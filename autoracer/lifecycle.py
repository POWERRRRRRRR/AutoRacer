"""Read an RC episode without trusting exit codes, event order or free-form log text."""
from pathlib import Path
import re

from .common import canonical, digest, file_hash, local, number, parse, require
from .experiments import EPISODE

MANIFEST = "manifests/session_manifest.json"
PLAN = "session/1-runtime-profile/mission.json"
OUTCOMES = ("finished", "cancelled_before_start", "preparation_failed", "runtime_fault",
            "recording_failed", "graph_exited", "interrupted", "started_unconfirmed_stop")
OWNERS = ("graph", "watcher", "recorder")
TRACE_KEYS = frozenset(("lifecycle", "events_sha256", "mission_sha256", "stop_confirmed", "cleanup_complete"))
PRE_START_EVENTS = frozenset({"preparing", "ready", "q_cancel", "operation_failed",
                              "cleanup_complete", "cleanup_failed"} |
                             {role + suffix for role in OWNERS for suffix in ("_started", "_reaped")})


def preparation_only(report):
    """Only a verified, wholly pre-start trace can rule out a start request."""
    events = report.get("events") or ()
    return (report.get("outcome") in ("preparation_failed", "cancelled_before_start")
            and report.get("stop_confirmed") is False and bool(events) and events[0] == "preparing"
            and events[-1] in ("cleanup_complete", "cleanup_failed")
            and PRE_START_EVENTS.issuperset(events))


def tracked(folder, doc):
    plan = folder / PLAN
    return bool(TRACE_KEYS.intersection(doc)) or plan.is_symlink() or plan.exists()


def stopped_state(evidence, start_ns, event_ns, *, live=False):
    """Use the same evidence rules for a live observation and a sealed journal."""
    require(isinstance(evidence, dict) and evidence.get("state") in ("FINISHED", "FAULT")
            and all(number(evidence.get(k)) for k in ("velocity", "stop_speed_mps", "fresh_until", "checked_at",
                                                      "stamp", "gear_stamp", "control_mode_stamp", "velocity_stamp"))
            and start_ns / 1e9 <= evidence["checked_at"] < evidence["fresh_until"]
            and evidence["checked_at"] <= event_ns / 1e9
            and abs(evidence["velocity"]) < evidence["stop_speed_mps"]
            and type(evidence.get("control_mode")) is int and evidence["control_mode"] in (0, 4)
            and type(evidence.get("gear")) is int and evidence["gear"] in (1, 22),
            "停稳证据不完整或不符合当次标准")
    # Historical journals only stored source stamps. Live feedback must also
    # prove reception after this start, in the supervisor's monotonic clock.
    if live or "oldest_received" in evidence or "latest_received" in evidence:
        require(number(evidence.get("oldest_received")) and number(evidence.get("latest_received"))
                and start_ns / 1e9 <= evidence["oldest_received"]
                <= evidence["latest_received"] <= evidence["checked_at"],
                "停稳反馈不属于本次启动时间窗")
    return evidence["state"]


def inspect_trace(folder, doc):
    """Project only validated, bounded lifecycle fields. Never export event detail strings."""
    raw = local(folder, "manifests/events.jsonl").read_bytes()
    require(doc.get("events_sha256") == digest(raw), "会话事件记录摘要不一致")
    rows = [parse(line) for line in raw.splitlines()]
    names = [row["event"] for row in rows]
    require(names and names == doc["lifecycle"] and names[0] == "preparing"
            and names[-1] in ("cleanup_complete", "cleanup_failed")
            and all(isinstance(name, str) and re.fullmatch("[a-z_]{1,48}", name) for name in names),
            "会话事件与清单不符")
    stamps = [row["monotonic_ns"] for row in rows]
    require(all(type(v) is int and v >= 0 for v in stamps) and stamps == sorted(stamps),
            "会话时钟无效")
    phases = ("preparing", "ready", "start_accepted", "active", "stopped_confirmed")
    positions = [names.index(k) for k in phases if k in names]
    require(positions == sorted(positions) and all(names.count(k) <= 1 for k in phases)
            and names.count("cleanup_complete") + names.count("cleanup_failed") == 1
            and ("active" not in names or "start_accepted" in names)
            and ("start_accepted" not in names or "ready" in names), "会话阶段顺序无效")
    owners, identities = {}, set()
    for role in OWNERS:
        start, end = role + "_started", role + "_reaped"
        require(names.count(end) <= names.count(start) <= 1, "进程归属事件不一致")
        if start not in names:
            continue
        ident = rows[names.index(start)]["detail"]
        require(re.fullmatch(r"PID/PGID=[1-9][0-9]*", ident) and ident not in identities, "无效的进程标识")
        identities.add(ident)
        require("ready" not in names or names.index(start) < names.index("ready"), "就绪后才创建进程")
        owners[role] = "unknown"
        if end in names:
            result = rows[names.index(end)]["detail"]
            require(names.index(start) < names.index(end)
                    and ("stopped_confirmed" not in names or names.index("stopped_confirmed") < names.index(end))
                    and result in (ident + " clean", ident + " forced"), "进程回收归属不一致")
            owners[role] = result.split()[-1]
    cleaned = names[-1] == "cleanup_complete"
    stop = "stopped_confirmed" in names
    require(doc["cleanup_complete"] is cleaned and doc["stop_confirmed"] is stop
            and (not cleaned or "unknown" not in owners.values()), "缺少回收或停稳证据")
    begin = (names.index("start_accepted") if "start_accepted" in names else
             max((i for i, name in enumerate(names) if name == "start_service_requested"), default=0))
    state = None
    if stop:
        row = rows[names.index("stopped_confirmed")]
        state = stopped_state(parse(row["detail"]), stamps[begin], row["monotonic_ns"])
    outcome = doc["run_outcome"]
    require(outcome in OUTCOMES, "未知的会话结果")
    if outcome == "finished":
        require(state == "FINISHED" and len(positions) == len(phases)
                and set(owners) == set(OWNERS)
                and not set(names).intersection({"runtime_fault", "runtime_lost", "recording_failed",
                                                "stop_unconfirmed", "graph_exited", "interrupted", "q_cancel"}),
                "会话缺少正常结束证据")
    elif outcome in ("preparation_failed", "cancelled_before_start"):
        require("start_accepted" not in names and (outcome != "cancelled_before_start" or "q_cancel" in names),
                "启动前结果和运行事件冲突")
    elif outcome == "runtime_fault":
        require("runtime_fault" in names or "runtime_lost" in names, "缺少运行故障事件")
    return dict(events=names, elapsed_ns=stamps[-1] - stamps[0], owners=owners,
                cleanup_complete=cleaned, stop_confirmed=stop)


def session(root, episode, expected=None):
    require(isinstance(episode, str) and EPISODE.fullmatch(episode), "无效的会话编号")
    prefix = f"data/episodes/{episode}/"
    manifest = local(Path(root), prefix + MANIFEST)
    return summarize(manifest.parents[1], parse(manifest.read_bytes()), expected)


def summarize(folder, doc, expected=None):
    episode = folder.name
    require(doc["episode_id"] == episode and doc["kind"] == "fixed_route_episode"
            and doc["schema_version"] == 1 and doc.get("credentials_recorded") is False
            and doc["status"] in ("CLOSED", "OPEN"), "会话身份或版本不符")
    report = dict(episode=episode, status="unverified", stop_confirmed=None, cleanup_complete=None,
                  execution_authorized=False)
    require(doc["status"] == "OPEN" or not tracked(folder, doc) or "lifecycle" in doc, "会话缺少运行事件")
    if doc["status"] == "OPEN" or "lifecycle" not in doc:
        report["status"] = "unsealed" if doc["status"] == "OPEN" else "legacy"
        return report
    report.update(inspect_trace(folder, doc))
    outcome = doc["run_outcome"]
    recording = doc["recording"]["status"]
    require(recording in ("COMPLETE", "INCOMPLETE", "NOT_STARTED", "FAILED"), "无效的录制状态")
    if (folder / PLAN).exists() or "mission_sha256" in doc or "ready" in report["events"]:
        from .mission import validate
        source = local(folder, PLAN)
        require(doc.get("mission_sha256") == file_hash(source), "会话中的任务文件已改变")
        plan = parse(source.read_bytes())
        validate(plan)
        require(plan["request"].get("vehicle") == "rc" and plan["request"]["environment"] == "vehicle"
                and (expected is None or canonical(plan) == canonical(expected)), "会话与已确认计划不符")
        report.update(plan_sha256=plan["plan_sha256"])
    status = "failed"
    if report["cleanup_complete"]:
        if outcome == "finished" and recording == "COMPLETE" and "forced" not in report["owners"].values():
            status = "completed"
        elif outcome == "cancelled_before_start":
            status = "cancelled"
    report.update(status=status, outcome=outcome, recording=recording)
    return report
