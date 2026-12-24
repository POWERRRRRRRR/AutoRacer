#!/usr/bin/env python3
"""RC episode storage. Only AutoRacer owns vehicle lifecycle/actions."""

from __future__ import annotations

import argparse
from contextlib import closing
from datetime import datetime
import hashlib
import json
import os
from pathlib import Path
import re
import shutil
import signal
import sqlite3
import subprocess
import sys
import tempfile
import time


if __name__ == "__main__":
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from autoracer.source import capture

RESERVED_BYTES = 5 * 1024**3
SPLIT_BYTES = 256 * 1024**2
SPLIT_SECONDS = 60
FRESH_SECONDS = 3.0
TOPICS = (
    "/planning/avoidance/reference", "/planning/avoidance/trajectory",
    "/planning/avoidance/path", "/planning/avoidance/status",
    "/perception/road/camera_grid", "/perception/road/lidar_grid",
    "/perception/road/local_grid", "/perception/road/obstacle_grid",
    "/perception/road/status", "/perception/road/map_constraints",
    "/planning/global_trajectory", "/planning/trajectory", "/planning/route_state",
    "/control/trajectory_follower/control_cmd", "/control/command/control_cmd",
    "/control/command/gear_cmd", "/control/command/emergency_cmd",
    "/vehicle_cmd_gate/is_filter_activated", "/vehicle_cmd_gate/is_filter_activated/flag",
    "/controller/output/lateral_diagnostic", "/controller/output/longitudinal_diagnostic",
    "/vehicle/status/velocity_status", "/vehicle/status/steering_status",
    "/vehicle/status/control_mode", "/vehicle/status/gear_status", "/vehicle/status/battery_state",
    "/sensing/imu/raw/imu_data", "/localization/kinematic_state", "/localization/acceleration",
    "/localization/pose_estimator/pose_with_covariance", "/api/localization/initialization_state",
    "/initialpose", "/system/race_runtime/state", "/system/operation_mode/state",
    "/api/autoware/get/engage", "/diagnostics", "/tf", "/tf_static", "/rosout",
)
GNSS_TOPICS = ("/sensing/gnss/pose_with_covariance", "/sensing/gnss/fixed")
LATCHED_TOPICS = {
    "/perception/road/map_constraints",
    "/planning/global_trajectory", "/planning/route_state", "/tf_static",
    "/api/localization/initialization_state", "/system/race_runtime/state",
    "/system/operation_mode/state", "/api/autoware/get/engage",
    "/vehicle_cmd_gate/is_filter_activated", "/vehicle_cmd_gate/is_filter_activated/flag",
}
SENSOR_TOPICS = {
    "/perception/road/camera_grid", "/perception/road/lidar_grid",
    "/perception/road/local_grid", "/perception/road/obstacle_grid",
    "/sensing/imu/raw/imu_data", "/diagnostics", "/tf", "/rosout",
    "/localization/pose_estimator/pose_with_covariance", *GNSS_TOPICS,
}
BEFORE_START_TOPICS = (
    "/planning/global_trajectory", "/planning/trajectory", "/tf_static",
    "/system/race_runtime/state", "/sensing/imu/raw/imu_data",
    "/vehicle/status/velocity_status", "/vehicle/status/steering_status",
    "/localization/kinematic_state", "/localization/pose_estimator/pose_with_covariance",
)
ACTIVE_TOPICS = (
    "/control/trajectory_follower/control_cmd", "/control/command/control_cmd",
    "/vehicle_cmd_gate/is_filter_activated",
    "/controller/output/lateral_diagnostic", "/controller/output/longitudinal_diagnostic",
)
MODES = ("ndt_only", "ndt_gnss_init", "ndt_gnss_fusion")


def now() -> str:
    return datetime.now().astimezone().isoformat(timespec="milliseconds")


def sync_directory(path: Path) -> None:
    fd = os.open(path, os.O_RDONLY | os.O_DIRECTORY)
    try:
        os.fsync(fd)
    finally:
        os.close(fd)


def atomic_json(path: Path, value: dict) -> None:
    atomic_text(path, json.dumps(value, ensure_ascii=False, sort_keys=True) + "\n")


def atomic_text(path: Path, value: str) -> None:
    descriptor, name = tempfile.mkstemp(prefix=f".{path.name}.", dir=path.parent)
    temporary = Path(name)
    try:
        with os.fdopen(descriptor, "w", encoding="utf-8") as stream:
            stream.write(value)
            stream.flush()
            os.fsync(stream.fileno())
        os.replace(temporary, path)
        sync_directory(path.parent)
    finally:
        temporary.unlink(missing_ok=True)


def read_json(path: Path) -> dict:
    return json.loads(path.read_text(encoding="utf-8"))


def digest(path: Path) -> str:
    checksum = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            checksum.update(block)
    return checksum.hexdigest()


def disk_error(path: Path) -> str:
    available = shutil.disk_usage(path).free
    return "" if available >= RESERVED_BYTES else f"磁盘剩余空间低于 5 GiB：{available} bytes"


def create_episode(product: Path, campaign: Path | None = None) -> Path:
    product = product.resolve()
    campaign = campaign or product / "data"
    episodes = campaign / "episodes"
    episodes.mkdir(parents=True, exist_ok=True)
    error = disk_error(episodes)
    if error:
        raise RuntimeError(error)
    stamp = datetime.now().astimezone().strftime("%Y%m%dT%H%M%S%z-")
    episode = Path(tempfile.mkdtemp(prefix=stamp, dir=episodes))
    for name in ("raw", "session/ros-cli", "manifests/config_snapshot"):
        (episode / name).mkdir(parents=True)
    manifest = {
        "schema_version": 1, "kind": "fixed_route_episode", "episode_id": episode.name,
        "created_at": now(), "status": "OPEN", "run_outcome": "not_started",
        "recording": {"status": "NOT_STARTED"}, "credentials_recorded": False,
        "product": capture(product, episode / "manifests"),
    }
    # Preserve even an invalid profile if preparation fails before configure().
    source = product / "src/platform/rc/autoracer_rc_bringup/config/rc/driving_profiles.yaml"
    if source.is_file():
        snapshot = episode / "manifests/config_snapshot/initial_driving_profiles.yaml"
        with source.open("rb") as src, snapshot.open("xb") as dst:
            shutil.copyfileobj(src, dst)
            dst.flush()
            os.fsync(dst.fileno())
        manifest["initial_profile"] = {
            "source": str(source), "snapshot": str(snapshot.relative_to(episode)),
            "sha256": digest(snapshot),
        }
    atomic_json(episode / "manifests/session_manifest.json", manifest)
    # The fixed name only points to evidence; it never replaces an Episode.
    link = campaign / f".latest-{episode.name}"
    link.symlink_to(Path("episodes") / episode.name, target_is_directory=True)
    os.replace(link, campaign / "latest")
    sync_directory(episodes)
    sync_directory(campaign)
    event(episode, "preparing")
    return episode


def event(episode: Path, name: str, detail: str = "") -> None:
    value = {"time": now(), "time_ns": time.time_ns(), "monotonic_ns": time.monotonic_ns(),
             "event": name, "detail": detail}
    with (episode / "manifests/events.jsonl").open("a", encoding="utf-8") as stream:
        stream.write(json.dumps(value, ensure_ascii=False) + "\n")
        stream.flush()
        os.fsync(stream.fileno())
    if name in {"active", "stopped_confirmed", "start_accepted"}:
        atomic_json(episode / "manifests/run_phase.json", value)


def topics_for_mode(mode: str) -> tuple[str, ...]:
    if mode not in MODES:
        raise ValueError(f"unsupported localization mode: {mode}")
    return TOPICS if mode == "ndt_only" else TOPICS + GNSS_TOPICS


def configure(episode: Path, product: Path, map_id: str, mode: str, resolved: Path,
              avoidance: str = "off") -> None:
    import yaml
    if not re.fullmatch(r"[a-zA-Z0-9_-]+", map_id):
        raise ValueError("invalid map_id")
    resolved.resolve().relative_to((episode / "session").resolve())
    profile = read_json(resolved)
    snapshot = episode / "manifests/config_snapshot"
    sources = [
        product / "src/platform/rc/autoracer_rc_bringup/config/rc/driving_profiles.yaml",
        product / "src/platform/rc/autoracer_rc_description/config/sensor_extrinsics.yaml",
        product / "courses" / map_id / "manifest.json",
    ]
    sources += [product / "maps" / map_id / name for name in (
        "input_contract.json", "release_manifest.json", "map_projector_info.yaml",
        "pointcloud_map_metadata.yaml",
    )]
    if avoidance not in ("off", "shadow", "enabled"):
        raise ValueError("unknown avoidance mode")
    if avoidance != "off":
        sources.append(product / "maps" / map_id / "indoor_perception.json")
    inputs = []
    for source in sources:
        if not source.is_file():
            continue  # Asset validity is checked by the existing formal loader.
        relative = source.relative_to(product)
        destination = snapshot / relative
        destination.parent.mkdir(parents=True, exist_ok=True)
        with source.open("rb") as src, destination.open("xb") as dst:
            shutil.copyfileobj(src, dst)
            dst.flush()
            os.fsync(dst.fileno())
        inputs.append({"source": str(source), "snapshot": str(destination.relative_to(episode)),
                       "sha256": digest(destination)})
    if avoidance != "off":
        folder = snapshot / "maps" / map_id
        if digest(folder / "indoor_perception.json") != read_json(folder / "release_manifest.json").get(
                "perception_contract_sha256"):
            raise ValueError("recorded perception contract differs from published map")
    selected = topics_for_mode(mode)
    qos = {topic: {"history": "keep_last", "depth": 100,
                   "reliability": "best_effort" if topic in SENSOR_TOPICS else "reliable",
                   "durability": "transient_local" if topic in LATCHED_TOPICS else "volatile"}
           for topic in selected}
    for name, text in (
        ("recording_qos.yaml", yaml.safe_dump(qos, sort_keys=True)),
        ("recording_storage.yaml", 'write:\n  pragmas: ["journal_mode=WAL", "synchronous=FULL"]\n'),
    ):
        with (episode / "manifests" / name).open("x", encoding="utf-8") as stream:
            stream.write(text)
            stream.flush()
            os.fsync(stream.fileno())
    manifest = read_json(episode / "manifests/session_manifest.json")
    manifest.update({"map_id": map_id, "localization_mode": mode, "avoidance_mode": avoidance, "inputs": inputs,
                     "resolved_profile": str(resolved.relative_to(episode)),
                     "resolved_profile_sha256": digest(resolved),
                     "profile": profile, "requested_topics": list(selected),
                     "storage": {"plugin": "sqlite3", "preset": "resilient", "cache_bytes": 0,
                                 "split_bytes": SPLIT_BYTES, "split_seconds": SPLIT_SECONDS,
                                 "reserved_bytes": RESERVED_BYTES}})
    atomic_json(episode / "manifests/session_manifest.json", manifest)


class BagProgress:
    """Read committed SQLite rows incrementally, without scanning old messages each second."""

    def __init__(self) -> None:
        self.offsets: dict[str, int] = {}
        self.topics: dict[str, dict] = {}
        self.messages = 0

    def update(self, bag: Path) -> None:
        for database in bag.glob("*.db3"):
            key = str(database)
            with closing(sqlite3.connect(database.resolve().as_uri() + "?mode=ro", uri=True, timeout=0.05)) as db:
                db.execute("BEGIN")
                # A newly opened split may not yet have its schema committed.
                if not db.execute("SELECT name FROM sqlite_master WHERE name='messages'").fetchone():
                    continue
                high = db.execute("SELECT COALESCE(MAX(id), 0) FROM messages").fetchone()[0]
                previous = self.offsets.get(key, 0)
                if high <= previous:
                    continue
                metadata = {row[0]: row[1:] for row in db.execute(
                    "SELECT id, name, type, offered_qos_profiles FROM topics")}
                for topic_id, count, first, last in db.execute(
                    "SELECT topic_id, COUNT(*), MIN(timestamp), MAX(timestamp) FROM messages "
                    "WHERE id > ? AND id <= ? GROUP BY topic_id", (previous, high)
                ):
                    name, type_name, qos = metadata[topic_id]
                    item = self.topics.setdefault(name, {"type": type_name, "offered_qos_profiles": qos,
                                                        "count": 0, "first_ns": first, "last_ns": last})
                    item["count"] += count
                    item["first_ns"] = min(item["first_ns"], first)
                    item["last_ns"] = max(item["last_ns"], last)
                    self.messages += count
                self.offsets[key] = high

    def missing(self, required: tuple[str, ...], timestamp_ns: int,
                *, fresh_latched: bool = False) -> list[str]:
        return [name for name in required if name not in self.topics or
                ((fresh_latched or name not in LATCHED_TOPICS) and
                 timestamp_ns - self.topics[name]["last_ns"] > FRESH_SECONDS * 1e9)]


def recorder_command(episode: Path, mode: str) -> list[str]:
    return ["ros2", "bag", "record", "--storage", "sqlite3", "--storage-preset-profile", "resilient",
            "--storage-config-file", str(episode / "manifests/recording_storage.yaml"),
            "--max-cache-size", "0", "--max-bag-size", str(SPLIT_BYTES),
            "--max-bag-duration", str(SPLIT_SECONDS),
            "--qos-profile-overrides-path", str(episode / "manifests/recording_qos.yaml"),
            "--output", str(episode / "raw/rosbag2"), *topics_for_mode(mode)]


def record(episode: Path, mode: str) -> int:
    if (episode / "raw/rosbag2").exists():
        raise RuntimeError("bag already exists; refusing to overwrite or resume it")
    stopping = False
    def stop_signal(_signum, _frame):
        nonlocal stopping
        stopping = True
    signal.signal(signal.SIGINT, stop_signal)
    signal.signal(signal.SIGTERM, stop_signal)
    progress = BagProgress()
    fault = ""
    child = None
    forced = False
    command = recorder_command(episode, mode)
    atomic_json(episode / "manifests/record_command.json", {"argv": command})
    status_path = episode / "manifests/recording_status.json"
    last_progress = time.monotonic()
    data_ready_seen = False
    try:
        error = disk_error(episode)
        if error:
            raise RuntimeError(error)
        with (episode / "session/recorder.log").open("xb") as log:
            # Inherit the helper's owned process group; SIGKILL of the helper
            # must not leave a recorder outside AutoRacer's cleanup boundary.
            child = subprocess.Popen(command, stdin=subprocess.DEVNULL, stdout=log, stderr=log)
            while not stopping:
                if child.poll() is not None:
                    fault = fault or f"rosbag recorder 意外退出：{child.returncode}"
                    break
                fault = fault or disk_error(episode)
                previous = progress.messages
                try:
                    progress.update(episode / "raw/rosbag2")
                except sqlite3.OperationalError:
                    # Short schema creation/checkpoint locks are not recording failures.
                    pass
                missing = progress.missing(BEFORE_START_TOPICS, time.time_ns())
                # Startup may contain only logs while drivers and manual
                # localization initialize. Arm the existing stall check once
                # the full set of before-start data has actually been recorded.
                if not missing:
                    data_ready_seen = True
                if progress.messages > previous:
                    last_progress = time.monotonic()
                elif data_ready_seen and time.monotonic() - last_progress > FRESH_SECONDS:
                    fault = fault or "bag 超过 3 秒没有新的已提交数据"
                phase_path = episode / "manifests/run_phase.json"
                phase = read_json(phase_path) if phase_path.exists() else {}
                if (phase.get("event") == "active" and
                        time.monotonic_ns() - phase["monotonic_ns"] > FRESH_SECONDS * 1e9):
                    active_missing = progress.missing(ACTIVE_TOPICS, time.time_ns(), fresh_latched=True)
                    if active_missing:
                        fault = fault or "运行中缺少记录数据：" + ", ".join(active_missing)
                atomic_json(status_path, {
                    "updated_at": now(), "heartbeat_monotonic_ns": time.monotonic_ns(),
                    "pid": os.getpid(), "recorder_pid": child.pid, "fault": fault,
                    "ready": not fault and not missing, "missing_before_start": missing,
                    "message_count": progress.messages, "topics": progress.topics,
                })
                # Continue collecting after a latched fault while the formal
                # entry requests and confirms stopping. No vehicle actions here.
                time.sleep(0.5)
    except Exception as error:
        fault = fault or f"记录写入失败：{error}"
        print(fault, file=sys.stderr, flush=True)
    finally:
        if child is not None and child.poll() is None:
            # The entry sends SIGINT to the whole owned group. Never send a
            # second interrupt while rosbag is flushing that first one.
            if not stopping:
                child.send_signal(signal.SIGINT)
            try:
                child.wait(timeout=15)
            except subprocess.TimeoutExpired:
                forced = True
                child.terminate()
                try:
                    child.wait(timeout=3)
                except subprocess.TimeoutExpired:
                    child.kill()
                    child.wait()
        try:
            progress.update(episode / "raw/rosbag2")
            result = {"stopped_at": now(), "requested_stop": stopping, "forced": forced,
                      "exit_code": None if child is None else child.returncode,
                      "fault": fault, "message_count": progress.messages, "topics": progress.topics}
            atomic_json(episode / "manifests/recording_result.json", result)
        except Exception as error:
            print(f"无法完成录制收尾，保留未完成记录：{error}", file=sys.stderr)
            fault = fault or str(error)
    return 1 if fault or forced else 0


def check(episode: Path, expected_pid: int) -> tuple[int, str]:
    try:
        state = read_json(episode / "manifests/recording_status.json")
        if state["pid"] != expected_pid:
            return 1, "记录进程身份不一致"
        age = (time.monotonic_ns() - state["heartbeat_monotonic_ns"]) / 1e9
        if age < 0 or age > FRESH_SECONDS:
            return 1, "记录监测状态已过期"
        if state.get("fault"):
            return 1, state["fault"]
        if state["ready"]:
            return 0, f"记录中 / 已写入 {state['message_count']} 条"
        return 2, "等待记录数据：" + ", ".join(state["missing_before_start"])
    except FileNotFoundError:
        return 2, "记录器正在启动"
    except (ValueError, KeyError, OSError) as error:
        return 1, f"记录状态不可读：{error}"


def group_alive(pgid: int, owner: str | None = None) -> bool:
    """Ignore adopted zombies, but include children of an already-dead supervisor."""
    if pgid <= 1:
        raise ValueError("invalid owned process group")
    if owner is not None and not re.fullmatch(r"[a-f0-9-]{36}", owner):
        raise ValueError("invalid process ownership")
    found = False
    for process in Path("/proc").iterdir():
        if not process.name.isdecimal():
            continue
        try:
            fields = (process / "stat").read_bytes().rsplit(b")", 1)[1].split()
            if fields[0] == b"Z" or int(fields[2]) != pgid:
                continue
            if owner is not None:
                marker = f"AUTORACER_RC_OWNER={owner}".encode()
                if int(fields[3]) != pgid:
                    raise RuntimeError("process ownership mismatch")
                env = (process / "environ").read_bytes()
                # During execve /proc can briefly return zero bytes even when
                # both images carry the owner. Never retry a different owner
                # or signal a process based on an empty snapshot.
                for pause in (.003, .010, .020):
                    if env:
                        break
                    time.sleep(pause)
                    again = (process / "stat").read_bytes().rsplit(b")", 1)[1].split()
                    if (again[2], again[3], again[19]) != (fields[2], fields[3], fields[19]):
                        raise RuntimeError("process ownership mismatch")
                    fields = again
                    if fields[0] == b"Z":
                        break
                    env = (process / "environ").read_bytes()
                if fields[0] == b"Z":
                    continue
                if marker not in env.split(b"\0"):
                    raise RuntimeError("process ownership mismatch")
            found = True
        except (FileNotFoundError, ProcessLookupError):
            continue
    if not found:
        # A caller racing setsid() must not lose track of the child or
        # signal a bare PID that may now refer to a different process.
        try:
            state = Path(f"/proc/{pgid}/stat").read_bytes().rsplit(b")", 1)[1].split()
            if state[0] != b"Z":
                raise RuntimeError("expected session leader has a different process group")
        except (FileNotFoundError, ProcessLookupError):
            pass
    return found


def stop_group(pgid: int, owner: str, role: str) -> bool:
    """Signal only the matching private session, including survivors of a failed leader."""
    grace = {"graph": (8, 4), "watcher": (2, 2), "recorder": (20, 3)}[role]
    forced = False
    for signum, seconds in zip((signal.SIGINT, signal.SIGTERM, signal.SIGKILL), (*grace, 2)):
        if not group_alive(pgid, owner):
            return forced
        try:
            os.killpg(pgid, signum)
        except ProcessLookupError:
            return forced
        forced |= signum != signal.SIGINT
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            # After a signal, Linux may revoke /proc/<pid>/environ before
            # reporting zombie state. Recheck ownership before every signal.
            if not group_alive(pgid):
                return forced
            time.sleep(0.1)
    raise RuntimeError("owned process group still alive")


def seal(episode: Path, outcome: str, detail: str, forced: bool = False) -> dict:
    import yaml
    manifest_path = episode / "manifests/session_manifest.json"
    manifest = read_json(manifest_path)
    if manifest["status"] == "CLOSED":
        return manifest  # Cleanup paths may converge; never rewrite a closed Episode.
    result_path = episode / "manifests/recording_result.json"
    result = read_json(result_path) if result_path.exists() else {}
    bag = episode / "raw/rosbag2"
    complete = False
    error = ""
    try:
        if bag.exists():
            metadata = yaml.safe_load((bag / "metadata.yaml").read_text())["rosbag2_bagfile_information"]
            progress = BagProgress()
            progress.update(bag)
            expected_files = set(metadata["relative_file_paths"])
            actual_files = {path.name for path in bag.glob("*.db3")}
            complete = (result.get("requested_stop") is True and result.get("exit_code") == 0 and
                        not result.get("forced") and not result.get("fault") and not forced and
                        expected_files == actual_files and progress.messages > 0 and
                        progress.messages == metadata["message_count"])
            result["topics"] = progress.topics
            result["message_count"] = progress.messages
            if outcome == "finished":
                required_missing = [name for name in BEFORE_START_TOPICS + ACTIVE_TOPICS
                                    if name not in progress.topics]
                result["missing_run_topics"] = required_missing
                complete = complete and not required_missing
    except (OSError, KeyError, TypeError, ValueError, sqlite3.Error, yaml.YAMLError) as failure:
        error = str(failure)
    hashes = []
    for path in sorted(bag.glob("*")):
        if path.is_file():
            hashes.append({"path": str(path.relative_to(episode)), "size_bytes": path.stat().st_size,
                           "sha256": digest(path)})
    # Derived index is replaceable until the manifest closes. A failed final
    # fsync must be retryable without changing any original bag bytes.
    atomic_text(episode / "manifests/raw_sha256.txt",
                "".join(f"{item['sha256']}  {item['path']}\n" for item in hashes))
    result.update({"status": "COMPLETE" if complete else "INCOMPLETE" if bag.exists() else "NOT_STARTED",
                   "validation_error": error, "files": hashes})
    journal = episode / "manifests/events.jsonl"
    events = [json.loads(line)["event"] for line in journal.read_text().splitlines()]
    manifest.update({"lifecycle": events, "events_sha256": digest(journal),
                     "stop_confirmed": events.count("stopped_confirmed") == 1,
                     "cleanup_complete": events[-1:] == ["cleanup_complete"] and events.count("cleanup_complete") == 1
                     and "cleanup_failed" not in events})
    mission = episode / "session/1-runtime-profile/mission.json"
    if mission.exists():
        if not mission.is_file() or mission.resolve() != mission:
            raise ValueError("invalid session mission path")
        manifest["mission_sha256"] = digest(mission)
    manifest.update({"status": "CLOSED", "ended_at": now(), "run_outcome": outcome,
                     "end_detail": detail, "recording": result})
    atomic_json(manifest_path, manifest)
    return manifest


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="action", required=True)
    stop = sub.add_parser("stop-group")
    stop.add_argument("--pgid", type=int, required=True)
    stop.add_argument("--owner", required=True)
    stop.add_argument("--role", choices=("graph", "watcher", "recorder"), required=True)
    for action in ("configure", "record", "seal"):
        command = sub.add_parser(action)
        command.add_argument("--episode", type=Path, required=True)
        if action in ("configure", "record"):
            command.add_argument("--mode", choices=MODES, required=True)
        if action == "configure":
            command.add_argument("--product-root", type=Path, required=True)
            command.add_argument("--map-id", required=True)
            command.add_argument("--resolved", type=Path, required=True)
            command.add_argument("--avoidance", choices=("off", "shadow", "enabled"), default="off")
        elif action == "seal":
            command.add_argument("--outcome", required=True)
            command.add_argument("--detail", default="")
            command.add_argument("--forced", action="store_true")
    args = parser.parse_args()
    try:
        if args.action == "stop-group":
            print("forced" if stop_group(args.pgid, args.owner, args.role) else "clean")
        elif args.action == "configure":
            configure(args.episode, args.product_root, args.map_id, args.mode, args.resolved, args.avoidance)
        elif args.action == "record":
            return record(args.episode, args.mode)
        elif args.action == "seal":
            result = seal(args.episode, args.outcome, args.detail, args.forced)
            print(result["recording"]["status"])
    except Exception as error:
        print(f"记录数据失败：{error}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
