"""Persistent offline experiments. No web, ROS or driver imports."""

from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from threading import Event, RLock
import fcntl
import os
import re
import sqlite3
import stat
import time
import uuid

from .common import Invalid, cancel_event, canonical, digest, file_hash, local, number, parse, require
from .experiments import ACTIONS, EPISODE, REPLAYS, run_action

HERE = Path(__file__).resolve().parent
REVISION = "offline-4"
ACTIVE = ("queued", "running")
FINISHED = ("done", "failed", "cancelled", "interrupted")
ID = re.compile("[a-f0-9]{32}")
SHA = re.compile("[a-f0-9]{64}")


def revision():
    """Fingerprint the comparison code, independently of browser styling."""
    files = ("queue", "mission", "experiments", "common", "trajectory", "replay", "bag", "episode", "lifecycle", "turn", "pipeline", "tuning",
             "integration", "assets", "research", "research_probes", "vehicles")
    sources = {k: file_hash(HERE / (k + ".py")) for k in files if (HERE / (k + ".py")).is_file()}
    return REVISION + "-" + digest(canonical(sources))


def summary(row):
    return {k: row[k] for k in ("id", "episode", "action", "status", "created", "parent", "elapsed_ms")}


def export(row):
    """Export only bounded identifiers, fixed labels and numeric metrics. Never copy raw results."""
    require(row["status"] in FINISHED and row["execution_authorized"] is False, "unfinished experiment")
    require(ID.fullmatch(row["id"]) and (row["parent"] is None or ID.fullmatch(row["parent"]))
            and row["action"] in ACTIONS and (row["episode"] == "" or EPISODE.fullmatch(row["episode"]))
            and number(row["created"]) and (row["elapsed_ms"] is None or number(row["elapsed_ms"]))
            and SHA.fullmatch(row["request_sha256"]) and (row["manifest"] is None or SHA.fullmatch(row["manifest"]))
            and re.fullmatch(r"offline-[0-9]+-[a-f0-9]{64}", row["revision"]), "invalid experiment metadata")
    history = row["history"]
    require(history and all(state in ACTIVE + FINISHED and number(t) for state, t in history)
            and history[-1][0] == row["status"], "invalid experiment history")
    report = dict(**summary(row), history=history, revision=row["revision"], manifest=row["manifest"],
                  request_sha256=row["request_sha256"], execution_authorized=False)
    if row["status"] == "done":
        result = row["result"]
        metrics = {}
        for field in ("paired", "target_controller_mae_mps", "comparison_gate_mae_mps",
                      "improvement_m", "verified_files", "declared_messages"):
            if number(result.get(field)):
                metrics[field] = result[field]
        metric = result.get("metric", {})
        if metric.get("metric") == "speed_tracking_mae" and metric.get("unit") == "m/s":
            metrics.update({"speed_mae_mps": metric["value"], "valid": metric["valid"],
                            "feedback": metric["feedback"]})
        for name in ("straight", "turn"):
            track = result.get("trajectories", {}).get(name)
            if track:
                for field in ("evaluated", "excluded", "mean_endpoint_error_m", "horizon_s"):
                    metrics[name + "_" + field] = track[field]
        require(all(value is None or number(value) for value in metrics.values()), "invalid experiment metric")
        report.update(metrics=metrics, result_sha256=digest(canonical(result)))
    return report


def compare(a, b):
    require(a["status"] == b["status"] == "done", "incomplete experiment")
    require(a["revision"] == b["revision"] and a["episode"] == b["episode"], "different source")
    require({a["action"], b["action"]} == {"replay", "straight"}, "select a straight and a replay job")
    if a["action"] == "replay":
        a, b = b, a
    x, y = a["result"], b["result"]
    require(
        all(x[k] == y[k] for k in ("manifest", "stream_sha256", "profile_sha256", "dbs", "metric")),
        "different data, metric or window",
    )
    left = x["trajectories"]["straight"]
    require("turn" in y["trajectories"], "turn implementation unavailable")
    right = y["trajectories"]["turn"]
    require(
        all(left[k] == right[k] for k in ("reference", "horizon_s", "evaluated", "excluded"))
        and left["evaluated"] > 0,
        "unequal reference coverage",
    )
    return dict(
        left="straight",
        right="turn",
        delta_m=right["mean_endpoint_error_m"] - left["mean_endpoint_error_m"],
        samples=left["evaluated"],
        metric=x["metric"],
        reference=left["reference"],
    )


class _Cancellation(Event):
    """Poll local cancellation at checkpoints, including requests from another terminal."""
    def __init__(self, jobs, key):
        super().__init__()
        self.jobs, self.key, self.next_check = jobs, key, 0

    def is_set(self):
        now = time.monotonic()
        if not super().is_set() and now >= self.next_check:
            self.next_check = now + .05
            if self.jobs.get(self.key)["status"] == "cancelled":
                self.set()
        return super().is_set()


def _private(path):
    info = path.lstat()
    require(info.st_uid == os.getuid() and stat.S_ISREG(info.st_mode) and info.st_nlink == 1
            and info.st_mode & 0o077 == 0, "unsafe experiment state file")


def _local_state(state):
    require(state.is_absolute() and state.resolve() == state, "invalid local state directory")
    state.mkdir(mode=0o700, parents=True, exist_ok=True)
    info = state.lstat()
    require(info.st_uid == os.getuid() and info.st_mode & 0o077 == 0, "private experiment directory required")
    for name in ("console.lock", "experiments.sqlite3"):
        path = state / name
        try:
            path.touch(mode=0o600, exist_ok=False)
        except FileExistsError:
            pass
        _private(path)
    for path in state.glob("experiments.sqlite3-*"):
        _private(path)


class Experiments:
    def __init__(self, workspace, state, *, local_mode=False):
        self.root = Path(workspace).resolve()
        self.inputs = self.root / "data/episodes"
        if local_mode:
            _local_state(state)
        else:
            state.mkdir(mode=0o700, parents=True, exist_ok=True)
        self.owner = (state / "console.lock").open("a")
        try:
            fcntl.flock(self.owner, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            self.owner.close()
            require(local_mode, "console already using this state directory")
        self.events = {}
        self.revision = revision()
        self.db = sqlite3.connect(state / "experiments.sqlite3", check_same_thread=False)
        self.lock = RLock()
        self.pool = ThreadPoolExecutor(max_workers=1)
        self.db.execute(
            "CREATE TABLE IF NOT EXISTS jobs(id TEXT PRIMARY KEY, ticket TEXT UNIQUE, data TEXT)"
        )
        # A restarted console never retries an interrupted request.
        if self.owner.closed:
            return
        for (item,) in self.db.execute("SELECT data FROM jobs").fetchall():
            row = parse(item)
            if row["status"] in ("running", "queued"):
                row.update(status="interrupted")
                self._update(row, item)

    def _update(self, row, previous=None):
        # Compare and replace. A concurrent cancellation must win over a late result.
        row.setdefault("history", []).append([row["status"], time.time()])
        updated = self.db.execute("UPDATE jobs SET data=? WHERE id=? AND (? IS NULL OR data=?)",
                                  (canonical(row), row["id"], previous, previous))
        self.db.commit()
        return updated.rowcount == 1

    def _get(self, key):
        item = self.db.execute("SELECT data FROM jobs WHERE id=?", (key,)).fetchone()
        require(item is not None, "unknown job")
        return parse(item[0])

    def get(self, key):
        with self.lock:
            return self._get(key)

    def list(self):
        with self.lock:
            return [
                summary(parse(row[0]))
                for row in self.db.execute("SELECT data FROM jobs ORDER BY rowid DESC")
            ]

    def episodes(self):
        if not self.inputs.is_dir():
            return []
        return sorted(
            (
                p.name
                for p in self.inputs.iterdir()
                if EPISODE.fullmatch(p.name)
                and not p.is_symlink()
                and (p / "manifests/session_manifest.json").is_file()
            ),
            reverse=True,
        )

    def plan(self, action, episode, parent=None):
        require(action in ACTIONS, "invalid request")
        if action == "research":
            episode = ""
        else:
            require(episode in self.episodes(), "unknown episode")
        if parent is not None:
            origin = self.get(parent)
            require(origin["action"] == action and origin["episode"] == episode and origin["status"] in FINISHED,
                    "not a retry of this experiment")
        path = self.inputs / episode
        manifest = file_hash(local(path, "manifests/session_manifest.json")) if episode else None
        plan_sha256 = None
        if action in REPLAYS:
            from .mission import resolve
            plan = resolve(dict(environment="replay", episode=episode, action=action), episode_path=path)
            require(manifest == plan["manifest_sha256"], "input changed")
            plan_sha256 = plan["plan_sha256"]
        elif action == "tune":
            from .replay import eligible_session
            require(eligible_session(path)["manifest_sha256"] == manifest, "input changed")
        return dict(action=action, episode=episode, manifest=manifest, parent=parent, revision=self.revision,
                    plan_sha256=plan_sha256,
                    request_sha256=digest(canonical([action, episode, manifest, parent, self.revision, plan_sha256])),
                    execution_authorized=False)

    def submit(self, ticket, action, episode, parent=None, expect=None):
        require(ID.fullmatch(ticket) and action in ACTIONS, "invalid request")
        if action == "research":
            episode = ""
        with self.lock:
            old = self.db.execute("SELECT data FROM jobs WHERE ticket=?", (ticket,)).fetchone()
            if old:
                row = parse(old[0])
                require(
                    (action, episode, parent) == (row["action"], row["episode"], row["parent"])
                    and (expect is None or row["request_sha256"] == expect),
                    "ticket already used",
                )
                return row["id"]
            require(not self.owner.closed, "本地实验正在运行，请先查看或取消该任务")
            plan = self.plan(action, episode, parent)
            require(expect is None or expect == plan["request_sha256"], "实验预览已变化")
            key = uuid.uuid4().hex
            row = dict(plan, id=key, created=time.time(), status="queued", elapsed_ms=None)
            row["history"] = [["queued", row["created"]]]
            self.db.execute("INSERT INTO jobs VALUES(?,?,?)", (key, ticket, canonical(row)))
            self.db.commit()
            self.events[key] = _Cancellation(self, key)
            self.pool.submit(self._run, key)
            return key

    def cancel(self, key):
        with self.lock:
            while True:
                row = self._get(key)
                if row["status"] not in ACTIVE:
                    return summary(row)
                previous = canonical(row)
                row["elapsed_ms"] = max(0, round(1000 * (time.time() - row["history"][-1][1])))
                row["status"] = "cancelled"
                if self._update(row, previous):
                    if key in self.events:
                        self.events[key].set()
                    return summary(row)

    def _run(self, key):
        with self.lock:
            row = self._get(key)
            if row["status"] != "queued":
                self.events.pop(key)
                return
            previous = canonical(row)
            row["status"] = "running"
            if not self._update(row, previous):
                self.events.pop(key)
                return
            running = canonical(row)
        start = time.monotonic()
        token = cancel_event.set(self.events[key])
        try:
            require(self.revision == revision(), "source changed, restart console")
            result = self.compute(row)
            row.update(result=result, status="done")
        except Invalid as exc:
            row.update(error=str(exc), status="failed")
        except Exception:
            row.update(error="input unreadable or unsupported", status="failed")
        finally:
            cancel_event.reset(token)
        row["elapsed_ms"] = round(1000 * (time.monotonic() - start))
        with self.lock:
            self.events.pop(key)
            self._update(row, running)

    def compute(self, row):
        action = row["action"]
        if action == "research":
            return run_action(self.root, action, None)
        path = self.inputs / row["episode"]
        require(
            not path.is_symlink()
            and file_hash(local(path, "manifests/session_manifest.json")) == row["manifest"],
            "input changed",
        )
        return run_action(self.root, action, path, expect=row.get("plan_sha256"))

    def close(self):
        self.pool.shutdown()
        self.db.close()
        self.owner.close()

    def handle(self, op, item):
        """The same operation boundary for the local terminal and loopback clients."""
        if op == "job-plan":
            return self.plan(**item)
        if op == "submit":
            return dict(id=self.submit(**item))
        if op == "retry":
            require(set(item) == {"id", "ticket"}, "invalid retry")
            old = self.get(item["id"])
            return dict(id=self.submit(item["ticket"], old["action"], old["episode"], old["id"]))
        if op == "compare":
            require(set(item) == {"a", "b"}, "invalid comparison")
            return compare(self.get(item["a"]), self.get(item["b"]))
        require(set(item) == {"id"} and op in ("job", "cancel", "export"), "invalid experiment operation")
        if op == "cancel":
            return self.cancel(item["id"])
        row = self.get(item["id"])
        return export(row) if op == "export" else row
