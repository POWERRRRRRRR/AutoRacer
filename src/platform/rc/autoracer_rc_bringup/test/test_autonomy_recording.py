"""RC session evidence and operator lifecycle, without ROS or hardware."""

import ctypes
import errno
import os
import signal
import sqlite3
import subprocess
import sys
import termios
import time
import uuid

import pytest
import yaml
from rc_source import ROOT

from autoracer import lifecycle, mission, rc, rc_runtime
from autoracer.common import Invalid, canonical
from scripts import autoracer_rc_run_recording as recording


PROFILE = "src/platform/rc/autoracer_rc_bringup/config/rc/driving_profiles.yaml"
PLAN = mission.seal(dict(environment="vehicle", vehicle="rc", localization="ndt_only"),
                    {"example": "isolated"}, {})


def test_indoor_evidence_topics_match_publisher_qos():
    for topic in ('/perception/road/local_grid', '/perception/road/obstacle_grid'):
        assert topic in recording.TOPICS and topic in recording.SENSOR_TOPICS
    assert '/perception/road/map_constraints' in recording.LATCHED_TOPICS
    assert '/perception/road/status' in recording.TOPICS


@pytest.fixture
def product(tmp_path, monkeypatch):
    root = tmp_path / "product"
    (root / PROFILE).parent.mkdir(parents=True)
    (root / PROFILE).write_text("active_profile: fixture\n")
    def git_identity(command, **_kwargs):
        return "rc-adaptation" if "branch" in command else "a" * 40 if "rev-parse" in command else ""
    monkeypatch.setattr(recording.subprocess, "check_output", git_identity)
    return root


@pytest.fixture
def episode(product, tmp_path):
    return recording.create_episode(product, tmp_path / "campaign")


def make_bag(episode, names, stamp=None, part=0):
    bag = episode / "raw/rosbag2"
    bag.mkdir(parents=True, exist_ok=True)
    path = bag / f"rosbag2_{part}.db3"
    with sqlite3.connect(path) as db:
        db.execute("CREATE TABLE topics(id INTEGER PRIMARY KEY, name TEXT, type TEXT, offered_qos_profiles TEXT)")
        db.execute("CREATE TABLE messages(id INTEGER PRIMARY KEY, topic_id INTEGER, timestamp INTEGER, data BLOB)")
        for index, name in enumerate(names, 1):
            db.execute("INSERT INTO topics VALUES (?, ?, ?, ?)",
                       (index, name, "std_msgs/msg/String", "[]"))
            db.execute("INSERT INTO messages VALUES (?, ?, ?, ?)",
                       (index, index, stamp or time.time_ns(), b"fixture"))
    return path


def clean_result(episode, count):
    bag = episode / "raw/rosbag2"
    (bag / "metadata.yaml").write_text(yaml.safe_dump({"rosbag2_bagfile_information": {
        "relative_file_paths": sorted(path.name for path in bag.glob("*.db3")),
        "message_count": count,
    }}))
    recording.atomic_json(episode / "manifests/recording_result.json", {
        "requested_stop": True, "forced": False, "exit_code": 0, "fault": "",
    })


def test_unique_episodes_latest_and_failed_profile_snapshot(product, episode):
    sentinel = episode / "session/operator.log"
    sentinel.write_bytes(b"previous attempt")
    (product / PROFILE).write_text("invalid: [\n")
    second = recording.create_episode(product, episode.parent.parent)
    assert second != episode
    assert (second.parent.parent / "latest").resolve() == second
    assert sentinel.read_bytes() == b"previous attempt"
    initial = recording.read_json(second / "manifests/session_manifest.json")["initial_profile"]
    assert (second / initial["snapshot"]).read_text() == "invalid: [\n"
    closed = recording.seal(second, "preparation_failed", "invalid profile")
    assert closed["recording"]["status"] == "NOT_STARTED"
    assert closed["end_detail"] == "invalid profile"
    assert "mission_sha256" not in closed


def test_sealed_episode_hashes_its_own_reviewed_mission(episode):
    mission = episode / "session/1-runtime-profile/mission.json"
    mission.parent.mkdir()
    mission.write_text('{"request":"fixture"}')
    original = recording.digest(mission)
    closed = recording.seal(episode, "preparation_failed", "fixture")
    assert closed["mission_sha256"] == original
    mission.write_text("{}")
    assert recording.seal(episode, "finished", "late") == closed
    assert recording.digest(mission) != original


def test_low_disk_refuses_new_episode_without_replacing_latest(product, episode, monkeypatch):
    monkeypatch.setattr(recording, "disk_error", lambda _path: "low disk")
    with pytest.raises(RuntimeError, match="low disk"):
        recording.create_episode(product, episode.parent.parent)
    assert (episode.parent.parent / "latest").resolve() == episode


@pytest.mark.parametrize("mode", recording.MODES)
def test_config_snapshots_allowlist_and_mode_qos(product, episode, mode):
    course = product / "courses/fixture/manifest.json"
    course.parent.mkdir(parents=True)
    course.write_text('{"map_id": "fixture"}')
    (product / "g90-ntrip.env").write_text("password=DO_NOT_RECORD")
    resolved = episode / "session/resolved_profile.json"
    recording.atomic_json(resolved, {"firmware": "fixture", "inputs": {"course": "sha"}})
    recording.configure(episode, product, "fixture", mode, resolved)
    manifest = recording.read_json(episode / "manifests/session_manifest.json")
    for item in manifest["inputs"]:
        assert recording.digest(episode / item["snapshot"]) == item["sha256"]
    qos = yaml.safe_load((episode / "manifests/recording_qos.yaml").read_text())
    assert qos["/tf_static"]["durability"] == "transient_local"
    assert qos["/sensing/imu/raw/imu_data"]["reliability"] == "best_effort"
    assert ("/sensing/gnss/fixed" in qos) == (mode != "ndt_only")
    assert "/parameter_events" not in qos
    assert not any("points" in topic or "ntrip" in topic for topic in qos)
    assert all("DO_NOT_RECORD" not in path.read_text() for path in episode.rglob("*") if path.is_file())
    command = recording.recorder_command(episode, mode)
    assert command[command.index("--max-cache-size") + 1] == "0"
    assert "--all" not in command


def test_atomic_write_failure_preserves_previous_json(episode, monkeypatch):
    path = episode / "manifests/recording_status.json"
    recording.atomic_json(path, {"ready": False})
    def fail_replace(*_args):
        raise OSError(errno.ENOSPC, "fixture disk full")
    monkeypatch.setattr(recording.os, "replace", fail_replace)
    with pytest.raises(OSError):
        recording.atomic_json(path, {"ready": True})
    assert recording.read_json(path) == {"ready": False}
    assert not list(path.parent.glob(".recording_status.json.*"))


def test_committed_progress_counts_splits_and_requires_fresh_sensor_data(episode):
    old = time.time_ns() - 10_000_000_000
    first = make_bag(episode, ["/tf_static", "/sensing/imu/raw/imu_data"], old)
    progress = recording.BagProgress()
    progress.update(first.parent)
    assert progress.messages == 2
    assert progress.missing(("/tf_static", "/sensing/imu/raw/imu_data"), time.time_ns()) == [
        "/sensing/imu/raw/imu_data"]
    assert progress.missing(("/tf_static",), time.time_ns(), fresh_latched=True) == ["/tf_static"]
    with sqlite3.connect(first) as db:
        db.execute("INSERT INTO messages VALUES (3, 2, ?, ?)", (time.time_ns(), b"new"))
        progress.update(first.parent)
        assert progress.messages == 2  # Uncommitted bytes cannot satisfy READY.
    make_bag(episode, ["/sensing/imu/raw/imu_data"], part=1)
    progress.update(first.parent)
    progress.update(first.parent)
    assert progress.messages == 4
    assert progress.topics["/sensing/imu/raw/imu_data"]["count"] == 3
    assert not progress.missing(("/tf_static", "/sensing/imu/raw/imu_data"), time.time_ns())


def test_health_requires_current_identity_heartbeat_and_written_data(episode):
    assert recording.check(episode, 42)[0] == 2
    state = {"pid": 42, "heartbeat_monotonic_ns": time.monotonic_ns(), "fault": "",
             "ready": True, "message_count": 100, "missing_before_start": []}
    path = episode / "manifests/recording_status.json"
    recording.atomic_json(path, state)
    assert recording.check(episode, 42)[0] == 0
    assert recording.check(episode, 43)[0] == 1
    for change, expected in (({"ready": False}, 2), ({"fault": "disk full"}, 1),
                             ({"heartbeat_monotonic_ns": 0}, 1)):
        recording.atomic_json(path, {**state, **change})
        assert recording.check(episode, 42)[0] == expected


def test_clean_seal_counts_and_hashes_original_data_idempotently(episode):
    names = recording.BEFORE_START_TOPICS + recording.ACTIVE_TOPICS
    database = make_bag(episode, names)
    original = database.read_bytes()
    clean_result(episode, len(names))
    manifest = recording.seal(episode, "finished", "stopped")
    assert manifest["recording"]["status"] == "COMPLETE"
    assert manifest["recording"]["message_count"] == len(names)
    assert recording.seal(episode, "interrupted", "late trap") == manifest
    assert database.read_bytes() == original
    assert recording.digest(database) in (episode / "manifests/raw_sha256.txt").read_text()


@pytest.mark.parametrize("damage", ["no_metadata", "empty_metadata", "forced", "count_mismatch", "missing_control", "unexpected_exit"])
def test_incomplete_runs_never_become_complete_and_keep_raw(episode, damage):
    names = recording.BEFORE_START_TOPICS + recording.ACTIVE_TOPICS
    if damage == "missing_control":
        names = recording.BEFORE_START_TOPICS
    database = make_bag(episode, names)
    original = database.read_bytes()
    clean_result(episode, len(names) + (damage == "count_mismatch"))
    if damage == "no_metadata":
        (database.parent / "metadata.yaml").unlink()
    if damage == "empty_metadata":
        (database.parent / "metadata.yaml").write_text("")
    if damage == "unexpected_exit":
        recording.atomic_json(episode / "manifests/recording_result.json", {"exit_code": -9})
    manifest = recording.seal(episode, "finished", damage, forced=damage == "forced")
    assert manifest["recording"]["status"] == "INCOMPLETE"
    assert database.read_bytes() == original


def test_seal_retries_after_manifest_write_failure_without_touching_bag(episode, monkeypatch):
    database = make_bag(episode, recording.BEFORE_START_TOPICS)
    clean_result(episode, len(recording.BEFORE_START_TOPICS))
    original = database.read_bytes()
    real_atomic = recording.atomic_json
    with monkeypatch.context() as patch:
        def fail_manifest(*_args):
            raise OSError(errno.ENOSPC, "fixture")
        patch.setattr(recording, "atomic_json", fail_manifest)
        with pytest.raises(OSError):
            recording.seal(episode, "cancelled_before_start", "Q")
    assert recording.atomic_json is real_atomic
    assert recording.seal(episode, "cancelled_before_start", "Q")["recording"]["status"] == "COMPLETE"
    assert database.read_bytes() == original


@pytest.mark.parametrize("fault", ["low_disk", "write_error", "child_exit"])
def test_recorder_faults_are_latched_and_child_is_reaped(episode, monkeypatch, fault):
    handlers = {}
    monkeypatch.setattr(recording.signal, "signal", lambda signum, handler: handlers.update({signum: handler}))
    class Child:
        pid = 424242
        returncode = 9 if fault == "child_exit" else None
        signals = []
        def poll(self):
            return self.returncode
        def send_signal(self, signum):
            self.signals.append(signum)
        def wait(self, timeout=None):
            self.returncode = self.returncode or 0
    child = Child()
    monkeypatch.setattr(recording.subprocess, "Popen", lambda *_args, **_kwargs: child)
    checks = iter(["", "fixture low disk", "fixture low disk"])
    monkeypatch.setattr(recording, "disk_error", lambda _path: next(checks) if fault == "low_disk" else "")
    real_atomic = recording.atomic_json
    def write(path, value):
        if fault == "write_error" and path.name == "recording_status.json":
            raise OSError(errno.ENOSPC, "fixture")
        real_atomic(path, value)
    monkeypatch.setattr(recording, "atomic_json", write)
    monkeypatch.setattr(recording.time, "sleep", lambda _seconds: handlers[signal.SIGINT](signal.SIGINT, None))
    assert recording.record(episode, "ndt_only") == 1
    result = recording.read_json(episode / "manifests/recording_result.json")
    assert result["fault"]
    assert child.returncode is not None
    if fault == "write_error":
        assert child.signals == [signal.SIGINT]


def test_existing_bag_is_never_overwritten(episode):
    path = make_bag(episode, ["/fixture"])
    original = path.read_bytes()
    with pytest.raises(RuntimeError, match="refusing to overwrite"):
        recording.record(episode, "ndt_only")
    assert path.read_bytes() == original


@pytest.fixture
def terminal(monkeypatch):
    master, slave = os.openpty()
    with os.fdopen(master, "wb", buffering=0) as keys, os.fdopen(slave, "rb") as tty:
        monkeypatch.setattr(sys, "stdin", tty)
        modes = termios.tcgetattr(slave)
        handlers = {sig: signal.getsignal(sig) for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP,
                                                               signal.SIGQUIT, signal.SIGTSTP)}
        yield keys
        assert termios.tcgetattr(slave) == modes
        assert all(signal.getsignal(sig) == handler for sig, handler in handlers.items())


def interrupt(sig):
    # Signal only this test process, while the product's real terminal handler owns it.
    assert getattr(signal.getsignal(sig), "__module__", None) == rc_runtime.__name__
    signal.raise_signal(sig)


def test_dry_run_does_not_initialize_an_episode_or_clobber_existing_logs(episode, monkeypatch):
    sentinel = episode / "session/operator.log"
    sentinel.write_text("previous")
    monkeypatch.setenv("RC_DRY_RUN", "1")
    monkeypatch.setattr(recording, "create_episode", lambda *_: pytest.fail("created a live episode"))
    plan = mission.resolve(mission.load(ROOT / "missions/rc-campus.json"))
    report = rc.drive(plan, lambda *_: pytest.fail("unexpected operator confirmation"))
    assert report["status"] == "rehearsed" and not report["execution_authorized"]
    assert sentinel.read_text() == "previous"


def test_preparation_failure_seals_logs_without_starting_a_graph(product, terminal, monkeypatch):
    def fail(io):
        (io.directory / "preparation.log").write_text("no input")
        raise Invalid("现场准备失败")

    monkeypatch.setattr(rc_runtime, "ROOT", product)
    monkeypatch.setattr(rc_runtime.RuntimeIO, "prepare", fail)
    with rc.field_lease("rc") as lease:
        report = rc_runtime.run(PLAN, lease)
    folder = product / "data/episodes" / report["episode"]
    manifest = recording.read_json(folder / lifecycle.MANIFEST)
    assert report["status"] == "failed" and report["cleanup_complete"]
    assert manifest["status"] == "CLOSED" and manifest["run_outcome"] == "preparation_failed"
    assert manifest["end_detail"] == "现场准备失败"
    assert (folder / "session/preparation.log").read_text() == "no input"
    assert report["events"] == ["preparing", "cleanup_complete"]


@pytest.mark.parametrize("role", ["graph", "watcher", "recorder"])
def test_cleanup_includes_child_of_killed_supervisor_but_not_unrelated_process(tmp_path, role, episode):
    # Become a subreaper only for this fixture, to reap the deliberately orphaned child.
    libc = ctypes.CDLL(None, use_errno=True)
    previous = ctypes.c_int()
    assert libc.prctl(37, ctypes.byref(previous), 0, 0, 0) == 0
    assert libc.prctl(36, 1, 0, 0, 0) == 0
    ready = tmp_path / "child_pid"
    code = ("import subprocess,sys,time,pathlib; "
            "p=subprocess.Popen([sys.executable,'-c','import time; time.sleep(30)']); "
            f"pathlib.Path({str(ready)!r}).write_text(str(p.pid)); time.sleep(30)")
    owner = str(uuid.uuid4())
    owned = subprocess.Popen([sys.executable, "-c", code], start_new_session=True,
                             env=dict(os.environ, AUTORACER_RC_OWNER=owner), stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    unrelated = subprocess.Popen([sys.executable, "-c", "import time; time.sleep(30)"],
                                 start_new_session=True)
    child_pid = None
    try:
        deadline = time.monotonic() + 5
        while not ready.exists() and time.monotonic() < deadline:
            time.sleep(0.02)
        child_pid = int(ready.read_text())
        owned.kill()
        owned.wait(timeout=3)
        assert recording.group_alive(owned.pid)
        io = rc_runtime.RuntimeIO(PLAN, episode, -1)
        io.children[role] = unrelated, owner
        with pytest.raises(RuntimeError, match="ownership"):
            io.reap(role)
        assert unrelated.poll() is None and recording.group_alive(owned.pid)
        io.children[role] = owned, owner
        io.reap(role)
        assert not recording.group_alive(owned.pid)
        assert unrelated.poll() is None
    finally:
        for pid in (owned.pid, unrelated.pid):
            try:
                os.killpg(pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
        owned.wait(timeout=3)
        unrelated.wait(timeout=3)
        if child_pid is not None:
            os.waitpid(child_pid, 0)
        libc.prctl(36, previous.value, 0, 0, 0)


@pytest.mark.parametrize("stall_after_ready", [False, True])
def test_startup_logs_do_not_arm_recording_stall_before_data_ready(
        episode, monkeypatch, stall_after_ready):
    handlers = {}
    monkeypatch.setattr(recording.signal, "signal",
                        lambda signum, handler: handlers.update({signum: handler}))
    clock = [1000.0]
    epoch = time.time_ns()
    monkeypatch.setattr(recording.time, "monotonic", lambda: clock[0])
    monkeypatch.setattr(recording.time, "monotonic_ns", lambda: int(clock[0] * 1e9))
    monkeypatch.setattr(recording.time, "time_ns", lambda: epoch + int(clock[0] * 1e9))
    monkeypatch.setattr(recording, "disk_error", lambda _path: "")
    database = episode / "raw/rosbag2/rosbag2_0.db3"

    def append(names):
        with sqlite3.connect(database) as db:
            for name in names:
                row = db.execute("SELECT id FROM topics WHERE name=?", (name,)).fetchone()
                if row is None:
                    topic_id = db.execute(
                        "INSERT INTO topics(name,type,offered_qos_profiles) VALUES (?,?,?)",
                        (name, "std_msgs/msg/String", "[]"),
                    ).lastrowid
                else:
                    topic_id = row[0]
                db.execute("INSERT INTO messages(topic_id,timestamp,data) VALUES (?,?,?)",
                           (topic_id, time.time_ns(), b"fixture"))

    class Child:
        pid = 424242
        returncode = None
        def poll(self):
            return self.returncode
        def wait(self, timeout=None):
            self.returncode = 0
        def send_signal(self, _signum):
            self.returncode = 0

    child = Child()
    def spawn(*_args, **_kwargs):
        make_bag(episode, ("/rosout",))
        append(("/rosout",))
        return child
    monkeypatch.setattr(recording.subprocess, "Popen", spawn)
    statuses = []
    real_atomic = recording.atomic_json
    def save(path, value):
        real_atomic(path, value)
        if path.name == "recording_status.json":
            statuses.append({key: value[key] for key in ("ready", "fault", "message_count")})
    monkeypatch.setattr(recording, "atomic_json", save)
    steps = iter(["startup_gap", "manual_wait", "ready"] +
                 (["stall", "recover"] if stall_after_ready else []) + ["stop"])
    def advance(_seconds):
        step = next(steps)
        if step == "startup_gap":
            clock[0] += 5.4
        elif step == "manual_wait":
            clock[0] += 600.0
            append(("/sensing/imu/raw/imu_data", "/vehicle/status/velocity_status"))
        elif step == "ready":
            clock[0] += 0.5
            append(recording.BEFORE_START_TOPICS)
        elif step == "stall":
            clock[0] += 4.0
        elif step == "recover":
            clock[0] += 0.5
            append(recording.BEFORE_START_TOPICS)
        else:
            handlers[signal.SIGINT](signal.SIGINT, None)
    monkeypatch.setattr(recording.time, "sleep", advance)
    assert recording.record(episode, "ndt_only") == (1 if stall_after_ready else 0)
    assert all(not item["fault"] and not item["ready"] for item in statuses[:3])
    assert statuses[3]["ready"] and not statuses[3]["fault"]
    if stall_after_ready:
        assert all(item["fault"] == "bag 超过 3 秒没有新的已提交数据"
                   and not item["ready"] for item in statuses[4:])
        assert statuses[-1]["message_count"] > statuses[-2]["message_count"]
    assert child.returncode == 0


def test_operator_messages_change_once_and_leave_previous_diagnostic(episode, capsys):
    io = rc_runtime.RuntimeIO(PLAN, episode, -1)
    io.show("preparing", "等待运行图")
    io.show("preparing", "等待运行图")
    io.show("failed", "准备失败")
    lines = capsys.readouterr().err.splitlines()
    assert len(lines) == 2 and "等待运行图" in lines[0] and "准备失败" in lines[1]


def test_unavailable_runtime_state_is_never_reused(episode, monkeypatch):
    io = rc_runtime.RuntimeIO(PLAN, episode, -1)
    monkeypatch.setattr(io, "watcher_alive", lambda: True)
    recording.atomic_json(io.watch, {"state": "FINISHED"})
    assert io.snapshot()["state"] == "FINISHED"
    io.watch.unlink()
    assert io.snapshot() is None
    io.watch.write_text('{"state":')
    assert io.snapshot() is None
    io.watch.unlink()
    io.watch.symlink_to(episode / lifecycle.MANIFEST)
    assert io.snapshot() is None


def test_avoidance_recording_keeps_selected_contract(product, episode):
    folder = product / "maps/fixture"
    folder.mkdir(parents=True, exist_ok=True)
    contract = folder / "indoor_perception.json"
    recording.atomic_json(contract, {"grid_sha256": "a" * 64})
    recording.atomic_json(folder / "release_manifest.json", {"perception_contract_sha256": recording.digest(contract)})
    resolved = episode / "session/resolved_profile.json"
    recording.atomic_json(resolved, {"firmware": "fixture"})
    recording.configure(episode, product, "fixture", "ndt_only", resolved, "shadow")
    doc = recording.read_json(episode / "manifests/session_manifest.json")
    assert doc["avoidance_mode"] == "shadow"
    assert any(item["snapshot"].endswith("/indoor_perception.json") and
               item["sha256"] == recording.digest(contract) for item in doc["inputs"])


@pytest.mark.parametrize("case,outcome,stopped,requests", [
    ("normal", "finished", True, 0),
    ("cancel", "cancelled_before_start", False, 0),
    ("reject", "preparation_failed", False, 0),
    ("graph_exited", "graph_exited", False, 0),
    ("fault", "runtime_fault", True, 1),
    ("control_lost", "runtime_fault", True, 1),
    ("expired", "runtime_fault", False, 1),
    ("unconfirmed", "started_unconfirmed_stop", False, 1),
    ("signal_INT", "interrupted", True, 1),
    ("signal_TERM", "interrupted", True, 1),
    ("signal_HUP", "interrupted", True, 1),
    ("signal_QUIT", "interrupted", True, 1),
    ("signal_TSTP", "interrupted", True, 1),
    ("signal_pending", "interrupted", True, 1),
    ("signal_stop_event", "interrupted", True, 1),
    ("signal_stop_service", "interrupted", True, 1),
    ("signal_missing", "interrupted", False, 1),
    ("before_INT", "interrupted", False, 0),
    ("before_TERM", "interrupted", False, 0),
    ("before_HUP", "interrupted", False, 0),
    ("before_QUIT", "interrupted", False, 0),
    ("before_TSTP", "interrupted", False, 0),
])
def test_operator_lifecycle_records_actual_outcome_and_cleanup(
        product, terminal, monkeypatch, case, outcome, stopped, requests):
    """Use actual terminal input, worker sessions, journal, SQLite evidence and sealing."""
    service_calls = []
    pids = {}
    ticks = 0
    names = recording.BEFORE_START_TOPICS + recording.ACTIVE_TOPICS
    original_event = rc_runtime.RuntimeIO.event
    original_snapshot = rc_runtime.RuntimeIO.snapshot
    original_clear = rc_runtime.RuntimeIO.clear_keys
    sent = False

    def clear_keys(io):
        nonlocal sent
        key = original_clear(io)
        if not sent and io.last_update and io.last_update[0] == "ready":
            sent = True
            if case.startswith("before_"):
                interrupt(getattr(signal, "SIG" + case[7:]))
            else:
                terminal.write(b"Q" if case == "cancel" else b"S")
        return key

    def prepare(io):
        io.output.mkdir()
        (io.output / "mission.json").write_bytes(canonical(io.plan))
        make_bag(io.episode, names)
        clean_result(io.episode, len(names))
        io.env = {"PATH": "/usr/bin:/bin"}
        for role in ("recorder", "graph", "watcher"):
            io.spawn(role, ["/usr/bin/env", "--default-signal=INT", "/usr/bin/sleep", "45"])
            pids[role] = io.children[role][0].pid
        recording.atomic_json(io.episode / "manifests/recording_status.json", {
            "pid": pids["recorder"], "heartbeat_monotonic_ns": time.monotonic_ns(),
            "ready": True, "message_count": len(names),
        })
        # Both keys are premature. The second must be discarded at the READY boundary.
        terminal.write(b"s\xffs")

    def event(io, name, detail=""):
        original_event(io, name, detail)
        if name == "ready":
            terminal.write(b"S")  # Also too early, the operator has not seen READY yet.
        if name == "active":
            if case in ("signal_INT", "signal_TERM", "signal_HUP", "signal_QUIT", "signal_TSTP"):
                interrupt(getattr(signal, "SIG" + case[7:]))
            elif case in ("signal_pending", "signal_stop_event", "signal_stop_service"):
                terminal.write(b"QQ")
            elif case == "signal_missing":
                interrupt(signal.SIGHUP)
        if name == "stop_requested" and case == "signal_stop_event":
            interrupt(signal.SIGTERM)

    def service(io, action):
        service_calls.append(action)
        if action == "start":
            if case == "reject":
                return 1
            if case == "graph_exited":
                child = io.children["graph"][0]
                child.terminate()
                child.wait(timeout=2)
        elif case == "signal_stop_service":
            interrupt(signal.SIGTERM)
        return 0

    def snapshot(io):
        nonlocal ticks
        now = time.monotonic()
        data = dict(state="IDLE", ready=True, stamp=time.time(), fresh_until=now + 0.25,
                    control_enabled=False, engaged=False, control_mode=4, gear=1)
        if service_calls:
            ticks += 1
            if ticks == 1:
                data.update(state="ACTIVE", control_enabled=True, engaged=True,
                            control_mode=4 if case == "control_lost" else 1,
                            raw_control_fresh=True, final_control_fresh=True)
            elif case == "signal_pending" and ticks == 2:
                interrupt(signal.SIGTERM)
                data.update(state="STOPPING")
            elif case in ("expired", "signal_missing"):
                data.update(fresh_until=now)
            elif case == "fault" and ticks == 2:
                data.update(state="FAULT")
            else:
                data.update(state="FINISHED", control_enabled=False, engaged=False, control_mode=4, gear=1)
                if case != "unconfirmed":
                    stamp = data["stamp"]
                    data["stop_evidence"] = dict(state="FINISHED", gear=1, control_mode=4, stamp=stamp,
                        velocity_stamp=stamp, gear_stamp=stamp, control_mode_stamp=stamp,
                        velocity=0.0, stop_speed_mps=0.1, fresh_until=data["fresh_until"],
                        oldest_received=now, latest_received=now)
        recording.atomic_json(io.watch, data)
        return original_snapshot(io)

    monkeypatch.setattr(rc_runtime, "ROOT", product)
    for method in (prepare, event, service, snapshot, clear_keys):
        monkeypatch.setattr(rc_runtime.RuntimeIO, method.__name__, method)
    monkeypatch.setattr(rc_runtime.RuntimeIO, "readback", lambda io: None)
    with rc.field_lease("rc") as lease:
        report = rc_runtime.run(PLAN, lease)
    folder = product / "data/episodes" / report["episode"]
    manifest = recording.read_json(folder / lifecycle.MANIFEST)
    assert all(not recording.group_alive(pid) for pid in pids.values())
    assert manifest["run_outcome"] == outcome and manifest["status"] == "CLOSED"
    assert manifest["cleanup_complete"] and manifest["stop_confirmed"] is stopped
    assert manifest["recording"]["status"] == "COMPLETE"
    assert report["owners"] == {role: "clean" for role in ("graph", "watcher", "recorder")}
    assert report["plan_sha256"] == PLAN["plan_sha256"]
    assert report["status"] == ("completed" if case == "normal" else "cancelled" if case == "cancel" else "failed")
    events = manifest["lifecycle"]
    assert manifest["events_sha256"] == recording.digest(folder / "manifests/events.jsonl")
    assert events[:5] == ["preparing", "recorder_started", "graph_started", "watcher_started", "ready"]
    assert events[-1] == "cleanup_complete"
    for phase in ("graph_reaped", "recorder_reaped", "watcher_reaped", "cleanup_complete"):
        assert events.count(phase) == 1
    assert events.count("stopped_confirmed") == int(stopped)
    assert events.count("interrupted") == int(outcome == "interrupted")
    assert events.count("stop_requested") == requests
    if case.startswith("signal_"):
        assert events.index("active") < events.index("interrupted") < events.index("watcher_reaped")
        assert ("stop_unconfirmed" in events) != stopped
        if case.startswith("signal_stop_"):
            assert events.index("stop_requested") < events.index("interrupted") < events.index("stopped_confirmed")
    if case == "cancel" or case.startswith("before_"):
        assert ("q_cancel" in events) == (case == "cancel")
        assert "start_service_requested" not in events and not service_calls
    else:
        assert service_calls == ["start"] + ["stop"] * requests
        assert events.count("start_service_requested") == 1
        assert ("start_accepted" in events) == (case != "reject")
        if stopped:
            assert events.index("start_accepted") < events.index("active") < events.index("stopped_confirmed")


def test_duplicate_launch_cannot_replace_active_ownership(episode):
    with rc.field_lease("rc") as lease:
        io = rc_runtime.RuntimeIO(PLAN, episode, lease)
        io.env = {"PATH": "/usr/bin:/bin"}
        io.spawn("graph", ["/usr/bin/env", "--default-signal=INT", "/usr/bin/sleep", "30"])
        try:
            existing = io.children["graph"]
            with pytest.raises(Invalid):
                io.spawn("graph", ["/usr/bin/true"])
            assert io.children["graph"] == existing and io.graph_alive()
            with pytest.raises(Invalid), rc.field_lease("rc"):
                pytest.fail("second lease was granted")
        finally:
            io.reap("graph")
        assert not recording.group_alive(existing[0].pid)


def test_real_start_launch_rejects_wrong_owner_and_retains_cleanup_fault(episode):
    with rc.field_lease("rc") as lease:
        io = rc_runtime.RuntimeIO(PLAN, episode, lease)
        io.env = {"PATH": "/usr/bin:/bin"}
        io.spawn("graph", ["/usr/bin/env", "--default-signal=INT", "/usr/bin/sleep", "30"])
        original = io.children["graph"]
        try:
            io.children["graph"] = original[0], str(uuid.uuid4())
            with pytest.raises(RuntimeError, match="ownership"):
                io.reap("graph")
            assert io.graph_alive()
        finally:
            io.children["graph"] = original
            assert not io.finish("preparation_failed", "")
    assert not recording.group_alive(original[0].pid)
    report = lifecycle.inspect_trace(episode, recording.read_json(episode / lifecycle.MANIFEST))
    assert report["owners"]["graph"] == "clean"
    assert not report["cleanup_complete"] and not report["stop_confirmed"]


@pytest.mark.parametrize("failure", ["", "foreign", "empty", "reused", "new_session"])
def test_empty_environment_requires_same_process_and_owner(monkeypatch, failure):
    owner = str(uuid.uuid4())
    marker = f"AUTORACER_RC_OWNER={owner}".encode()
    path = recording.Path
    process = path("/proc/1234")
    monkeypatch.setattr(path, "iterdir", lambda p: iter([process]))
    reads = []
    signals = []

    def read(p):
        if p.name == "stat":
            session = 4321 if reads and failure == "new_session" else 1234
            started = 99 if reads and failure == "reused" else 1
            return f"1234 (test) S 1 1234 {session} ".encode() + b"0 " * 15 + str(started).encode()
        assert p == process / "environ"
        reads.append(p)
        if failure == "foreign":
            return b"AUTORACER_RC_OWNER=other\0"
        return b"" if len(reads) == 1 or failure == "empty" else marker + b"\0"

    monkeypatch.setattr(path, "read_bytes", read)
    monkeypatch.setattr(recording.os, "killpg", lambda *args: signals.append(args))
    if not failure:
        assert recording.group_alive(1234, owner)
    else:
        with pytest.raises(RuntimeError, match="ownership"):
            recording.stop_group(1234, owner, "graph")
    assert len(reads) == {"": 2, "empty": 4}.get(failure, 1)
    assert not signals


def test_escalation_revalidates_ownership_before_each_signal(monkeypatch):
    sent = []
    probes = []
    owner = str(uuid.uuid4())

    def alive(pgid, marker=None):
        assert pgid == 1234
        if marker is not None:
            assert marker == owner
            probes.append(len(sent))
        return len(sent) < 3

    ticks = iter((0, 9, 10, 15, 20, 21))
    monkeypatch.setattr(recording.time, "monotonic", lambda: next(ticks))
    monkeypatch.setattr(recording, "group_alive", alive)
    monkeypatch.setattr(recording.os, "killpg", lambda pid, sig: sent.append(sig))
    assert recording.stop_group(1234, owner, "graph")
    assert sent == [signal.SIGINT, signal.SIGTERM, signal.SIGKILL]
    assert probes == [0, 1, 2]
