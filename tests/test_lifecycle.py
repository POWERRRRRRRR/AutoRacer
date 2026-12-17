"""Consumer checks with sealed and partial sessions. No device or ROS imports."""
from contextlib import redirect_stderr
from io import StringIO
from pathlib import Path
import os
import subprocess
import tempfile
import unittest
from unittest.mock import patch

from autoracer import lifecycle, mission, rc, rc_runtime
from autoracer.common import Invalid, canonical, digest, parse


class Lifecycle(unittest.TestCase):
    def test_retired_helper_commands_cannot_bypass_supervision(self):
        for action in ("init", "event", "check", "group-alive"):
            with self.subTest(action=action):
                result = subprocess.run(["/usr/bin/python3", "-I", "-B", rc_runtime.HELPER, action],
                                        text=True, capture_output=True, env={"LC_ALL": "C.UTF-8"})
                self.assertEqual(result.returncode, 2, result.stderr)
                self.assertIn("invalid choice", result.stderr)
        generator = rc_runtime.ROOT / "scripts/autoracer_rc_speed_profile.py"
        for action in ("describe", "materialize"):
            result = subprocess.run(["/usr/bin/python3", "-I", "-B", generator, action],
                                    text=True, capture_output=True)
            self.assertEqual(result.returncode, 1, result.stderr)
            self.assertIn("./AutoRacer", result.stderr)

    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        self.key = "20261216T142647+0800-ab_cde12"
        self.folder = self.root / "data/episodes" / self.key
        (self.folder / "manifests").mkdir(parents=True)
        (self.folder / lifecycle.PLAN).parent.mkdir(parents=True)
        self.plan = mission.seal(dict(environment="vehicle", vehicle="rc"), {"example": 1}, {})
        (self.folder / lifecycle.PLAN).write_bytes(canonical(self.plan))
        self.doc = dict(episode_id=self.key, kind="fixed_route_episode", schema_version=1,
                        status="CLOSED", credentials_recorded=False, run_outcome="finished",
                        mission_sha256=digest(canonical(self.plan)), recording=dict(status="COMPLETE"))
        self.events = ["preparing", "recorder_started", "graph_started", "watcher_started", "ready",
                       "start_accepted", "active", "stopped_confirmed", "watcher_reaped", "recorder_reaped",
                       "graph_reaped", "cleanup_complete"]
        self.evidence = dict(state="FINISHED", velocity=0.0, control_mode=4, gear=1, velocity_stamp=3,
                             gear_stamp=3, control_mode_stamp=3, stamp=3, checked_at=6e-9, fresh_until=1.05, stop_speed_mps=0.05)

    def seal(self, changed=None):
        rows = []
        for i, name in enumerate(self.events):
            detail = "PRIVATE"
            for j, role in enumerate(lifecycle.OWNERS):
                if name in (role + "_started", role + "_reaped"):
                    detail = f"PID/PGID={j + 80}" + (" clean" if name.endswith("_reaped") else "")
            if name == "stopped_confirmed":
                detail = canonical(self.evidence).decode()
            rows.append(dict(event=name, monotonic_ns=i, detail=detail))
        if changed:
            changed(rows)
        raw = b"".join(canonical(row) + b"\n" for row in rows)
        (self.folder / "manifests/events.jsonl").write_bytes(raw)
        self.doc.update(lifecycle=self.events, events_sha256=digest(raw),
                        stop_confirmed="stopped_confirmed" in self.events,
                        cleanup_complete=self.events[-1] == "cleanup_complete")
        (self.folder / lifecycle.MANIFEST).write_bytes(canonical(self.doc))

    def check(self):
        return lifecycle.session(self.root, self.key, self.plan)

    def test_start_and_cleanup_are_distinct(self):
        self.seal()
        self.assertEqual(self.check()["status"], "completed")
        self.assertNotIn(b"PRIVATE", canonical(self.check()))
        self.events[-1] = "cleanup_failed"
        self.seal()
        result = self.check()
        self.assertTrue(result["stop_confirmed"])
        self.assertFalse(result["cleanup_complete"])
        self.assertEqual(result["status"], "failed")

    def test_cancel_and_failed_before_configuration(self):
        self.doc.pop("mission_sha256")
        (self.folder / lifecycle.PLAN).unlink()
        self.doc["recording"]["status"] = "NOT_STARTED"
        self.doc["run_outcome"] = "preparation_failed"
        self.events = ["preparing", "cleanup_complete"]
        self.seal()
        self.assertEqual(self.check()["status"], "failed")
        self.events.insert(1, "q_cancel")
        self.doc["run_outcome"] = "cancelled_before_start"
        self.seal()
        self.assertEqual(self.check()["status"], "cancelled")
        self.assertFalse(self.check()["stop_confirmed"])

    def test_fault_cannot_be_overwritten_by_finish(self):
        self.events.insert(7, "runtime_fault")
        self.seal()
        with self.assertRaises(Invalid):
            self.check()
        self.doc["run_outcome"] = "runtime_fault"
        self.seal()
        self.assertTrue(self.check()["stop_confirmed"])
        self.assertEqual(self.check()["status"], "failed")

    def test_unconfirmed_stop_and_wrong_owner(self):
        for field, value in (("gear", 0), ("velocity", 0.05), ("control_mode", 1), ("fresh_until", 0), ("checked_at", 0)):
            with self.subTest(field=field), patch.dict(self.evidence, {field: value}):
                self.seal()
                with self.assertRaises(Invalid):
                    self.check()
        for change in (lambda r: r[-2].update(detail="PID/PGID=999 clean"),
                       lambda r: [v.update(detail=v["detail"].replace("81", "80")) for v in r],
                       lambda r: r[-1].update(monotonic_ns=0)):
            self.seal(change)
            with self.assertRaises(Invalid):
                self.check()
        self.events.remove("watcher_reaped")
        self.events.insert(4, "watcher_reaped")
        self.seal()
        with self.assertRaises(Invalid):
            self.check()

    def test_changed_evidence_and_untrusted_paths(self):
        self.seal()
        for key in ("../session", "/tmp/test", self.key + "/.."):
            with self.assertRaises(Invalid):
                lifecycle.session(self.root, key)
        for name in ("manifests/events.jsonl", lifecycle.PLAN):
            p = self.folder / name
            before = p.read_bytes()
            p.write_bytes(before + b" ")
            with self.assertRaises(Invalid):
                self.check()
            p.write_bytes(before)

    def test_stop_feedback_reception_window_in_sealed_record(self):
        self.evidence.update(oldest_received=5.5e-9, latest_received=6e-9)
        self.seal()
        self.assertTrue(self.check()["stop_confirmed"])
        for oldest, latest in ((4e-9, 6e-9), (5.5e-9, 7e-9), (6e-9, 5e-9), (None, 6e-9)):
            self.evidence.update(oldest_received=oldest, latest_received=latest)
            self.seal()
            with self.assertRaises(Invalid):
                self.check()

    def test_supervised_recorder_keeps_child_output_separate_and_detects_child_exit(self):
        # The real helper must reach this substitute, even on machines without ROS.
        ros2 = self.root / "ros2"
        ros2.write_text("#!/bin/sh\necho child-output >&2\nexit 29\n")
        ros2.chmod(0o700)
        with rc.field_lease("rc") as lease:
            io = rc_runtime.RuntimeIO({"request": {"localization": "ndt_only"}}, self.folder, lease)
            io.env = {"PATH": str(self.root)}
            io.start_recorder()
            try:
                self.assertEqual(io.children["recorder"][0].wait(timeout=10), 1)
                self.assertEqual(io.recording(), 1)
            finally:
                io.reap("recorder")
        result = parse((self.folder / "manifests/recording_result.json").read_bytes())
        self.assertEqual(result["exit_code"], 29, result["fault"])
        self.assertEqual((io.directory / "recorder.log").read_text(), "child-output\n")
        self.assertNotIn("child-output", (io.directory / "recorder-helper.log").read_text())

    def test_neither_recorder_log_can_be_overwritten(self):
        with rc.field_lease("rc") as lease:
            io = rc_runtime.RuntimeIO({"request": {"localization": "ndt_only"}}, self.folder, lease)
            io.env = {"PATH": str(self.root)}
            child = io.directory / "recorder.log"
            child.write_bytes(b"original bag log")
            io.start_recorder()
            try:
                self.assertEqual(io.children["recorder"][0].wait(timeout=10), 1)
            finally:
                io.reap("recorder")
            result = parse((self.folder / "manifests/recording_result.json").read_bytes())
            self.assertIsNone(result["exit_code"])
            self.assertIn("[Errno 17]", result["fault"])
            self.assertEqual(child.read_bytes(), b"original bag log")
            helper = io.directory / "recorder-helper.log"
            before = helper.read_bytes()
            self.assertIn(b"recorder.log", before)
            (io.directory / "recorder-ros").rmdir()
            with self.assertRaises(FileExistsError) as error:
                io.start_recorder()
            self.assertEqual(Path(error.exception.filename), helper)
            self.assertEqual(helper.read_bytes(), before)
            self.assertFalse(io.children)

    def test_readback_can_be_cancelled_during_first_consumer(self):
        io = rc_runtime.RuntimeIO({"request": {"localization": "ndt_only"}}, self.folder, -1)
        io.env = {"TOPIC_WAIT_SEC": "10"}
        launched, popen = [], subprocess.Popen

        def sleeping_child(args, **kwargs):
            self.assertEqual(args[5], "/controller")
            launched.append(popen(["/usr/bin/sleep", "10"], **kwargs))
            return launched[-1]

        master, slave = os.openpty()
        with os.fdopen(master, "wb", buffering=0) as keys, os.fdopen(slave, "rb") as tty, \
                patch("sys.stdin", tty), rc_runtime.operator_terminal(io), \
                patch.object(rc_runtime.subprocess, "Popen", side_effect=sleeping_child):
            keys.write(b"\xffsQ")
            io.readback()
            self.assertEqual(io.clear_keys(), "q")
            self.assertEqual(len(launched), 1)
            self.assertIsNotNone(launched[0].poll())

    def test_preparation_binds_only_reviewed_args_and_owned_session(self):
        plan = {"request": {"localization": "ndt_only", "map": "A", "avoidance": "enabled"}}
        io = rc_runtime.RuntimeIO(plan, self.folder, 42)
        args = ["selected" + str(i) for i in range(18)]
        settings = {v: "/dev/fixture-" + k for k, v in rc_runtime.DEVICES.items()}
        with patch.object(rc, "materialize_mission", return_value={"arguments": args}) as bind, \
                patch("scripts.lib.rc.viewer.check_display") as display, \
                patch.object(rc_runtime, "check_perception") as perception, \
                patch.object(rc_runtime, "prepare_environment", return_value=settings), \
                patch.object(rc_runtime.subprocess, "run", return_value=subprocess.CompletedProcess([], 0)), \
                patch.object(io, "show"), patch.object(io, "spawn") as start:
            io.prepare()
        bind.assert_called_once_with(plan, io.output)
        display.assert_called_once_with()
        perception.assert_called_once_with("enabled")
        self.assertEqual([call.args[0] for call in start.call_args_list], ["recorder", "graph", "watcher"])
        graph = start.call_args_list[1].args[1]
        self.assertEqual(graph[:4], ["ros2", "launch", "autoracer_rc_bringup", "race.launch.py"])
        self.assertEqual(graph[4:22], args)
        self.assertEqual(graph[22], "reviewed_mission:=" + str(io.output / "mission.json"))
        self.assertEqual(set(graph[23:]), {k + ":=" + settings[v] for k, v in rc_runtime.DEVICES.items()})

    def test_positioning_prepares_its_own_tools_and_explains_the_next_action(self):
        settings = dict.fromkeys(rc_runtime.DEVICES.values(), "/fixture")
        for mode, manual in (("ndt_only", True), ("ndt_gnss_init", False), ("ndt_gnss_fusion", False)):
            plan = {"request": dict(localization=mode, map="A", avoidance="off")}
            io = rc_runtime.RuntimeIO(plan, self.folder, 42)
            with self.subTest(mode=mode), redirect_stderr(StringIO()) as output, \
                    patch.object(rc, "materialize_mission", return_value={"arguments": ["a"] * 18}), \
                    patch("scripts.lib.rc.viewer.check_display") as display, \
                    patch.object(rc_runtime, "prepare_environment", return_value=settings), \
                    patch.object(rc_runtime.subprocess, "run", return_value=subprocess.CompletedProcess([], 0)) as run, \
                    patch.object(io, "spawn") as start:
                io.prepare()
                self.assertEqual(display.call_count, int(manual))
                self.assertEqual([c.args[0] for c in start.call_args_list], ["recorder", "graph", "watcher"])
                run.assert_called_once()  # Recording setup only. No camera service probe.
                self.assertIn("configure", run.call_args.args[0])
                message = output.getvalue()
                for word in ("自动打开", "2D Pose Estimate", "车头方向"):
                    self.assertEqual(word in message, manual)
                self.assertEqual("无需标车位" in message, not manual)
                self.assertNotIn("按 S", message)
                io.show("ready", "按 S 请求开始行驶")
                self.assertIn("准备完成 (READY)", output.getvalue())
                self.assertEqual(io.last_update[0], "ready")
            (io.directory / "recording-configure.log").unlink()

    def test_missing_desktop_explains_recovery_before_probing_devices(self):
        plan = {"request": dict(localization="ndt_only", map="A", avoidance="enabled")}
        io = rc_runtime.RuntimeIO(plan, self.folder, 42)
        with patch.dict(os.environ, {}, clear=True), patch.object(rc, "materialize_mission"), \
                patch.object(rc_runtime, "prepare_environment") as probe, \
                patch.object(rc_runtime, "check_perception") as camera, patch.object(io, "spawn") as start:
            with self.assertRaisesRegex(ValueError, "定位地图.*未启动设备.*图形桌面"):
                io.prepare()
            probe.assert_not_called()
            camera.assert_not_called()
            start.assert_not_called()

    def test_unsealed_or_historical_no_implied_stop(self):
        (self.folder / lifecycle.MANIFEST).write_bytes(canonical(self.doc))
        with self.assertRaises(Invalid):
            self.check()
        self.doc.pop("mission_sha256")
        (self.folder / lifecycle.PLAN).unlink()
        for status, expected in (("OPEN", "unsealed"), ("CLOSED", "legacy")):
            self.doc["status"] = status
            (self.folder / lifecycle.MANIFEST).write_bytes(canonical(self.doc))
            self.assertEqual(self.check()["status"], expected)
            self.assertIsNone(self.check()["stop_confirmed"])

    def test_driving_uses_exact_plan_and_lease_without_a_shell_dispatcher(self):
        def child(plan, lease, verbose):
            self.assertIs(plan, self.plan)
            os.fstat(lease)
            return {"status": "failed", "episode": self.key}
        with patch.object(rc, "_operator", side_effect=[False, True]), patch.object(rc, "active_profile", return_value=True), \
                patch.object(rc, "_supervise", side_effect=AssertionError("maintenance only")), \
                patch("autoracer.rc_runtime.run", side_effect=child) as worker, patch.dict(os.environ, {}, clear=True):
            self.assertEqual(rc.drive(self.plan, lambda *_: False)["status"], "cancelled")
            worker.assert_not_called()
            report = rc.drive(self.plan, lambda *_: True)
            worker.assert_called_once()
            with self.assertRaises(OSError):
                os.fstat(worker.call_args.args[1])
        self.assertEqual(report["status"], "failed")
        self.assertEqual(report["episode"], self.key)

    def test_exclusion_across_processes_and_release(self):
        cmd = ["/usr/bin/python3", "-B", "-S", "-c",
               "from autoracer.rc import field_lease;\nwith field_lease('rc'): pass"]
        with rc.field_lease("rc"):
            occupied = subprocess.run(cmd, cwd=rc.ROOT, capture_output=True)
            self.assertIn("已有现场任务", occupied.stderr.decode())
            with patch.object(rc, "_operator") as operator, self.assertRaises(Invalid):
                rc.maintenance("rc", "check lidar", lambda *_: True)
            operator.assert_not_called()
        subprocess.run(cmd, cwd=rc.ROOT, check=True)


class RecordingFeedback(unittest.TestCase):
    def test_real_recorder_check_labels_each_required_stream_and_clears_old_hints(self):
        from types import SimpleNamespace
        recorder = rc_runtime.recording
        io = rc_runtime.RuntimeIO({"request": dict(localization="ndt_only", avoidance="enabled")}, Path("fixture"), -1)
        io.children["recorder"] = SimpleNamespace(pid=42, poll=lambda: None), "owner"
        state = dict(pid=42, heartbeat_monotonic_ns=recorder.time.monotonic_ns(), ready=False)
        with patch.object(recorder, "read_json", return_value=state):
            for topic in recorder.BEFORE_START_TOPICS:
                state["missing_before_start"] = [topic]
                self.assertEqual(io.recording(), 2)
                self.assertTrue(io.status.startswith("等待录制更新"), topic)
                self.assertNotIn(topic, io.status)
            state.update(ready=True, message_count=10)
            self.assertEqual(io.recording(force=True), 0)
            self.assertFalse(io.status)
            state.update(pid=99, fault="private diagnostic")
            self.assertEqual(io.recording(), 1)
            self.assertIn("身份不一致", io.status)
            self.assertNotIn("private", io.status)

    def test_recording_exit_does_not_displace_the_stop_warning(self):
        io = rc_runtime.RuntimeIO({"request": dict(localization="ndt_only")}, Path("fixture"), -1)
        io.start_attempted = True
        self.assertEqual(io.recording(), 1)
        output = StringIO()
        with patch.object(io, "event"), patch.object(rc_runtime.subprocess, "run") as seal, redirect_stderr(output):
            seal.return_value.returncode = 0
            self.assertTrue(io.finish("recording_failed", ""))
        self.assertFalse(io.stopped)
        self.assertLess(output.getvalue().index("停稳未确认"), output.getvalue().index("session/recorder-helper.log"))
