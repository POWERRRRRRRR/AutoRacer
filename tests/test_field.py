"""Real operator sequence with scripted device observations and a deterministic clock."""
from collections import deque
import unittest
from unittest.mock import patch

from autoracer import field
from autoracer.common import Invalid, parse
from autoracer.lifecycle import stopped_state


def idle(**changes):
    data = dict(state="IDLE", ready=True, control_enabled=False, engaged=False, control_mode=4, gear=1,
                fresh_until=200, g90_correction_ready=True,
                g90_correction_hard_failure=False)
    return {**data, **changes}


def active(**changes):
    return idle(**{**dict(state="ACTIVE", control_enabled=True, engaged=True, control_mode=1,
                         raw_control_fresh=True, final_control_fresh=True), **changes})


def terminal(state="FINISHED"):
    data = dict(state=state, gear=1, control_mode=4, stamp=9, fresh_until=200)
    evidence = dict(**data, velocity=0.0, stop_speed_mps=0.1, velocity_stamp=9, gear_stamp=9,
                    control_mode_stamp=9)
    return dict(**data, engaged=False, control_enabled=False, stop_evidence=evidence)


class Operator:
    stopped = interrupted = started = False
    graph = watcher = True
    clock = 100
    interrupt_at = fail_at = None
    before = None
    pending = ""
    stop_reply = 0
    clears = 0

    def __init__(self, *snapshots, keys=" s", replies=(0,)):
        self.keys = deque(keys)
        self.replies = deque(replies)
        self.observations = deque(snapshots or (active(), terminal()))
        self.before = idle()
        self.services, self.events, self.details, self.calls = [], [], {}, []

    def monotonic(self):
        return self.clock

    def monotonic_ns(self):
        return round(self.clock * 1e9)

    def sleep(self, duration):
        self.clock += duration

    def step(self, name):
        self.calls.append(name)
        if name == self.interrupt_at:
            self.interrupted = True
        if name == self.fail_at:
            raise OSError("private diagnostic")

    def check_viewer(self):
        self.step("viewer")

    def key(self, timeout):
        if not timeout:
            return self.pending
        self.sleep(timeout)
        # An overrun must fail a test even if the supervisor handles I/O exceptions.
        if self.clock > 120:
            raise SystemExit("unexpectedly waited for user input")
        if self.keys:
            return self.keys.popleft().strip()
        return ""

    def clear_keys(self):
        self.clears += 1

    def graph_alive(self):
        return self.graph

    def watcher_alive(self):
        return self.watcher

    def recording(self, force=False):
        self.step("forced" if force else "recording")
        return 0

    def snapshot(self):
        if not self.started:
            return self.before
        state = self.observations.popleft() if len(self.observations) > 1 else self.observations[0]
        if state and state.get("stop_evidence"):
            now = self.monotonic_ns() / 1e9
            state["stop_evidence"].setdefault("oldest_received", now)
            state["stop_evidence"].setdefault("latest_received", now)
        return state

    def readback(self):
        self.step("readback")

    def event(self, name, detail=""):
        self.events.append(name)
        self.details[name] = detail
        self.step(name)

    def service(self, action):
        self.services.append(action)
        if action == "start":
            reply = self.replies.popleft()
            self.started = reply not in (1, 3)
            self.step("start")
            return reply
        self.step(action)
        return self.stop_reply

    def show(self, phase, message):
        self.step("show_" + phase)


class TestField(unittest.TestCase):
    def check(self, io, outcome, requests, *, stopped=False, manual=True):
        with patch.object(field, "time", io):
            self.assertEqual(field.supervise(io, manual=manual), outcome, io.calls)
        self.assertEqual(io.services, requests)
        self.assertIs(io.stopped, stopped)
        self.assertEqual(io.events.count("stopped_confirmed"), int(stopped))
        self.assertEqual(io.events.count("stop_requested"), requests.count("stop"))
        self.assertEqual(io.events.count("interrupted"), int(outcome == "interrupted"))
        self.assertTrue(all(type(detail) is str for detail in io.details.values()))
        self.assertNotIn("private diagnostic", str(io.details))
        if stopped:
            stopped_state(parse(io.details["stopped_confirmed"]), 100_000_000_000, io.monotonic_ns())

    def test_complete_start_and_fresh_stop(self):
        for manual in (True, False):
            io = Operator()
            self.check(io, "finished", ["start"], stopped=True, manual=manual)
            self.assertLess(io.calls.index("readback"), io.calls.index("ready"))
            self.assertEqual(io.calls.count("readback"), 2)
            self.assertIn("readback", io.calls[io.calls.index("s_requested"):io.calls.index("start")])
            self.assertLess(io.calls.index("start_service_requested"), io.calls.index("start"))
            self.assertLess(io.calls.index("start_accepted"), io.calls.index("active"))
            self.assertLess(io.calls.index("active"), io.calls.index("stopped_confirmed"))
            self.assertGreaterEqual(io.calls.count("forced"), 2)

    def test_bag_pending_discards_early_s_and_preserves_cancel(self):
        io = Operator(keys="ssq")
        with patch.object(io, "recording", side_effect=[2, 0, 0]):
            self.check(io, "cancelled_before_start", [])
        self.assertEqual(io.clears, 2)
        self.assertIn("ready", io.events)
        for keys in ("q", " q", " s"):
            io = Operator(keys=keys)
            io.pending = "q"
            self.check(io, "cancelled_before_start", [])
            self.assertIn("q_cancel", io.events)
        io = Operator()
        with patch.object(io, "clear_keys", side_effect=(None, None, "q")):
            self.check(io, "cancelled_before_start", [])
            self.assertIn("start_service_requested", io.events)

    def test_buffered_s_during_ready_journal_or_prompt_never_starts(self):
        for where in ("ready", "show_ready"):
            io = Operator(keys=" q")
            buffered = deque()
            step, key = io.step, io.key

            def inject(name):
                step(name)
                if name == where:
                    buffered.append("s")

            io.step = inject
            io.key = lambda timeout: buffered.popleft() if buffered else key(timeout)
            io.clear_keys = buffered.clear
            self.check(io, "cancelled_before_start", [])
            self.assertNotIn("s_requested", io.events)
        io = Operator()
        with patch.object(io, "clear_keys", side_effect=(None, "q")):
            self.check(io, "cancelled_before_start", [])
            self.assertIn("show_ready", io.calls)

    def test_second_readback_failure_invalidates_ready(self):
        io = Operator()
        with patch.object(io, "readback", side_effect=(None, Invalid("changed"))):
            self.check(io, "preparation_failed", [])
        self.assertIn("s_requested", io.events)
        self.assertNotIn("start_service_requested", io.events)

    def test_idle_requires_explicit_release_at_every_start_check(self):
        for manual in (False, True):
            for change in (dict(control_enabled=True, engaged=True, control_mode=1, gear=2),
                           dict(control_enabled=True), dict(engaged=True), dict(engaged=None),
                           dict(control_enabled=0), dict(control_mode=1), dict(control_mode=False),
                           dict(gear=2), dict(gear=True), dict(gear=None)):
                for index in range(5):
                    with self.subTest(manual=manual, change=change, index=index):
                        io = Operator()
                        with patch.object(io, "snapshot", side_effect=[idle()] * index + [idle(**change)]):
                            self.check(io, "preparation_failed", [], manual=manual)
                            self.assertIn("operation_failed", io.events)
            io = Operator(keys="  s")
            no_command = idle(gear=22, control_mode=0)
            states = [idle(ready=False, gear=None, control_mode=None)] + [no_command] * 5
            finish = terminal()
            finish["stop_evidence"].update(oldest_received=100.75, latest_received=100.8)
            with patch.object(io, "snapshot", side_effect=states + [active(), finish]):
                self.check(io, "finished", ["start"], stopped=True, manual=manual)

    def test_fresh_state_required_after_journal_write(self):
        for changed in (idle(ready=False), idle(g90_correction_ready=False)):
            io = Operator(keys=" sq")
            with patch.object(io, "snapshot", side_effect=[idle()] * 4 + [changed]):
                self.check(io, "cancelled_before_start", [], manual=False)
                self.assertIn("start_service_requested", io.events)
        for changed in (idle(state=None, ready=None), idle(state="FAULT")):
            io = Operator()
            io.before = changed
            self.check(io, "preparation_failed", [])

    def test_readback_start_condition_and_event_failure_cannot_start(self):
        for failure in ("viewer", "readback", "ready", "s_requested", "start_service_requested"):
            with self.subTest(failure=failure):
                io = Operator()
                io.fail_at = failure
                self.check(io, "preparation_failed", [])
        for source in ("recording", "check_viewer"):
            io = Operator()
            with patch.object(io, source, side_effect=[0, 0, 0, 0, Invalid("failed")]):
                self.check(io, "preparation_failed", [])
            self.assertIn("s_requested", io.events)

    def test_early_gnss_condition_and_failure(self):
        for hard in (False, True):
            io = Operator(keys=" sq")
            io.before = idle(g90_correction_ready=False, g90_correction_hard_failure=hard)
            self.check(io, "preparation_failed" if hard else "cancelled_before_start", [], manual=False)
            self.assertNotIn("ready", io.events)
        io = Operator()
        io.before = idle(g90_correction_ready=False, g90_correction_hard_failure=True)
        self.check(io, "finished", ["start"], stopped=True)

    def test_s_dropped_across_loss_of_readiness_and_manual_reinitialization(self):
        for manual, not_ready in ((True, idle(ready=False)), (False, idle(g90_correction_ready=False))):
            io = Operator(keys=" s q")
            with patch.object(io, "snapshot", side_effect=[idle(), idle(), not_ready, idle(), idle()]):
                self.check(io, "cancelled_before_start", [], manual=manual)
            self.assertEqual(io.events.count("ready"), 1)
            self.assertEqual(io.clears, 4)
        for missing in (None, idle(fresh_until=100), idle(fresh_until=float("nan"))):
            io = Operator()
            with patch.object(io, "snapshot", side_effect=[idle(), idle(), missing]):
                self.check(io, "preparation_failed", [])

    def test_only_explicit_manual_wait_allows_a_new_s(self):
        io = Operator(keys=" s q", replies=(3,))
        self.check(io, "cancelled_before_start", ["start"])
        io = Operator(keys=" s s", replies=(3, 0))
        self.check(io, "finished", ["start", "start"], stopped=True)
        self.assertEqual(io.events.count("s_requested"), 2)
        self.assertEqual(io.events.count("start_accepted"), 1)
        for code, manual in ((1, True), (1, False), (3, False)):
            io = Operator(keys=" s s", replies=(code,))
            self.check(io, "preparation_failed", ["start"], manual=manual)
            self.assertNotIn("start_accepted", io.events)

    def test_ambiguous_start_and_failed_acceptance_record_still_request_stop(self):
        for reply, fail in ((2, None), (None, None), (False, None), (0, "start"), (0, "start_accepted")):
            with self.subTest(reply=reply, fail=fail):
                io = Operator(replies=(reply,))
                io.fail_at = fail
                self.check(io, "started_unconfirmed_stop", ["start", "stop"], stopped=True)
                self.assertNotIn("active", io.events)

    def test_recording_fault_stops_once_and_waits_for_feedback(self):
        for status in (1, 2):
            io = Operator(active(), idle(state="STOPPING"), terminal())
            with patch.object(io, "recording", side_effect=lambda force=False: status if io.started else 0):
                self.check(io, "recording_failed", ["start", "stop"], stopped=True)
            self.assertIn("recording_failed", io.events)

    def test_repeat_keys_and_signal_during_stop_never_repeat_service(self):
        for where in (None, "q_stop", "stop_requested", "stop", "show_stopping"):
            with self.subTest(where=where):
                io = Operator(active(), active(), idle(state="STOPPING"), terminal(), keys=" s qqs")
                io.interrupt_at = where
                self.check(io, "interrupted" if where else "finished", ["start", "stop"], stopped=True)
                if where:
                    self.assertLess(io.events.index("interrupted"), io.events.index("stopped_confirmed"))

    def test_interruption_before_start_and_during_or_after_dispatch(self):
        for where in ("ready", "s_requested", "start_service_requested", "start", "start_accepted", "active"):
            with self.subTest(where=where):
                io = Operator()
                io.interrupt_at = where
                started = where in ("start", "start_accepted", "active")
                self.check(io, "interrupted", ["start", "stop"] if started else [], stopped=started)
        io = Operator(replies=(1,))
        io.interrupt_at = "start"
        self.check(io, "interrupted", ["start"])

    def test_interrupted_missing_stop_waits_five_seconds_and_reports_unknown(self):
        io = Operator(active(), None)
        io.interrupt_at = "active"
        self.check(io, "interrupted", ["start", "stop"])
        self.assertIn("stop_unconfirmed", io.events)
        self.assertAlmostEqual(io.clock, 105.6)

    def test_fresh_state_does_not_extend_stop_deadline(self):
        for state in (active(), idle(state="ARMING"), idle(state="STOPPING")):
            for keys in (" sq", " sqqqqq"):
                with self.subTest(state=state["state"], keys=keys):
                    io = Operator(state, keys=keys)
                    self.check(io, "started_unconfirmed_stop", ["start", "stop"])
                    self.assertEqual(io.events.count("stop_unconfirmed"), 1)
                    self.assertAlmostEqual(io.clock, 105.6)
        # Autonomous stopping starts the same deadline even without a Q.
        for keys in (" s", " s  q"):
            io = Operator(active(), idle(state="STOPPING"), keys=keys)
            self.check(io, "started_unconfirmed_stop", ["start", "stop"])
            self.assertEqual(io.events.count("stop_unconfirmed"), 1)
            self.assertAlmostEqual(io.clock, 105.8)

    def test_stop_deadline_includes_service_and_rejects_late_confirmation(self):
        for elapsed in (5, 6):
            io = Operator(active(), terminal(), keys=" s q")
            service = io.service

            def slow(action):
                if action == "stop":
                    io.sleep(elapsed)
                return service(action)

            io.service = slow
            self.check(io, "started_unconfirmed_stop", ["start", "stop"])
            self.assertEqual(io.events.count("stop_unconfirmed"), 1)
            self.assertAlmostEqual(io.clock, 100.8 + elapsed)

    def test_faults_latch_across_later_terminal_feedback(self):
        for bad in (active(control_mode=4), active(control_enabled=False), active(engaged=False),
                    active(ready=False), active(raw_control_fresh=False), active(final_control_fresh=False),
                    idle(), idle(state="UNKNOWN"), terminal("FAULT")):
            with self.subTest(bad=bad):
                io = Operator(active(), bad, terminal())
                self.check(io, "runtime_fault", ["start", "stop"], stopped=True)
                self.assertIn("runtime_fault", io.events)
        self.check(Operator(terminal()), "runtime_fault", ["start"], stopped=True)
        for regression in (active(), idle(state="ARMING")):
            io = Operator(active(), idle(state="STOPPING"), regression, terminal())
            self.check(io, "runtime_fault", ["start", "stop"], stopped=True)

    def test_stop_failure_is_never_success_even_with_feedback(self):
        for fail in ("stop", "stop_requested", None):
            io = Operator(keys=" s q")
            io.stop_reply = 1
            io.fail_at = fail
            expected = "recording_failed" if fail == "stop_requested" else "started_unconfirmed_stop"
            self.check(io, expected, ["start", "stop"], stopped=True)
            self.assertIn("stop_request_failed", io.events)

    def test_missing_graph_watcher_or_runtime_state_never_reuses_old_data(self):
        for source in ("graph", "watcher"):
            io = Operator()
            setattr(io, source, False)
            self.check(io, "preparation_failed", [])
        io = Operator()
        io.graph_alive = lambda: not io.started
        self.check(io, "graph_exited", ["start"])
        io = Operator()
        io.watcher_alive = lambda: not io.started
        self.check(io, "runtime_fault", ["start", "stop"])
        for missing in (None, idle(fresh_until=0)):
            self.check(Operator(active(), missing), "runtime_fault", ["start", "stop"])

    def test_terminal_state_alone_does_not_prove_standstill(self):
        for key, value in (("stop_evidence", None), ("engaged", True), ("control_enabled", None),
                           ("control_mode", 0), ("gear", 22), ("stamp", 10)):
            with self.subTest(key=key):
                state = terminal()
                state[key] = value
                self.check(Operator(active(), state), "started_unconfirmed_stop", ["start", "stop"])
        for key, value in (("velocity", 0.1), ("velocity", -0.1), ("fresh_until", 100), ("gear_stamp", None),
                           ("oldest_received", 99), ("oldest_received", None), ("latest_received", 201),
                           ("state", "FAULT"), ("control_mode", True), ("velocity_stamp", float("nan"))):
            with self.subTest(key=key):
                state = terminal()
                state["stop_evidence"][key] = value
                self.check(Operator(active(), state), "started_unconfirmed_stop", ["start", "stop"])


class PreparationFeedback(unittest.TestCase):
    def observe(self, state, check, *, keys="s" * 65 + "q", avoidance="enabled", exited=None):
        from contextlib import redirect_stderr
        from io import StringIO
        from pathlib import Path
        from types import SimpleNamespace
        from autoracer import rc_runtime

        clock = Operator(keys=keys)
        plan = {"request": dict(localization="ndt_only", avoidance=avoidance)}
        io = rc_runtime.RuntimeIO(plan, Path("fixture"), -1)
        for role in ("graph", "watcher", "recorder"):
            process = SimpleNamespace(pid=42, poll=lambda role=role: 1 if role == exited else None)
            io.children[role] = process, "owner"
        io.key, io.event, io.check_viewer = clock.key, clock.event, clock.check_viewer
        io.readback, io.clear_keys, io.service = clock.readback, clock.clear_keys, clock.service
        output = StringIO()
        with patch.object(field, "time", clock), patch.object(io, "snapshot", side_effect=lambda: state(clock)), \
                patch.object(rc_runtime.recording, "check", side_effect=lambda *_: check(clock)), redirect_stderr(output):
            outcome = field.supervise(io, manual=True)
        self.assertEqual(clock.services, [])
        self.assertNotIn("s_requested", clock.events)
        return outcome, output.getvalue(), clock.events

    def test_waiting_is_throttled_and_deduplicated_then_q_cancels(self):
        def check(clock):
            if clock.clock < 104:
                names = "/sensing/imu/raw/imu_data, /localization/pose_estimator/pose_with_covariance"
            elif clock.clock < 105:
                names = "/tf_static"
            else:
                names = "/planning/trajectory"
            return 2, "等待记录数据：" + names
        outcome, messages, events = self.observe(lambda _: idle(ready=False), check)
        self.assertEqual(outcome, "cancelled_before_start")
        self.assertIn("q_cancel", events)
        self.assertNotIn("ready", events)
        self.assertEqual(messages.count("IMU"), 1)
        self.assertIn("激光雷达定位", messages)
        self.assertNotIn("静态坐标变换", messages)
        self.assertEqual(messages.count("避障轨迹"), 1)
        self.assertNotIn("/planning/", messages)
        self.assertIn("已取消", messages)

    def test_pending_state_and_recovery_cannot_reuse_an_early_s(self):
        def state(clock):
            if clock.clock < 104:
                return None
            return idle(ready=clock.clock >= 108, reason="WAITING_FOR_START")
        outcome, messages, events = self.observe(state, lambda _: (0, "记录中"), keys="s" * 35 + " " * 10 + "q")
        self.assertEqual(outcome, "cancelled_before_start")
        self.assertIn("运行状态", messages)
        self.assertIn("session/graph.log", messages)
        self.assertNotIn("故障", messages)
        self.assertIn("ready", events)
        self.assertTrue(messages.index("运行状态") < messages.index("READY") < messages.index("已取消"))

    def test_required_process_exit_identifies_log_without_new_actions(self):
        for role, log in (("recorder", "recorder-helper.log"), ("watcher", "watcher.log"), ("graph", "graph.log")):
            with self.subTest(role=role):
                outcome, messages, events = self.observe(lambda _: idle(), lambda _: (0, ""), exited=role)
                self.assertEqual(outcome, "preparation_failed")
                self.assertIn("operation_failed", events)
                self.assertIn("session/" + log, messages)
                self.assertNotIn("已取消", messages)

    def test_unknown_details_are_not_echoed_or_attributed_to_unselected_devices(self):
        def state(_):
            return idle(ready=False, reason="private diagnostic")
        for code, detail, expected in ((2, "等待记录数据：/planning/trajectory, /private diagnostic", "局部轨迹"),
                                       (1, "记录写入失败：private diagnostic", "录制失败"),
                                       (1, "磁盘剩余空间低于 5 GiB：123 bytes", "磁盘"),
                                       (1, "rosbag recorder 意外退出：1", "session/recorder.log")):
            outcome, messages, _ = self.observe(state, lambda _: (code, detail), avoidance="off")
            self.assertEqual(outcome, "cancelled_before_start" if code == 2 else "preparation_failed")
            self.assertNotIn("private diagnostic", messages)
            self.assertNotIn("避障", messages)
            self.assertIn(expected, messages)

    def test_fresh_feedback_only_identifies_observed_missing_inputs(self):
        def state(clock):
            if clock.clock < 104:
                return idle(ready=False, reason="NDT_POSE_STALE", fresh_until=0)
            return idle(ready=False, reason="TRAJECTORY_INVALID", gear=None)
        outcome, messages, _ = self.observe(state, lambda _: (0, ""))
        self.assertEqual(outcome, "cancelled_before_start")
        self.assertNotIn("激光雷达定位未更新", messages)
        self.assertIn("规划轨迹无效", messages)
        self.assertIn("挡位反馈", messages)
        self.assertNotIn("底盘模式", messages)
