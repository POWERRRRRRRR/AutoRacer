"""Operator sequence for an owned RC graph. Only Runtime and Gate control motion."""
import time

from .common import Invalid, canonical, number, require
from .lifecycle import stopped_state


def _fresh(snapshot, now):
    return (isinstance(snapshot, dict) and number(snapshot.get("fresh_until"))
            and now < snapshot["fresh_until"])


def _controlled(snapshot):
    return (type(snapshot.get("control_mode")) is int and snapshot["control_mode"] == 1
            and all(snapshot.get(k) is True for k in
                    ("control_enabled", "engaged", "ready", "raw_control_fresh", "final_control_fresh")))


class _Session:
    def __init__(self, io, manual):
        self.io = io
        self.manual = manual
        self.start_ns = None
        self.stop_requested = False
        self.stop_deadline_ns = None
        self.interrupted = False
        self.write_failed = False
        self.wait_reported_at = None

    def _note(self, name, detail=""):
        # A disk fault must never prevent a stop request or another observation.
        try:
            self.io.event(name, detail)
        except Exception:
            self.write_failed = True

    def _interrupted(self):
        if self.io.interrupted and not self.interrupted:
            self.interrupted = True
            self._note("interrupted")
        return self.interrupted

    def _snapshot(self):
        if self.io.watcher_alive():
            snapshot = self.io.snapshot()
            if _fresh(snapshot, time.monotonic()):
                return snapshot
        return None

    def _waiting(self, recording, state):
        # Display only. Reuse this poll's observations, never probe a second time.
        now = time.monotonic()
        if self.wait_reported_at is None:
            self.wait_reported_at = now
        if now - self.wait_reported_at < 3:
            return
        self.wait_reported_at = now
        pending = []
        if recording == 2:
            pending.append(getattr(self.io, "status", "") or "等待录制数据")
        if state is None:
            pending.append("尚无有效运行状态，查看 session/watcher.log")
        else:
            if not self.manual and state.get("g90_correction_ready") is not True:
                pending.append("等待 G90 差分数据")
            if state.get("control_mode") is None:
                pending.append("等待底盘模式反馈")
            if state.get("gear") is None:
                pending.append("等待挡位反馈")
            if state.get("ready") is not True:
                reason = state.get("reason")
                hints = {
                    "LOCALIZATION_NOT_INITIALIZED": "定位尚未初始化",
                    "LOCALIZATION_STALE": "定位结果未更新",
                    "NDT_POSE_STALE": "NDT 激光雷达定位未更新",
                    "TRAJECTORY_STALE": "规划轨迹未更新",
                    "TRAJECTORY_INVALID": "规划轨迹无效",
                }
                if isinstance(reason, str) and reason in hints:
                    pending.append(hints[reason])
        # WAITING_FOR_START alone does not identify a failed sensor.
        if not pending:
            check = "查看 session/graph.log"
            if getattr(self.io, "request", {}).get("avoidance") == "enabled":
                check += "，核对定位、激光雷达和 ZED X 避障数据"
            pending.append("运行条件尚未满足，" + check)
        self.io.show("preparing", "。".join(pending) + "。按 Q 取消。")

    def _ready(self, *, first=False, force=False):
        io = self.io
        io.check_viewer()
        recording = io.recording(force=force)
        if type(recording) is not int or recording not in (0, 2):
            raise Invalid("准备期间录制失败。" + getattr(io, "status", ""))
        require(io.graph_alive(), "运行进程已退出，查看 session/graph.log")
        require(io.watcher_alive(), "状态监测进程已退出，查看 session/watcher.log")
        state = self._snapshot()
        if state is None:
            require(first, "就绪后运行状态缺失或过期")
            self._waiting(recording, None)
            return False
        require(state.get("state") == "IDLE", "启动前运行状态异常")
        require(state.get("control_enabled") is False and state.get("engaged") is False,
                "启动前控制权或接管状态异常")
        # IDLE may precede the first chassis reports. Once Runtime declares
        # readiness, require positive feedback for manual/no-command and park/neutral.
        if state.get("ready") is True:
            require(type(state.get("control_mode")) is int and state["control_mode"] in (0, 4)
                    and type(state.get("gear")) is int and state["gear"] in (1, 22),
                    "启动前须确认手动或无指令模式以及驻车或空挡")
        if not self.manual:
            require(state.get("g90_correction_hard_failure") is False, "G90 差分链路异常")
            if state.get("g90_correction_ready") is not True:
                self._waiting(recording, state)
                return False
        if recording == 0 and state.get("ready") is True:
            self.wait_reported_at = None
            return True
        self._waiting(recording, state)
        return False

    def _start(self):
        io = self.io
        io.show("preparing", "等待定位、规划、录制和底盘反馈。按 Q 取消。")
        announced = ready = False
        while not self._interrupted():
            key = io.key(0.2)
            if key == "q":
                break
            if not self._ready(first=not announced):
                if ready:
                    io.show("preparing", "就绪条件已变化，恢复后请重新按 S")
                ready = False
                continue
            if not ready:
                io.readback()
                if not self._ready(first=not announced, force=True):
                    continue
                if io.clear_keys() == "q":
                    break
                if not announced:
                    io.event("ready", "运行图、参数回读与录制已就绪")
                    announced = True
                io.show("ready", "按 S 请求开始行驶，按 Q 取消。")
                # The journal and terminal may block. A key typed during either
                # operation predates the visible prompt and cannot authorize start.
                if io.clear_keys() == "q":
                    break
                ready = True
                continue
            if key != "s":
                continue
            io.event("s_requested")
            io.show("starting", "正在复核启动条件")
            ready = False
            io.readback()
            if not self._ready(force=True):
                io.show("preparing", "启动条件已失效，恢复后请重新按 S")
                continue
            if io.key(0.0) == "q":
                break
            io.event("start_service_requested")
            # Writing the intent can block. Check again after it, immediately before dispatch.
            if not self._ready(force=True):
                io.show("preparing", "启动条件已失效，恢复后请重新按 S")
                continue
            if io.clear_keys() == "q" or self._interrupted():
                break
            self.start_ns = time.monotonic_ns()
            response = io.service("start")
            if type(response) is int and response in (1, 3):
                self.start_ns = None  # An explicit rejection rules out engagement.
                io.event("start_rejected")
                require(response == 3 and self.manual, "启动请求被拒绝")
                io.show("preparing", "重新定位中，显示「准备完成」后请重新按 S。")
                continue
            require(type(response) is int and response == 0, "启动请求结果未知")
            io.event("start_accepted")
            self.start_ns = time.monotonic_ns()
            io.show("starting", "已发出启动请求，等待车辆响应。按 Q 请求停车。")
            return self._monitor()
        if self._interrupted():
            return "interrupted"
        io.event("q_cancel", "ready" if ready else "preparing")
        io.show("已取消", "正在关闭本次任务的进程。")
        return "cancelled_before_start"

    def _begin_stop(self):
        # One deadline covers the service call, repeated observations and signals.
        if self.stop_deadline_ns is None:
            self.stop_deadline_ns = time.monotonic_ns() + 5_000_000_000

    def _remaining(self):
        return max(0, self.stop_deadline_ns - time.monotonic_ns()) / 1e9

    def _stop(self, cause):
        if self.stop_requested:
            return True
        self._begin_stop()
        self.stop_requested = True
        self._note("stop_requested", cause)
        try:
            reply = self.io.service("stop")
            if type(reply) is int and reply == 0:
                return True
        except Exception:
            pass
        self._note("stop_request_failed", cause)
        return False

    def _confirm(self, snapshot):
        if not self.io.graph_alive() or not self.io.watcher_alive():
            return False
        now = time.monotonic_ns()
        if (self.stop_deadline_ns is not None and now >= self.stop_deadline_ns
                or not _fresh(snapshot, now / 1e9)):
            return False
        feedback = snapshot.get("stop_evidence")
        if (not _fresh(feedback, now / 1e9)
                or snapshot.get("engaged") is not False or snapshot.get("control_enabled") is not False
                or any(type(snapshot.get(k)) is not int for k in ("control_mode", "gear"))
                or any(snapshot.get(k) != feedback.get(k) for k in ("control_mode", "gear", "state", "stamp"))):
            return False
        evidence = dict(feedback, checked_at=now / 1e9)
        try:
            stopped_state(evidence, self.start_ns, now, live=True)
        except Invalid:
            return False
        self._note("stopped_confirmed", canonical(evidence).decode())
        self.io.stopped = True
        return True

    def _monitor(self):
        io = self.io
        active = False
        previous = None
        while not self._interrupted():
            if not io.graph_alive():
                self._note("graph_exited")
                return "graph_exited"
            wait = 0.2
            if self.stop_deadline_ns is not None:
                wait = min(wait, self._remaining())
                if wait <= 0:
                    return "started_unconfirmed_stop"
            if io.key(wait) == "q" and not self.stop_requested:
                self._begin_stop()
                self._note("q_stop")
                if not self._stop("operator"):
                    return "started_unconfirmed_stop"
                io.show("stopping", "已请求停车，等待车辆反馈")
            if self._interrupted():
                break
            recording = io.recording()
            if type(recording) is not int or recording != 0:
                self._note("recording_failed")
                return "recording_failed"
            snapshot = self._snapshot()
            if not io.graph_alive():
                self._note("graph_exited")
                return "graph_exited"
            if not snapshot:
                self._note("runtime_lost")
                return "runtime_fault"
            state = snapshot.get("state")
            if state == "STOPPING":
                self._begin_stop()
            stopping = previous == "STOPPING"
            if state != previous:
                io.event("runtime_state", str(state))
                previous = state
            if self._interrupted():
                break
            if state == "ACTIVE":
                # Record what Runtime reported, even if that first ACTIVE sample
                # already proves loss of control and immediately triggers a stop.
                first = not active
                if first:
                    active = True
                    io.event("active")
                if not stopping and _controlled(snapshot):
                    if first and not self.stop_requested:
                        io.show("active", "按 Q 请求停车。")
                    continue
            if state == "FINISHED":
                if not self._confirm(snapshot):
                    return "started_unconfirmed_stop"
                if active:
                    return "finished"
                self._note("runtime_fault", "未观察到 ACTIVE")
                return "runtime_fault"
            elif state == "STOPPING":
                io.show("stopping", "等待停稳反馈")
            elif active or stopping or state not in ("IDLE", "READY", "ARMING"):
                self._note("runtime_fault", "运行状态、控制权或输入异常")
                self._stop("runtime_fault")
                self._interrupted()
                if state == "FAULT":
                    self._confirm(snapshot)
                return "runtime_fault"
        return "interrupted"

    def _await_stop(self):
        # Signals, failed recording, lost observations and uncertain starts all use
        # the same bounded wait. Service success is never proof of standstill.
        while self._remaining():
            self._interrupted()
            try:
                if not self.io.graph_alive() or not self.io.watcher_alive():
                    break
                if self._confirm(self._snapshot()):
                    return
            except Exception:
                break
            time.sleep(min(0.1, self._remaining()))
        self._note("stop_unconfirmed")

    def run(self):
        try:
            outcome = self._start()
        except Exception as error:
            outcome = "preparation_failed" if self.start_ns is None else "started_unconfirmed_stop"
            if self.start_ns is not None and not self.io.stopped:
                self._stop(outcome)
            self._note("operation_failed", type(error).__name__)
            try:
                self.io.show("failed", str(error) if isinstance(error, Invalid) else "现场操作失败")
            except Exception:
                pass
        if self.start_ns is not None and not self.io.stopped and outcome != "graph_exited":
            self._stop(outcome)
            self._await_stop()
        if self._interrupted():
            return "interrupted"
        if self.write_failed:
            return "recording_failed"
        return outcome


def supervise(io, *, manual: bool) -> str:
    """Supervise one already owned graph, recorder and watcher until cleanup can begin."""
    require(type(manual) is bool and io.stopped is False, "无效的现场会话状态")
    return _Session(io, manual).run()
