"""Local RC I/O for the platform supervisor. No prompts, policy selection or auto-start."""
import ast
from contextlib import contextmanager
import os
import select
import signal
import subprocess
import sys
import termios
import time
import uuid

from scripts import autoracer_rc_run_recording as recording

from .common import Invalid, parse, require
from .source import ROOT
from .vehicles import rc_localization_services, rc_perception_services

HELPER = ROOT / "scripts/autoracer_rc_run_recording.py"
WATCH = ROOT / "scripts/autoracer_rc_runtime_state_watch.py"
PYTHON = "/usr/bin/python3"
DEVICES = dict(chassis_serial_port="CHASSIS_DEVICE", imu_device="IMU_DEVICE",
               g90_device="G90_DEVICE", g90_com2_device="G90_COM2_DEVICE",
               g90_ntrip_config_file="G90_NTRIP_CONFIG_FILE")
PHASES = dict(preparing="准备中", ready="准备完成 (READY)", starting="正在启动",
              active="自动行驶中 (ACTIVE)", stopping="正在停车", failed="任务中断")


def check_perception(avoidance):
    if "zedx_depth" in rc_perception_services(avoidance):
        check = subprocess.run(["systemctl", "--user", "is-active", "--quiet", "zedx-recorder.service"],
                               capture_output=True, timeout=5)
        require(check.returncode != 0, "ZED X 正由录像服务占用，请先结束该录像")
        require(check.returncode in (3, 4), "无法确认 ZED X 录像服务状态")


def trigger_response(raw):
    """Parse the Humble Trigger response, never treating message text as a success field."""
    require(len(raw) <= 8192, "服务响应过长")
    lines = [line.strip() for line in raw.splitlines() if line.strip()]
    for line in ("waiting for service to become available...",
                 "requester: making request: std_srvs.srv.Trigger_Request()", "response:"):
        if lines[:1] == [line]:
            lines.pop(0)
    require(len(lines) == 1, "服务返回条数无效")
    body = lines[0]
    prefix = "std_srvs.srv.Trigger_Response("
    if body.startswith(prefix) and body.endswith(")"):
        body = body[len(prefix):-1]
    else:
        require(body.startswith("success=False, message="), "服务返回类型无效")
    flag, sep, text = body.partition(", message=")
    require(sep and flag in ("success=True", "success=False"), "服务响应字段无效")
    try:
        value = ast.literal_eval(text)
    except (ValueError, SyntaxError, RecursionError):
        raise Invalid("服务响应内容无效") from None
    require(isinstance(value, str) and repr(value) == text, "服务响应格式无效")
    if flag == "success=True":
        return "accepted"
    return "manual_wait" if value.startswith("RC_MANUAL_START_NOT_READY:") else "rejected"


# Only distro setup and the same device probes used for maintenance need Bash.
# The shell has no plan, key reader, launch command, service or long-lived processes.
_SETUP = r"""
set -eo pipefail
PRODUCT_ROOT="$PWD"
ENV_READY=0
VERBOSE=0
export PYTHONNOUSERSITE=1 AUTORACER_SOURCE_VENDOR_SETUP=true AUTORACER_SOURCE_PRODUCT_SETUP=true
source scripts/lib/rc/console.bash
source scripts/lib/rc/ports.bash
ensure_environment >&2
validate_drive_ports "$1" >&2
device_available 底盘 "$CHASSIS_DEVICE" >&2
device_available IMU "$IMU_DEVICE" >&2
if [[ "$1" != ndt_only ]]; then
  device_available G90 "$G90_DEVICE" >&2
  validate_g90_correction_inputs >&2
fi
report_lidar_network >&2 || exit 41
export CHASSIS_DEVICE IMU_DEVICE G90_DEVICE G90_COM2_DEVICE G90_NTRIP_CONFIG_FILE TOPIC_WAIT_SEC
/usr/bin/env -0
"""


def prepare_environment(mode, directory):
    from .rc import _env
    from .routes import MODES
    require(mode in MODES, "定位选择无效")
    env = _env()
    require(env.get("RC_DRY_RUN", "0") == "0", "演练不连接设备")
    env["ROS_LOG_DIR"] = str(directory / "ros-cli")
    result = subprocess.run(["/bin/bash", "--noprofile", "--norc", "-c", _SETUP, "preflight", mode],
                            cwd=ROOT, env=env, stdout=subprocess.PIPE, stdin=subprocess.DEVNULL, timeout=40)
    require(result.returncode != 41, "雷达有线网络未就绪，请检查雷达供电、网线和有线连接配置")
    require(result.returncode == 0, "ROS 环境或设备检查未通过")
    settings = dict(os.fsdecode(field).split("=", 1) for field in result.stdout.split(b"\0") if field)
    for name in DEVICES.values():
        value = settings.get(name, "")
        require(value.isprintable() and value.startswith("/") and ":=" not in value, "设备绑定无效")
    return settings


def launch_arguments(packet, output, settings):
    args = packet["arguments"]
    require(len(args) == 18, "运行实参数量不符")
    return [*args, "reviewed_mission:=" + str(output / "mission.json"),
            *(key + ":=" + settings[name] for key, name in DEVICES.items())]


@contextmanager
def operator_terminal(io):
    """Signal handlers only latch cancellation. Never unwind a half-dispatched service."""
    def interrupt(*_):
        io.interrupted = True

    fd = sys.stdin.fileno()
    before = termios.tcgetattr(fd)
    saved = {}
    try:
        for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP, signal.SIGQUIT, signal.SIGTSTP):
            saved[sig] = signal.signal(sig, interrupt)
        keys = termios.tcgetattr(fd)
        keys[3] &= ~(termios.ICANON | termios.ECHO)
        keys[0] &= ~termios.IXON
        keys[6][termios.VMIN], keys[6][termios.VTIME] = 1, 0
        termios.tcsetattr(fd, termios.TCSANOW, keys)
        yield
    finally:
        try:
            try:
                termios.tcsetattr(fd, termios.TCSANOW, before)
            except termios.error:
                io.show("终端", "终端已断开，无法恢复输入设置")
        finally:
            for sig, handler in saved.items():
                signal.signal(sig, handler)


class RuntimeIO:
    def __init__(self, plan, episode, lease, verbose=False):
        self.plan = plan
        self.request = plan["request"]
        self.manual = "rviz_initial_pose" in rc_localization_services(self.request["localization"])
        self.episode, self.lease, self.verbose = episode, lease, verbose
        self.directory = episode / "session"
        self.output = self.directory / "1-runtime-profile"
        self.watch = self.directory / "1-runtime-state.json"
        self.env = None
        self.children = {}
        self.stopped = self.interrupted = self.forced = self.event_failed = False
        self.cleanup_failed = False
        self.start_attempted = False
        self.cancel_pending = False
        self.last_update = None
        self.status = ""

    def show(self, phase, message):
        update = (phase, message)
        if update == self.last_update:
            return
        self.last_update = update
        if not sys.stderr.closed:
            try:
                print(f"  {PHASES.get(phase, phase)}  ·  {message}", file=sys.stderr, flush=True)
            except OSError:
                self.interrupted = True

    def key(self, timeout):
        if self.cancel_pending:
            return "q"
        if self.interrupted or not select.select([sys.stdin], [], [], timeout)[0]:
            return ""
        data = os.read(sys.stdin.fileno(), 1)
        if not data:
            self.interrupted = True
            return "q"
        return data.decode("ascii", errors="replace").lower()

    def clear_keys(self):
        # A buffered S before readiness must never start the car. Preserve cancellation.
        for _ in range(4096):
            key = self.key(0)
            if not key or key == "q":
                return key or None
        raise Invalid("终端输入积压，启动取消")

    def event(self, name, detail=""):
        if name == "start_rejected":
            self.start_attempted = False
        try:
            recording.event(self.episode, name, detail)
        except Exception:
            self.event_failed = True
            raise

    def spawn(self, role, args):
        require(role in ("watcher", "graph", "recorder") and role not in self.children,
                "重复或无效的进程角色")
        require(not self.interrupted, "准备已中断")
        owner = str(uuid.uuid4())
        log = self.directory / (role + "-ros")
        log.mkdir()
        env = dict(self.env, AUTORACER_RC_OWNER=owner, ROS_LOG_DIR=str(log))
        # The recording helper itself opens recorder.log exclusively for rosbag.
        output = "recorder-helper.log" if role == "recorder" else role + ".log"
        with (self.directory / output).open("xb") as stream:
            child = subprocess.Popen(args, cwd=ROOT, env=env, stdin=subprocess.DEVNULL, stdout=stream,
                                     stderr=subprocess.STDOUT, start_new_session=True, pass_fds=(self.lease,))
        self.children[role] = (child, owner)
        self.event(role + "_started", f"PID/PGID={child.pid}")

    def alive(self, role):
        return role in self.children and self.children[role][0].poll() is None

    def graph_alive(self):
        return self.alive("graph")

    def watcher_alive(self):
        return self.alive("watcher")

    def _recording_hint(self, code, detail):
        # Only display known fields. Raw recorder errors can contain paths or terminal escapes.
        if not isinstance(detail, str):
            detail = ""
        if code == 2:
            if detail == "记录器正在启动":
                return detail
            labels = {
                "/planning/global_trajectory": "全局路线",
                "/planning/trajectory": "避障轨迹" if self.request.get("avoidance") == "enabled" else "局部轨迹",
                "/tf_static": "静态坐标变换",
                "/system/race_runtime/state": "运行状态",
                "/sensing/imu/raw/imu_data": "IMU",
                "/vehicle/status/velocity_status": "底盘车速",
                "/vehicle/status/steering_status": "底盘转向",
                "/localization/kinematic_state": "定位结果",
                "/localization/pose_estimator/pose_with_covariance": "NDT 激光雷达定位",
            }
            missing = set(detail.partition("等待记录数据：")[2].split(", "))
            names = [label for topic, label in labels.items() if topic in missing]
            return "等待录制更新（" + "、".join(names) + "）" if names else "等待录制数据"
        for prefix in ("记录进程身份不一致", "记录监测状态已过期", "记录状态不可读"):
            if detail.startswith(prefix):
                return prefix
        if detail.startswith("磁盘剩余空间低于"):
            return "录制磁盘剩余空间不足"
        if detail.startswith("bag 超过"):
            return "录制数据未及时写入"
        if detail.startswith("rosbag recorder 意外退出"):
            return "rosbag 已退出，查看 session/recorder.log"
        return "查看 session/recorder-helper.log"

    def recording(self, force=False):
        if not self.alive("recorder"):
            self.status = "录制进程已退出，查看 session/recorder-helper.log"
            return 1
        if self.event_failed:
            self.status = "任务事件写入失败"
            return 1
        code, detail = recording.check(self.episode, self.children["recorder"][0].pid)
        self.status = self._recording_hint(code, detail) if code else ""
        return code

    def snapshot(self):
        if not self.watcher_alive() or not self.watch.is_file() or self.watch.is_symlink():
            return None
        try:
            with self.watch.open("rb") as stream:
                raw = stream.read(65537)
            data = parse(raw) if len(raw) <= 65536 else None
            return data if isinstance(data, dict) else None
        except (OSError, ValueError, Invalid):
            return None

    def service(self, action):
        require(action in ("start", "stop"), "未知现场服务")
        if action == "start":
            try:
                self.check_viewer()
            except Invalid:
                return 1
            if self.interrupted or not self.graph_alive() or not self.watcher_alive():
                return 1
            self.start_attempted = True
        try:
            result = subprocess.run(["ros2", "service", "call", "/autoracer/race/" + action,
                                     "std_srvs/srv/Trigger", "{}"], cwd=ROOT, env=self.env,
                                    stdin=subprocess.DEVNULL, capture_output=True, timeout=5, start_new_session=True)
            if result.returncode:
                return 2
            state = trigger_response(result.stdout.decode())
        except (OSError, ValueError, Invalid, subprocess.TimeoutExpired):
            return 2
        if state == "manual_wait" and action == "start" and self.manual:
            return 3
        return 0 if state == "accepted" else 1

    def check_viewer(self):
        marker = self.output / "rviz.exited"
        if self.manual:
            require(not marker.exists() and not marker.is_symlink(), "定位窗口已退出，请重新准备任务")

    def readback(self):
        timeout = float(self.env["TOPIC_WAIT_SEC"])
        require(0 < timeout <= 120, "参数等待时间无效")
        for node, param, label in (
            ("/controller", "controller", "控制器"), ("/controller", "vehicle_info", "控制器车辆模型"),
            ("/vehicle_cmd_gate", "vehicle_cmd_gate", "门控"),
            ("/vehicle_cmd_gate", "vehicle_info", "门控车辆模型"),
            ("/rc_vehicle_interface", "vehicle", "底盘适配"),
        ):
            require(not self.interrupted, "回读中断")
            self.check_viewer()
            with (self.directory / (label + ".readback.log")).open("wb") as stream:
                with subprocess.Popen(
                    [PYTHON, "-B", ROOT / "scripts/lib/rc/readback.py", self.output / (param + ".param.yaml"),
                     self.directory / (label + ".actual.params.yaml"), node, str(timeout)],
                    cwd=ROOT, env=self.env, stdin=subprocess.DEVNULL, stdout=stream, stderr=subprocess.STDOUT,
                    start_new_session=True,
                ) as result:
                    deadline = time.monotonic() + 2 * timeout + 10
                    try:
                        while result.poll() is None:
                            require(time.monotonic() < deadline, label + "回读超时")
                            if self.interrupted or self.key(0.1) == "q":
                                self.cancel_pending = True
                                return
                    finally:
                        if result.poll() is None:
                            result.kill()
            require(result.returncode == 0, label + "实际值与已选方案不符")

    def start_recorder(self):
        self.spawn("recorder", [PYTHON, "-B", HELPER, "record", "--episode", self.episode,
                                "--mode", self.request["localization"]])

    def prepare(self):
        from .rc import materialize_mission
        packet = materialize_mission(self.plan, self.output)
        if self.manual:
            from scripts.lib.rc.viewer import check_display
            check_display()
        check_perception(self.request["avoidance"])
        require(not self.interrupted, "准备中断")
        self.env = prepare_environment(self.request["localization"], self.directory)
        args = launch_arguments(packet, self.output, self.env)
        mode = self.request["localization"]
        with (self.directory / "recording-configure.log").open("xb") as stream:
            result = subprocess.run(
                [PYTHON, "-B", HELPER, "configure", "--episode", self.episode, "--product-root", ROOT,
                 "--map-id", self.request["map"], "--mode", mode, "--avoidance", self.request["avoidance"],
                 "--resolved", self.output / "resolved_profile.json"],
                cwd=ROOT, env=self.env, stdin=subprocess.DEVNULL, stdout=stream, stderr=subprocess.STDOUT, timeout=30)
        require(result.returncode == 0, "运行记录配置失败")
        self.start_recorder()
        self.spawn("graph", ["ros2", "launch", "autoracer_rc_bringup", "race.launch.py", *args])
        self.spawn("watcher", [PYTHON, "-B", WATCH, "--output", self.watch])
        if self.manual:
            self.show("NDT 手动初始化", "保持手动模式和静止，等待 RViz 自动打开。")
            self.show("标出车位", "看到路线后，选择 2D Pose Estimate。")
            self.show("标出朝向", "从车所在的位置按住鼠标，向车头方向拖动后松开。")
        else:
            self.show("自动定位", "等待 RTK 和 LiDAR 数据，无需标车位。")

    def reap(self, role):
        if role in self.children:
            process, owner = self.children[role]
            try:
                forced = recording.stop_group(process.pid, owner, role)
                self.forced |= forced
                process.wait(timeout=2)
            except Exception:
                self.cleanup_failed = True
                raise
            del self.children[role]
            self.event(role + "_reaped", f"PID/PGID={process.pid} " + ("forced" if forced else "clean"))

    def finish(self, outcome, detail):
        if self.start_attempted and not self.stopped:
            self.show("停稳未确认", "请立即按现场应急流程接管。退出进程不代表车辆已经停止。")
        if outcome == "recording_failed" and self.status:
            self.show("录制失败", self.status)
        sequence = ("watcher", "recorder", "graph") if self.stopped else ("watcher", "graph", "recorder")
        cleaned = not self.cleanup_failed
        for role in sequence:
            try:
                self.reap(role)
            except Exception:
                cleaned = False
                self.show("回收失败", role + " 归属或进程退出未确认")
        try:
            self.event("cleanup_complete" if cleaned else "cleanup_failed")
        except Exception:
            self.event_failed = True
            self.show("记录失败", "清理事件未能写入，保留已有记录")
        args = [PYTHON, "-I", "-B", HELPER, "seal", "--episode", self.episode,
                "--outcome", outcome, "--detail", detail]
        if self.forced or self.event_failed or not cleaned:
            args.append("--forced")
        result = subprocess.run(args, cwd=ROOT, stdin=subprocess.DEVNULL, capture_output=True)
        require(result.returncode == 0, f"封存失败，原始记录保留在 {self.episode.name}")
        return cleaned and not self.forced and not self.event_failed


def run(plan, lease, verbose=False):
    from .field import supervise
    from .lifecycle import session
    try:
        episode = recording.create_episode(ROOT)
    except (OSError, RuntimeError, ValueError) as exc:
        raise Invalid("无法创建运行记录，未启动设备。请检查数据目录权限及剩余空间") from exc
    io = RuntimeIO(plan, episode, lease, verbose)
    io.show("记录编号", episode.name)
    outcome, detail = "preparation_failed", ""
    with operator_terminal(io):
        try:
            io.prepare()
            outcome = supervise(io, manual=io.manual)
        except Exception as exc:
            detail = str(exc) if isinstance(exc, (ValueError, Invalid)) else type(exc).__name__
            io.show("准备或监督失败", detail)
            if io.interrupted:
                outcome = "interrupted"
                io.event("interrupted")
        finally:
            clean = io.finish(outcome, detail)
    report = session(ROOT, episode.name, expected=plan)
    if not clean:
        report["status"] = "failed"
    return report
