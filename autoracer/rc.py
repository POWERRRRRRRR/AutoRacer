"""Local RC boundary. Preparation has no driver imports, the operator gets a fixed action set."""
from contextlib import contextmanager
from pathlib import Path
import errno
import fcntl
import signal
import socket
import os
import subprocess
import sys
import tempfile

from .common import Invalid, canonical, number, parse, require
from .source import ROOT

ACTIONS = {
    "check lidar": "test_lidar",
    "check imu": "test_imu",
    "check g90": "test_g90",
    "check chassis": "test_chassis",
    "check devices": "test_all_devices",
    "record mapping": "record_mapping",
    "record mapping_degraded": "record_mapping gnss_degraded",
    "record vehicle_dynamics": "record_vehicle_dynamics",
    "record manual_model": "record_vehicle_dynamics manual_model",
    "field-test stage1": "gnss_ndt_field_test",
}

# Site devices are resolved only on the operator machine. No ambient mission/approval inputs.
OVERRIDES = frozenset(("RC_AUTOTUNE_MODE", "RC_CONTROL_PARAM_FILE", "RC_GATE_PARAM_FILE",
                       "RC_G90_PARAM_FILE", "RC_DRIVING_PROFILE", "RC_DRIVING_PROFILES_FILE",
                       "RC_MAX_SPEED_CMPS", "RC_MAP_ID", "RC_LOCALIZATION_MODE", "RC_AVOIDANCE_MODE",
                       "RC_PLAN_SHA256", "RC_AUTONOMY_AUTHORIZED"))


def check_environment(env):
    require(not OVERRIDES.intersection(env), "检测到旧的驾驶或调参环境变量，请清除后使用任务文件")
    require(env.get("RC_DRY_RUN", "0") in ("0", "1"), "演练开关必须为 0 或 1")


def _prepare(selection, destination):
    try:
        result = subprocess.run(
            ["/usr/bin/python3", "-I", "-B", "scripts/lib/rc/prepare.py", str(destination)],
            input=canonical(selection), cwd=ROOT, capture_output=True, timeout=60,
            env={"HOME": "/tmp", "PATH": "/usr/bin:/bin", "LANG": "C.UTF-8"})
    except subprocess.TimeoutExpired:
        raise Invalid("限时内未能完成运行方案校验") from None
    if result.returncode:
        messages = result.stderr.decode(errors="replace").splitlines()
        reason = next((line for line in reversed(messages) if line.startswith("[FAIL]")), "运行参数无效")
        raise Invalid(reason.replace(str(ROOT), ".")[:220])
    return parse(result.stdout)


def projections(plan, limits):
    """Projection results contain no executable parameters and carry no authority."""
    from .mission import resolve, validate
    validate(plan)
    item = plan["request"]
    require(item["environment"] == "vehicle" and item["vehicle"] == "rc", "仅支持 RC 正式方案的离线速度对照")
    require(resolve(item) == plan, "计划或依赖已变化，请重新复核")
    low = plan["envelope"]["departure_speed_mps"]
    high = plan["envelope"]["max_speed_mps"]
    require(isinstance(limits, list) and 1 <= len(limits) <= 12
            and all(number(x) and low <= x <= high for x in limits) and len(set(limits)) == len(limits),
            f"候选速度需互异，最多 12 个，限于 {low} 至 {high} m/s")
    evidence = _prepare(dict(map=item["map"], limits=limits, speed_limit_mps=high), "--project-limits")
    rows = evidence["rows"]
    require(evidence["baseline_sha256"] == plan["outputs"]["course/course.csv"]
            and evidence["source_sha256"] == plan["source_sha256"]
            and evidence["profile_sha256"] == plan["profile_sha256"]
            and evidence["dynamics_sha256"] == plan["outputs"].get("course/vehicle_capabilities.json")
            and len({r["points"] for r in rows}) == 1, "限速对照输入与正式速度表不符")
    require([row["limit_mps"] for row in rows] == list(dict.fromkeys([high, *limits]))
            and rows[0]["peak_mps"] == plan["planned_peak_mps"]
            and all(0 < row["peak_mps"] <= row["limit_mps"] and row["estimated_s"] > 0 for row in rows)
            and resolve(item) == plan, "速度对照与当前路线不符")
    for row in rows:
        row["delta_s"] = row["estimated_s"] - rows[0]["estimated_s"]
    return dict(plan_sha256=plan["plan_sha256"], request=item, active_limit_mps=high,
                interpretation="distance_and_reference_velocity_only", projections=rows,
                auto_apply=False, execution_authorized=False)


def materialize(selection, output):
    """Run the dependency-bearing RC adapter in an isolated interpreter, with no shell."""
    from scripts.lib.rc.arguments import verified_profile, verify_arguments
    packet = _prepare(selection, output)
    profile, outputs = verified_profile(output / "resolved_profile.json")
    launch = verify_arguments(packet["arguments"], output, selection["map"], profile)
    actual = packet["actual"]
    require(launch == actual["launch_sha256"] and actual["outputs"] == outputs
            and "localization_mode:=" + selection["localization"] in packet["arguments"]
            and "avoidance_mode:=" + selection["avoidance"] in packet["arguments"]
            and actual["localization"] == selection["localization"]
            and actual["avoidance"] == selection["avoidance"], "实际启动参数未绑定")
    return packet


def _operator(vehicle, confirm, rehearsal=False):
    from .operations import system_state
    require(sys.stdin.isatty() and sys.stdout.isatty(), "现场操作需要本机交互终端")
    require(not system_state()["vehicles"][vehicle]["missing_packages"], "缺少对应产品安装，请先构建")
    return confirm(vehicle, rehearsal)


def _env():
    return {k: v for k, v in os.environ.items()
            if k not in {"BASH_ENV", "ENV", "RC_AUTONOMY_AUTHORIZED", "RC_TELEMETRY_AUTHORIZED",
                         "RC_PLAN_SHA256", "PYTHONHOME", "PYTHONSTARTUP"} and not k.startswith("BASH_FUNC_")}


def _shell(function, verbose, *args):
    # The function string comes solely from the maintenance allowlist.
    return ["/bin/bash", "--noprofile", "--norc", "-c",
            'source scripts/lib/rc/adapter.bash; INTERACTIVE=1; VERBOSE="$1"; shift; ' + function,
            "AutoRacer", str(int(verbose)), *args]


@contextmanager
def field_lease(vehicle):
    """Linux abstract sockets provide process lifetime exclusion across product copies."""
    require(vehicle in ("rc", "hooke2"), "未知现场目标")
    with socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM) as guard:
        try:
            guard.bind(b"\0autoracer.field." + vehicle.encode("ascii"))
        except OSError as error:
            if error.errno != errno.EADDRINUSE:
                raise
            raise Invalid("该底盘已有现场任务，不能重复启动") from None
        # Keep the lease in each owned worker until cleanup, even if the parent dies.
        # Keep it clear of fd 3, reserved by the operator console.
        fd = fcntl.fcntl(guard, fcntl.F_DUPFD_CLOEXEC, 16)
        try:
            yield fd
        finally:
            os.close(fd)


def _supervise(args, fds=()):
    """Let the owning shell run its cleanup traps even when the parent is interrupted."""
    pending = None

    def request_stop(signum, frame):
        nonlocal pending
        pending = signum

    saved = {sig: signal.getsignal(sig) for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP)}
    try:
        for sig in saved:
            signal.signal(sig, request_stop)
        child = subprocess.Popen(args, cwd=ROOT, env=_env(), pass_fds=fds)
        sent = False
        while True:
            if pending and not sent:
                child.send_signal(signal.SIGTERM)
                sent = True
            try:
                return child.wait(timeout=0.2)
            except subprocess.TimeoutExpired:
                pass
    finally:
        for sig, handler in saved.items():
            signal.signal(sig, handler)


def maintenance(vehicle, command, confirm, verbose=False):
    if vehicle == "rc":
        require(command in ACTIONS, "未知 RC 维护操作")
        args = _shell(ACTIONS[command], verbose)
    else:
        require(vehicle == "hooke2" and command == "feedback", "Hooke2 仅支持现场反馈检查")
        args = ["/bin/bash", "scripts/verify_sensing_feedback.sh"]
    with field_lease(vehicle) as lease:
        if _operator(vehicle, confirm):
            require(_supervise(args, (lease,)) == 0, "现场操作未完成，请查看终端记录")


def active_profile(plan):
    from .vehicles import RC
    model = RC.model(ROOT)
    return (plan["request"]["profile"] == plan["profile"] == model["profile"]
            and plan["profile_sha256"] == model["source"]
            and plan["request"]["speed_limit_mps"] == plan["envelope"]["max_speed_mps"]
            == model["maximum_speed_mps"])


def drive(plan, confirm, verbose=False):
    from .mission import validate
    validate(plan)
    require(plan["request"]["vehicle"] == "rc", "不支持该车的现场任务")
    check_environment(os.environ)
    if os.environ.get("RC_DRY_RUN") == "1":
        rehearse(plan)
        return dict(status="rehearsed", plan_sha256=plan["plan_sha256"], execution_authorized=False)
    require(active_profile(plan), "任务与当前生效的性能配置不一致，只能检查方案")
    with field_lease("rc") as lease:
        if not _operator("rc", confirm):
            return dict(status="cancelled", execution_authorized=False)
        from .rc_runtime import run
        return run(plan, lease, verbose)


def consume(plan, output):
    """Materialize in the session folder, recheck consumer values, then hand off inert data."""
    from .mission import validate
    from .operations import match_session
    validate(plan)
    request = plan["request"]
    require(request["environment"] == "vehicle" and request["vehicle"] == "rc", "任务目标不一致")
    selection = {k: v for k, v in request.items() if k not in ("profile", "environment")}
    packet = materialize(selection, output)
    complete = match_session(ROOT, selection, packet["actual"], plan["plan_sha256"])
    require(complete == plan, "本次方案与预览不符")
    return packet


def materialize_mission(plan, output):
    packet = consume(plan, output)
    with (output / "mission.json").open("xb") as stream:
        stream.write(canonical(plan))
    return packet


def rehearse(plan):
    """Follow the same materialization path without touching the vehicle or ROS."""
    check_environment(os.environ)
    with tempfile.TemporaryDirectory(prefix="autoracer-rehearse-", dir="/tmp") as tmp:
        output = Path(tmp) / "profile"
        packet = materialize_mission(plan, output)
        verify_launch(output / "mission.json", packet["arguments"], rehearsal=True)


def verify_launch(path, arguments, *, rehearsal=False):
    """Check the resolved LaunchContext immediately before ROS builds the node actions."""
    from .mission import resolve, validate
    from scripts.lib.rc.arguments import verified_profile, verify_arguments
    require(path.name == "mission.json" and path == path.resolve() and path.is_file()
            and path.stat().st_size <= 65536, "启动计划路径无效")
    raw = path.read_bytes()
    plan = parse(raw)
    validate(plan)
    item = plan["request"]
    require(item["environment"] == "vehicle" and item["vehicle"] == "rc"
            and raw == canonical(plan) and resolve(item) == plan, "启动计划已变化")
    require(rehearsal or active_profile(plan), "任务与当前生效的性能配置不一致，不能启动实车")
    profile, outputs = verified_profile(path.parent / "resolved_profile.json")
    signature = verify_arguments(arguments, path.parent, item["map"], profile)
    require(signature == plan["launch_sha256"] and outputs == plan["outputs"]
            and "localization_mode:=" + item["localization"] in arguments
            and "avoidance_mode:=" + item["avoidance"] in arguments, "实际启动值与计划不符")


if __name__ == "__main__":
    # ROS preflight accepts only an existing mission, never a command or device.
    try:
        require(len(sys.argv) == 3 and sys.argv[1] == "--verify-launch", "缺少启动计划")
        raw = sys.stdin.buffer.read(65537)
        require(0 < len(raw) <= 65536, "启动实参无效")
        verify_launch(Path(sys.argv[2]), parse(raw))
    except (ValueError, LookupError, OSError, TypeError, AttributeError):
        sys.exit("任务交接失败，未启动设备")
