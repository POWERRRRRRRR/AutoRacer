"""Stage 1 evidence, no-actuation composition, and software-only recording tests."""
import importlib.util
import json
import os
from pathlib import Path
import subprocess
import sys
import tarfile
import time

import pytest
import yaml
from rc_source import run_adapter

ROOT = Path(__file__).resolve().parents[5]
sys.path.insert(0, str(ROOT / "scripts"))
import autoracer_rc_gnss_ndt_field_test as field

CONFIG = yaml.safe_load((ROOT / field.CONFIG).read_text())


def test_numbered_map_selection_reprompts_and_uses_sorted_names(tmp_path, monkeypatch, capsys):
    for name in ("map_z", "map_a"):
        folder = tmp_path / "maps" / name
        folder.mkdir(parents=True)
        (folder / "release_manifest.json").write_text("{}")
    answers = iter(["", "map_a", "3", "-1", "2"])
    monkeypatch.setattr("builtins.input", lambda prompt: next(answers))
    assert field.select_map(tmp_path) == "map_z"
    output = capsys.readouterr().out
    assert "1. map_a" in output and "2. map_z" in output
    monkeypatch.setattr("builtins.input", lambda prompt: "0")
    assert field.select_map(tmp_path) is None
    monkeypatch.setattr("builtins.input", lambda prompt: (_ for _ in ()).throw(EOFError()))
    assert field.select_map(tmp_path) is None


def test_panel_plain_output_has_no_terminal_controls(monkeypatch):
    import io
    monkeypatch.setenv("TERM", "xterm-256color")
    stream = io.StringIO()
    panel = field.TerminalPanel(stream)
    panel.render(["PREFLIGHT", "DO NOT DRIVE"])
    panel.close()
    assert stream.getvalue() == "PREFLIGHT\nDO NOT DRIVE\n"


def test_panel_real_pty_resize_and_restore(monkeypatch):
    import fcntl
    import pty
    import struct
    import termios
    monkeypatch.setenv("TERM", "xterm-256color")
    master, slave = pty.openpty()
    stream = os.fdopen(os.dup(slave), "w", buffering=1)
    panel = field.TerminalPanel(stream)
    try:
        fcntl.ioctl(slave, termios.TIOCSWINSZ, struct.pack("HHHH", 6, 40, 0, 0))
        panel.render(["DO NOT DRIVE", "x" * 100, "third", "fourth", "hidden"])
        first = os.read(master, 8192).decode()
        assert first.startswith("\x1b[?1049h\x1b[H")
        assert "x" * 40 not in first and "hidden" not in first
        assert "DO NOT DRIVE" in first and "Q 停车" in first
        fcntl.ioctl(slave, termios.TIOCSWINSZ, struct.pack("HHHH", 4, 20, 0, 0))
        panel.render(["FAULT", "y" * 60, "hidden"])
        second = os.read(master, 8192).decode()
        assert second.startswith("\x1b[H") and "1049h" not in second
        assert "y" * 20 not in second and "hidden" not in second
        panel.close()
        assert os.read(master, 8192).decode() == "\x1b[?1049l"
        assert not panel.active
    finally:
        panel.close()
        stream.close()
        os.close(slave)
        os.close(master)


def test_panel_clips_display_cells_and_sanitizes_diagnostics():
    assert field.TerminalPanel.clip("车辆状态", 5) == "车辆"
    assert "\x1b" not in field.TerminalPanel.clip("error\x1b[2J\nnext", 80)


def test_panel_separates_recording_from_localization_and_requires_write_evidence():
    state = {"critical": [], "warnings": [], "drive_observation_ready": False,
             "g90": {}, "gnss_state": "unknown", "ndt_fresh": False, "ekf_fresh": False}
    def render(started=False, writing=False, fault=None):
        return field.panel_lines(state, Path("episode"), "map", started, writing, 65, 1048576, "", fault)
    assert "尚未录制" in render()[0]
    assert "等待订阅或数据写入" in render(True)[0]
    lines = render(True, True)
    assert "正在录制" in lines[0] and "保持停车" in lines[1]
    assert "01:05" in lines[2] and "1.0 MiB" in lines[2]
    assert "质量 未知" in "\n".join(lines)
    state["drive_observation_ready"] = True
    assert "保持停车" in render(True, False)[1]
    assert "可进行人工遥控" in render(True, True)[1]
    state["critical"] = ["missing lidar"]
    assert "保持停车" in render(True, True)[1]
    assert "故障" in render(True, True, "recorder exited")[0]


def test_operator_keys_work_without_enter_survive_redraw_and_restore(monkeypatch):
    import pty
    import termios
    monkeypatch.setenv("TERM", "xterm")
    master, slave = pty.openpty()
    stream = os.fdopen(os.dup(slave), "r")
    output = os.fdopen(os.dup(slave), "w")
    original = termios.tcgetattr(slave)
    keys = field.OperatorKeys(stream)
    panel = field.TerminalPanel(output)
    try:
        keys.start()
        attrs = termios.tcgetattr(slave)
        assert not attrs[3] & (termios.ICANON | termios.ECHO)
        assert attrs[3] & termios.ISIG == original[3] & termios.ISIG
        assert keys.read() is None
        os.write(master, b"S")
        panel.render(["PREFLIGHT", "DO NOT DRIVE"])
        assert keys.read() == "s"
        os.write(master, b"s\nq")
        assert keys.read() == "s"
        assert keys.read() is None  # Optional Enter is harmless.
        assert keys.read() == "q"
        keys.close()
        assert termios.tcgetattr(slave) == original
        keys.close()  # Exception/finally cleanup can both call it.
    finally:
        keys.close()
        panel.close()
        stream.close()
        output.close()
        os.close(slave)
        os.close(master)


def test_panel_disconnected_terminal_does_not_block_cleanup(monkeypatch):
    class Disconnected:
        def isatty(self):
            return True

        def write(self, text):
            raise OSError("terminal disconnected")

    monkeypatch.setenv("TERM", "xterm")
    panel = field.TerminalPanel(Disconnected())
    panel.active = True
    panel.close()
    assert not panel.active


def readings():
    return {topic: {"valid": True, "stamp": 100.0, "received": 50.0}
            for topic in (*field.CRITICAL, field.NDT, field.EKF)}


def test_missing_gnss_is_unknown_not_zero_and_does_not_invalidate_ndt():
    state = field.evaluate(readings(), {}, 100.1, 50.1, CONFIG, .5, .2)
    assert state["critical"] == []
    assert state["localization_ready"]
    assert state["gnss_state"] == "unknown"
    assert state["g90"] == {}
    assert state["ekf_position_update_debug"] is None


@pytest.mark.parametrize("kind", ["missing", "stale", "future", "invalid"])
def test_ndt_failure_cannot_be_masked_by_gnss(kind):
    samples = readings()
    if kind == "missing":
        del samples[field.NDT]
    elif kind == "stale":
        samples[field.NDT]["stamp"] = 98
    elif kind == "future":
        samples[field.NDT]["stamp"] = 101
    else:
        samples[field.NDT]["valid"] = False
    diags = {"G90": {"received": 50, "values": {"core_gnss_usable": "true"}}}
    state = field.evaluate(samples, diags, 100.1, 50.1, CONFIG, .5, .2)
    assert state["gnss_state"] == "accepted"
    assert not state["localization_ready"]


def test_stale_diagnostic_is_not_last_known_good():
    state = field.evaluate(readings(), {"G90": {"received": 40, "values": {"core_gnss_usable": "true"}}},
                           100.1, 50.1, CONFIG, .5, .2)
    assert state["gnss_state"] == "stale"
    assert state["localization_ready"]


@pytest.mark.parametrize("sequence,transition", [(["accepted"]*5, False), (["rejected"]*5, False),
    (["unknown"]*5, False), (["accepted", "stale"], True)])
def test_observational_coverage_does_not_invent_transitions(sequence, transition):
    evidence = field.Evidence()
    for value in sequence:
        evidence.observe({"gnss_state": value, "localization_ready": True})
    assert evidence.summary()["valid_to_unavailable_observed"] is transition


def test_source_snapshot_preserves_staged_unstaged_and_untracked(tmp_path):
    product = tmp_path / "product"
    product.mkdir()
    def git(*args):
        return subprocess.check_output(["git", "-C", str(product), *args])
    git("init", "-q")
    (product / "src").mkdir()
    p = product / "src/a.py"
    p.write_text("original = 1\n")
    git("add", "src/a.py")
    git("-c", "user.name=Test", "-c", "user.email=test@example.invalid", "commit", "-qm", "fixture")
    p.write_text("staged = 2\n")
    git("add", "src/a.py")
    p.write_text("unstaged = 3\n")
    (product / "src/new.yaml").write_text("value: true\n")
    before = git("diff", "--cached", "--binary"), git("diff", "--binary"), git("status", "--porcelain")
    ep = tmp_path / "session"
    (ep / "manifests").mkdir(parents=True)
    result = field.snapshot_context(product, ep, "map")
    assert result["head"] == git("rev-parse", "HEAD").decode().strip()
    with tarfile.open(ep / "manifests/software_context.tar.gz") as archive:
        assert archive.extractfile("src/a.py").read() == b"unstaged = 3\n"
        assert archive.extractfile("src/new.yaml").read() == b"value: true\n"
    after = git("diff", "--cached", "--binary"), git("diff", "--binary"), git("status", "--porcelain")
    assert before == after


def test_map_validation_and_path_escape():
    assert field.validate_map(ROOT, "rc_wangu_run02_loop_eval_v1_lio").is_dir()
    with pytest.raises(ValueError):
        field.validate_map(ROOT, "../other")
    with pytest.raises(ValueError):
        field.safe_child(ROOT, "../outside")


def test_actual_workspace_session_context_creation_and_cancel_seal(tmp_path, monkeypatch):
    # Ambient Git overrides must never assign a different worktree's revision.
    monkeypatch.setenv("GIT_DIR", str(tmp_path / "foreign.git"))
    episode, manifest = field.create_session(ROOT, tmp_path / "campaign", "rc_wangu_run02_loop_eval_v1_lio", "software-test")
    second, _ = field.create_session(ROOT, tmp_path / "campaign", "rc_wangu_run02_loop_eval_v1_lio", "software-test")
    assert manifest["product"]["source_sha256"] == field.digest(episode / "manifests/product_sources.json")
    assert manifest["product"]["head"] == json.loads(
        (second / "manifests/session_manifest.json").read_text())["product"]["head"]
    assert episode != second
    assert manifest["localization_mode"] == "ndt_gnss_fusion"
    assert manifest["product"]["source_archive_sha256"] == field.digest(episode / "manifests/software_context.tar.gz")
    assert manifest["vehicle_profile_context_only"]
    manifest["status"] = "CANCELLED"
    field.finalize(episode, manifest, CONFIG, field.Evidence())
    assert json.loads((episode / "manifests/session_manifest.json").read_text())["recording"]["status"] == "NOT_STARTED"


def test_launch_only_composes_production_localization_and_receive_only_vehicle():
    pytest.importorskip("launch")
    from launch import LaunchContext
    from launch.actions import IncludeLaunchDescription
    path = ROOT / field.RC / "launch/gnss_ndt_field_test.launch.py"
    spec = importlib.util.spec_from_file_location("stage1_launch", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    actions = module.generate_launch_description().entities
    includes = [a for a in actions if isinstance(a, IncludeLaunchDescription)]
    context = LaunchContext()
    context.launch_configurations.update(localization_map_path="/tmp/map", g90_ntrip_config_file="/tmp/private")
    for action in includes:
        action.launch_description_source.get_launch_description(context)
    paths = [a.launch_description_source.location for a in includes]
    assert [Path(p).name for p in paths] == ["sensing.launch.py", "vehicle.launch.py", "localization.launch.py"]
    vehicle = dict(includes[1].launch_arguments)
    localization = dict(includes[2].launch_arguments)
    assert vehicle["telemetry_only"] == "true"
    assert localization["use_autoware_pose_covariance_modifier"] == "true"
    assert localization["gnss_initializer_enabled"] == "true"
    assert localization["use_sim_time"] == "false"


def test_maintenance_excludes_driving_and_field_test_dispatches_only_its_helper():
    from autoracer.operations import RC_MAINTENANCE
    from autoracer.rc import ACTIONS

    commands = [command for _, command in RC_MAINTENANCE]
    assert {"record mapping", "record vehicle_dynamics", "record manual_model",
            "field-test stage1"} <= set(commands)
    assert len(commands) == len(set(commands))
    assert "start autonomy" not in commands
    assert set(ACTIONS) == set(commands)
    assert ACTIONS["field-test stage1"] == "gnss_ndt_field_test"
    run = run_adapter('is_dry_run() { return 0; }\n"$1" --map-id example', ACTIONS["field-test stage1"])
    assert run.returncode == 0, run.stderr
    assert "autoracer_rc_gnss_ndt_field_test.py" in run.stdout
    assert "--map-id example" in run.stdout
    assert "race.launch.py" not in run.stdout


def test_real_recorder_start_stop_and_manifest_without_gnss(tmp_path, monkeypatch):
    """Isolated DDS domain; synthetic transport fixture only, no GNSS/outage injection."""
    rclpy = pytest.importorskip("rclpy")
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, DurabilityPolicy
    from sensor_msgs.msg import Imu, PointCloud2
    from autoware_vehicle_msgs.msg import VelocityReport
    from diagnostic_msgs.msg import DiagnosticArray
    from tf2_msgs.msg import TFMessage
    monkeypatch.setenv("ROS_DOMAIN_ID", "207")
    monkeypatch.setenv("ROS_LOCALHOST_ONLY", "1")
    monkeypatch.setenv("ROS_LOG_DIR", str(tmp_path / "ros"))
    episode = tmp_path / "episode"
    for name in ("raw", "manifests", "session"):
        (episode / name).mkdir(parents=True)
    manifest = {"status": "COMPLETED", "recording": {"status": "RECORDING"}, "software_only_fixture": True}
    rclpy.init()
    node = Node("stage1_recording_fixture")
    recorder = None
    try:
        publishers = [(node.create_publisher(cls, topic, 10), cls) for topic, cls in (
            (field.CRITICAL[0], PointCloud2), (field.CRITICAL[1], Imu),
            (field.VELOCITY, VelocityReport), ("/diagnostics", DiagnosticArray))]
        tf = node.create_publisher(TFMessage, "/tf_static", QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        recorder = field.OwnedProcess(field.recording_command(episode, CONFIG), episode / "session/recorder.log")
        until = time.monotonic()+5
        while time.monotonic() < until:
            for publisher, cls in publishers:
                msg = cls()
                msg.header.stamp = node.get_clock().now().to_msg()
                publisher.publish(msg)
            tf.publish(TFMessage())
            rclpy.spin_once(node, timeout_sec=.05)
        assert field.recorder_has_subscriptions(node, (*field.CRITICAL, "/diagnostics", "/tf_static"))
        forced = recorder.stop()
        recorder = None
        field.finalize(episode, manifest, CONFIG, field.Evidence(), forced)
        result = json.loads((episode / "manifests/session_manifest.json").read_text())
        assert result["recording"]["status"] == "COMPLETE"
        assert field.GNSS in result["recording"]["unobserved_topics"]
        assert "/g90/fix" not in result["recording"]["actual_topics"]
        assert result["recording"]["actual_topics"][field.VELOCITY]["type"] == "autoware_vehicle_msgs/msg/VelocityReport"
        assert not result["observations"]["valid_to_unavailable_observed"]
        assert (episode / "manifests/session_hashes.json").exists()
    finally:
        if recorder:
            recorder.stop()
        node.destroy_node()
        rclpy.shutdown()


def test_real_monitor_startup_missing_data_and_parameter_fail_closed(tmp_path, monkeypatch):
    rclpy = pytest.importorskip("rclpy")
    monkeypatch.setenv("ROS_DOMAIN_ID", "209")
    monkeypatch.setenv("ROS_LOCALHOST_ONLY", "1")
    monkeypatch.setenv("ROS_LOG_DIR", str(tmp_path / "ros"))
    (tmp_path / "manifests").mkdir()
    rclpy.init()
    monitor = field.make_monitor(CONFIG, tmp_path)
    try:
        monitor.discover()
        state = monitor.state()
        assert not state["record_ready"]
        assert not state["drive_observation_ready"]
        assert state["gnss_state"] == "unknown"
        assert any("parameter readback unavailable" in x for x in state["critical"])
        assert any("missing TF" in x for x in state["critical"])
    finally:
        monitor.destroy_node()
        rclpy.shutdown()


@pytest.mark.parametrize("level", [0, 1, 2, 3])
def test_real_diagnostic_levels_survive_monitor_and_json(tmp_path, monkeypatch, level):
    """Humble DiagnosticStatus.level is a byte, including after DDS deserialization."""
    rclpy = pytest.importorskip("rclpy")
    from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
    from rclpy.serialization import deserialize_message, serialize_message
    monkeypatch.setenv("ROS_DOMAIN_ID", "210")
    monkeypatch.setenv("ROS_LOCALHOST_ONLY", "1")
    monkeypatch.setenv("ROS_LOG_DIR", str(tmp_path / "ros"))
    (tmp_path / "manifests").mkdir()
    rclpy.init()
    monitor = field.make_monitor(CONFIG, tmp_path)
    try:
        status = DiagnosticStatus(name="ndt_scan_matcher", hardware_id="test", message="fixture")
        status.level = bytes([level]) if isinstance(status.level, bytes) else level
        g90 = DiagnosticStatus(name="g90", hardware_id="G90", level=DiagnosticStatus.WARN,
                               values=[KeyValue(key="core_gnss_usable", value="false")])
        message = DiagnosticArray(status=[status, g90])
        message.header.stamp = monitor.get_clock().now().to_msg()
        message = deserialize_message(serialize_message(message), DiagnosticArray)
        monitor.receive("/diagnostics", message)
        state = monitor.state()
        assert type(monitor.diagnostics["ndt_scan_matcher"]["level"]) is int
        assert monitor.diagnostics["ndt_scan_matcher"]["level"] == level
        assert ("ndt_scan_matcher: fixture" in state["warnings"]) == (level >= 2)
        assert state["gnss_state"] == "rejected"
        assert not state["drive_observation_ready"]
        # This is also the runtime status.jsonl payload: bytes must not leak into it.
        json.dumps({"state": state, "readings": monitor.readings, "diagnostics": monitor.diagnostics})
    finally:
        monitor.destroy_node()
        rclpy.shutdown()


def test_diagnostic_timestamps_are_compared_per_source(tmp_path, monkeypatch):
    rclpy = pytest.importorskip("rclpy")
    from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
    from autoware_vehicle_msgs.msg import VelocityReport
    monkeypatch.setenv("ROS_DOMAIN_ID", "210")
    monkeypatch.setenv("ROS_LOCALHOST_ONLY", "1")
    monkeypatch.setenv("ROS_LOG_DIR", str(tmp_path / "ros"))
    (tmp_path / "manifests").mkdir()
    rclpy.init()
    monitor = field.make_monitor(CONFIG, tmp_path)
    try:
        def send(name, stamp, hardware="fixture"):
            msg = DiagnosticArray(status=[DiagnosticStatus(name=name, hardware_id=hardware)])
            msg.header.stamp.sec = stamp
            monitor.receive("/diagnostics", msg)

        for name, stamp in [("ndt", 100), ("ekf", 99), ("ndt", 101), ("ekf", 100)]:
            send(name, stamp)
        # Same status name on another device is also an independent source.
        send("sensor", 100, "device_a")
        send("sensor", 90, "device_b")
        assert monitor.readings["/diagnostics"]["stamp_regressions"] == 0
        assert monitor.readings["/diagnostics"]["valid"]
        assert not any("timestamp regression" in warning for warning in monitor.state()["warnings"])

        send("ndt", 100)
        send("ndt", 102)
        assert monitor.diagnostics["ndt"]["stamp_regressions"] == 1
        assert monitor.diagnostics["ekf"]["stamp_regressions"] == 0
        assert "timestamp regression observed: /diagnostics [ndt]" in monitor.state()["warnings"]

        # The fix must retain regression detection for single-source sensor data.
        for stamp in (100, 99):
            msg = VelocityReport()
            msg.header.stamp.sec = stamp
            monitor.receive(field.VELOCITY, msg)
        assert monitor.readings[field.VELOCITY]["stamp_regressions"] == 1
        assert not monitor.readings[field.VELOCITY]["valid"]
    finally:
        monitor.destroy_node()
        rclpy.shutdown()


def test_installed_nodes_parameter_contract_and_receive_only_pty(tmp_path, monkeypatch):
    """Real executables, no drivers; chassis uses a disposable PTY, never a device."""
    rclpy = pytest.importorskip("rclpy")
    from ament_index_python.packages import get_package_prefix
    import pty
    import select
    monkeypatch.setenv("ROS_DOMAIN_ID", "211")
    monkeypatch.setenv("ROS_LOCALHOST_ONLY", "1")
    monkeypatch.setenv("ROS_LOG_DIR", str(tmp_path / "ros"))
    (tmp_path / "manifests").mkdir()
    master, slave = pty.openpty()
    rclpy.init()
    monitor = field.make_monitor(CONFIG, tmp_path)
    children = []
    core = ROOT / "src/core/autoracer_localization/config/pilot_compatible"
    rc = ROOT / field.RC / "config/rc"
    entries = [
        ("autoware_pose_covariance_modifier", "autoware_pose_covariance_modifier_node", "pose_covariance_modifier_node",
         "/localization/pose_estimator", core / "pose_covariance_modifier.param.yaml", []),
        ("autoware_ekf_localizer", "autoware_ekf_localizer_node", "ekf_localizer",
         "/localization/pose_twist_fusion_filter", core / "ekf_localizer.param.yaml", []),
        ("autoware_ndt_scan_matcher", "autoware_ndt_scan_matcher_node", "ndt_scan_matcher",
         "/localization/pose_estimator", rc / "ndt_scan_matcher.param.yaml", []),
        ("autoracer_rc_adapter", "g90_nmea_adapter", "g90_nmea_adapter", "/g90", rc / "g90.param.yaml", []),
        ("autoracer_rc_adapter", "rc_vehicle_interface_node", "rc_vehicle_interface", "/", rc / "vehicle.param.yaml",
         ["-p", "telemetry_only:=true", "-p", "serial_port:=" + os.ttyname(slave)]),
    ]
    try:
        for pkg, exe, name, namespace, params, extra in entries:
            argv = [str(Path(get_package_prefix(pkg)) / "lib" / pkg / exe), "--ros-args",
                    "-r", "__node:=" + name, "-r", "__ns:=" + namespace,
                    "--params-file", str(params), "-p", "use_sim_time:=false", *extra]
            children.append(field.OwnedProcess(argv, tmp_path / (name + ".log")))
        deadline = time.monotonic()+15
        while time.monotonic() < deadline and len(monitor.actual) < len(monitor.expected):
            rclpy.spin_once(monitor, timeout_sec=.1)
        for name, expected in monitor.expected.items():
            actual = monitor.actual.get(name, {})
            assert actual == expected, (name, {k: (v, actual.get(k)) for k, v in expected.items() if actual.get(k) != v})
        deadline = time.monotonic()+5
        while not monitor.diagnostics and time.monotonic() < deadline:
            rclpy.spin_once(monitor, timeout_sec=.1)
        assert monitor.diagnostics, "installed nodes did not publish diagnostics"
        state = monitor.state()
        assert not state["drive_observation_ready"]
        json.dumps({"state": state, "diagnostics": monitor.diagnostics})
        assert not select.select([master], [], [], .1)[0], "telemetry-only node transmitted serial bytes"
    finally:
        for child in children:
            child.stop()
        assert not select.select([master], [], [], .1)[0], "shutdown transmitted serial bytes"
        os.close(master)
        os.close(slave)
        monitor.destroy_node()
        rclpy.shutdown()
