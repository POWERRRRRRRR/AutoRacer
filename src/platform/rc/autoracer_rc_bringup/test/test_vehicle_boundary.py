import importlib.util
import subprocess
from pathlib import Path
from rc_source import ROOT

import pytest
import yaml


PACKAGE_ROOT = Path(__file__).resolve().parents[1]
RC_ROOT = PACKAGE_ROOT.parent
ADAPTER_ROOT = RC_ROOT / "autoracer_rc_adapter"
ADAPTER_CMAKE_SOURCE = (ADAPTER_ROOT / "CMakeLists.txt").read_text(encoding="utf-8")
ADAPTER_PACKAGE_SOURCE = (ADAPTER_ROOT / "package.xml").read_text(encoding="utf-8")
VEHICLE_LAUNCH_SOURCE = (PACKAGE_ROOT / "launch" / "vehicle.launch.py").read_text(
    encoding="utf-8"
)
VEHICLE_CONFIG_SOURCE = (
    PACKAGE_ROOT / "config" / "rc" / "vehicle.param.yaml"
).read_text(encoding="utf-8")
UDEV_SOURCE = (
    PACKAGE_ROOT / "udev" / "99-autoracer-rc-chassis.rules"
).read_text(encoding="utf-8")
VEHICLE_NODE_SOURCE = (
    ADAPTER_ROOT / "src" / "rc_vehicle_interface_node.cpp"
).read_text(encoding="utf-8")
PROTOCOL_HEADER_SOURCE = (
    ADAPTER_ROOT
    / "include"
    / "autoracer_rc_adapter"
    / "rc_serial_protocol.hpp"
).read_text(encoding="utf-8")
PROTOCOL_SOURCE = (ADAPTER_ROOT / "src" / "rc_serial_protocol.cpp").read_text(
    encoding="utf-8"
)
KINEMATICS_SOURCE = (
    ADAPTER_ROOT / "src" / "rc_vehicle_kinematics.cpp"
).read_text(encoding="utf-8")
VEHICLE_STATE_SOURCE = (
    ADAPTER_ROOT / "src" / "rc_vehicle_state.cpp"
).read_text(encoding="utf-8")
VEHICLE_STATE_HEADER_SOURCE = (
    ADAPTER_ROOT
    / "include"
    / "autoracer_rc_adapter"
    / "rc_vehicle_state.hpp"
).read_text(encoding="utf-8")
VEHICLE_INFO_SOURCE = (
    PACKAGE_ROOT / "config" / "rc" / "vehicle_info.param.yaml"
).read_text(encoding="utf-8")
VEHICLE_CMD_GATE_SOURCE = (
    PACKAGE_ROOT / "config" / "rc" / "vehicle_cmd_gate.param.yaml"
).read_text(encoding="utf-8")
RACE_RUNTIME_SOURCE = (
    PACKAGE_ROOT / "config" / "rc" / "race_runtime.param.yaml"
).read_text(encoding="utf-8")
RACE_LAUNCH_SOURCE = (PACKAGE_ROOT / "launch" / "race.launch.py").read_text(
    encoding="utf-8"
)
SPEED_PROFILE_SOURCE = (
    PACKAGE_ROOT.parents[3] / "scripts" / "autoracer_rc_speed_profile.py"
).read_text(encoding="utf-8")
POLARITY_DOC_SOURCE = (
    PACKAGE_ROOT.parents[3] / "docs" / "rc_temporary_steering_polarity.md"
).read_text(encoding="utf-8")


def _vehicle_parameters():
    return yaml.safe_load(VEHICLE_CONFIG_SOURCE)["rc_vehicle_interface"][
        "ros__parameters"
    ]


def _global_parameters(source):
    return yaml.safe_load(source)["/**"]["ros__parameters"]


def _runtime_parameters():
    return yaml.safe_load(RACE_RUNTIME_SOURCE)["race_runtime_manager"][
        "ros__parameters"
    ]


def test_launch_parameters_are_bound_to_the_reviewed_profile(tmp_path):
    from autoracer.common import file_hash
    from autoracer.rc import materialize

    selection = dict(map="rc_campus_long_route_v1", vehicle="rc", localization="ndt_gnss_init", avoidance="off")
    output = tmp_path / "runtime"
    plan = materialize(selection, output)
    args = dict(item.split(":=", 1) for item in plan["arguments"])
    assert len(args) == len(plan["arguments"])
    assert args["localization_mode"] == selection["localization"]
    assert args["avoidance_mode"] == selection["avoidance"]
    assert Path(args["localization_map_path"]) == PACKAGE_ROOT.parents[3] / "maps" / selection["map"]
    assert Path(args["g90_param_file"]) == PACKAGE_ROOT / "config/rc/g90.param.yaml"
    assert Path(args["course_path"]) == output / "course"
    for name, filename in (
        ("control_param_file", "controller.param.yaml"),
        ("gate_param_file", "vehicle_cmd_gate.param.yaml"),
        ("vehicle_param_file", "vehicle.param.yaml"),
        ("vehicle_info_param_file", "vehicle_info.param.yaml"),
    ):
        assert f'LaunchConfiguration("{name}")' in RACE_LAUNCH_SOURCE
        assert f'"{name}": {name}' in RACE_LAUNCH_SOURCE
        assert Path(args[name]) == output / filename
        assert file_hash(output / filename) == plan["actual"]["outputs"][filename]


def test_runtime_readback_covers_controller_gate_and_vehicle(monkeypatch, tmp_path):
    from autoracer.common import Invalid
    from autoracer.rc_runtime import RuntimeIO

    io = RuntimeIO({"request": {"localization": "ndt_only"}}, tmp_path, lease=-1)
    io.directory.mkdir()
    io.env = {"TOPIC_WAIT_SEC": "10"}
    checks = []
    popen = subprocess.Popen
    monkeypatch.setattr(io, "key", lambda timeout: "")

    def readback(args, **kwargs):
        assert args[2] == ROOT / "scripts/lib/rc/readback.py"
        assert args[3].parent == io.output and args[4].parent == io.directory
        checks.append((args[5], args[3].name))
        return popen(["/usr/bin/true"], **kwargs)

    monkeypatch.setattr(subprocess, "Popen", readback)
    io.readback()
    assert checks == [
        ("/controller", "controller.param.yaml"),
        ("/controller", "vehicle_info.param.yaml"),
        ("/vehicle_cmd_gate", "vehicle_cmd_gate.param.yaml"),
        ("/vehicle_cmd_gate", "vehicle_info.param.yaml"),
        ("/rc_vehicle_interface", "vehicle.param.yaml"),
    ]
    monkeypatch.setattr(subprocess, "Popen", lambda args, **kw: popen(["/usr/bin/false"], **kw))
    with pytest.raises(Invalid, match="控制器"):
        io.readback()


def _reviewed_launch_inputs(folder, plan):
    """Use the real finalized session data and synthetic device bindings."""
    from autoracer.rc import materialize_mission
    from autoracer.rc_runtime import DEVICES, launch_arguments

    output = folder / "1-runtime-profile"
    packet = materialize_mission(plan, output)
    argv = launch_arguments(packet, output, {v: "/fixture/" + v for v in DEVICES.values()})
    values = dict(item.split(":=", 1) for item in argv)
    assert len(values) == len(argv) == 18 + 5 + 1
    return values


def test_ros_launch_rechecks_reviewed_mission_before_any_node(tmp_path, monkeypatch):
    from ament_index_python.packages import get_package_share_directory
    from autoracer.common import canonical
    from autoracer.operations import review
    from launch import LaunchContext
    from launch.actions import DeclareLaunchArgument, OpaqueFunction

    # Import the installed launch description, including non-symlink colcon installs.
    installed = Path(get_package_share_directory("autoracer_rc_bringup")) / "launch/race.launch.py"
    spec = importlib.util.spec_from_file_location("reviewed_launch", installed)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    actions = module.generate_launch_description().entities
    guard = next(action for action in actions if isinstance(action, OpaqueFunction))
    before = actions[:actions.index(guard)]
    assert all(isinstance(action, DeclareLaunchArgument) for action in before)
    declarations = {action.name: action for action in before}
    selection = dict(map="rc_campus_long_route_v1", vehicle="rc", localization="ndt_gnss_init", avoidance="off")
    plan = review(PACKAGE_ROOT.parents[3], selection)
    inputs = _reviewed_launch_inputs(tmp_path, plan)
    assert set(declarations) == set(inputs)
    site = {"chassis_serial_port", "imu_device", "g90_device", "g90_com2_device", "g90_ntrip_config_file"}
    for name in inputs.keys() - site:
        with pytest.raises(RuntimeError):
            declarations[name].execute(LaunchContext())

    monkeypatch.chdir(tmp_path)
    monkeypatch.setenv("PYTHONPATH", str(tmp_path))
    context = LaunchContext()
    context.launch_configurations.update(inputs)
    for action in before:
        action.execute(context)
    monkeypatch.delenv("DISPLAY", raising=False)
    assert guard.execute(context) == []

    # A valid alternative mode and a byte-identical copy still differ from this review.
    gate = Path(inputs["gate_param_file"])
    copy = tmp_path / "gate.yaml"
    copy.write_bytes(gate.read_bytes())
    for key, changed in (("localization_mode", "ndt_gnss_fusion"), ("max_speed_mps", "0.7"),
                         ("gate_param_file", str(copy)), ("reviewed_mission", str(tmp_path / "mission.json"))):
        context.launch_configurations[key] = changed
        with pytest.raises(RuntimeError, match="reviewed mission"):
            guard.execute(context)
        context.launch_configurations[key] = inputs[key]

    mission = Path(inputs["reviewed_mission"])
    mission.write_bytes(canonical(review(PACKAGE_ROOT.parents[3], dict(selection, localization="ndt_gnss_fusion"))))
    with pytest.raises(RuntimeError, match="reviewed mission"):
        guard.execute(context)
    mission.write_bytes(canonical(plan))
    gate.write_bytes(gate.read_bytes() + b"\n")
    with pytest.raises(RuntimeError, match="reviewed mission"):
        guard.execute(context)


def test_manual_launch_requires_desktop_only_after_plan_check(tmp_path, monkeypatch):
    from ament_index_python.packages import get_package_share_directory
    from autoracer.operations import review
    from autoracer.rc import drive
    from launch import LaunchContext
    from launch.actions import IncludeLaunchDescription, OpaqueFunction, RegisterEventHandler

    installed = Path(get_package_share_directory("autoracer_rc_bringup")) / "launch/race.launch.py"
    spec = importlib.util.spec_from_file_location("manual_desktop_launch", installed)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    guard = next(a for a in module.generate_launch_description().entities if isinstance(a, OpaqueFunction))
    plan = review(ROOT, dict(map="rc_indoor01_run02_lio_loop_v2", vehicle="rc",
                             localization="ndt_only", avoidance="enabled"))
    monkeypatch.delenv("DISPLAY", raising=False)
    monkeypatch.setenv("RC_DRY_RUN", "1")
    assert drive(plan, lambda *a: pytest.fail("dry run requested device consent"))["status"] == "rehearsed"
    monkeypatch.delenv("RC_DRY_RUN")
    context = LaunchContext()
    context.launch_configurations.update(_reviewed_launch_inputs(tmp_path, plan))
    with pytest.raises(ValueError, match="RViz"):
        guard.execute(context)
    monkeypatch.setenv("DISPLAY", ":9999999")
    monkeypatch.setenv("QT_QPA_PLATFORM", "xcb")
    real_run = subprocess.run

    def fake_desktop_only(args, **kwargs):
        if args[-1] == str(ROOT / "scripts/lib/rc/viewer.py"):
            return subprocess.CompletedProcess(args, 0)
        assert "--verify-launch" in args
        return real_run(args, **kwargs)

    monkeypatch.setattr(subprocess, "run", fake_desktop_only)
    handler, include = guard.execute(context)
    assert isinstance(handler, RegisterEventHandler)
    assert isinstance(include, IncludeLaunchDescription)


@pytest.mark.parametrize("setting", [
    "RC_AUTOTUNE_MODE", "RC_CONTROL_PARAM_FILE", "RC_GATE_PARAM_FILE", "RC_MAX_SPEED_CMPS",
    "RC_DRIVING_PROFILES_FILE", "RC_DRIVING_PROFILE", "RC_G90_PARAM_FILE",
    "RC_MAP_ID", "RC_LOCALIZATION_MODE", "RC_AVOIDANCE_MODE", "RC_PLAN_SHA256", "RC_AUTONOMY_AUTHORIZED",
])
def test_formal_run_rejects_ambient_tuning_overrides(setting):
    from autoracer.common import Invalid
    from autoracer.rc import check_environment

    check_environment({})
    with pytest.raises(Invalid):
        check_environment({setting: "1"})


def test_vehicle_launch_uses_a_stable_overridable_chassis_identity():
    assert "/dev/autoracer_rc_chassis" in VEHICLE_LAUNCH_SOURCE
    assert 'LaunchConfiguration("serial_port")' in VEHICLE_LAUNCH_SOURCE
    assert '"serial_port": ParameterValue(serial_port, value_type=str)' in (
        VEHICLE_LAUNCH_SOURCE
    )
    assert "serial_port" not in _vehicle_parameters()
    assert "1a86" in UDEV_SOURCE
    assert "55d4" in UDEV_SOURCE
    assert "0003" in UDEV_SOURCE
    for unstable_name in ("/dev/ttyUSB", "/dev/ttyCH343", "/dev/wheeltec_"):
        assert unstable_name not in VEHICLE_LAUNCH_SOURCE
        assert unstable_name not in VEHICLE_CONFIG_SOURCE


def test_vehicle_launch_requires_the_formal_profile_for_control_speed():
    assert 'LaunchConfiguration("maximum_command_speed_mps")' in (
        VEHICLE_LAUNCH_SOURCE
    )
    assert '"maximum_command_speed_mps",\n                default_value="0.0"' in (
        VEHICLE_LAUNCH_SOURCE
    )
    assert '"maximum_command_speed_mps": ParameterValue(' in (
        VEHICLE_LAUNCH_SOURCE
    )
    assert '"maximum_command_speed_mps": max_speed_mps' in RACE_LAUNCH_SOURCE


def test_telemetry_only_mode_is_explicit_receive_only_and_fail_closed():
    assert 'LaunchConfiguration("telemetry_only")' in VEHICLE_LAUNCH_SOURCE
    assert '"telemetry_only",\n                default_value="false"' in (
        VEHICLE_LAUNCH_SOURCE
    )
    assert '"telemetry_only": ParameterValue(' in VEHICLE_LAUNCH_SOURCE
    assert 'declare_parameter<bool>("telemetry_only", false)' in (
        VEHICLE_NODE_SOURCE
    )
    assert "if (!telemetry_only_)" in VEHICLE_NODE_SOURCE
    assert "the zero default therefore fails closed before serial I/O" in (
        VEHICLE_NODE_SOURCE
    )
    assert "telemetry_only_ ? O_RDONLY : O_RDWR" in VEHICLE_NODE_SOURCE
    assert "telemetry_open_attempted_" in VEHICLE_NODE_SOURCE
    assert "::tcflow(file_descriptor, TCOOFF)" in VEHICLE_NODE_SOURCE
    assert "::tcflush(file_descriptor, TCOFLUSH)" in VEHICLE_NODE_SOURCE
    assert "discard_telemetry_output(serial_fd_)" in VEHICLE_NODE_SOURCE
    assert "blocked an internal frame-write attempt" in VEHICLE_NODE_SOURCE
    assert "blocked_transmit_count_" in VEHICLE_NODE_SOURCE
    assert "output suspended" in VEHICLE_NODE_SOURCE
    assert "disconnects do not reconnect" in VEHICLE_NODE_SOURCE


def test_vehicle_parameters_match_frozen_firmware_and_confirmed_boundaries():
    params = _vehicle_parameters()
    assert params["baud_rate"] == 115200
    assert "maximum_command_speed_mps" not in params
    assert params["minimum_command_speed_mps"] == 0.3
    assert params["maximum_reverse_command_speed_mps"] == 3.0
    assert "maximum_reverse_command_speed_mps_" in VEHICLE_NODE_SOURCE
    assert "directional_limits.maximum_command_speed_mps = std::min(" in VEHICLE_NODE_SOURCE
    assert params["max_steering_tire_angle_rad"] == 0.349
    assert params["firmware_command_timeout_ms"] == 250
    assert params["emergency_status_timeout_ms"] == 250
    assert params["esc_feedback_acquisition_timeout_ms"] == 1500
    assert params["esc_feedback_loss_timeout_ms"] == 250
    assert params["base_frame_id"] == "base_link"
    assert "wheelbase_m" not in params


def test_vehicle_node_exposes_the_standard_control_and_status_contract():
    assert '"/control/command/control_cmd"' in VEHICLE_NODE_SOURCE
    assert '"/control/command/gear_cmd"' in VEHICLE_NODE_SOURCE
    assert '"/control/command/emergency_cmd"' in VEHICLE_NODE_SOURCE
    assert '"/vehicle/status/velocity_status"' in VEHICLE_NODE_SOURCE
    assert '"/vehicle/status/steering_status"' in VEHICLE_NODE_SOURCE
    assert '"/vehicle/status/gear_status"' in VEHICLE_NODE_SOURCE
    assert '"/vehicle/status/control_mode"' in VEHICLE_NODE_SOURCE
    assert '"/vehicle/status/battery_state"' in VEHICLE_NODE_SOURCE
    assert '"/control/control_mode_request"' in VEHICLE_NODE_SOURCE
    assert "autoware_control_msgs::msg::Control" in VEHICLE_NODE_SOURCE
    assert "autoware_vehicle_msgs::msg::VelocityReport" in VEHICLE_NODE_SOURCE
    assert "autoware_vehicle_msgs::msg::SteeringReport" in VEHICLE_NODE_SOURCE
    assert "autoware_vehicle_msgs::msg::GearReport" in VEHICLE_NODE_SOURCE
    assert "autoware_vehicle_msgs::msg::ControlModeReport" in VEHICLE_NODE_SOURCE
    assert "sensor_msgs::msg::BatteryState" in VEHICLE_NODE_SOURCE
    assert "autoware_vehicle_msgs::srv::ControlModeCommand" in VEHICLE_NODE_SOURCE
    assert "tier4_vehicle_msgs::msg::VehicleEmergencyStamped" in VEHICLE_NODE_SOURCE
    assert "logical_gear_allows_speed" in VEHICLE_NODE_SOURCE
    assert "autonomous_requested_" in VEHICLE_NODE_SOURCE
    assert "apply_temporary_firmware_steering_polarity" in VEHICLE_NODE_SOURCE
    assert "command.software_stop = false" in VEHICLE_NODE_SOURCE
    assert "feedback.yaw_rate_estimate_rad_s" in VEHICLE_NODE_SOURCE
    assert "command_stamp_is_fresh" in VEHICLE_NODE_SOURCE
    assert "age_ns > maximum_age_ns" in VEHICLE_NODE_SOURCE
    assert "rejected stale Control command" in VEHICLE_NODE_SOURCE
    assert "software_stop.enable = false" in VEHICLE_NODE_SOURCE
    assert "software_stop.software_stop = true" in VEHICLE_NODE_SOURCE

    forbidden = (
        "enable_drive_commands",
        "sensor_msgs::msg::Imu",
    )
    for token in forbidden:
        assert token not in VEHICLE_NODE_SOURCE


def test_formal_emergency_and_esc_feedback_fail_closed_contract():
    combined_state = VEHICLE_STATE_HEADER_SOURCE + VEHICLE_STATE_SOURCE
    assert "EmergencyStatusMonitor" in combined_state
    assert "fresh_and_clear" in combined_state
    assert "EscFeedbackMonitor" in combined_state
    assert "EscFeedbackDecision::kFault" in combined_state
    assert "loss_timeout_ms_" in combined_state
    assert "manual_stop_is_required" in combined_state

    assert "on_emergency_status" in VEHICLE_NODE_SOURCE
    assert "latch_safety_stop" in VEHICLE_NODE_SOURCE
    assert "safety_stop_latched_" in VEHICLE_NODE_SOURCE
    assert "esc_feedback_fault_latched_" not in VEHICLE_NODE_SOURCE
    assert "missing or stale formal emergency status" in VEHICLE_NODE_SOURCE
    assert "persistent ESC feedback loss" in VEHICLE_NODE_SOURCE
    assert "stop_frame=%s" in VEHICLE_NODE_SOURCE
    assert "velocity_report_is_publishable" in VEHICLE_NODE_SOURCE
    assert "VelocityFeedbackState::kMeasuredMotion" in combined_state
    assert "VelocityFeedbackState::kConfirmedStandstill" in combined_state
    assert "kRcStatusEscStandstillConfirmed" in VEHICLE_STATE_SOURCE
    assert "kConfirmedAutomaticStop" not in VEHICLE_STATE_SOURCE
    assert "tier4_vehicle_msgs" in ADAPTER_CMAKE_SOURCE
    assert "<depend>tier4_vehicle_msgs</depend>" in ADAPTER_PACKAGE_SOURCE


def test_standard_status_fields_keep_their_actual_sources_explicit():
    assert "feedback.esc_speed_mps" in VEHICLE_NODE_SOURCE
    assert "feedback.yaw_rate_estimate_rad_s" in VEHICLE_NODE_SOURCE
    assert "feedback.steering_angle_estimate_rad" in VEHICLE_NODE_SOURCE
    assert "steering_estimate_is_valid(feedback)" in VEHICLE_NODE_SOURCE
    assert "gear_report.report = logical_gear_report_" in VEHICLE_NODE_SOURCE
    assert "reported_control_mode(feedback)" in VEHICLE_NODE_SOURCE
    assert "feedback.esc_pwm_us" in VEHICLE_NODE_SOURCE
    assert "battery_state.voltage = unknown" in VEHICLE_NODE_SOURCE
    assert "POWER_SUPPLY_STATUS_UNKNOWN" in VEHICLE_NODE_SOURCE
    assert "POWER_SUPPLY_HEALTH_UNKNOWN" in VEHICLE_NODE_SOURCE
    assert "POWER_SUPPLY_TECHNOLOGY_UNKNOWN" in VEHICLE_NODE_SOURCE
    assert "battery_state.percentage = unknown" in VEHICLE_NODE_SOURCE
    assert "battery_state.present = false" in VEHICLE_NODE_SOURCE

    assert "kRcStatusSteeringEstimateValid" in VEHICLE_STATE_SOURCE
    assert "kRcStatusRcOverrideActive" in VEHICLE_STATE_SOURCE
    assert "kRcStatusAutoEnabled" in VEHICLE_STATE_SOURCE
    assert "kRcStatusCommandTimeout" in VEHICLE_STATE_SOURCE
    assert "kRcStatusStopOverrideActive" in VEHICLE_STATE_SOURCE
    assert "kRcStatusEscStandstillConfirmed" in VEHICLE_STATE_SOURCE
    assert "kRcStatusSteeringIsMeasured" not in VEHICLE_STATE_SOURCE


def test_temporary_firmware_steering_polarity_is_symmetric_at_the_rc_boundary():
    marker = "kTemporaryFirmwareSteeringPolarityInversionEnabled = "
    assert VEHICLE_NODE_SOURCE.count(marker) == 1
    assert marker + "true" in VEHICLE_NODE_SOURCE or marker + "false" in (
        VEHICLE_NODE_SOURCE
    )
    assert "-firmware_convention_value : firmware_convention_value" in (
        VEHICLE_NODE_SOURCE
    )
    assert (
        VEHICLE_NODE_SOURCE.count(
            "apply_temporary_firmware_steering_polarity("
        )
        == 4
    )
    assert (
        "last_steering_estimate_rad_ = ros_steering_estimate_rad"
        in VEHICLE_NODE_SOURCE
    )
    assert (
        "last_yaw_rate_estimate_rad_s_ = ros_yaw_rate_estimate_rad_s"
        in VEHICLE_NODE_SOURCE
    )
    assert "static_cast<float>(ros_steering_estimate_rad)" in VEHICLE_NODE_SOURCE
    assert "static_cast<float>(ros_yaw_rate_estimate_rad_s)" in VEHICLE_NODE_SOURCE
    assert (
        "command.steering_tire_angle_rad = setpoint.steering_tire_angle_rad"
        not in VEHICLE_NODE_SOURCE
    )
    assert "physical_to_firmware_steering_estimate(" not in VEHICLE_NODE_SOURCE
    assert "firmware_estimate_to_physical_steering(" not in VEHICLE_NODE_SOURCE


def test_documented_polarity_patch_identifies_exactly_one_reversible_state():
    start = "<!-- steering-polarity-disable-patch:start -->"
    end = "<!-- steering-polarity-disable-patch:end -->"
    lines = POLARITY_DOC_SOURCE.splitlines()
    start_lines = [index for index, line in enumerate(lines) if line == start]
    end_lines = [index for index, line in enumerate(lines) if line == end]
    assert len(start_lines) == 1
    assert len(end_lines) == 1
    assert start_lines[0] < end_lines[0]
    embedded = lines[start_lines[0] + 1:end_lines[0]]
    patch = "\n".join(
        line for line in embedded if not line.startswith("```")
    ).strip() + "\n"
    results = [
        subprocess.run(
            ["git", "apply", "--check", "--unidiff-zero", *arguments, "-"],
            cwd=PACKAGE_ROOT.parents[3],
            input=patch,
            text=True,
            capture_output=True,
            check=False,
        )
        for arguments in ((), ("--reverse",))
    ]
    assert sum(result.returncode == 0 for result in results) == 1


def test_protocol_matches_frozen_ackermann_wire_contract():
    combined = PROTOCOL_HEADER_SOURCE + PROTOCOL_SOURCE
    assert "kRcCommandFrameSize = 11U" in PROTOCOL_HEADER_SOURCE
    assert "kRcFeedbackFrameSize = 24U" in PROTOCOL_HEADER_SOURCE
    assert "kRcAckermannCommandId = 0x01U" in PROTOCOL_HEADER_SOURCE
    assert "kRcTelemetryProtocolId = 0xA1U" in PROTOCOL_HEADER_SOURCE
    assert "kRcCommandFlagEnable = 0x01U" in PROTOCOL_HEADER_SOURCE
    assert "kRcCommandFlagSoftwareStop = 0x80U" in PROTOCOL_HEADER_SOURCE
    assert "kRcStatusEscStandstillConfirmed = 1UL << 12U" in PROTOCOL_HEADER_SOURCE
    assert "speed_mps" in combined
    assert "steering_tire_angle_rad" in combined
    assert "frame[7] = 0U" in PROTOCOL_SOURCE
    assert "frame[8] = 0U" in PROTOCOL_SOURCE
    assert "calculate_bcc(frame.data(), 9U)" in PROTOCOL_SOURCE
    assert "calculate_bcc(frame.data(), 22U)" in PROTOCOL_SOURCE
    for legacy_field in ("vx_mps", "vy_mps", "wz_rad_s", "imu_placeholder"):
        assert legacy_field not in combined


def test_command_boundary_keeps_nominal_steering_direct_and_dynamic_evidence_out():
    combined = VEHICLE_NODE_SOURCE + KINEMATICS_SOURCE
    assert "maximum_command_speed_mps" in combined
    assert "minimum_command_speed_mps" in combined
    assert "max_steering_tire_angle_rad" in combined
    assert "speed_below_minimum" in combined
    assert "positive_effective_full_scale_rad" not in combined
    assert "negative_effective_full_scale_rad" not in combined
    assert "SteeringCalibration" not in combined
    assert "physical_to_firmware_steering_estimate" not in combined
    assert "firmware_estimate_to_physical_steering" not in combined
    assert "kinematic_yaw_rate" not in combined
    for legacy_conversion in ("wheelbase_m", "wz_rad_s", "vy_mps"):
        assert legacy_conversion not in combined


def test_vehicle_node_has_no_fixed_product_speed_limit():
    combined = VEHICLE_NODE_SOURCE + VEHICLE_CONFIG_SOURCE + KINEMATICS_SOURCE
    assert "maximum_command_speed_mps: 3.0" not in combined
    assert 'declare_parameter<double>("maximum_command_speed_mps", 0.0)' in (
        VEHICLE_NODE_SOURCE
    )
    assert "maximum_command_speed_mps{0.0}" in (
        ADAPTER_ROOT
        / "include"
        / "autoracer_rc_adapter"
        / "rc_vehicle_kinematics.hpp"
    ).read_text(encoding="utf-8")
    assert "0.5 m/s" not in combined
    assert "0.500" not in combined


def test_rc_vehicle_info_matches_the_confirmed_geometry():
    params = _global_parameters(VEHICLE_INFO_SOURCE)
    assert params == {
        "wheel_radius": 0.115,
        "wheel_width": 0.100,
        "wheel_base": 0.600,
        "wheel_tread": 0.500,
        "front_overhang": 0.150,
        "rear_overhang": 0.130,
        "left_overhang": 0.050,
        "right_overhang": 0.050,
        "vehicle_height": 0.515,
        "max_steer_angle": 0.349,
    }
    assert round(
        params["wheel_base"]
        + params["front_overhang"]
        + params["rear_overhang"],
        3,
    ) == 0.880
    assert round(
        params["wheel_tread"]
        + params["left_overhang"]
        + params["right_overhang"],
        3,
    ) == 0.600


def test_rc_gate_template_has_no_runnable_speed_ceiling():
    params = _global_parameters(VEHICLE_CMD_GATE_SOURCE)
    for profile_name in ("nominal", "on_transition"):
        profile = params[profile_name]
        assert profile["vel_lim"] == 0.0
        assert profile["steer_cmd_lim"] == [0.349] * 4
        assert profile["steer_cmd_diff_lim_from_current_steer"] == [0.349] * 4
        assert max(profile["steer_rate_lim_for_steer_cmd"]) <= 0.9
        assert profile["lon_acc_lim_for_lon_vel"] == [0.6] * 4
    assert "fail-closed structural/emergency template" in (
        VEHICLE_CMD_GATE_SOURCE
    )
    assert "_materialize_parameter_files" in SPEED_PROFILE_SOURCE
    assert '"vel_lim": policy.maximum_speed_mps' in SPEED_PROFILE_SOURCE
    assert '"maximum_command_speed_mps": max_speed_mps' in RACE_LAUNCH_SOURCE
    assert '"vehicle_param_file": vehicle_param_file' in RACE_LAUNCH_SOURCE
    assert '"vehicle_info_param_file": vehicle_info_param_file' in RACE_LAUNCH_SOURCE
    assert 'DeclareLaunchArgument("gate_param_file")' in RACE_LAUNCH_SOURCE
    assert 'default_value=_rc_config("vehicle_cmd_gate.param.yaml")' not in (
        RACE_LAUNCH_SOURCE
    )
    assert "0.488" not in VEHICLE_CMD_GATE_SOURCE


def test_rc_runtime_grants_only_velocity_the_hall_acquisition_window():
    params = _runtime_parameters()
    vehicle_params = _vehicle_parameters()
    assert params["auto_start"] is False
    assert params["velocity_status_timeout_sec"] == 1.75
    assert params["require_ndt_pose_health"] is True
    assert params["ndt_pose_timeout_sec"] == 0.50
    assert params["ndt_pose_source_timeout_sec"] == 0.50
    assert params["vehicle_status_timeout_sec"] == 0.25
    assert params["velocity_status_timeout_sec"] > (
        vehicle_params["esc_feedback_acquisition_timeout_ms"] / 1000.0
    )


def test_vehicle_launch_remains_chassis_only():
    forbidden = (
        "sensing.launch",
        "lslidar",
        "hipnuc",
        "map_loader",
        "localization",
        "planning",
        "race.launch",
        "autoracer_control",
    )
    for token in forbidden:
        assert token not in VEHICLE_LAUNCH_SOURCE
