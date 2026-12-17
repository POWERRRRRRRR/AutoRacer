from pathlib import Path
from rc_source import run_adapter

import yaml


PACKAGE_ROOT = Path(__file__).resolve().parents[1]
REPOSITORY_ROOT = next(
    parent for parent in Path(__file__).resolve().parents if (parent / "dependencies").is_dir()
)
LAUNCH_SOURCE = (
    PACKAGE_ROOT / "launch" / "vehicle_dynamics.launch.py"
).read_text(encoding="utf-8")
QOS_PATH = (
    PACKAGE_ROOT / "config" / "rc" / "vehicle_dynamics_recording_qos.yaml"
)
HELPER_SOURCE = (
    REPOSITORY_ROOT / "scripts" / "autoracer_rc_vehicle_dynamics.sh"
).read_text(encoding="utf-8")
MONITOR_SOURCE = (
    REPOSITORY_ROOT / "scripts" / "autoracer_rc_vehicle_dynamics_monitor.py"
).read_text(encoding="utf-8")


def test_dynamics_launch_is_measurement_only():
    for token in (
        '"launch_static_tf": "true"',
        '"launch_lidar": manual',
        '"launch_imu": "true"',
        '"launch_g90": "false"',
        '"launch_g90_driver": dynamics',
        '"launch_g90_corrections": dynamics',
        '"telemetry_only": "true"',
        '"maximum_command_speed_mps": "0.0"',
    ):
        assert token in LAUNCH_SOURCE
    for forbidden in (
        "race.launch",
        "planning",
        "autoracer_control",
        "vehicle_cmd_gate",
        "rviz",
        "ndt",
    ):
        assert forbidden not in LAUNCH_SOURCE.lower()


def test_dynamics_recording_qos_names_only_the_approved_topics():
    qos = yaml.safe_load(QOS_PATH.read_text(encoding="utf-8"))
    assert set(qos) == {
        "/sensing/imu/raw/imu_data",
        "/g90/raw/nmea_sentence",
        "/vehicle/status/velocity_status",
        "/vehicle/status/steering_status",
        "/vehicle/status/gear_status",
        "/vehicle/status/control_mode",
        "/vehicle/status/battery_state",
        "/tf_static",
        "/tf",
        "/diagnostics",
    }
    assert qos["/sensing/imu/raw/imu_data"]["reliability"] == "best_effort"
    assert qos["/vehicle/status/velocity_status"]["reliability"] == "reliable"


def test_dynamics_actions_delegate_to_one_measurement_helper(tmp_path):
    from autoracer.operations import RC_MAINTENANCE
    from autoracer.rc import ACTIONS

    helper = tmp_path / "measurement"
    helper.write_text('#!/bin/bash\nprintf "%s\\n" "$@"\n')
    helper.chmod(0o700)
    labels = dict(RC_MAINTENANCE)
    for label, mode in (("车辆动力学测量", "vehicle_dynamics"), ("遥控建模采集", "manual_model")):
        command = ACTIONS[labels[label]].split()
        assert command[0] == "record_vehicle_dynamics"
        result = run_adapter("""
[[ "$VEHICLE_DYNAMICS_HELPER" == "$PRODUCT_ROOT/scripts/autoracer_rc_vehicle_dynamics.sh" ]]
VEHICLE_DYNAMICS_HELPER=$1
RC_VEHICLE_DYNAMICS_OPERATOR=autoracer
shift
is_dry_run() { return 0; }
"$@"
""", str(helper), *command)
        assert result.returncode == 0, result.stderr
        assert result.stdout.splitlines() == ["--mode", mode, "--operator", "autoracer", "--dry-run"]


def test_helper_never_starts_autonomy_or_publishes_control():
    assert "vehicle_dynamics.launch.py" in HELPER_SOURCE
    assert "telemetry_only:=true" not in HELPER_SOURCE
    assert "ros2 bag record" in HELPER_SOURCE
    assert "RC_TELEMETRY_AUTHORIZED" in HELPER_SOURCE
    assert 'FIRMWARE_BASELINE="d31c6046234caa785f5ed5aa391b7fe0b16fb9c9"' in (
        HELPER_SOURCE
    )
    assert '"profile_candidate": "profile_candidate.yaml"' in HELPER_SOURCE
    assert "evidence only; manual review required" in HELPER_SOURCE
    assert "kill -- \"-${process_group}\"" in HELPER_SOURCE
    for forbidden in (
        "start autonomy",
        "/control/command/",
        "control_mode_request",
        "race.launch.py",
        "pkill",
        "killall",
    ):
        assert forbidden not in HELPER_SOURCE
    assert "create_publisher" not in MONITOR_SOURCE


def test_esc_layout_does_not_require_unavailable_battery_for_ready():
    readiness = MONITOR_SOURCE.split("def _readiness(", 1)[1].split("\n    def ", 1)[0]
    assert '"battery_invalid"' not in readiness
    assert '"battery"' not in readiness
