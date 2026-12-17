import importlib.util
from pathlib import Path
import re
import xml.etree.ElementTree as ET

import yaml
from launch import LaunchContext
from launch.actions import IncludeLaunchDescription
from launch.utilities import normalize_to_list_of_substitutions, perform_substitutions


SENSING_SOURCE = (
    Path(__file__).resolve().parents[1] / "launch" / "sensing.launch.py"
).read_text(encoding="utf-8")
PACKAGE_ROOT = Path(__file__).resolve().parents[1]
PLATFORM = PACKAGE_ROOT.parent
CORE = PLATFORM.parents[1] / "core"
HOOK_CONFIG = PACKAGE_ROOT / "config" / "hooke2"
FIXPOSITION_CONFIG = (
    PACKAGE_ROOT / "config" / "hooke2" / "fixposition.param.yaml"
).read_text(encoding="utf-8")


def test_hooke2_sensing_owns_static_sensor_transforms():
    assert 'get_package_share_directory("hooke2_description")' in SENSING_SOURCE
    assert '"static_tf.launch.py"' in SENSING_SOURCE


def test_fixposition_normalization_terminates_at_standard_topics():
    for token in (
        'get_package_share_directory("autoware_gnss_poser")',
        'package="topic_tools"',
        '"/sensing/gnss/pose_with_covariance"',
        '"/sensing/imu/imu_data"',
    ):
        assert token in SENSING_SOURCE


def test_gnss_poser_uses_independent_receiver_solution_not_fused_ins_output():
    assert '"input_topic_fix": "/fixposition/gnss1"' in SENSING_SOURCE
    assert '"input_topic_fix": "/fixposition/fix"' not in SENSING_SOURCE
    assert '"NOV_B-BESTGNSSPOS"' in FIXPOSITION_CONFIG
    assert '"FP_A-ODOMETRY"' in FIXPOSITION_CONFIG
    assert '"FP_A-ODOMSTATUS"' in FIXPOSITION_CONFIG


def test_hardware_driver_switch_does_not_disable_normalization():
    assert 'launch_fixposition_driver = LaunchConfiguration(' in SENSING_SOURCE
    assert SENSING_SOURCE.count("condition=IfCondition(launch_fixposition_driver)") == 2
    assert "fixposition_gnss_normalization," in SENSING_SOURCE
    assert "fixposition_imu_normalization," in SENSING_SOURCE


def _actions(name, monkeypatch):
    # Resolve substitutions against source packages without starting ROS or any launch action.
    spec = importlib.util.spec_from_file_location(name, PACKAGE_ROOT / f"launch/{name}.launch.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)

    def share(package):
        root = PLATFORM if (PLATFORM / package).is_dir() else CORE
        return str(root / package)

    monkeypatch.setattr(module, "get_package_share_directory", share)
    return module.generate_launch_description().entities


def _includes(name, monkeypatch):
    return [dict(action.launch_arguments) for action in _actions(name, monkeypatch)
            if isinstance(action, IncludeLaunchDescription)]


def _resolve(value, **parameters):
    context = LaunchContext()
    context.launch_configurations.update(parameters)
    return perform_substitutions(context, normalize_to_list_of_substitutions(value))


def test_hooke2_race_uses_shared_control_and_own_runtime(monkeypatch):
    args = _includes("race", monkeypatch)[-1]
    expected_files = {
        "control_param_file": CORE / "autoracer_control/config/race_controller.param.yaml",
        "gate_param_file": CORE / "autoracer_safety/config/race/vehicle_cmd_gate.safe.param.yaml",
        "runtime_param_file": HOOK_CONFIG / "race_runtime.param.yaml",
        "vehicle_info_param_file": HOOK_CONFIG / "vehicle_info.param.yaml",
    }
    for key, path in expected_files.items():
        assert path.is_file() and Path(_resolve(args[key])) == path
    for key in ("max_accel_mps2", "max_decel_mps2", "command_latency_sec", "stopping_margin_m"):
        assert key in args

    runtime = CORE / "autoracer_safety/config/race/race_runtime.safe.param.yaml"
    expected = yaml.safe_load(runtime.read_text())
    expected["race_runtime_manager"]["ros__parameters"].update(
        auto_start=False, require_ndt_pose_health=True
    )
    assert yaml.safe_load(expected_files["runtime_param_file"].read_text()) == expected


def test_hooke2_geometry_flows_to_vehicle_and_visualization(monkeypatch):
    import xacro

    interface, _ = _includes("vehicle", monkeypatch)
    info = HOOK_CONFIG / "vehicle_info.param.yaml"
    assert Path(_resolve(interface["hooke2_param_path"])) == HOOK_CONFIG / "hooke2.param.yaml"
    assert Path(_resolve(interface["vehicle_info_param_file"])) == info
    xml = ET.parse(PLATFORM / "hooke2_interface/launch/hooke2_interface.launch.xml")
    for key in ("vehicle_info_param_file", "hooke2_param_path"):
        assert "default" not in xml.find(f"arg[@name='{key}']").attrib
        assert xml.find(f"node/param[@from='$(var {key})']") is not None

    rviz = next(x for x in _includes("lidar_vehicle_rviz", monkeypatch)
                if "vehicle_info_param_file" in x)
    geometry = _resolve(rviz["vehicle_info_param_file"])
    assert Path(geometry) == info
    model = PLATFORM / "hooke2_description/urdf/vehicle.xacro"
    doc = xacro.process_file(str(model), mappings={"vehicle_info_param_file": geometry})
    visual = ET.fromstring(doc.toxml()).find("link[@name='base_link']/visual/origin")
    wheel_base = yaml.safe_load(info.read_text())["/**"]["ros__parameters"]["wheel_base"]
    assert float(visual.get("xyz").split()[0]) == wheel_base / 2


def test_hooke2_can_driver_and_diagnostics_observe_same_stream(monkeypatch):
    _, driver = _includes("vehicle", monkeypatch)
    assert _resolve(driver["channel_id"], can_channel_id="1") == "1"
    assert _resolve(driver["baudrate"], can_baudrate="500000") == "500000"
    topic = _resolve(driver["can_tx_topic"])
    launch = PLATFORM / "can_driver/launch/can_driver_node_socket_can0.launch.xml"
    node = ET.parse(launch).find("node")
    assert node.find("param[@name='can_tx_topic']").get("value") == "$(var can_tx_topic)"
    assert ET.parse(launch).find("arg[@name='brand']").get("default") == "0"
    for name in ("hooke2_interface", "hooke2_diag_publisher"):
        source = (PLATFORM / f"hooke2_interface/src/hooke2_interface/{name}.cpp").read_text()
        subscribed = re.findall(r'create_subscription<can_msgs::msg::Frame>\(\s*"([^"]+)"', source)
        assert subscribed == [topic]


def test_no_alternative_drivers_or_duplicate_configuration():
    can = PLATFORM / "can_driver"
    assert {p.name for p in (can / "launch").glob("*.xml")} == {
        "can_driver_node_socket_can0.launch.xml"
    }
    assert not list(can.rglob("*.so*"))
    for name in ("third_lib", "esd", "innodisk", "kvaser"):
        assert not (can / "can_client" / name).exists()
    for path in (
        PLATFORM / "hooke2_interface/tools/vehicle_interface_test_script.py",
        PLATFORM / "hooke2_interface/config/hooke2.param.yaml",
        PLATFORM / "hooke2_description/config/vehicle_info.param.yaml",
        HOOK_CONFIG / "controller.param.yaml",
        HOOK_CONFIG / "vehicle_cmd_gate.param.yaml",
    ):
        assert not path.exists()


def test_hooke2_drive_is_inspectable_but_rejected_before_any_include(monkeypatch):
    from launch.actions import OpaqueFunction
    import pytest

    actions = _actions("race", monkeypatch)
    assert len([a for a in actions if isinstance(a, IncludeLaunchDescription)]) == 3
    assert isinstance(actions[0], OpaqueFunction)
    for overrides in ({}, dict(reviewed_mission="/fixture/mission.json", auto_start="true",
                               localization_map_path="/fixture/map", course_path="/fixture/course",
                               max_speed_mps="0.3", authorized="true")):
        context = LaunchContext()
        context.launch_configurations.update(overrides)
        monkeypatch.setenv("RC_AUTONOMY_AUTHORIZED", "1")
        monkeypatch.setenv("HOOKE2_AUTHORIZED", "1")
        with pytest.raises(RuntimeError, match="Hooke2 整车启动未开放"):
            actions[0].execute(context)
