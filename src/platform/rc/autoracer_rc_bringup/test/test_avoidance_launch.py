"""Switch wiring: disabled is unchanged, shadow never diverts Core output."""
import ast
import importlib.util
import subprocess
from pathlib import Path
from rc_source import ROOT

import pytest
from launch import LaunchContext
from launch_ros.actions import Node


LAUNCH = ROOT / 'src/platform/rc/autoracer_rc_bringup/launch/race.launch.py'


@pytest.mark.parametrize('mode, expected', [('off', False), ('shadow', True), ('enabled', True)])
def test_node_condition(mode, expected):
    spec = importlib.util.spec_from_file_location('rc_race', LAUNCH)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    context = LaunchContext()
    context.launch_configurations['avoidance_mode'] = mode
    nodes = [e for e in module.generate_launch_description().entities if isinstance(e, Node)]
    avoidance = [n for n in nodes if n.node_executable == 'rc_obstacle_avoidance']
    assert len(avoidance) == 1
    assert avoidance[0].condition.evaluate(context) is expected
    perception = [n for n in nodes if n.node_executable == 'rc_indoor_perception']
    assert len(perception) == 1
    assert perception[0].condition.evaluate(context) is expected


def test_only_original_planner_publisher_is_remapped_in_enabled_mode():
    tree = ast.parse(LAUNCH.read_text())
    matches = []
    for n in ast.walk(tree):
        if isinstance(n, ast.Call) and isinstance(n.func, ast.Name) and n.func.id == 'SetRemap':
            args = {k.arg: k.value for k in n.keywords}
            if isinstance(args.get('src'), ast.Constant) and args['src'].value == 'local_trajectory_planner:/planning/trajectory':
                matches.append(args)
    assert len(matches) == 1
    assert matches[0]['dst'].value == '/planning/avoidance/reference'
    assert 'enabled' in ast.unparse(matches[0]['condition'])


@pytest.mark.parametrize('mode', ['off', 'shadow', 'enabled', 'true', 'invalid', ''])
def test_formal_entry_mode_validation_without_devices(mode):
    from autoracer.common import Invalid
    from autoracer.operations import AVOIDANCE
    from autoracer.routes import driving_plan

    request = dict(vehicle="rc", map="rc_indoor01_run02_lio_loop_v2", localization="ndt_only", avoidance=mode)
    if mode in ("off", "shadow", "enabled"):
        assert mode in AVOIDANCE
        plan = driving_plan(ROOT, request)
        assert plan["avoidance"] == mode
        assert plan["execution_authorized"] is False
    else:
        assert mode not in AVOIDANCE
        with pytest.raises(Invalid):
            driving_plan(ROOT, request)


def test_no_automatic_device_launch_in_adapter():
    text = (ROOT/'src/platform/rc/autoracer_rc_adapter/autoracer_rc_adapter/avoidance_node.py').read_text()
    assert '/control/command/' not in text
    assert '/dev/' not in text


@pytest.mark.parametrize("mode", ["off", "shadow", "enabled", "invalid"])
def test_camera_query_is_read_only_and_only_required_for_perception(mode, monkeypatch):
    from autoracer.common import Invalid
    from autoracer.rc_runtime import check_perception

    calls = []

    def query(args, **kwargs):
        calls.append(args)
        return subprocess.CompletedProcess(args, status)

    monkeypatch.setattr(subprocess, "run", query)
    for status in (0, 1, 3, 4):
        if mode == "off" or (mode in ("shadow", "enabled") and status in (3, 4)):
            check_perception(mode)
        else:
            with pytest.raises(Invalid):
                check_perception(mode)
    expected = ["systemctl", "--user", "is-active", "--quiet", "zedx-recorder.service"]
    assert calls == ([expected] * 4 if mode in ("shadow", "enabled") else [])


@pytest.mark.parametrize("invalid", ["plan", "display", "camera", "gnss_camera"])
def test_failed_preflight_prevents_device_checks(invalid, monkeypatch, tmp_path):
    from autoracer import rc, rc_runtime
    from autoracer.common import Invalid
    from scripts.lib.rc import viewer

    mode = "ndt_gnss_fusion" if invalid == "gnss_camera" else "ndt_only"
    io = rc_runtime.RuntimeIO({"request": {"localization": mode, "avoidance": "enabled"}},
                              tmp_path, lease=-1)
    calls = []

    def plan(*args):
        calls.append("plan")
        if invalid == "plan":
            raise Invalid("plan")
        return {}

    def camera(args, **kwargs):
        assert args == ["systemctl", "--user", "is-active", "--quiet", "zedx-recorder.service"]
        calls.append("camera")
        return subprocess.CompletedProcess(args, 0)

    monkeypatch.delenv("DISPLAY", raising=False)
    monkeypatch.setattr(rc, "materialize_mission", plan)
    monkeypatch.setattr(subprocess, "run", camera)
    monkeypatch.setattr(rc_runtime, "prepare_environment", lambda *a: pytest.fail("device probe reached"))
    if invalid in ("camera", "gnss_camera"):
        monkeypatch.setattr(viewer, "check_display", lambda: calls.append("display"))
    expected = {"plan": ["plan"], "display": ["plan"], "camera": ["plan", "display", "camera"],
                "gnss_camera": ["plan", "camera"]}
    with pytest.raises(ValueError, match={"plan": "plan", "display": "RViz"}.get(invalid, "ZED X")):
        io.prepare()
    assert calls == expected[invalid] and not io.children


def test_local_map_modes_use_existing_ndt_only_without_satellite_inputs(tmp_path):
    import json
    from autoracer_rc_adapter.map_coordinates import validate_map_coordinates
    (tmp_path/'map_projector_info.yaml').write_text('projector_type: Local\n')
    contract = dict(projector={'projector_type': 'Local'},
                    coordinate_reference=dict(type='local_metric', frame='map', georeferenced=False),
                    allowed_localization_modes=['ndt_only'])
    (tmp_path/'input_contract.json').write_text(json.dumps(contract))
    assert validate_map_coordinates(tmp_path, 'ndt_only') == 'Local'
    for mode in ('ndt_gnss_init', 'ndt_gnss_fusion'):
        with pytest.raises(ValueError, match='GNSS'):
            validate_map_coordinates(tmp_path, mode)
    from autoracer.routes import MODES, compatible_modes

    # Both the declared capability and the local projector independently rule out GNSS.
    assert compatible_modes({}, contract, "projector_type: Local") == ["ndt_only"]
    assert compatible_modes({}, {}, "projector_type: Local") == ["ndt_only"]
    assert compatible_modes({"allowed_localization_modes": list(MODES[1:])},
                            contract, "projector_type: Local") == []
    # Missing explicit coordinate provenance must not masquerade as an approved local map.
    del contract['coordinate_reference']
    (tmp_path/'input_contract.json').write_text(json.dumps(contract))
    with pytest.raises(ValueError):
        validate_map_coordinates(tmp_path, 'ndt_only')


@pytest.mark.parametrize("mode, avoidance, exit_code", [
    ("ndt_only", "off", 0),
    ("ndt_only", "shadow", -11),
    ("ndt_only", "enabled", 0),
    ("ndt_gnss_init", "off", None),
    ("ndt_gnss_fusion", "off", None),
])
def test_reviewed_launch_owns_viewer_and_camera(monkeypatch, tmp_path, mode, avoidance, exit_code):
    from ament_index_python.packages import get_package_share_directory
    from autoracer.common import Invalid
    from autoracer.operations import review
    from autoracer.rc import materialize_mission
    from autoracer.rc_runtime import DEVICES, RuntimeIO, launch_arguments
    from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, RegisterEventHandler
    from launch.events import Shutdown
    from launch.events.process import ProcessExited

    manual = mode == "ndt_only"
    course = "rc_indoor01_run02_lio_loop_v2_1" if manual else "rc_campus_long_route_v1"
    plan = review(ROOT, dict(vehicle="rc", map=course, localization=mode, avoidance=avoidance))
    io = RuntimeIO(plan, tmp_path, lease=-1)
    packet = materialize_mission(plan, io.output)
    args = launch_arguments(packet, io.output, {name: "/fixture/" + name for name in DEVICES.values()})
    installed = Path(get_package_share_directory("autoracer_rc_bringup")) / "launch/race.launch.py"
    spec = importlib.util.spec_from_file_location("rc_race", installed)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    ctx = LaunchContext()
    ctx.launch_configurations.update(item.split(":=", 1) for item in args)
    ctx.launch_configurations["rviz_config"] = "/tmp/unreviewed.rviz"
    monkeypatch.setattr(io, "alive", lambda role: True)
    mission = io.output / "mission.json"
    marker = io.output / "rviz.exited"
    monkeypatch.delenv("DISPLAY", raising=False)
    if manual:
        monkeypatch.setenv("DISPLAY", ":9999999")
    monkeypatch.setenv("QT_QPA_PLATFORM", "xcb")
    run = subprocess.run

    def fake_display(args, **kwargs):
        if args[-2:] == ["--verify-launch", str(mission)]:
            return run(args, **kwargs)
        assert manual
        assert args[-1] == str(ROOT / "scripts/lib/rc/viewer.py")
        return subprocess.CompletedProcess(args, 0)

    monkeypatch.setattr(subprocess, "run", fake_display)
    # Resolve the installed RC boundary and its dynamically included viewer.
    # Never execute nodes or descend into the vehicle, sensor or Core launches.
    actions = module.generate_launch_description().entities
    guard, = [a for a in actions if isinstance(a, OpaqueFunction)]
    for action in actions:
        if isinstance(action, DeclareLaunchArgument):
            action.visit(ctx)
    extras = guard.visit(ctx)
    nodes = [a for a in actions if isinstance(a, Node) and (a.condition is None or a.condition.evaluate(ctx))]
    names = [node.node_executable for node in nodes]
    assert names.count("manual_initial_pose_bridge") == int(manual)
    assert names.count("rc_indoor_perception") == names.count("rc_obstacle_avoidance") == int(avoidance != "off")
    if avoidance != "off":
        camera, = [node for node in nodes if node.node_executable == "rc_indoor_perception"]
        fault = ProcessExited(action=camera, name="camera", cmd=[], cwd=None, env={}, pid=41, returncode=1)
        observer, = [a.event_handler for a in actions if isinstance(a, RegisterEventHandler)
                     and a.event_handler.matches(fault)]
        shutdown, = observer.handle(fault, ctx)
        assert isinstance(shutdown.event, Shutdown)
    assert "rviz2" not in names
    assert not any(isinstance(a, IncludeLaunchDescription) and "viewer.launch.py" in a.launch_description_source.location
                   for a in actions)
    if not manual:
        assert extras == []
        return
    register, include = extras
    assert isinstance(register, RegisterEventHandler)
    assert isinstance(include, IncludeLaunchDescription)
    register.visit(ctx)
    set_config, graph = include.visit(ctx)
    set_config.visit(ctx)
    config = Path(ctx.launch_configurations["rviz_config"])
    assert config.read_bytes() == (ROOT / "src/platform/rc/autoracer_rc_visualization/rviz/rc_runtime.rviz").read_bytes()
    viewer, = [entity for entity in graph.entities if isinstance(entity, Node)]
    assert viewer.node_executable == viewer.node_package == "rviz2"
    assert viewer.condition is None or viewer.condition.evaluate(ctx)
    handler = register.event_handler
    options = dict(name="viewer", cmd=[], cwd=None, env={}, pid=42, returncode=exit_code)
    unrelated = Node(package="rviz2", executable="rviz2")
    assert not handler.matches(ProcessExited(action=unrelated, **options))
    io.check_viewer()
    event = ProcessExited(action=viewer, **options)
    assert handler.matches(event) and ctx.would_handle_event(event)
    with monkeypatch.context() as patch:
        patch.setattr(LaunchContext, "is_shutdown", True)
        assert handler.handle(event, ctx) is None
        assert not marker.exists()
    assert handler.handle(event, ctx) is None
    assert marker.read_text() == f"{exit_code}\n"
    with pytest.raises(RuntimeError, match="already exited"):
        guard.visit(ctx)
    with pytest.raises(Invalid, match="退出"):
        io.check_viewer()
    assert io.service("start") == 1  # fake_display would reject any ROS request

    def stop(args, **kwargs):
        assert args[3] == "/autoracer/race/stop"
        return subprocess.CompletedProcess(args, 0, stdout=b"std_srvs.srv.Trigger_Response(success=True, message='ok')")

    monkeypatch.setattr(subprocess, "run", stop)
    assert io.service("stop") == 0
    assert io.stopped is False
