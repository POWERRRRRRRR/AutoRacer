"""Inspect production launch actions without executing any node or service."""
import importlib.util
from pathlib import Path

import pytest

from autoracer.common import Invalid
from autoracer.routes import MODES, driving_plan

PACKAGE = Path(__file__).resolve().parents[1]
ROOT = PACKAGE.parents[3]
CAMPUS = "rc_campus_long_route_v1"
INDOOR = "rc_indoor01_run02_lio_loop_v2_1"


@pytest.mark.parametrize("mode", MODES)
@pytest.mark.parametrize("avoidance", ("off", "shadow", "enabled"))
def test_launch_contract(mode, avoidance):
    from launch import LaunchContext
    from launch.actions import GroupAction, IncludeLaunchDescription, SetEnvironmentVariable
    from launch.utilities import perform_substitutions
    from launch_ros.actions import Node, SetRemap

    spec = importlib.util.spec_from_file_location("rc_plan", PACKAGE / "launch/race.launch.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    actions = module.generate_launch_description().entities
    ctx = LaunchContext()
    ctx.launch_configurations.update(localization_mode=mode, avoidance_mode=avoidance, max_speed_mps="0.5")
    def value(subs):
        return subs if isinstance(subs, str) else perform_substitutions(ctx, subs)
    env = {value(a.name): value(a.value) for a in actions if isinstance(a, SetEnvironmentVariable)}
    assert env["CM_LOCALIZATION_USE_GNSS_FUSION"].lower() == str(mode == "ndt_gnss_fusion").lower()
    assert env["CM_LOCALIZATION_GNSS_INITIALIZER_ENABLED"].lower() == str(mode != "ndt_only").lower()
    nodes = {value(a.node_executable) for a in actions if isinstance(a, Node) and a.condition.evaluate(ctx)}
    expected = {"manual_initial_pose_bridge"} if mode == "ndt_only" else set()
    if avoidance != "off":
        expected.update({"rc_indoor_perception", "rc_obstacle_avoidance"})
    assert nodes == expected
    nested = next(a for a in actions if isinstance(a, GroupAction)).get_sub_entities()
    for a in nested:
        if isinstance(a, SetRemap) and a.condition.evaluate(ctx):
            a.execute(ctx)
    remaps = dict(ctx.launch_configurations.get("ros_remaps", []))
    assert remaps.get("local_trajectory_planner:/planning/trajectory") == (
        "/planning/avoidance/reference" if avoidance == "enabled" else None)
    includes = [dict(a.launch_arguments) for a in [*actions, *nested] if isinstance(a, IncludeLaunchDescription)]
    for name in ("launch_g90", "launch_g90_driver", "launch_g90_corrections"):
        assert next(d[name] for d in includes if name in d).perform(ctx).lower() == str(mode != "ndt_only").lower()
    for name in ("maximum_command_speed_mps", "max_speed_mps"):
        assert next(d[name] for d in includes if name in d).perform(ctx) == "0.5"


@pytest.mark.parametrize("mid, mode", [
    (mid, mode) for mid in (CAMPUS, "rc_site2_20261124_lio_v1") for mode in MODES
] + [(mid, "ndt_only") for mid in (INDOOR, "rc_indoor01_run02_lio_loop_v2")])
def test_session_inputs(mid, mode, monkeypatch):
    monkeypatch.setenv("RC_AUTONOMY_AUTHORIZED", "1")
    monkeypatch.setenv("RC_MAX_SPEED_CMPS", "999")
    result = driving_plan(ROOT, dict(map=mid, vehicle="rc", localization=mode, avoidance="off"))
    assert result["execution_authorized"] is False
    assert result["localization"] == mode
    assert 0 < result["planned_peak_mps"] <= result["envelope"]["max_speed_mps"] == 0.5
    assert {"course/course.csv", "controller.param.yaml", "vehicle_cmd_gate.param.yaml",
            "vehicle.param.yaml", "vehicle_info.param.yaml"} <= result["outputs"].keys()


@pytest.mark.parametrize("change, reason", [
    ({"vehicle": "hooke2"}, "转角"),
    ({"map": INDOOR, "localization": "ndt_gnss_init"}, "定位"),
    ({"map": "rc_wangu_run02_loop_eval_v1_lio"}, "摘要"),
    ({"avoidance": "enabled"}, "indoor_perception"),
    ({"avoidance": "shadow"}, "indoor_perception"),
    ({"max_speed_mps": 1}, "只接受"),
])
def test_incompatible_plan(change, reason):
    request = dict(map=CAMPUS, vehicle="rc", localization="ndt_only", avoidance="off")
    with pytest.raises(Invalid, match=reason):
        driving_plan(ROOT, {**request, **change})


def test_derived_course_is_bound_to_published_inputs_and_session_outputs(tmp_path):
    from scripts.autoracer_rc_speed_profile import materialize_runtime_profile
    from scripts.lib.rc.assets import inspect_pair

    folder = ROOT / "maps" / CAMPUS
    source = ROOT / "courses" / CAMPUS
    config = PACKAGE / "config/rc"
    profile = config / "driving_profiles.yaml"
    output = tmp_path / "runtime"
    summary = materialize_runtime_profile(
        source, output, profile, ROOT / "src/core/autoracer_control/config/race_controller.param.yaml",
        config / "vehicle_cmd_gate.param.yaml", config / "vehicle.param.yaml", config / "vehicle_info.param.yaml")
    binding = (source / "course.csv", profile, summary["generated_course_sha256"])
    args = folder, output / "course/course.csv", config / "g90.param.yaml"
    assert inspect_pair(*args, binding)
    with pytest.raises(ValueError):
        inspect_pair(*args)
    with pytest.raises(ValueError, match="摘要"):
        inspect_pair(*args, (*binding[:2], "0" * 64))
    with pytest.raises(ValueError, match="摘要"):
        inspect_pair(*args, (binding[0], config / "vehicle.param.yaml", binding[2]))
    (output / "vehicle_cmd_gate.param.yaml").write_text("{}")
    with pytest.raises(ValueError, match="摘要"):
        inspect_pair(*args, binding)


def test_operator_rechecks_freshly_generated_arguments(tmp_path):
    from autoracer.operations import match_session, review
    from autoracer.rc import consume
    from scripts.lib.rc.arguments import verified_profile, verify_arguments

    selection = dict(map=CAMPUS, vehicle="rc", localization="ndt_gnss_fusion", avoidance="off")
    preview = review(ROOT, selection)
    folder = tmp_path / "materialized"
    packet = consume(preview, folder)
    actual = packet["actual"]
    profile, _ = verified_profile(folder / "resolved_profile.json")
    arguments = packet["arguments"]
    assert verify_arguments(arguments, folder, CAMPUS, profile) == preview["launch_sha256"]
    for bad in (arguments[1:], arguments + [arguments[0]], arguments + ["extra:=1"]):
        with pytest.raises(Invalid):
            verify_arguments(bad, folder, CAMPUS, profile)
    for key in ("localization_map_path", "g90_param_file", "control_param_file", "max_speed_mps"):
        altered = [key + ":=/tmp/unrelated" if item.startswith(key + ":=") else item for item in arguments]
        with pytest.raises(Invalid):
            verify_arguments(altered, folder, CAMPUS, profile)
    match_session(ROOT, selection, actual, preview["plan_sha256"])
    with pytest.raises(Invalid, match="预览"):
        match_session(ROOT, selection, actual, "0" * 64)
    actual["outputs"]["controller.param.yaml"] = "a" * 64
    with pytest.raises(Invalid, match="预览"):
        match_session(ROOT, selection, actual, preview["plan_sha256"])


@pytest.mark.parametrize("mid", [INDOOR, "rc_indoor01_run02_lio_loop_v2"])
@pytest.mark.parametrize("mode", ["shadow", "enabled"])
def test_indoor_avoidance_plan(mid, mode):
    from autoracer.common import file_hash
    result = driving_plan(ROOT, dict(map=mid, vehicle="rc", localization="ndt_only", avoidance=mode))
    assert result["avoidance"] == mode and result["execution_authorized"] is False
    assert result["perception_contract_sha256"] == file_hash(ROOT / "maps" / mid / "indoor_perception.json")
    assert result["planned_peak_mps"] == 0.5


def test_performance_baseline_matches_every_published_target(tmp_path, monkeypatch):
    import csv
    from autoracer import mission, rc
    from autoracer.common import canonical, digest

    selection = dict(environment="vehicle", map=CAMPUS, vehicle="rc", localization="ndt_gnss_fusion",
                     avoidance="off")
    plan = mission.resolve(selection)
    observed = rc.projections(plan, [.3, .5, .4])
    assert not observed["execution_authorized"] and not observed["auto_apply"]
    assert observed["plan_sha256"] == plan["plan_sha256"]
    base, low, mid = observed["projections"]
    assert [r["peak_mps"] for r in (base, low, mid)] == [.5, .3, .4]
    assert low["delta_s"] > mid["delta_s"] > base["delta_s"] == 0
    assert low["peak_lateral_mps2"] < mid["peak_lateral_mps2"] < base["peak_lateral_mps2"]
    output = tmp_path / "profile"
    rc.consume(plan, output)
    with (output / "course/course.csv").open() as f:
        rows = list(csv.DictReader(f))
    assert len(rows) == base["points"]
    fields = ("target_velocity", "target_acceleration")
    assert digest(canonical([[float(r[k]) for r in rows] for k in fields])) == base["targets_sha256"]
    assert mission.resolve(selection) == plan

    for mid, limits in (("rc_wangu_run02_loop_eval_v1_lio", [.4]), (CAMPUS, [.3, .3])):
        with pytest.raises(Invalid):
            rc._prepare(dict(map=mid, limits=limits), "--project-limits")

    monkeypatch.setattr(mission, "resolve", lambda req: plan)
    worker = rc._prepare
    monkeypatch.setattr(rc, "_prepare", lambda item, *a: worker(dict(item, map=INDOOR), *a))
    with pytest.raises(Invalid, match="正式速度表"):
        rc.projections(plan, [.4])
    monkeypatch.setattr(rc, "_prepare", lambda *a: pytest.fail("invalid candidate reached worker"))
    for limits in ([], [.2], [.51], [.4, .4], [.4] * 13, [True], ["0.3"], [float("nan")]):
        with pytest.raises(Invalid):
            rc.projections(plan, limits)
    altered = dict(plan, planned_peak_mps=.4)
    altered["plan_sha256"] = digest(canonical({k: v for k, v in altered.items() if k != "plan_sha256"}))
    with pytest.raises(Invalid, match="计划"):
        rc.projections(altered, [.4])


@pytest.mark.parametrize("mid, mode, avoidance, limit", [
    (CAMPUS, "ndt_gnss_init", "off", .300),
    (INDOOR, "ndt_only", "enabled", .333),
    (INDOOR, "ndt_only", "shadow", .499),
])
def test_requested_speed_reaches_every_consumer_and_remains_offline(tmp_path, mid, mode, avoidance, limit):
    import csv
    import json
    import yaml
    from autoracer import mission, rc
    from autoracer.routes import bind_session, inspect_route

    selection = dict(vehicle="rc", map=mid, localization=mode, avoidance=avoidance)
    request = dict(selection, speed_limit_mps=limit)
    plan = mission.resolve(dict(request, environment="vehicle"))
    assert plan["execution_authorized"] is False
    assert plan["request"]["speed_limit_mps"] == plan["envelope"]["max_speed_mps"] == limit
    assert plan["planned_peak_mps"] <= limit and plan["envelope"]["departure_speed_mps"] <= limit
    folder = tmp_path / "session"
    packet = rc.materialize_mission(plan, folder)
    assert f"max_speed_mps:={limit:.3f}" in packet["arguments"]
    assert packet["actual"]["launch_sha256"] == plan["launch_sha256"]
    with pytest.raises(Invalid, match="回读"):
        bind_session(inspect_route(ROOT, mid), selection, packet["actual"])
    rc.verify_launch(folder / "mission.json", packet["arguments"], rehearsal=True)
    with pytest.raises(Invalid):
        rc.verify_launch(folder / "mission.json", packet["arguments"])
    with (folder / "course/course.csv").open() as stream:
        velocities = [float(row["target_velocity"]) for row in csv.DictReader(stream)]
    assert velocities[-1] == 0. and max(velocities) == limit
    consumers = json.loads((folder / "resolved_profile.json").read_text())["consumers"]
    for name in ("planning", "command_gate", "rc_adapter"):
        assert consumers[name]["maximum_speed_mps"] == limit
    gate = next(iter(yaml.safe_load((folder / "vehicle_cmd_gate.param.yaml").read_text()).values()))
    for name in ("nominal", "on_transition"):
        params = gate["ros__parameters"][name]
        assert params["vel_lim"] == limit and params["reference_speed_points"] == [0., limit]
    adapter = yaml.safe_load((folder / "vehicle.param.yaml").read_text())["rc_vehicle_interface"]["ros__parameters"]
    assert adapter["maximum_command_speed_mps"] == adapter["maximum_reverse_command_speed_mps"] == limit


def test_tightened_projection_uses_selected_course_and_forbids_larger_limits(tmp_path):
    from autoracer import mission, rc
    from autoracer.common import file_hash

    request = dict(environment="vehicle", vehicle="rc", map=INDOOR, localization="ndt_only", avoidance="off")
    default = mission.resolve(request)
    assert default == mission.resolve(dict(request, speed_limit_mps=.5))
    plan = mission.resolve(dict(request, speed_limit_mps=.367))
    assert default["plan_sha256"] != plan["plan_sha256"]
    assert default["profile_sha256"] == plan["profile_sha256"]
    rows = rc.projections(plan, [.3, .367, .333])["projections"]
    assert [row["limit_mps"] for row in rows] == [.367, .3, .333]
    folder = tmp_path / "resolved"
    rc.consume(plan, folder)
    assert plan["outputs"]["course/course.csv"] == file_hash(folder / "course/course.csv")
    for invalid in (.3671, .368, .3001, .299):
        with pytest.raises(Invalid):
            rc.projections(plan, [invalid])


@pytest.mark.parametrize("limit", [None, True, "0.4", .299, .501, .3339])
def test_invalid_limits_never_reach_generated_files(tmp_path, limit):
    from autoracer import rc

    request = dict(vehicle="rc", map=INDOOR, localization="ndt_only", avoidance="off", speed_limit_mps=limit)
    with pytest.raises(Invalid):
        rc.materialize(request, tmp_path / "bad")
    assert not (tmp_path / "bad").exists()
