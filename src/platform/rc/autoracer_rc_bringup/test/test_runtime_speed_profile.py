import csv
from copy import deepcopy
import hashlib
import importlib.util
import json
import math
from pathlib import Path
import sys

import pytest
import yaml


REPOSITORY_ROOT = next(
    parent for parent in Path(__file__).resolve().parents if (parent / "dependencies").is_dir()
)
GENERATOR_PATH = REPOSITORY_ROOT / "scripts" / "autoracer_rc_speed_profile.py"
RC_CONFIG_ROOT = (
    REPOSITORY_ROOT
    / "src"
    / "platform"
    / "rc"
    / "autoracer_rc_bringup"
    / "config"
    / "rc"
)
PROFILE_CONFIG = RC_CONFIG_ROOT / "driving_profiles.yaml"
CURRENT_COURSE_DIR = REPOSITORY_ROOT / "courses" / "rc_wangu_run02_loop_eval_v1_lio"
CONTROLLER_TEMPLATE = (
    REPOSITORY_ROOT
    / "src"
    / "core"
    / "autoracer_control"
    / "config"
    / "race_controller.param.yaml"
)
GATE_TEMPLATE = RC_CONFIG_ROOT / "vehicle_cmd_gate.param.yaml"
VEHICLE_TEMPLATE = RC_CONFIG_ROOT / "vehicle.param.yaml"
VEHICLE_INFO_TEMPLATE = RC_CONFIG_ROOT / "vehicle_info.param.yaml"
CORE_PLANNING_SOURCE = REPOSITORY_ROOT / "src" / "core" / "autoracer_planning"
IMMUTABLE_COLUMNS = (
    "s",
    "x",
    "y",
    "z",
    "yaw",
    "curvature",
    "left_offset",
    "right_offset",
)
COURSE_COLUMNS = (*IMMUTABLE_COLUMNS, "target_velocity", "target_acceleration")


def _sha256(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def _load_generator():
    spec = importlib.util.spec_from_file_location(
        "autoracer_rc_speed_profile_test_module", GENERATOR_PATH
    )
    assert spec is not None
    assert spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


def _rows(path):
    with path.open("r", encoding="utf-8", newline="") as stream:
        return list(csv.DictReader(stream))


def _parameters(path):
    document = yaml.safe_load(path.read_text(encoding="utf-8"))
    for entry in document.values():
        if isinstance(entry, dict) and isinstance(entry.get("ros__parameters"), dict):
            return entry["ros__parameters"]
    raise AssertionError(f"missing ros__parameters: {path}")


def _write_feasible_course(directory):
    directory.mkdir()
    rows = []
    for index in range(7):
        rows.append(
            {
                "s": f"{float(index):.9f}",
                "x": f"{float(index):.9f}",
                "y": "0.000000000",
                "z": "0.000000000",
                "yaw": "0.000000000",
                "curvature": "0.100000000",
                "left_offset": "0.500000000",
                "right_offset": "0.500000000",
                "target_velocity": "0.000000000" if index in (0, 6) else "0.500000000",
                "target_acceleration": "0.000000000",
            }
        )
    course = directory / "course.csv"
    with course.open("w", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=COURSE_COLUMNS, lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)

    manifest = deepcopy(
        json.loads((CURRENT_COURSE_DIR / "manifest.json").read_text(encoding="utf-8"))
    )
    manifest["map_id"] = "feasible_fixture"
    manifest["map"]["id"] = "feasible_fixture"
    manifest["assets"] = {
        "course.csv": {"rows": len(rows), "sha256": _sha256(course)}
    }
    manifest["geometry"]["course_length_m"] = 6.0
    manifest["validation"]["metrics"].update(
        {
            "course_length_m": 6.0,
            "point_count": len(rows),
            "max_abs_curvature_per_m": 0.1,
            "required_max_steering_rad": math.atan(0.6 * 0.1),
        }
    )
    (directory / "manifest.json").write_text(
        json.dumps(manifest, indent=2, sort_keys=True) + "\n", encoding="utf-8"
    )
    return course


@pytest.mark.parametrize("mid, published_name, cap, lap", [
    ("rc_indoor01_run02_lio_loop_v2", "indoor_ndt_only_0.5mps", .5, False),
    ("rc_indoor01_run02_lio_loop_v2_1", "indoor_ndt_only_0.5mps", .5, False),
    ("rc_campus_long_route_v1", "wangu_asphalt_20260907", 4.3, None),
])
def test_published_route_policy_is_independent_of_active_vehicle_profile(tmp_path, mid, published_name, cap, lap):
    from autoracer.rc import materialize
    from autoracer.routes import bind_session, inspect_route

    request = dict(vehicle="rc", map=mid, localization="ndt_only", avoidance="off")
    route = inspect_route(REPOSITORY_ROOT, mid)
    expected = dict(runtime_profile=published_name, speed_upper_bound_mps=cap,
                    terminal_stop=True, stops_after_one_lap=lap)
    assert route["published_policy"] == expected
    output = tmp_path / "resolved"
    actual = materialize(request, output)["actual"]
    plan = bind_session(route, request, actual)
    assert plan["published_policy"] == expected and plan["execution_authorized"] is False
    assert plan["profile"] == "wangu_asphalt_20260907"
    assert plan["envelope"]["max_speed_mps"] == .5
    source = REPOSITORY_ROOT / "courses" / mid / "manifest.json"
    runtime = json.loads((output / "course/manifest.json").read_text())
    derivation = runtime["runtime_derivation"]
    assert _sha256(source) == route["manifest_sha256"] == derivation["source_manifest_sha256"]
    assert derivation["source_approval_decision"] == json.loads(source.read_text())["approval"]["decision"]
    assert derivation["published_policy"] == expected
    assert runtime["approval"]["terminal_stop"] is True
    assert runtime["approval"].get("stops_after_one_lap") is lap
    assert runtime["approval"]["speed_upper_bound_mps"] == cap
    assert runtime["speed_profile"]["runtime_profile"] == plan["profile"]
    with pytest.raises(ValueError, match="批准上限"):
        bind_session(dict(route, published_policy=dict(expected, speed_upper_bound_mps=.4)), request, actual)
    for override in (dict(published_policy={}), dict(execution_authorized=True)):
        with pytest.raises(ValueError, match="不能覆盖"):
            bind_session(route, request, dict(actual, **override))


@pytest.mark.parametrize("approval", [
    {"speed_upper_bound_mps": .4, "max_speed_mps": .8},
    {"max_speed_mps": .4},
    {"speed_upper_bound_mps": True},
    {"speed_upper_bound_mps": None},
    {"terminal_stop": False},
    {"stops_after_one_lap": "false"},
])
def test_declared_route_limit_and_stop_contract_gate_generation_and_projection(tmp_path, approval):
    generator = _load_generator()
    source = tmp_path / "source"
    _write_feasible_course(source)
    path = source / "manifest.json"
    data = json.loads(path.read_text())
    data["approval"].update(approval)
    path.write_text(json.dumps(data))
    output = tmp_path / "runtime"
    with pytest.raises(ValueError, match="批准|终点停车"):
        generator.generate_runtime_course(source, output, PROFILE_CONFIG)
    with pytest.raises(ValueError, match="批准|终点停车"):
        generator.project_limits(source, PROFILE_CONFIG, None, [.3])
    assert not output.exists()


def test_explicit_lower_limit_must_obey_both_approved_route_and_vehicle(tmp_path):
    generator = _load_generator()
    source = tmp_path / "source"
    _write_feasible_course(source)
    path = source / "manifest.json"
    data = json.loads(path.read_text())
    data["approval"].update(speed_upper_bound_mps=.423, stops_after_one_lap=True)
    path.write_text(json.dumps(data))
    with pytest.raises(ValueError, match="批准上限"):
        generator.generate_runtime_course(source, tmp_path / "over", PROFILE_CONFIG, speed_limit_mps=.424)
    result = generator.generate_runtime_course(source, tmp_path / "ok", PROFILE_CONFIG, speed_limit_mps=.423)
    assert result["requested_max_speed_mps"] == result["actual_max_speed_mps"] == .423
    manifest = json.loads((tmp_path / "ok/manifest.json").read_text())
    assert manifest["approval"]["stops_after_one_lap"] is True
    assert manifest["approval"]["real_vehicle_authorization"] is False


def test_active_profile_materializes_every_nominal_consumer(tmp_path):
    generator = _load_generator()
    source_dir = tmp_path / "source"
    source_course = _write_feasible_course(source_dir)
    source_hash = _sha256(source_course)
    output_root = tmp_path / "runtime-profile"

    summary = generator.materialize_runtime_profile(
        source_dir,
        output_root,
        PROFILE_CONFIG,
        CONTROLLER_TEMPLATE,
        GATE_TEMPLATE,
        VEHICLE_TEMPLATE,
        VEHICLE_INFO_TEMPLATE,
    )

    policy = generator.load_speed_policy(PROFILE_CONFIG)
    assert summary["profile_id"] == policy.profile_id
    assert summary["requested_max_speed_mps"] == policy.maximum_speed_mps
    assert summary["actual_max_speed_mps"] <= policy.maximum_speed_mps
    assert summary["source_course_sha256"] == source_hash
    assert _sha256(source_course) == source_hash
    derived = json.loads((output_root / "course/manifest.json").read_text())
    assert derived["approval"]["real_vehicle_authorization"] is False
    assert "stops_after_one_lap" not in derived["approval"]
    assert derived["runtime_derivation"]["published_policy"]["speed_upper_bound_mps"] is None

    output_rows = _rows(output_root / "course" / "course.csv")
    source_rows = _rows(source_course)
    for source_row, output_row in zip(source_rows, output_rows):
        assert {name: output_row[name] for name in IMMUTABLE_COLUMNS} == {
            name: source_row[name] for name in IMMUTABLE_COLUMNS
        }
    speeds = [float(row["target_velocity"]) for row in output_rows]
    accelerations = [float(row["target_acceleration"]) for row in output_rows]
    assert speeds[0] == speeds[-1] == 0.0
    assert max(speeds) <= policy.maximum_speed_mps + 2.0e-8
    assert max(accelerations) <= policy.max_accel_mps2 + 2.0e-8
    assert min(accelerations) >= policy.max_decel_mps2 - 2.0e-8

    # Humble rcl_yaml_param_parser rejects YAML aliases at node startup.
    for parameter_file in output_root.glob("*.param.yaml"):
        assert not any(
            isinstance(token, (yaml.tokens.AnchorToken, yaml.tokens.AliasToken))
            for token in yaml.scan(parameter_file.read_text(encoding="utf-8"))
        ), str(parameter_file)

    controller = _parameters(output_root / "controller.param.yaml")
    assert controller["max_acc"] == policy.controller_longitudinal_max_accel_mps2
    assert controller["min_acc"] == policy.controller_longitudinal_min_accel_mps2
    assert controller["mpc_acceleration_limit"] == (
        policy.controller_mpc_acceleration_limit_mps2
    )
    # The MPC internal member is not a declared ROS parameter.
    assert "acceleration_limit" not in controller
    assert controller["input_delay"] == policy.controller_steering_input_delay_sec
    assert controller["vehicle_model_steer_tau"] == (
        policy.controller_steering_time_constant_sec
    )
    assert controller["max_jerk"] == policy.controller_longitudinal_max_jerk_mps3
    assert controller["min_jerk"] == policy.controller_longitudinal_min_jerk_mps3
    assert controller["max_acc_cmd_diff"] == (
        policy.controller_maximum_acceleration_command_rate_mps3
    )
    assert controller["delay_compensation_time"] == (
        policy.controller_longitudinal_delay_compensation_sec
    )
    assert all(
        math.isclose(math.radians(value), policy.controller_maximum_steering_rate_radps)
        for value in controller["steer_rate_lim_dps_list_by_velocity"]
    )

    gate = _parameters(output_root / "vehicle_cmd_gate.param.yaml")
    for mode in (gate["nominal"], gate["on_transition"]):
        assert mode["vel_lim"] == policy.maximum_speed_mps
        assert mode["reference_speed_points"] == [0.0, policy.maximum_speed_mps]
        assert mode["steer_cmd_lim"] == [
            policy.max_steering_tire_angle_rad,
            policy.max_steering_tire_angle_rad,
        ]
        assert mode["lat_acc_lim_for_steer_cmd"] == [
            policy.gate_maximum_lateral_accel_mps2,
            policy.gate_maximum_lateral_accel_mps2,
        ]
        assert mode["steer_rate_lim_for_steer_cmd"] == [
            policy.gate_maximum_steering_rate_radps,
            policy.gate_maximum_steering_rate_radps,
        ]
        assert mode["lon_acc_lim_for_lon_vel"] == [
            policy.gate_maximum_longitudinal_accel_mps2,
            policy.gate_maximum_longitudinal_accel_mps2,
        ]
        assert mode["lon_jerk_lim_for_lon_acc"] == [
            policy.gate_maximum_longitudinal_jerk_mps3,
            policy.gate_maximum_longitudinal_jerk_mps3,
        ]
        assert mode["lat_jerk_lim_for_steer_cmd"] == [
            policy.gate_maximum_lateral_jerk_mps3,
            policy.gate_maximum_lateral_jerk_mps3,
        ]
        assert mode["lat_jerk_lim_for_steer_rate"] == (
            policy.gate_maximum_lateral_jerk_for_steering_rate_mps3
        )

    vehicle = _parameters(output_root / "vehicle.param.yaml")
    vehicle_info = _parameters(output_root / "vehicle_info.param.yaml")
    assert vehicle["maximum_command_speed_mps"] == policy.maximum_speed_mps
    assert vehicle["maximum_reverse_command_speed_mps"] == min(
        policy.maximum_speed_mps, policy.firmware_maximum_reverse_speed_mps
    )
    assert vehicle["max_steering_tire_angle_rad"] == (
        policy.max_steering_tire_angle_rad
    )
    for removed_runtime_calibration in (
        "firmware_steering_full_scale_rad",
        "positive_effective_full_scale_steering_rad",
        "negative_effective_full_scale_steering_rad",
        "wheel_base_m",
    ):
        assert removed_runtime_calibration not in vehicle
    assert vehicle_info["max_steer_angle"] == policy.max_steering_tire_angle_rad
    assert vehicle_info["wheel_base"] == policy.wheel_base_m

    resolved = json.loads(
        (output_root / "resolved_profile.json").read_text(encoding="utf-8")
    )
    assert all(resolved["checks"].values())
    assert resolved["consumers"]["planning"]["stopping_margin_m"] == policy.stopping_margin_m
    assert resolved["consumers"]["planning"]["obstacle_stop_reserve_m"] == policy.obstacle_stop_reserve_m
    assert policy.stopping_margin_m == 5.0 and policy.obstacle_stop_reserve_m == .30
    assert resolved["firmware_contract"]["commit"] == generator.EXPECTED_FIRMWARE_BASELINE
    assert resolved["consumers"]["planning"]["maximum_speed_mps"] == (
        policy.maximum_speed_mps
    )
    assert resolved["consumers"]["planning"]["departure_speed_mps"] == (
        policy.departure_speed_mps
    )
    assert resolved["consumers"]["command_gate"]["maximum_speed_mps"] == (
        policy.maximum_speed_mps
    )
    assert resolved["vehicle_calibration"] == {
        "wheel_base_m": policy.wheel_base_m,
        "max_steering_tire_angle_rad": policy.max_steering_tire_angle_rad,
    }
    dynamic = resolved["demonstrated_capability"]["dynamic_steering_evidence"]
    assert dynamic["positive_left_equivalent_steering_rad"] == pytest.approx(0.237)
    assert dynamic["negative_right_equivalent_steering_rad"] == pytest.approx(0.227)
    assert dynamic["use"].startswith("diagnostic evidence only")
    assert "curvature_speed_caps" not in resolved["consumers"]["planning"]

    sys.path.insert(0, str(CORE_PLANNING_SOURCE))
    try:
        from autoracer_planning.fixed_course import load_course_asset

        manifest, samples = load_course_asset(output_root / "course")
    finally:
        sys.path.pop(0)
    assert manifest["publication_status"] == "SESSION_DERIVED"
    assert manifest["runtime_derivation"]["profile_id"] == policy.profile_id
    assert len(samples) == len(source_rows)


def test_current_published_route_uses_vehicle_lateral_acceleration_envelope(tmp_path):
    generator = _load_generator()
    output_root = tmp_path / "current-route"
    summary = generator.materialize_runtime_profile(
        CURRENT_COURSE_DIR,
        output_root,
        PROFILE_CONFIG,
        CONTROLLER_TEMPLATE,
        GATE_TEMPLATE,
        VEHICLE_TEMPLATE,
        VEHICLE_INFO_TEMPLATE,
    )
    geometry = summary["geometry"]
    policy = generator.load_speed_policy(PROFILE_CONFIG)
    source_curvature = max(abs(float(row["curvature"])) for row in _rows(CURRENT_COURSE_DIR / "course.csv"))
    assert geometry["required_maximum_steering_rad"] == pytest.approx(
        math.atan(policy.wheel_base_m * source_curvature), abs=1.0e-9
    )
    assert geometry["nominal_max_steering_rad"] == pytest.approx(0.349)
    assert geometry["required_maximum_steering_rad"] < geometry[
        "nominal_max_steering_rad"
    ]
    assert summary["requested_max_speed_mps"] == pytest.approx(policy.maximum_speed_mps)
    assert summary["minimum_curve_speed_mps"] == pytest.approx(
        min(policy.maximum_speed_mps,
            math.sqrt(policy.max_lateral_accel_mps2 / source_curvature))
    )
    assert output_root.is_dir()


def test_measurement_file_changes_speed_profile_and_is_snapshotted(tmp_path):
    generator = _load_generator()
    source_dir = tmp_path / "source"
    _write_feasible_course(source_dir)
    capabilities = tmp_path / "capabilities.json"
    capabilities.write_text(json.dumps({
        "schema_version": 2, "kind": "measured_ggv", "status": "USABLE_WITHIN_COVERAGE",
        "planning_fraction": 0.8, "planning_max_speed_mps": 1,
        "quality": dict(imu_orientation_valid_fraction=1, imu_plausible_fraction=1, ntrip_rtcm_fresh_fraction=1),
        "source_episode": {"firmware_baseline": generator.EXPECTED_FIRMWARE_BASELINE,
            "profile_id": generator.load_speed_policy(PROFILE_CONFIG).profile_id,
            "surface": generator.load_speed_policy(PROFILE_CONFIG).surface,
            "session_id": "synthetic", "raw_sha256_manifest": "synthetic-test-only"},
        "speed_bins": [dict(speed_min_mps=0.0, speed_max_mps=1.0,
                            complete=True, points=[[0.5, ax, ay]
                                for ax in (0.25, -0.2) for ay in (-0.5, 0, 0.5)])],
    }))
    output = tmp_path / "runtime"
    result = generator.materialize_runtime_profile(
        source_dir, output, PROFILE_CONFIG, CONTROLLER_TEMPLATE, GATE_TEMPLATE,
        VEHICLE_TEMPLATE, VEHICLE_INFO_TEMPLATE, capabilities,
    )
    assert result["actual_max_speed_mps"] <= 1
    assert result["max_target_acceleration_mps2"] <= 0.25 + 1e-8
    assert result["min_target_acceleration_mps2"] >= -0.2 - 1e-8
    assert (output / "course/vehicle_capabilities.json").read_bytes() == capabilities.read_bytes()
    resolved = json.loads((output / "resolved_profile.json").read_text())
    assert resolved["inputs"]["measured_dynamics"]["sha256"] == _sha256(capabilities)
    assert resolved["outputs"]["measured_dynamics"]["sha256"] == _sha256(capabilities)
    reduced = json.loads(capabilities.read_text())
    reduced["planning_max_speed_mps"] = reduced["speed_bins"][0]["speed_max_mps"] = .4
    for point in reduced["speed_bins"][0]["points"]:
        point[0] = .35
    capabilities.write_text(json.dumps(reduced))
    with pytest.raises(ValueError, match="限速超出"):
        generator.generate_runtime_course(source_dir, tmp_path / "unsupported", PROFILE_CONFIG,
                                          capabilities_file=capabilities, speed_limit_mps=.401)
    result = generator.generate_runtime_course(source_dir, tmp_path / "covered", PROFILE_CONFIG,
                                               capabilities_file=capabilities, speed_limit_mps=.4)
    assert result["actual_max_speed_mps"] <= .4


def test_ggv_priority_replaces_old_scalar_but_preserves_consumer_bounds(tmp_path):
    generator = _load_generator()
    source = tmp_path / "source"
    _write_feasible_course(source)
    document = yaml.safe_load(PROFILE_CONFIG.read_text())
    # Exercise acceleration precedence at sufficient synthetic speed even when
    # the operator has selected a slower live validation ceiling.
    document["profiles"][document["active_profile_id"]]["operating"]["maximum_speed_mps"] = 4.3
    document["profiles"][document["active_profile_id"]]["operating"]["max_accel_mps2"] = 1.5
    fixture_config = tmp_path / "profile.yaml"
    fixture_config.write_text(yaml.safe_dump(document))
    policy = generator.load_speed_policy(fixture_config)
    capability = dict(schema_version=2, kind="measured_ggv", status="USABLE_WITHIN_COVERAGE",
        planning_fraction=0.8, planning_max_speed_mps=4.5,
        quality=dict(imu_orientation_valid_fraction=1, imu_plausible_fraction=1, ntrip_rtcm_fresh_fraction=1),
        source_episode=dict(firmware_baseline=policy.firmware_commit, profile_id=policy.profile_id,
            surface=policy.surface, session_id="synthetic", raw_sha256_manifest="synthetic-test-only"),
        speed_bins=[dict(speed_min_mps=i*.5, speed_max_mps=(i+1)*.5, complete=True,
            points=[[i*.5+.25, ax, k*(i*.5+.25)**2] for ax in (2.5, -1.2) for k in (-1, 0, 1)])
            for i in range(9)])
    path = tmp_path / "ggv.json"
    path.write_text(json.dumps(capability))
    result = generator.materialize_runtime_profile(source, tmp_path / "ggv-runtime", fixture_config,
        CONTROLLER_TEMPLATE, GATE_TEMPLATE, VEHICLE_TEMPLATE, VEHICLE_INFO_TEMPLATE, path)
    assert result["max_target_acceleration_mps2"] > policy.max_accel_mps2
    assert result["max_target_acceleration_mps2"] <= policy.controller_longitudinal_max_accel_mps2
    resolved = json.loads((tmp_path / "ggv-runtime/resolved_profile.json").read_text())
    assert resolved["consumers"]["planning"]["limit_source"] == "measured_ggv"
    assert resolved["consumers"]["planning"]["max_accel_mps2"] == 2.5
    for key in ("firmware_baseline", "profile_id", "surface"):
        damaged = deepcopy(capability)
        damaged["source_episode"][key] = "wrong"
        path.write_text(json.dumps(damaged))
        with pytest.raises(ValueError, match="differs"):
            generator.generate_runtime_course(source, tmp_path / key, PROFILE_CONFIG, capabilities_file=path)
    for status in ("RECORDING_IN_PROGRESS", "ANALYSIS_FAILED", "INSUFFICIENT_COVERAGE"):
        path.write_text(json.dumps(dict(capability, status=status)))
        with pytest.raises(ValueError, match="unusable"):
            generator.generate_runtime_course(source, tmp_path / status, PROFILE_CONFIG, capabilities_file=path)
    damaged = deepcopy(capability)
    damaged["quality"]["imu_orientation_valid_fraction"] = 0.1
    path.write_text(json.dumps(damaged))
    with pytest.raises(ValueError, match="quality"):
        generator.generate_runtime_course(source, tmp_path / "bad-quality", PROFILE_CONFIG, capabilities_file=path)
    damaged = deepcopy(capability)
    for row in damaged["speed_bins"]:
        for point in row["points"]:
            point[1] *= 0.001
    path.write_text(json.dumps(damaged))
    with pytest.raises(ValueError, match="firmware minimum"):
        generator.generate_runtime_course(source, tmp_path / "too-slow", PROFILE_CONFIG, capabilities_file=path)


def test_latest_publication_invalidates_old_evidence_before_recording(tmp_path):
    import subprocess
    entry = (REPOSITORY_ROOT / "scripts/autoracer_rc_vehicle_dynamics.sh").read_text()
    function = entry.split("publish_latest_capabilities() {", 1)[1].split("\n}\n", 1)[0]
    campaign = tmp_path / "campaign"
    episode = campaign / "episode"
    episode.mkdir(parents=True)
    current = campaign / "latest_vehicle_capabilities.json"
    current.write_text('{"old":true}')
    (episode / "vehicle_capabilities.json").write_text('{"new":true}')
    for state in ("RECORDING_IN_PROGRESS", "ANALYSIS_FAILED", "RECORDING_FAULT", "COMPLETE"):
        script = 'publish_latest_capabilities() {' + function + '\n}\npublish_latest_capabilities "$1"'
        subprocess.run(["bash", "-c", script, "test", state], check=True,
            env={"PATH": "/usr/bin:/bin", "MODE": "vehicle_dynamics",
                 "CAMPAIGN_ROOT": str(campaign), "SESSION_DIR": str(episode)})
        value = json.loads(current.read_text())
        assert value == {"new": True} if state == "COMPLETE" else value["status"] == state
    assert entry.index("publish_latest_capabilities RECORDING_IN_PROGRESS") < entry.index('start_owned "recorder"')


def test_profile_rejects_hidden_tighter_gate_and_unapproved_override(tmp_path):
    generator = _load_generator()
    document = yaml.safe_load(PROFILE_CONFIG.read_text(encoding="utf-8"))
    active = document["active_profile_id"]
    document["profiles"][active]["command_gate"][
        "maximum_lateral_accel_mps2"
    ] = 0.5
    invalid = tmp_path / "invalid.yaml"
    invalid.write_text(yaml.safe_dump(document), encoding="utf-8")
    with pytest.raises(ValueError, match="command gate is tighter"):
        generator.load_speed_policy(invalid)
    with pytest.raises(ValueError, match="active_profile_id"):
        generator.load_speed_policy(PROFILE_CONFIG, "another_profile")

    document = yaml.safe_load(PROFILE_CONFIG.read_text(encoding="utf-8"))
    active = document["active_profile_id"]
    document["profiles"][active]["command_gate"][
        "maximum_longitudinal_jerk_mps3"
    ] = 1.0
    invalid_jerk = tmp_path / "invalid-jerk.yaml"
    invalid_jerk.write_text(yaml.safe_dump(document), encoding="utf-8")
    with pytest.raises(ValueError, match="gate jerk is tighter"):
        generator.load_speed_policy(invalid_jerk)

    document = yaml.safe_load(PROFILE_CONFIG.read_text(encoding="utf-8"))
    document["firmware_contract"]["commit"] = "0" * 40
    invalid_firmware = tmp_path / "invalid-firmware.yaml"
    invalid_firmware.write_text(yaml.safe_dump(document), encoding="utf-8")
    with pytest.raises(ValueError, match="locked RC baseline"):
        generator.load_speed_policy(invalid_firmware)

    document = yaml.safe_load(PROFILE_CONFIG.read_text(encoding="utf-8"))
    active = document["active_profile_id"]
    document["profiles"][active]["operating"]["curvature_speed_caps"] = [
        {"minimum_abs_curvature_per_m": 0.35, "maximum_speed_mps": 1.0}
    ]
    invalid_caps = tmp_path / "invalid-caps.yaml"
    invalid_caps.write_text(yaml.safe_dump(document), encoding="utf-8")
    with pytest.raises(ValueError, match="course-specific curvature speed caps"):
        generator.load_speed_policy(invalid_caps)

    document = yaml.safe_load(PROFILE_CONFIG.read_text(encoding="utf-8"))
    document["vehicle_calibration"]["max_steering_tire_angle_rad"] = 0.237
    invalid_steering = tmp_path / "invalid-steering.yaml"
    invalid_steering.write_text(yaml.safe_dump(document), encoding="utf-8")
    with pytest.raises(ValueError, match="nominal tire-angle limit"):
        generator.load_speed_policy(invalid_steering)


def test_materializer_refuses_existing_output(tmp_path):
    generator = _load_generator()
    source_dir = tmp_path / "source"
    _write_feasible_course(source_dir)
    output_root = tmp_path / "runtime-profile"
    output_root.mkdir()
    with pytest.raises(FileExistsError):
        generator.materialize_runtime_profile(
            source_dir,
            output_root,
            PROFILE_CONFIG,
            CONTROLLER_TEMPLATE,
            GATE_TEMPLATE,
            VEHICLE_TEMPLATE,
            VEHICLE_INFO_TEMPLATE,
        )


def _open_episode_fixture(generator, tmp_path, monkeypatch):
    product = tmp_path / "workspace/renamed-product"
    monkeypatch.setattr(generator, "__file__", str(product / "scripts/autoracer_rc_speed_profile.py"))
    episode = product / "data/episodes/fixture"
    (episode / "session").mkdir(parents=True)
    (episode / "manifests").mkdir()
    manifest = {
        "kind": "fixed_route_episode", "episode_id": episode.name,
        "status": "OPEN", "product": {"root": str(product)},
    }
    (episode / "manifests/session_manifest.json").write_text(json.dumps(manifest))
    return product, episode, manifest


def test_materializer_accepts_open_episode_session(tmp_path, monkeypatch):
    generator = _load_generator()
    _, episode, _ = _open_episode_fixture(generator, tmp_path, monkeypatch)
    output = episode / "session/1-runtime-profile"
    assert generator._is_open_episode_session_output(output)
    assert generator._is_open_episode_session_output(episode / "session/.1-runtime-profile.stage/course")
    source_hash = _sha256(CURRENT_COURSE_DIR / "course.csv")
    summary = generator.materialize_runtime_profile(
        CURRENT_COURSE_DIR, output, PROFILE_CONFIG, CONTROLLER_TEMPLATE,
        GATE_TEMPLATE, VEHICLE_TEMPLATE, VEHICLE_INFO_TEMPLATE,
    )
    assert (output / "course/course.csv").is_file()
    resolved = json.loads((output / "resolved_profile.json").read_text())
    for item in resolved["outputs"].values():
        assert _sha256(output / item["path"]) == item["sha256"]
    assert _sha256(CURRENT_COURSE_DIR / "course.csv") == source_hash
    assert summary["requested_max_speed_mps"] == generator.load_speed_policy(PROFILE_CONFIG).maximum_speed_mps
    with pytest.raises(FileExistsError):
        generator._validate_output_path(CURRENT_COURSE_DIR, output)
    with pytest.raises(ValueError, match="source course"):
        generator._validate_output_path(CURRENT_COURSE_DIR, CURRENT_COURSE_DIR / "generated")


@pytest.mark.parametrize("damage", [
    "missing_manifest", "invalid_json", "wrong_kind", "wrong_episode",
    "sealed", "wrong_product", "raw_directory", "session_root", "symlink_escape",
])
def test_persistent_output_requires_own_open_episode_session(tmp_path, monkeypatch, damage):
    generator = _load_generator()
    _, episode, manifest = _open_episode_fixture(generator, tmp_path, monkeypatch)
    output = episode / "session/1-runtime-profile"
    path = episode / "manifests/session_manifest.json"
    if damage == "missing_manifest":
        path.unlink()
    elif damage == "invalid_json":
        path.write_text("{")
    elif damage == "wrong_kind":
        manifest["kind"] = "other"
    elif damage == "wrong_episode":
        manifest["episode_id"] = "other"
    elif damage == "sealed":
        manifest["status"] = "SEALED"
    elif damage == "wrong_product":
        manifest["product"]["root"] = str(tmp_path / "unrelated")
    elif damage == "raw_directory":
        output = episode / "raw/1-runtime-profile"
    elif damage == "session_root":
        output = episode / "session"
    elif damage == "symlink_escape":
        link = episode / "session/outside"
        link.symlink_to(tmp_path / "outside", target_is_directory=True)
        output = link / "1-runtime-profile"
    if damage not in ("missing_manifest", "invalid_json"):
        path.write_text(json.dumps(manifest))
    assert not generator._is_open_episode_session_output(output)


def test_persistent_output_rejects_arbitrary_paths_and_keeps_tmp(tmp_path):
    generator = _load_generator()
    generator._validate_output_path(CURRENT_COURSE_DIR, tmp_path / "profile")
    for output in [
        Path("/tmp"),
        REPOSITORY_ROOT / "courses/accidental-profile-output",
        REPOSITORY_ROOT / "maps/accidental-profile-output",
        REPOSITORY_ROOT / "data/session/invalid-output",
    ]:
        with pytest.raises(ValueError, match="may only"):
            generator._validate_output_path(CURRENT_COURSE_DIR, output)
