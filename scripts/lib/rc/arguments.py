"""Bind ROS launch arguments to the materialized RC session. Standard library only."""
from pathlib import Path

from autoracer.common import canonical, digest, file_hash, identifier, local, number, parse, require
from autoracer.routes import requested_speed
from autoracer.vehicles import RC_PROFILE, rc_model

ROOT = Path(__file__).resolve().parents[3]
CONFIG = ROOT / Path(RC_PROFILE).parent
G90 = CONFIG / "g90.param.yaml"
EVIDENCE = ROOT / "data/vehicle_dynamics/latest_vehicle_capabilities.json"
TEMPLATES = {
    "controller": ROOT / "src/core/autoracer_control/config/race_controller.param.yaml",
    "gate": CONFIG / "vehicle_cmd_gate.param.yaml",
    "vehicle": CONFIG / "vehicle.param.yaml",
    "vehicle_info": CONFIG / "vehicle_info.param.yaml",
}
PARAMETERS = {
    "control_param_file": "controller.param.yaml",
    "gate_param_file": "vehicle_cmd_gate.param.yaml",
    "vehicle_param_file": "vehicle.param.yaml",
    "vehicle_info_param_file": "vehicle_info.param.yaml",
}
PLANNING = ("max_lateral_accel_mps2", "departure_speed_mps", "max_accel_mps2", "max_decel_mps2",
            "command_latency_sec", "stopping_margin_m", "obstacle_stop_reserve_m")


def input_files():
    paths = dict(profile_config=ROOT / RC_PROFILE, **TEMPLATES)
    if EVIDENCE.exists() or EVIDENCE.is_symlink():
        paths["measured_dynamics"] = EVIDENCE
    for path in (*paths.values(), G90):
        local(ROOT, path.relative_to(ROOT))
    return paths


def verified_profile(path):
    require(path.resolve() == path and path.name == "resolved_profile.json", "解析清单路径无效")
    profile = parse(local(path.parent, path.name).read_bytes())
    require(profile["schema_version"] == 2 and profile["kind"] == "autoracer_rc_resolved_runtime_profile"
            and profile["checks"] and all(v is True for v in profile["checks"].values()), "运行方案校验未通过")
    expected = dict(course="course/course.csv", course_manifest="course/manifest.json",
                    controller=PARAMETERS["control_param_file"], gate=PARAMETERS["gate_param_file"],
                    vehicle=PARAMETERS["vehicle_param_file"], vehicle_info=PARAMETERS["vehicle_info_param_file"])
    if "measured_dynamics" in profile["inputs"]:
        expected["measured_dynamics"] = "course/vehicle_capabilities.json"
    require(profile["outputs"].keys() == expected.keys(), "运行方案输出不完整")
    outputs = {}
    for role, filename in expected.items():
        item = profile["outputs"][role]
        require(item["path"] == filename and file_hash(local(path.parent, filename)) == item["sha256"],
                "运行方案输出路径或摘要不一致")
        outputs[filename] = item["sha256"]
    return profile, outputs


def launch_values(output, mid, profile, mode, avoidance):
    """The five site device arguments are bound by the local operator only."""
    require(identifier(mid) and mode in ("ndt_only", "ndt_gnss_init", "ndt_gnss_fusion")
            and avoidance in ("off", "shadow", "enabled"), "地图、定位或避障选择无效")
    consumers = profile["consumers"]
    planning = consumers["planning"]
    speed = planning["maximum_speed_mps"]
    model = rc_model(local(ROOT, RC_PROFILE).read_bytes())
    requested_speed({"speed_limit_mps": speed}, model["maximum_speed_mps"], planning["departure_speed_mps"])
    require(speed == consumers["command_gate"]["maximum_speed_mps"]
            == consumers["rc_adapter"]["maximum_speed_mps"], "运行限速与消费者不一致")
    envelope = {key: planning[key] for key in PLANNING}
    envelope["steering_rate_radps"] = min(consumers[role]["maximum_steering_rate_radps"]
                                          for role in ("controller", "command_gate"))
    require(all(number(value) for value in envelope.values()), "运行包络无效")
    return dict(localization_map_path=str(ROOT / "maps" / mid), localization_mode=mode,
                avoidance_mode=avoidance, max_speed_mps=f"{speed:.3f}",
                **{key: str(value) for key, value in envelope.items()},
                course_path=str(output / "course"), g90_param_file=str(G90),
                **{key: str(output / filename) for key, filename in PARAMETERS.items()})


def verify_arguments(arguments, output, mid, profile):
    """Re-read bindings and return a checkout- and temporary-directory-independent digest."""
    output = Path(output)
    checked, _ = verified_profile(output / "resolved_profile.json")
    require(checked == profile, "本次解析清单已变化")
    values = {}
    require(isinstance(arguments, (list, tuple)), "启动参数类型无效")
    for argument in arguments:
        require(isinstance(argument, str), "启动参数类型无效")
        key, sep, value = argument.partition(":=")
        require(sep and value and key not in values and ":=" not in value, "启动参数无效或重复")
        values[key] = value
    expected = launch_values(output, mid, profile, values.get("localization_mode"), values.get("avoidance_mode"))
    require(values == expected, "启动参数与本次运行方案不一致")
    inputs = {k: dict(path=str(path), sha256=file_hash(path)) for k, path in input_files().items()}
    require(profile["inputs"] == inputs and profile["profile_config_sha256"] == inputs["profile_config"]["sha256"],
            "运行方案输入路径或摘要不一致")
    folder = ROOT / "maps" / mid
    require(folder.resolve() == folder and folder.is_dir(), "本次地图路径无效")
    normalized = dict(values, localization_map_path=mid, course_path="course",
                      g90_param_file=file_hash(G90), **PARAMETERS)
    # Only input paths contain checkout-specific prefixes. Keep all other profile
    # fields bound, including the firmware declaration and steering geometry.
    portable = dict(checked, inputs={key: value["sha256"] for key, value in inputs.items()})
    return digest(canonical(dict(arguments=normalized, profile=portable)))
