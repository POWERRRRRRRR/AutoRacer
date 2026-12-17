"""Read-only Pilot/RC provenance and vehicle qualification, never a launch path."""

import ast
import math
import re
from pathlib import Path

from .assets import inspect_assets
from .common import Invalid, canonical, digest, file_hash, local, require
from .episode import audit, checked_document
from .routes import catalog, inspect_route
from .vehicles import HOOKE, PARAM, QUALIFICATION_BLOCKERS, RC_PROFILE, hooke_model, rc_model

IMPORT_SHA256 = "828aa650227cad7889ebccfc71115067c3fd235e00d6ae136ca309dd19365dee"
PILOT = "8ab7b803c8b5e78a8ee8cecefe22f8fd0fc5197f"


def _number(key, value):
    require(re.fullmatch(r"[0-9]+(?:\.[0-9]+)?", str(value).strip()), "Hooke2 参数格式无效 " + key)
    value = float(value)
    require(0 < value < math.inf, "Hooke2 参数超出范围 " + key)
    return value


def _positive(text, key, section=None):
    """Read just the scalar shape of the local ROS parameter files, never a launch command."""
    if section:
        groups = re.findall(r"(?m)^    " + section + r": *\n((?:^      [^\n]*\n?)+)", text)
        require(len(groups) == 1, "Hooke2 门控配置缺失或重复")
        text = groups[0]
    values = re.findall(r"(?m)^ +" + key + r":[ \t]*([^#\n]*)", text)
    require(len(values) == 1, "Hooke2 参数缺失或不唯一 " + key)
    return _number(key, values[0])


def _launch_limit(root):
    source = local(root, HOOKE + "/autoracer_hooke2_bringup/launch/race.launch.py").read_text()
    try:
        tree = ast.parse(source)
    except SyntaxError:
        raise Invalid("Hooke2 启动描述无效") from None
    values = [kw.value.value for call in ast.walk(tree)
              if isinstance(call, ast.Call) and isinstance(call.func, ast.Name)
              and call.func.id == "DeclareLaunchArgument" and call.args
              and isinstance(call.args[0], ast.Constant) and call.args[0].value == "max_speed_mps"
              for kw in call.keywords if kw.arg == "default_value" and isinstance(kw.value, ast.Constant)]
    return _number("max_speed_mps", values[0]) if len(values) == 1 else None


def hooke_diagnostics(root):
    geometry = hooke_model(root)
    runtime = local(root, PARAM + "race_runtime.param.yaml").read_text()
    impl = local(root, HOOKE + "/hooke2_interface/src/hooke2_interface/hooke2_interface.cpp").read_text()
    def setting(name, expected):
        entries = re.findall(r"(?m)^ +" + name + r":[ \t]*([^#\n]+)", runtime)
        return [v.strip() for v in entries] == [expected]

    interface = local(root, PARAM + "hooke2.param.yaml").read_text()
    gate = local(root, "src/core/autoracer_safety/config/race/vehicle_cmd_gate.safe.param.yaml").read_text()
    limits = dict(interface=_positive(interface, "max_speed"), launch_default=_launch_limit(root),
                  nominal=_positive(gate, "vel_lim", "nominal"),
                  on_transition=_positive(gate, "vel_lim", "on_transition"))
    deadlines = dict(runtime_control=_positive(runtime, "control_timeout_sec") * 1000,
                     interface_command=_positive(interface, "command_timeout_ms"))
    return dict(
        template_limits_mps=limits,
        template_limits_aligned=None not in limits.values() and len(set(limits.values())) == 1,
        timeouts_ms=deadlines,
        timeout_chain_verified=False,
        wheelbase_m=geometry["wheel_base_m"],
        max_steer_rad=geometry["max_steering_tire_angle_rad"],
        chained_timeout="control_cmd_delta_time_ms > t_out > t_out" in impl,
        auto_start=not setting("auto_start", "false"),
        ndt_health_disabled=not setting("require_ndt_pose_health", "true"),
    )


def _hooke_blockers(hooke):
    blocked = ["hooke_calibration_missing", "reference_transform_unverified",
               "missing_hooke_profile_and_readback", "hooke_route_approval_missing",
               "command_timeout_chain_unverified", "ndt_health_topics_unverified",
               "control_handover_braking_unverified", "hooke_vehicle_launch_unqualified"]
    if not hooke["template_limits_aligned"]:
        blocked.append("speed_limit_templates_not_aligned")
    return blocked + [key for key in ("chained_timeout", "auto_start", "ndt_health_disabled") if hooke[key]]


def _rc_contract(root):
    raw = local(root, RC_PROFILE).read_bytes()
    model = rc_model(raw)
    commits = re.findall(rb'(?m)^  commit: "([a-f0-9]{40})"$', raw)
    require(len(commits) == 1, "RC 固件声明缺失或重复")
    return dict(profile=model["profile"], profile_sha256=model["source"], limit_rad=model["max_steering_tire_angle_rad"],
                wheelbase_m=model["wheel_base_m"],
                firmware_declared=commits[0].decode(), firmware_attested=False)


def _vehicle_gaps(root, hooke):
    """Screen only this root's live catalogue. The historical import does not select routes."""
    models = dict(rc=_rc_contract(root), hooke2=dict(
        wheelbase_m=hooke["wheelbase_m"], limit_rad=hooke["max_steer_rad"]))
    common = ["vehicle_instance_unknown", "firmware_identity_unverified",
              "carmaker_qualification_missing", "no_bench_or_field_evidence", *QUALIFICATION_BLOCKERS]
    models["rc"].update(blockers=common + ["live_parameter_readback_missing"],
                        next_checks=["核对车号、固件烧录记录和在车标定。", "按同一任务核对所有参数回读及独立停稳证据。"])
    models["hooke2"].update(blockers=common + _hooke_blockers(hooke), next_checks=[
        "核对本车参考点、轴距、转向与传感器外参，依本车最小转弯半径重做路线。",
        "为本车建立统一限速和动态包络，复核规划、控制、门控和底盘回读。",
        "分别验证指令超时与缓存撤回、定位健康、模式交接、制动和独立停稳反馈。",
    ])
    for item in models.values():
        item["minimum_radius_m"] = item["wheelbase_m"] / math.tan(item["limit_rad"])
        item["routes"] = []
    for mid in catalog(root):
        route = inspect_route(root, mid)
        for key, item in models.items():
            model = route["models"][key]
            blockers = []
            if not model["feasible"]:
                blockers.append("steering_geometry")
            if route["map_mismatches"]:
                blockers.append("map_binding_mismatch")
            elif not route["map_modes"]:
                blockers.append("no_localization_mode")
            row = dict(map=mid, peak_s_m=route["shape"]["peak_s_m"],
                       steering_margin_rad=model["max_steering_tire_angle_rad"] - model["required_rad"],
                       map_modes=route["map_modes"], blockers=blockers)
            if key == "rc":
                row["approval_profile_matches"] = route["profile_matches"]
            item["routes"].append(row)
    for item in models.values():
        if not item["routes"]:
            item["blockers"].append("local_route_assets_missing")
        elif all(row["blockers"] for row in item["routes"]):
            item["blockers"].append("no_compatible_route")
    return dict(scope="local_static_only", execution_authorized=False, **models)


def provenance(product):
    """Audit the imported source tree without a checkout, Git refs or upstream files."""
    root = Path(product)
    manifest = local(root, "migration.sha256").read_bytes()
    require(digest(manifest) == IMPORT_SHA256,
            "migration inventory changed")
    files = {}
    changed = []
    removed = []
    for line in manifest.decode().splitlines():
        expected, name = line.split("  ", 1)
        if not (root / name).exists() and not (root / name).is_symlink():
            removed.append(name)
            continue
        current = file_hash(local(root, name))
        files[name] = current
        if current != expected:
            changed.append(name)
    blocked = ["unapproved_import", "pilot_mapping_not_unique"]
    if changed or removed:
        blocked.append("source_changed_since_import")
    hooke = hooke_diagnostics(root)
    return dict(
        vehicle_gaps=_vehicle_gaps(root, hooke),
        pilot=PILOT, hooke=hooke, hooke_model_sha256=files[PARAM + "vehicle_info.param.yaml"],
        imported_from_head="8d6b5e76b57bc39a468b85bf393bb8d29e1b78c6",
        included_local_changes=True, imported_files=len(files) + len(removed), removed_since_import=removed,
        current_files_sha256=digest(canonical(files)), changed_since_import=changed,
        blockers=blocked, execution_authorized=False,
    )


def readiness(product, episode):
    meta = audit(Path(episode))
    assets = inspect_assets(episode, product)
    geo = assets["geometry"]
    hooke = hooke_diagnostics(product)
    needed = math.atan(geo["peak_curvature_per_m"] * hooke["wheelbase_m"])
    shared = [
        "carmaker_qualification_missing",
        "no_bench_or_field_evidence",
        *QUALIFICATION_BLOCKERS,
    ]
    if not assets["current_matches_snapshot"]:
        shared.append("asset_binding_changed")
    rc = shared + ["firmware_identity_unverified", "full_consumer_readback_unverified"]
    contract = _rc_contract(product)
    profile = checked_document(Path(episode), meta)["profile"]
    if meta["firmware_declared"] != contract["firmware_declared"]:
        rc.append("firmware_contract_mismatch")
    if meta["profile"] != contract["profile"] or profile.get("profile_config_sha256") != contract["profile_sha256"]:
        rc.append("recorded_profile_mismatch")
    if meta["instance"] is None:
        rc.append("vehicle_instance_unknown")
    if not geo["nominal_feasible"]:
        rc.append("steering_geometry")
    if any(assets["readbacks"].get(key) != "match" for key in ("controller", "gate", "adapter")):
        rc.append("parameter_readback_incomplete")
    if meta["use"] != "check_window":
        rc.append("no_normal_finish")
    other = shared + ["vehicle_instance_unknown", "firmware_identity_unverified", *_hooke_blockers(hooke)]
    if needed > hooke["max_steer_rad"]:
        other.append("steering_geometry")
    return dict(
        map_id=meta["map_id"],
        session_csv=assets["session_csv"],
        rc=dict(required_rad=geo["required_rad"], limit_rad=geo["limit_rad"], blockers=rc,
                current_contract=contract, historical_scalar_readbacks=assets["readbacks"]),
        hooke2=dict(required_rad=needed, limit_rad=hooke["max_steer_rad"], blockers=other,
                    template_limits_mps=hooke["template_limits_mps"], timeouts_ms=hooke["timeouts_ms"]),
        reference="historical_course_only",
        execution_authorized=False,
    )
