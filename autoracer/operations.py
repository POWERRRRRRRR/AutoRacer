"""Shared operator choices. This module only resolves inputs and never starts a driver."""
from pathlib import Path

from . import plan5
from .common import canonical, digest, file_hash, local, parse, require
from .routes import MODES, bind_session, catalog, inspect_route
from .source import ROOT, index
from .vehicles import route_models, vehicle_specs

LOCALIZATION = dict(zip(MODES, ("NDT 手动初始化", "RTK 初始化 + NDT", "RTK 与 NDT 融合")))
AVOIDANCE = {"off": "关闭", "shadow": "观察", "enabled": "启用"}
RC_MAINTENANCE = (
    ("检查 LiDAR 数据", "check lidar"),
    ("检查 IMU 数据", "check imu"),
    ("检查 G90 数据", "check g90"),
    ("检查底盘串口数据", "check chassis"),
    ("检查全部设备", "check devices"),
    ("录制建图数据", "record mapping"),
    ("车辆动力学测量", "record vehicle_dynamics"),
    ("遥控建模采集", "record manual_model"),
    ("GNSS–NDT 场测", "field-test stage1"),
    ("GNSS 退化建图采集", "record mapping_degraded"),
)


def fingerprint(value):
    return digest(canonical(value))


def system_state(product=ROOT):
    root = Path(product).resolve()
    require(root == ROOT, "仅检查本仓安装")
    models = route_models(root)
    vehicles = {}
    for key, spec in vehicle_specs().items():
        missing = [p for p in spec.packages if not (root / spec.install / p / "share" / p / "package.xml").is_file()]
        vehicles[key] = dict(label=spec.label, missing_packages=missing, model=models[key],
                             field_authorized=False)
    return dict(source_sha256=fingerprint(index(root)), vehicles=vehicles, maps=catalog(root),
                localization=LOCALIZATION, avoidance=AVOIDANCE,
                simulation=dict(bundle=plan5.BUNDLE, assets=plan5.ASSETS_SHA,
                                choices=plan5.CHOICES, profiles=plan5.PROFILES),
                execution_authorized=False)


def field_options(root, vehicle, mid):
    spec = vehicle_specs().get(vehicle)
    require(spec is not None, "未知底盘")
    route = inspect_route(root, mid)
    options = route_options(route, vehicle, mid, root)
    if spec.profiles is not None:
        limit = route["published_policy"]["speed_upper_bound_mps"]
        options["profile"] = spec.available_profiles(route["models"][vehicle], limit)
        if not options["profile"]:
            options["blockers"].append("没有适用于此路线的性能配置")
    return options


def route_options(route, vehicle, mid, root=ROOT):
    spec = vehicle_specs().get(vehicle)
    require(spec is not None and vehicle in route["models"], "未知底盘")
    model = route["models"][vehicle]
    blockers = []
    if route["map_mismatches"]:
        blockers.append("地图或路线文件已变更")
    if not model["feasible"]:
        blockers.append(f"转角需 {model['required_rad']:.3f}，上限 {model['max_steering_tire_angle_rad']:.3f} rad")
    if spec.blocker:
        blockers.append(spec.blocker)
    # This is an early exclusion only. The product validator checks the full calibration and grid.
    contract = Path(root) / "maps" / mid / "indoor_perception.json"
    bound = (spec.indoor_perception and contract.is_file() and not contract.is_symlink()
             and route.get("perception_contract_sha256") == file_hash(contract))
    choices = list(AVOIDANCE) if bound else ["off"]
    return dict(map=mid, vehicle=vehicle, localization=route["map_modes"], blockers=blockers,
                avoidance=choices, avoidance_note="" if len(choices) > 1 else "缺少匹配的避障配置或标定",
                execution_authorized=False)


def inventory(root=ROOT):
    """Screen every map once, without treating a nominal fit as an approved session."""
    state = system_state(root)
    rows = []
    for mid in state["maps"]:
        route = inspect_route(root, mid)
        for key in state["vehicles"]:
            options = route_options(route, key, mid, root)
            rows.append(dict(**options, required_rad=route["models"][key]["required_rad"],
                             profile_matches=route["profile_matches"],
                             manifest_sha256=route["manifest_sha256"]))
    return dict(**state, routes=rows, tm99=coverage(Path(root) / "dist/tm99"))


def coverage(folder, runs=None):
    """Keep attempts, substituted-body diagnostics and formal qualification distinct."""
    from .tm99 import CHECKS, dashboard
    if runs is None:
        runs = dashboard(folder)["runs"]
    reports, tickets = [], set()
    for run in runs:
        job = run.get("managed")
        if not job or job["launcher"] != plan5.BUNDLE:
            continue
        require(job["ticket"] not in tickets, "仿真任务重复")
        tickets.add(job["ticket"])
        raw = parse(local(folder, run["session"] + ".json").read_bytes())
        claimed = raw.pop("snapshot_sha256")
        require(claimed == run["sha256"] == fingerprint(raw)
                and raw["fixed_assets_sha256"] == plan5.ASSETS_SHA
                and raw["road_extents_sha256"] == plan5.ROAD_SHA
                and raw["managed"] == job, "仿真输入与当前部署不匹配")
        reports.append(diagnostic(run, raw["checked"], len(CHECKS)))
    return dict(launcher=plan5.BUNDLE, reports=reports, other_versions_or_unmanaged=len(runs)-len(reports),
                diagnostic_only=True, robustness_verified=False, execution_authorized=False)


def contract_thresholds():
    """Read the pinned evaluator's literals without loading the simulator or executing its code."""
    from .tm99 import THRESHOLDS
    # Offline report readers must also work on a vehicle without the simulator.
    values = {
        "route_end_tolerance_m": 5.0,
        "minimum_physical_road_margin_m": 0.2,
        "course_tracking_cross_track_p95_m": 0.5,
        "heading_error_p95_deg": 3.0,
        "course_tracking_heading_error_max_deg": 8.0,
        "speed_overshoot_allowance_mps": 0.5,
        "steady_speed_error_p95_mps": 0.5,
        "steady_speed_error_max_mps": 1.0,
        "control_apply_age_p95_sec": 0.05,
        "control_apply_age_max_sec": 0.1,
        "localization_xy_max_m": 2.0,
        "localization_xy_p95_m": 1.0,
        "localization_xy_p99_m": 1.5,
        "localization_yaw_p95_deg": 1.5,
        "localization_matched_ratio": 0.995,
        "localization_first_output_delay_sec": 25.0,
        "localization_max_output_gap_sec": 0.5,
        "raw_control_rate_hz": 30.0,
        "final_control_rate_hz": 30.0,
        "trajectory_rate_hz": 9.0,
        "localization_rate_hz": 45.0,
        "vehicle_status_rate_hz": 18.0,
        "raw_control_max_gap_sec": 0.2,
        "final_control_max_gap_sec": 0.2,
        "trajectory_max_gap_sec": 0.35,
        "sim_to_wall_ratio_min": 0.9,
        "sim_to_wall_ratio_max": 1.1
    }
    require(fingerprint(values) == THRESHOLDS, "天门山阈值版本不匹配")
    return values


def diagnostic(run, checked, total):
    thresholds = contract_thresholds()
    failures = run["failed_checks"]
    require(type(checked) is int and 0 <= len(failures) <= checked <= total
            and len(set(failures)) == len(failures), "仿真判据计数不一致")
    job = run["managed"]
    full = job["config"]["scope"] == "full"
    complete = (full and run["progress_m"] >= run["course_m"] - thresholds["route_end_tolerance_m"]
                and run["stopped"] is True
                and checked == total and run["contract"] != "absent")
    passed = (complete and job["exit"] == 0 and job["status"] == "passed"
              and run["runtime"] == run["contract"] == "PASS" and not run["failed_checks"]
              and not run["faults"])
    outcome = ("smoke" if not full else "incomplete" if not complete else "passed" if passed else "rejected")
    metrics = run["metrics"]
    # Positive deltas are remaining headroom, negative values are deficits. Never replace contract checks.
    limits = {
        "heading_p95_deg": ("heading_error_p95", thresholds["heading_error_p95_deg"]),
        "physical_margin_m": ("physical_road_margin", thresholds["minimum_physical_road_margin_m"]),
        "steady_speed_max_mps": ("steady_speed_error_max", thresholds["steady_speed_error_max_mps"]),
        "tracking_heading_max_deg": ("course_tracking_heading_error_max",
                                     thresholds["course_tracking_heading_error_max_deg"]),
        "speed_peak_mps": ("speed_bounded", plan5.LIMITS[job["config"]["profile"]]
                           + thresholds["speed_overshoot_allowance_mps"]),
        "localization_p95_m": ("localization_xy_p95", thresholds["localization_xy_p95_m"]),
        "tracking_p95_m": ("course_tracking_cross_track_p95", thresholds["course_tracking_cross_track_p95_m"]),
        "apply_age_p95_s": ("control_apply_age_p95", thresholds["control_apply_age_p95_sec"]),
    }
    headroom = {}
    for key, (check, bound) in limits.items():
        if not complete or metrics.get(key) is None:
            continue
        delta = metrics[key] - bound if key == "physical_margin_m" else bound - metrics[key]
        require((delta < 0) == (check in run["failed_checks"]), "仿真判据与实际测量值不一致")
        headroom[key] = delta
    require(not passed or len(headroom) == len(limits), "仿真通过记录缺少量化证据")
    clearance = run.get("clearance")
    if clearance is not None:
        require(metrics.get("physical_margin_m") is not None
                and abs(clearance["margin_m"] - metrics["physical_margin_m"]) < 1e-6
                and abs(clearance["extent_m"] - clearance["half_width_m"] - clearance["heading_sweep_m"]
                        - clearance["toward_edge_m"] - clearance["margin_m"]) < 1e-6, "道路余量与分解不一致")
    return dict(session=run["session"], config=job["config"], outcome=outcome, checked=checked,
                total=total, passed_checks=checked-len(failures) if complete else None,
                failed_checks=failures, headroom=headroom, course_m=run["course_m"],
                stopped=run["stopped"], faults=run["faults"], proxy_body=run.get("proxy"),
                measured={key: metrics.get(key) for key in limits},
                extrema_m=run.get("extrema_m", {}), clearance=clearance,
                limits={key: limits[key][1] for key in headroom},
                progress_m=run["progress_m"], sha256=run["sha256"])


def review(root, selection):
    from .mission import resolve
    require(isinstance(selection, dict) and "environment" not in selection, "车辆方案请求无效")
    return resolve(dict(environment="vehicle", **selection), root)


def match_session(root, selection, actual, expected):
    """Bind the second materialization to the reviewed request and source identity."""
    from .mission import vehicle_plan
    route = inspect_route(root, selection["map"])
    complete = vehicle_plan(root, selection, bind_session(route, selection, actual))
    require(complete["plan_sha256"] == expected, "本次运行参数与预览不一致")
    return complete


def simulation_plan(config):
    from .mission import resolve
    require(plan5.valid(config), "仿真配置无效")
    return resolve(dict(environment="carmaker", **config))
