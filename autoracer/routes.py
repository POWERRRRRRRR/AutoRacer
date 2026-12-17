"""Static route screening against local product inputs. No ROS or vehicle commands."""
from pathlib import Path
import csv
import math

from .assets import geometry, LEGACY_RELEASE
from .common import digest, file_hash, identifier, local, number, parse, require
from .vehicles import QUALIFICATION_BLOCKERS, route_models

INDOOR_V2 = "3536c9fc7093be93c1b1ba58102a8fd5dbb934a19c170a3501c53c92dd89e377"
MODES = ("ndt_only", "ndt_gnss_init", "ndt_gnss_fusion")


def catalog(product):
    root = Path(product)
    if any((root / k).is_symlink() for k in ("maps", "courses")):
        return []
    return sorted(p.name for p in (root / "courses").glob("*")
                  if identifier(p.name) and not p.is_symlink() and (p / "manifest.json").is_file()
                  and not (root / "maps" / p.name).is_symlink()
                  and (root / "maps" / p.name / "input_contract.json").is_file())


def compatible_modes(course, contract, projector):
    modes = set(MODES)
    for declaration in (course, contract):
        allowed = declaration.get("allowed_localization_modes", list(MODES))
        require(isinstance(allowed, list) and all(k in MODES for k in allowed),
                "unknown localization mode")
        modes.intersection_update(allowed)
    if projector != "projector_type: LocalCartesianUTM" or contract.get("no_gnss_runtime"):
        modes.intersection_update(["ndt_only"])
    return [k for k in MODES if k in modes]


def published_policy(course):
    """Keep route approval separate from the current vehicle's operating profile."""
    require(course.get("publication_status") == "PUBLISHED", "需要正式发布的路线")
    approval = course.get("approval", {})
    speed = course.get("speed_profile", {})
    checks = course.get("validation", {}).get("checks", {})
    require(all(isinstance(item, dict) for item in (approval, speed, checks)), "路线发布策略无效")
    profile = speed.get("runtime_profile")
    require(profile is None or identifier(profile), "路线发布方案名称无效")
    # A target velocity in the CSV or a nominal profile peak does not grant
    # permission to run at that speed. Only explicit approval fields set a cap.
    limits = [approval[key] for key in ("speed_upper_bound_mps", "max_speed_mps") if key in approval]
    require(all(number(value) and value > 0 for value in limits), "路线批准限速无效")
    require(checks.get("terminal_stop") is True and approval.get("terminal_stop", True) is True,
            "固定路线必须通过终点停车校验")
    for key in ("stops_after_one_lap", "real_vehicle_authorization"):
        require(key not in approval or type(approval[key]) is bool, "路线批准字段无效")
    return dict(runtime_profile=profile, speed_upper_bound_mps=min(limits, default=None),
                terminal_stop=checks["terminal_stop"], stops_after_one_lap=approval.get("stops_after_one_lap"))


def check_published_limit(policy, maximum):
    limit = policy["speed_upper_bound_mps"]
    require(number(maximum) and maximum > 0 and (limit is None or maximum <= limit),
            "运行限速超过路线批准上限")


def requested_speed(selection, maximum, departure=0.):
    """Use the same millimetre-per-second precision as the RC launch and wire format."""
    value = selection.get("speed_limit_mps", maximum)
    require(number(maximum) and number(departure) and type(value) in (int, float)
            and 0 < value <= maximum and value >= departure, "限速超出可用范围")
    require(value == round(value, 3), "限速步进为 0.001 m/s")
    return float(value)


def outline(path, max_points=700):
    with path.open(encoding="utf-8", newline="") as stream:
        rows = [(float(r["s"]), float(r["x"]), float(r["y"]), abs(float(r["curvature"])))
                for r in csv.DictReader(stream)]
    peak = max(range(len(rows)), key=lambda i: rows[i][3])
    stride = math.ceil(len(rows) / max_points)
    keep = sorted({*range(0, len(rows), stride), peak, len(rows) - 1})
    _, x0, y0, _ = rows[0]
    return dict(length_m=rows[-1][0], peak_s_m=rows[peak][0],
                points=[[round(rows[i][0], 2), round(rows[i][1] - x0, 2),
                         round(rows[i][2] - y0, 2)] for i in keep])


def inspect_route(product, mid):
    product = Path(product).resolve()
    require(identifier(mid) and mid in catalog(product), "unknown published map/course pair")
    def asset(name):
        return local(product, f"maps/{mid}/{name}")
    def course_file(name):
        return local(product, f"courses/{mid}/{name}")
    raw = course_file("manifest.json").read_bytes()
    course = parse(raw)
    binding = course["map"]
    require(course["schema_version"] == 2 and course["frame_id"] == "map"
            and course["validation"]["status"] == "PASS" and binding["id"] == mid,
            "unsupported course")
    inputs = {}
    issues = []
    for key, ext in (("input_contract", "json"), ("release_manifest", "json"),
                     ("map_projector_info", "yaml"), ("pointcloud_map_metadata", "yaml")):
        inputs[key] = asset(key + "." + ext).read_bytes()
        if digest(inputs[key]) != binding[key + "_sha256"]:
            issues.append(key)
    release = parse(inputs["release_manifest"])
    contract = parse(inputs["input_contract"])
    require(all(v["publication_status"] == "PUBLISHED" and v["map_id"] == mid
                for v in (release, contract, course)) and release["status"] == "PASS"
            and contract["schema_version"] == 1 and (release.get("schema_version") == 1
            or digest(inputs["release_manifest"]) in (LEGACY_RELEASE, INDOOR_V2)), "unknown publication")
    projector = inputs["map_projector_info"].decode().splitlines()[0]
    modes = compatible_modes(course, contract, projector)
    tiles = release["tiled_map"]
    names = set()
    for tile in tiles["tiles"]:
        name = tile["path"]
        require(name not in names and "/" not in name and name.endswith(".pcd"), "tile name")
        names.add(name)
        require(file_hash(asset(name)) == tile["sha256"], "point cloud hash conflict")
    require(len(names) == tiles["tile_count"] > 0, "tile count")
    source = course["assets"]["course.csv"]
    path = course_file("course.csv")
    require(file_hash(path) == source["sha256"], "course hash conflict")
    vehicles = route_models(product)
    rc = vehicles["rc"]
    geo = geometry(path, rc, source["rows"])
    shape = outline(path)
    require(file_hash(path) == source["sha256"], "course changed during check")
    models = {}
    for key, model in vehicles.items():
        limit = model["max_steering_tire_angle_rad"]
        needed = math.atan(model["wheel_base_m"] * geo["peak_curvature_per_m"])
        models[key] = dict(**model, required_rad=needed, feasible=needed <= limit,
                           minimum_radius_m=model["wheel_base_m"] / math.tan(limit))
    speed = course["speed_profile"]["max_speed_mps"]
    require(number(speed) and speed > 0, "invalid course speed")
    policy = published_policy(course)
    approval = course.get("approval", {})
    approved_profile = approval.get("profile_config_sha256")
    blockers = list(QUALIFICATION_BLOCKERS)
    if approval.get("real_vehicle_authorization") is False:
        blockers.append("route_field_use_prohibited")
    return dict(map_id=mid, perception_contract_sha256=release.get("perception_contract_sha256"),
                map_mismatches=issues, tiles=len(names), map_modes=modes if not issues else [],
                manifest_sha256=digest(raw), course_sha256=source["sha256"], models=models,
                course_speed_mps=speed, profile_matches=None if not approved_profile else approved_profile == rc["source"],
                published_policy=policy, shape=shape, product_blockers=blockers, execution_authorized=False)


def driving_plan(product, selection, *, profile=None):
    """Materialize the supervised RC session inputs in a private temporary directory."""
    import tempfile
    from .rc import materialize

    fields = {"map", "vehicle", "localization", "avoidance"}
    require(isinstance(selection, dict) and set(selection) in (fields, fields | {"speed_limit_mps"}),
            "只接受地图、底盘、定位、避障和限速选择")
    root = Path(__file__).resolve().parents[1]
    require(Path(product).resolve() == root, "仅支持当前安装的产品目录")
    vehicle, mode, avoidance = (selection[k] for k in ("vehicle", "localization", "avoidance"))
    require(vehicle in ("rc", "hooke2") and mode in MODES and avoidance in ("off", "shadow", "enabled"),
            "未知底盘、定位或避障策略")
    route = inspect_route(root, selection["map"])
    require(not route["map_mismatches"], "地图与路线摘要不一致")
    require(mode in route["map_modes"], "地图不支持所选定位模式")
    model = route["models"][vehicle]
    require(model["feasible"], f"路线要求 {model['required_rad']:.3f} rad，超过底盘转角上限")
    require(vehicle == "rc", "本机缺少适配此路线的 Hooke2 运行方案")
    require(profile is None or profile == model["profile"], "此底盘没有可用的指定性能配置")
    check_published_limit(route["published_policy"], requested_speed(selection, model["maximum_speed_mps"]))
    with tempfile.TemporaryDirectory(prefix="autoracer-plan-", dir="/tmp") as tmp:
        packet = materialize(selection, Path(tmp) / "profile")
        return bind_session(route, selection, packet["actual"])


def bind_session(route, selection, plan):
    vehicle, mode, avoidance = (selection[k] for k in ("vehicle", "localization", "avoidance"))
    model = route["models"][vehicle]
    require(vehicle == "rc" and selection["map"] == route["map_id"]
            and model["feasible"] and mode in route["map_modes"]
            and not route["map_mismatches"], "本次路线或策略已变更")
    require("route_field_use_prohibited" not in route["product_blockers"], "该路线明确禁止实车使用")
    require("published_policy" not in plan and "execution_authorized" not in plan,
            "运行参数不能覆盖路线批准或执行权限")
    limit = requested_speed(selection, model["maximum_speed_mps"], plan["envelope"]["departure_speed_mps"])
    check_published_limit(route["published_policy"], limit)
    require(plan["profile_sha256"] == model["source"] and plan["profile"] == model["profile"]
            and plan["source_sha256"] == route["course_sha256"]
            and plan["localization"] == mode and plan["avoidance"] == avoidance
            and plan["envelope"]["max_speed_mps"] == limit
            and 0 < plan["planned_peak_mps"] <= limit
            and plan["checks"] and all(v is True for v in plan["checks"].values()), "运行参数回读不一致")
    if avoidance != "off":
        require(route.get("perception_contract_sha256"), "缺少发布的感知合同")
        plan = dict(**plan, perception_contract_sha256=route["perception_contract_sha256"])
    return dict(**plan, vehicle=vehicle, map_id=route["map_id"], manifest_sha256=route["manifest_sha256"],
                published_policy=dict(route["published_policy"]),
                published_profile_matches=route["profile_matches"], product_blockers=route["product_blockers"],
                execution_authorized=False)
