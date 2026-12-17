"""T03. Compare immutable episode snapshots to explicitly supplied product assets."""
import csv
import math
import re
from pathlib import Path

from .common import file_hash, local, number, parse, require
from .episode import audit, checked_document

COLUMNS = "s x y z yaw curvature left_offset right_offset target_velocity target_acceleration".split()
# Unversioned historical sidecar: accept only this exact, reviewed byte sequence.
LEGACY_RELEASE = "69014006fadfeb2168d1b31dc3662bbc127588043942137ad357834fe769f912"


def geometry(path, calibration, expected_rows):
    wheel = calibration["wheel_base_m"]
    limit = calibration["max_steering_tire_angle_rad"]
    require(number(wheel) and wheel > 0 and number(limit) and limit > 0, "calibration")
    previous, peak = -math.inf, 0.0
    with path.open(newline="", encoding="utf-8") as stream:
        reader = csv.reader(stream)
        require(next(reader, None) == COLUMNS, "course columns")
        count = 0
        for row in reader:
            vals = list(map(float, row))
            require(len(vals) == len(COLUMNS) and all(map(math.isfinite, vals)), "course row")
            require(vals[0] > previous, "non-increasing distance")
            previous = vals[0]
            peak = max(peak, abs(vals[5]))
            count += 1
    require(count == expected_rows and count >= 2, "course row count")
    angle = math.atan(peak * wheel)
    return dict(rows=count, peak_curvature_per_m=peak, required_rad=angle, limit_rad=limit,
                nominal_feasible=angle <= limit)


def readbacks(root, profile):
    # Only the scalar names from these two historical ROS parameter layouts.
    checks = {}
    for label, file, key, expected in (
        ("controller", "控制器", "max_steer_angle", profile["controller"]["max_steering_rad"]),
        ("gate", "门控", "vel_lim", profile["command_gate"]["maximum_speed_mps"]),
        ("adapter", "底盘适配", "maximum_command_speed_mps", profile["rc_adapter"]["maximum_speed_mps"]),
    ):
        name = f"session/{file}.actual.params.yaml"
        values = []
        if (root / name).exists():
            text = local(root, name).read_text()
            values = re.findall(r"(?m)^ *(?:[\w.]+\.)?" + key + r": *([^\s#]+)", text)
        checks[label] = ("unknown" if not values else
                         "match" if all(float(v) == expected for v in values) else "conflict")
    return checks


def inspect_assets(root, product):
    root, product = Path(root), Path(product)
    report = audit(root)
    doc = checked_document(root, report)
    mid = report["map_id"]
    base = f"manifests/config_snapshot/maps/{mid}/"
    manifest_path = local(root, f"manifests/config_snapshot/courses/{mid}/manifest.json")
    course = parse(manifest_path.read_bytes())
    mismatches = []
    if file_hash(local(product, f"courses/{mid}/manifest.json")) != file_hash(manifest_path):
        mismatches.append("course_manifest")
    binding = course["map"]
    require(course["schema_version"] == 2 and course["frame_id"] == "map" and
            binding["id"] == course["map_id"] == mid, "course binding")
    for key, suffix in (("release_manifest", "json"), ("input_contract", "json"),
                        ("map_projector_info", "yaml"), ("pointcloud_map_metadata", "yaml")):
        require(file_hash(local(root, base + key + "." + suffix)) == binding[key + "_sha256"],
                "map sidecar hash")
        if file_hash(local(product, f"maps/{mid}/{key}.{suffix}")) != binding[key + "_sha256"]:
            mismatches.append(key)
    contract = parse(local(root, base + "input_contract.json").read_bytes())
    release = parse(local(root, base + "release_manifest.json").read_bytes())
    require(contract["schema_version"] == 1 and
            (release.get("schema_version") == 1 or binding["release_manifest_sha256"] == LEGACY_RELEASE),
            "unknown map version")
    require(release["status"] == "PASS" and all(v["publication_status"] == "PUBLISHED"
            and v["map_id"] == mid for v in (course, release, contract)), "map publication")
    mode = report["localization"]
    for v in (course, contract):
        require(mode in v.get("allowed_localization_modes", [mode]), "localization conflict")
    projector = local(root, base + "map_projector_info.yaml").read_text().splitlines()[0]
    require(mode == "ndt_only" or (projector == "projector_type: LocalCartesianUTM"
            and not contract.get("no_gnss_runtime")), "GNSS requires geographic frame")
    tiles = release["tiled_map"]
    names = set()
    for tile in tiles["tiles"]:
        name = tile["path"]
        require(name not in names and "/" not in name and name.endswith(".pcd"), "tile name")
        names.add(name)
        require(file_hash(local(product, f"maps/{mid}/{name}")) == tile["sha256"], "tile hash")
    require(len(names) == tiles["tile_count"] > 0, "tile count")
    runtime = local(root, doc["resolved_profile"]).parent
    derived = parse(local(runtime, "course/manifest.json").read_bytes())
    csv_path = local(runtime, "course/course.csv")
    original = course["assets"]["course.csv"]
    require(derived["map"] == binding and derived["map_id"] == mid and
            derived["runtime_derivation"]["source_course_sha256"] == original["sha256"] and
            derived["assets"]["course.csv"]["sha256"] == file_hash(csv_path), "derivation mismatch")
    profile = doc["profile"]
    geom = geometry(csv_path, profile["vehicle_calibration"], original["rows"])
    require(math.isclose(geom["required_rad"], profile["route_geometry"]["required_maximum_steering_rad"],
                         abs_tol=1e-8), "recorded geometry mismatch")
    current = file_hash(local(product, f"courses/{mid}/course.csv"))
    if current != original["sha256"]:
        mismatches.append("course_csv")
    matched = not mismatches
    if matched:
        require(geometry(local(product, f"courses/{mid}/course.csv"),
                         profile["vehicle_calibration"], original["rows"]) == geom, "geometry changed")
    consumers = profile["consumers"]
    require(derived["runtime_derivation"]["maximum_speed_mps"] ==
            consumers["planning"]["maximum_speed_mps"], "derived profile speed mismatch")
    return dict(map_id=mid, verified_tiles=len(names), release=binding["release_manifest_sha256"],
                source_csv=original["sha256"], current_csv=current, current_matches_snapshot=matched,
                mismatches=mismatches, reuse_current="hash_matched" if matched else "rejected",
                session_csv=file_hash(csv_path), geometry=geom,
                readbacks=readbacks(root, consumers), declared_mps=consumers["planning"]["maximum_speed_mps"],
                execution_authorized=False)
