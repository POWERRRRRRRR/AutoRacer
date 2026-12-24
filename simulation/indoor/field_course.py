"""Historical RC inputs and independent scoring for full, isolated outdoor trials.

The archived files are inert data. No path in a recorded profile is executed or
used to locate a checkout. This module cannot create a vehicle launch packet.
"""

import math

from autoracer.common import canonical, file_hash, local, parse, require
from scripts.lib.rc.arguments import PLANNING, verified_profile

from .scenes import MAPS

EPISODES = {
    "wangu": (
        "20261015T171652+0800-e3x7uuq3",
        1,
        "d6ce0326af3878a0e060ec202bfb85991f1dc8735eba81dbd40df091866fd551",
    ),
    "site2": (
        "20261126T102249+0800-ho6zdcke",
        5,
        "b32684285c6b85ea278ec8fb063922291b9c238b59604557f165317498152832",
    ),
}
DEFAULT_SEED = 20261218
READBACK = {
    "控制器.actual.params.yaml": "f1cd8d802af2e1271e49cff51693d3fa97fddb16a58ee0c8166c68127b0f10c5",
    "门控.actual.params.yaml": "cc87a0254a5f4a9bace8c87d4b3dc9d3db8b5602d324b12f7f5aabd8fd18067b",
}
MAX_SPEED = 4.3
# New avoidance-only parameter. It did not exist in these two sessions.
RESERVE = 0.30
PREVIEW = ("field-preview", "field-width", "field-hold")
VARIANTS = ("field", "field-local", *PREVIEW)
WIDTH_TRIAL_M = 1.
FIELD_SCENES = ("clear", "random")
TIMEOUT = 1500


def valid_selection(version, variant, window):
    return (version in EPISODES and variant in VARIANTS
            and (variant != "field-width" or version == "wangu")
            and (window == "stock" or (variant in PREVIEW and window in ("3", "5", "7"))))


def directory(version):
    episode, seq, _ = EPISODES[version]
    return f"data/episodes/{episode}/session/{seq}-runtime-profile"


def archived(root, version):
    """Check the original profile, each file it generated and all map bindings."""
    episode, _, digest = EPISODES[version]
    prefix = directory(version)
    name = f"{prefix}/resolved_profile.json"
    path = local(root, name)
    require(file_hash(path) == digest, "实跑配置摘要不匹配")
    profile, outputs = verified_profile(path)
    files = {name: digest, **{f"{prefix}/{k}": h for k, h in outputs.items()}}
    for filename, sha in READBACK.items():
        readback = f"data/episodes/{episode}/session/{filename}"
        require(file_hash(local(root, readback)) == sha, "实跑参数回读摘要不匹配")
        files[readback] = sha
    course = parse((path.parent / "course/manifest.json").read_bytes())
    route = MAPS[version]
    require(course["map_id"] == course["map"]["id"] == route
            and course["assets"]["course.csv"]["sha256"] == outputs["course/course.csv"],
            "实跑路线不匹配")
    for filename in ("input_contract.json", "pointcloud_map_metadata.yaml",
                     "release_manifest.json", "map_projector_info.yaml"):
        asset = f"maps/{route}/{filename}"
        expected = course["map"][filename.split(".")[0] + "_sha256"]
        snapshot = f"data/episodes/{episode}/manifests/config_snapshot/{asset}"
        require(file_hash(local(root, asset)) == file_hash(local(root, snapshot)) == expected,
                "实跑与仿真地图版本不一致")
        files[asset] = files[snapshot] = expected
    consumers = profile["consumers"]
    plan = consumers["planning"]
    require(all(consumers[k]["maximum_speed_mps"] == MAX_SPEED
                for k in ("planning", "command_gate", "rc_adapter"))
            and plan["realized_course_maximum_speed_mps"] == MAX_SPEED,
            "历史限速不一致")
    return files, consumers, course["geometry"]["course_length_m"]


def width_trial(course):
    """One explicit counterfactual in a disposable Wangu sandbox.

    The recorded poses' protected envelope extends 0.876 m from the
    reference. Test 1 m on each side. No physical edge has been surveyed.
    """
    from autoracer_planning.fixed_course import load_course_asset
    from tests.verify_chain import require_isolation

    require_isolation()
    original, _ = load_course_asset(course)
    require(original["map_id"] == MAPS["wangu"], "仅 Wangu 支持参考宽度诊断")
    path = course / "course.csv"
    header, *rows = path.read_text().splitlines()
    require(header.split(",")[6:8] == ["left_offset", "right_offset"], "路线宽度列不匹配")
    result = [header]
    for row in rows:
        values = row.split(",")
        require(list(map(float, values[6:8])) == [.5, .5], "原参考宽度不匹配")
        values[6:8] = [str(WIDTH_TRIAL_M)] * 2
        result.append(",".join(values))
    path.write_text("\n".join(result) + "\n")
    # The unchanged columns were checked by load_course_asset above.
    # Carry only the invariant checks and recompute the changed one.
    checks = {k: original["validation"]["checks"][k] for k in (
        "finite", "s_strictly_increasing", "speed_bounded", "terminal_stop")}
    checks["positive_offsets"] = math.isfinite(WIDTH_TRIAL_M) and WIDTH_TRIAL_M > 0.
    require(all(checks.values()), "诊断路线未满足固定路线合同")
    trial = {k: original[k] for k in ("schema_version", "frame_id", "map", "map_id", "speed_profile")}
    trial.update(
        publication_status="SIMULATION_ONLY", autonomous_driving_approved=False,
        limitations=["Hypothetical Wangu reference offsets. Physical road edges unmeasured."],
        geometry=dict(original["geometry"], left_offset_m=WIDTH_TRIAL_M, right_offset_m=WIDTH_TRIAL_M),
        original_course_sha256=original["assets"]["course.csv"]["sha256"],
        assets={"course.csv": {"sha256": file_hash(path), "rows": len(rows)}},
        validation=dict(status="PASS", runtime_contract="fixed_route_v1", checks=checks),
    )
    (course / "manifest.json").write_bytes(canonical(trial) + b"\n")
    load_course_asset(course)


def simulation_profile(root, route, output, variant="field"):
    """Read only six pinned outputs into the RC test namespace. No launch paths."""
    from tests.verify_chain import require_isolation

    require_isolation()
    version = next(k for k in EPISODES if MAPS[k] == route)
    require(valid_selection(version, variant, "stock"), "无效的室外试验")
    files, consumers, _ = archived(root, version)
    prefix = directory(version) + "/"
    (output / "course").mkdir(parents=True)
    for name, expected in files.items():
        if name.startswith(prefix) and not name.endswith("resolved_profile.json"):
            dst = output / name[len(prefix):]
            dst.write_bytes(local(root, name).read_bytes())
            require(file_hash(dst) == expected, "隔离配置副本摘要不一致")
    if variant == "field-width":
        width_trial(output / "course")
    plan = dict(consumers["planning"], obstacle_stop_reserve_m=RESERVE)
    settings = {k: plan[k] for k in PLANNING}
    settings.update(
        avoidance_mode="enabled", max_speed_mps=MAX_SPEED,
        steering_rate_radps=min(consumers[k]["maximum_steering_rate_radps"]
                                for k in ("controller", "command_gate")),
    )
    return {"arguments": [f"{k}:={v}" for k, v in settings.items()]}


def passed(report):
    """A real controller-confirmed finish is mandatory, even on a closed loop."""
    if (report["outcome"] != "finished" or report["terminal"] != "STOP_CONFIRMED"
            or report.get("parked") is not True
            or not report["arrived"] or not -1e-6 <= report["target_m"] - report["end_s_m"] <= 2.
            or not 0 <= report["goal_error_m"] <= 2. or not abs(report["end_speed_mps"]) <= .01
            or report["first_contact_s"] or report["held_at"] is not None
            or not 0 < report["peak_speed_mps"] <= MAX_SPEED or report["overspeed_s"] != 0
            or report["first_error"] is not None or report["invalid_scans"]
            or not report["emergency_clear"] or report["emergency_status_messages"] <= 0
            or not 0 <= report["max_emergency_gap_ms"] <= 250.
            or not 0 < report["max_step_s"] <= .2 or report["perception"] != "c32"):
        return False
    objects = report["objects"]
    if report["scene"] == "clear":
        return not objects
    if (report["scene"] != "random" or len(objects) != COUNT[report["map"]]
            or report["inserted_s"] != 0):
        return False
    previous = 0.
    for index, o in enumerate(objects, 1):
        if (o["id"] != index or not previous < o["s_m"] < report["end_s_m"]
                or o["seen"] < 2 or not o["passed"] or not o["rejoined"]
                or o["gap_m"] is None or not .10 < o["gap_m"] < math.inf
                or None in (o["first_seen_s"], o["pass_s"], o["rejoin_s"])
                or not 0 <= o["first_seen_s"] < o["pass_s"] <= o["rejoin_s"]):
            return False
        previous = o["s_m"]
    return True


COUNT = {"wangu": 6, "site2": 26}


def preview_speed(limits):
    """Advisory pace for the isolated 4.5 m local horizon.

    Budget two opposite arcs to shift a protected half-width, using half
    the steering curvature. Keep the remaining distance for one delayed
    stop. Actual footprint, trajectory timing and brake checks still apply.
    """
    k = math.tan(limits.steering) / (2 * limits.wheelbase)
    shift = limits.width / 2 + limits.clearance
    transition = math.sqrt(4 * shift / k - shift**2)
    remaining = limits.horizon - limits.front - limits.stopping_margin - transition
    if remaining <= 0.:
        raise ValueError("No room for a local maneuver")
    lag = limits.latency + limits.max_age + limits.budget
    a = limits.decel
    return min(limits.speed, math.sqrt((a * lag) ** 2 + 2 * a * remaining) - a * lag)
