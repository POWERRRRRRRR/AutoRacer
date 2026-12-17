#!/usr/bin/env python3

import argparse
import csv
from dataclasses import replace
import json
import math
from pathlib import Path
import shutil

from autoracer_planning.fixed_course import (
    _accelerations,
    load_course_csv,
    sha256_file,
    write_course_csv,
)


GEOMETRY_FIELDS = (
    "s",
    "x",
    "y",
    "z",
    "yaw",
    "curvature",
    "left_offset",
    "right_offset",
)


def _distance_xy(left, right):
    return math.hypot(right.x - left.x, right.y - left.y)


def _parse_speed_zone(value):
    try:
        start_m, end_m, maximum_speed_mps = (float(part) for part in value.split(":"))
    except (TypeError, ValueError):
        raise argparse.ArgumentTypeError(
            "speed zone must be START_M:END_M:MAXIMUM_SPEED_MPS"
        ) from None
    return start_m, end_m, maximum_speed_mps


def _normalize_speed_zones(speed_zones, *, route_start_m, route_end_m):
    normalized = []
    for zone in speed_zones or ():
        if len(zone) != 3:
            raise ValueError("speed zone must contain start, end and maximum speed")
        start_m, end_m, maximum_speed_mps = (float(value) for value in zone)
        if not all(
            math.isfinite(value)
            for value in (start_m, end_m, maximum_speed_mps)
        ):
            raise ValueError("speed-zone values must be finite")
        if not route_start_m <= start_m < end_m <= route_end_m:
            raise ValueError("speed zone must be inside the course progress range")
        if maximum_speed_mps <= 0.0:
            raise ValueError("speed-zone maximum speed must be positive")
        normalized.append((start_m, end_m, maximum_speed_mps))
    normalized.sort()
    for previous, current in zip(normalized, normalized[1:]):
        if current[0] < previous[1]:
            raise ValueError("speed zones must not overlap")
    return tuple(normalized)


def _bounded_speed_profile(
    samples,
    *,
    maximum_speed_mps,
    maximum_lateral_acceleration_mps2,
    maximum_acceleration_mps2,
    maximum_deceleration_mps2,
    wheel_base_m,
    maximum_steering_angle_rad,
    maximum_steering_rate_radps,
    maximum_combined_acceleration_mps2=None,
    maximum_curvature_gradient_lateral_jerk_mps3=None,
    speed_zones=(),
):
    if len(samples) < 2:
        raise ValueError("course needs at least two samples")
    limits = (
        maximum_speed_mps,
        maximum_lateral_acceleration_mps2,
        maximum_acceleration_mps2,
        maximum_deceleration_mps2,
        wheel_base_m,
        maximum_steering_angle_rad,
        maximum_steering_rate_radps,
    )
    if not all(math.isfinite(value) and value > 0.0 for value in limits):
        raise ValueError("all vehicle and profile limits must be finite and positive")
    if maximum_curvature_gradient_lateral_jerk_mps3 is not None and not (
        math.isfinite(maximum_curvature_gradient_lateral_jerk_mps3)
        and maximum_curvature_gradient_lateral_jerk_mps3 > 0.0
    ):
        raise ValueError("lateral-jerk limit must be finite and positive")
    normalized_speed_zones = _normalize_speed_zones(
        speed_zones,
        route_start_m=samples[0].s,
        route_end_m=samples[-1].s,
    )

    steering_angles = [math.atan(wheel_base_m * sample.curvature) for sample in samples]
    if max(abs(value) for value in steering_angles) > maximum_steering_angle_rad:
        raise ValueError("course geometry exceeds the frozen steering-angle limit")

    speed_caps = []
    for sample in samples:
        cap = maximum_speed_mps
        if abs(sample.curvature) > 1.0e-12:
            cap = min(
                cap,
                math.sqrt(maximum_lateral_acceleration_mps2 / abs(sample.curvature)),
            )
        speed_caps.append(cap)

    # A speed zone is a pointwise safety constraint, not a separate planner.
    # Applying it before the forward/backward and jerk passes makes every
    # transition into and out of the zone obey the same vehicle limits.
    for start_m, end_m, zone_speed_mps in normalized_speed_zones:
        for index, sample in enumerate(samples):
            if start_m <= sample.s <= end_m:
                speed_caps[index] = min(speed_caps[index], zone_speed_mps)

    steering_rate_limited_segments = 0
    for index in range(len(samples) - 1):
        spacing = max(samples[index + 1].s - samples[index].s, 1.0e-9)
        steering_delta = abs(steering_angles[index + 1] - steering_angles[index])
        if steering_delta <= 1.0e-12:
            continue
        cap = maximum_steering_rate_radps * spacing / steering_delta
        if cap < speed_caps[index] or cap < speed_caps[index + 1]:
            steering_rate_limited_segments += 1
        speed_caps[index] = min(speed_caps[index], cap)
        speed_caps[index + 1] = min(speed_caps[index + 1], cap)

    # The curvature-only lateral-jerk term is v^3 * dk/ds.  Bounding it here
    # prevents a high target speed from turning harmless small-scale curvature
    # variation into an unrealistically abrupt lateral-acceleration request.
    if maximum_curvature_gradient_lateral_jerk_mps3 is not None:
        for index in range(len(samples) - 1):
            spacing = max(samples[index + 1].s - samples[index].s, 1.0e-9)
            curvature_gradient = (
                abs(samples[index + 1].curvature - samples[index].curvature) / spacing
            )
            if curvature_gradient <= 1.0e-12:
                continue
            cap = (
                maximum_curvature_gradient_lateral_jerk_mps3 / curvature_gradient
            ) ** (1.0 / 3.0)
            speed_caps[index] = min(speed_caps[index], cap)
            speed_caps[index + 1] = min(speed_caps[index + 1], cap)

    segment_acceleration_limits, segment_deceleration_limits = (
        _segment_longitudinal_limits(
            samples,
            speed_caps,
            maximum_acceleration_mps2=maximum_acceleration_mps2,
            maximum_deceleration_mps2=maximum_deceleration_mps2,
            maximum_combined_acceleration_mps2=maximum_combined_acceleration_mps2,
        )
    )

    speeds = list(speed_caps)
    speeds[0] = 0.0
    speeds[-1] = 0.0
    # Alternating projections converge to the largest profile satisfying all
    # pointwise, forward-acceleration and backward-deceleration constraints.
    # A fixed iteration count keeps output deterministic and content-addressable.
    for _ in range(10):
        for index in range(1, len(samples)):
            spacing = max(_distance_xy(samples[index - 1], samples[index]), 1.0e-9)
            cap = math.sqrt(
                speeds[index - 1] ** 2
                + 2.0 * segment_acceleration_limits[index - 1] * spacing
            )
            speeds[index] = min(speeds[index], cap)
        speeds[-1] = 0.0
        for index in range(len(samples) - 2, -1, -1):
            spacing = max(_distance_xy(samples[index], samples[index + 1]), 1.0e-9)
            cap = math.sqrt(
                speeds[index + 1] ** 2
                + 2.0 * segment_deceleration_limits[index] * spacing
            )
            speeds[index] = min(speeds[index], cap)
        speeds[0] = 0.0

    rates = []
    for index in range(len(samples) - 1):
        spacing = max(samples[index + 1].s - samples[index].s, 1.0e-9)
        rates.append(
            abs(steering_angles[index + 1] - steering_angles[index])
            / spacing
            * max(speeds[index], speeds[index + 1])
        )
    return speeds, steering_angles, rates, steering_rate_limited_segments


def _segment_longitudinal_limits(
    samples,
    speed_caps,
    *,
    maximum_acceleration_mps2,
    maximum_deceleration_mps2,
    maximum_combined_acceleration_mps2,
):
    """Return conservative outgoing-segment limits under a vector acceleration cap."""
    if maximum_combined_acceleration_mps2 is None:
        return (
            [maximum_acceleration_mps2] * (len(samples) - 1),
            [maximum_deceleration_mps2] * (len(samples) - 1),
        )
    if not (
        math.isfinite(maximum_combined_acceleration_mps2)
        and maximum_combined_acceleration_mps2 > 0.0
    ):
        raise ValueError("combined-acceleration limit must be finite and positive")
    acceleration_limits = []
    deceleration_limits = []
    for index in range(len(samples) - 1):
        lateral_cap = abs(samples[index].curvature) * speed_caps[index] ** 2
        reserve = math.sqrt(
            max(maximum_combined_acceleration_mps2**2 - lateral_cap**2, 0.0)
        )
        acceleration_limits.append(min(maximum_acceleration_mps2, reserve))
        deceleration_limits.append(min(maximum_deceleration_mps2, reserve))
    return acceleration_limits, deceleration_limits


def _discrete_lateral_jerks(samples, speeds):
    lateral_accelerations = [
        speed * speed * sample.curvature for speed, sample in zip(speeds, samples)
    ]
    jerks = []
    for index in range(len(samples) - 1):
        spacing = max(samples[index + 1].s - samples[index].s, 1.0e-9)
        speed_sum = speeds[index] + speeds[index + 1]
        if speed_sum <= 1.0e-12:
            continue
        delta_time = 2.0 * spacing / speed_sum
        jerks.append(
            abs(lateral_accelerations[index + 1] - lateral_accelerations[index])
            / delta_time
        )
    return jerks


def _discrete_longitudinal_jerks(samples, speeds, accelerations):
    """Return acceleration-transition jerk at every interior course point."""
    segment_times = []
    for index in range(len(samples) - 1):
        spacing = max(_distance_xy(samples[index], samples[index + 1]), 1.0e-9)
        speed_sum = speeds[index] + speeds[index + 1]
        if speed_sum <= 1.0e-12:
            segment_times.append(math.inf)
        else:
            segment_times.append(2.0 * spacing / speed_sum)

    jerks = []
    for index in range(1, len(accelerations) - 1):
        transition_time = 0.5 * (segment_times[index - 1] + segment_times[index])
        if not math.isfinite(transition_time) or transition_time <= 1.0e-12:
            continue
        jerks.append(
            abs(accelerations[index] - accelerations[index - 1]) / transition_time
        )
    return jerks


def _longitudinal_jerk_limited_profile(
    samples,
    speed_caps,
    *,
    maximum_acceleration_mps2,
    maximum_deceleration_mps2,
    maximum_longitudinal_jerk_mps3,
    maximum_combined_acceleration_mps2=None,
):
    """Find a deterministic high-speed profile with executable acceleration slew.

    The linear-program state is squared speed.  Segment acceleration is therefore
    linear in the state.  Jerk constraints use traversal times computed from the
    incoming speed caps.  The solved speed can only be lower, so its real segment
    time can only be longer and the resulting jerk bound is conservative.
    """
    import numpy as np
    from scipy.optimize import linprog
    from scipy.sparse import coo_matrix

    if len(samples) != len(speed_caps):
        raise ValueError("sample and speed-cap populations differ")
    if len(samples) < 3:
        raise ValueError("longitudinal-jerk profiling needs at least three samples")
    if not (
        math.isfinite(maximum_longitudinal_jerk_mps3)
        and maximum_longitudinal_jerk_mps3 > 0.0
    ):
        raise ValueError("longitudinal-jerk limit must be finite and positive")

    count = len(samples)
    caps = np.asarray(speed_caps, dtype=np.float64)
    spacing = np.asarray(
        [
            max(_distance_xy(samples[index], samples[index + 1]), 1.0e-9)
            for index in range(count - 1)
        ],
        dtype=np.float64,
    )
    minimum_segment_time = 2.0 * spacing / np.maximum(caps[:-1] + caps[1:], 1.0e-9)
    segment_acceleration_limits, segment_deceleration_limits = (
        _segment_longitudinal_limits(
            samples,
            caps,
            maximum_acceleration_mps2=maximum_acceleration_mps2,
            maximum_deceleration_mps2=maximum_deceleration_mps2,
            maximum_combined_acceleration_mps2=maximum_combined_acceleration_mps2,
        )
    )

    rows = []
    columns = []
    values = []
    upper_bounds = []
    row = 0

    # a_i = (v_{i+1}^2 - v_i^2) / (2 ds_i)
    for index, distance in enumerate(spacing):
        for column, value in ((index, -1.0), (index + 1, 1.0)):
            rows.append(row)
            columns.append(column)
            values.append(value)
        upper_bounds.append(2.0 * segment_acceleration_limits[index] * distance)
        row += 1
        for column, value in ((index, 1.0), (index + 1, -1.0)):
            rows.append(row)
            columns.append(column)
            values.append(value)
        upper_bounds.append(2.0 * segment_deceleration_limits[index] * distance)
        row += 1

    for index in range(1, count - 1):
        previous_scale = 1.0 / (2.0 * spacing[index - 1])
        next_scale = 1.0 / (2.0 * spacing[index])
        coefficients = (
            previous_scale,
            -previous_scale - next_scale,
            next_scale,
        )
        transition_time = 0.5 * (
            minimum_segment_time[index - 1] + minimum_segment_time[index]
        )
        limit = maximum_longitudinal_jerk_mps3 * transition_time
        for sign in (1.0, -1.0):
            for offset, coefficient in enumerate(coefficients):
                rows.append(row)
                columns.append(index - 1 + offset)
                values.append(sign * coefficient)
            upper_bounds.append(limit)
            row += 1

    constraints = coo_matrix((values, (rows, columns)), shape=(row, count)).tocsr()

    # A first-order travel-time objective favors useful speed where it saves
    # the most time.  It does not claim global time optimality; hard physical
    # bounds and the measured runtime gates remain the acceptance authority.
    objective_weights = np.zeros(count, dtype=np.float64)
    for index, distance in enumerate(spacing):
        reference_speed = max(0.5 * (caps[index] + caps[index + 1]), 2.0)
        weight = distance / reference_speed**3
        objective_weights[index] += weight
        objective_weights[index + 1] += weight

    bounds = [(0.0, 0.0)]
    bounds.extend((0.0, float(cap * cap)) for cap in caps[1:-1])
    bounds.append((0.0, 0.0))
    result = linprog(
        -objective_weights,
        A_ub=constraints,
        b_ub=np.asarray(upper_bounds, dtype=np.float64),
        bounds=bounds,
        method="highs",
        options={"presolve": True},
    )
    if not result.success or result.x is None:
        raise ValueError(f"longitudinal-jerk optimizer failed: {result.message}")
    squared_speeds = np.maximum(result.x, 0.0)
    speeds = np.sqrt(squared_speeds).tolist()
    speeds[0] = 0.0
    speeds[-1] = 0.0
    return speeds, {
        "algorithm": "scipy_highs_squared_speed_linear_program_v1",
        "solver_status": int(result.status),
        "solver_message": str(result.message),
        "solver_iterations": int(result.nit),
        "constraint_rows": int(row),
        "objective_value": float(result.fun),
        "conservative_time_source": "incoming_speed_caps",
        "combined_acceleration_constraint": (
            maximum_combined_acceleration_mps2 is not None
        ),
    }


def _copy_manifest_assets(source, temporary, assets):
    copied = {}
    for name, contract in assets.items():
        if name == "course.csv":
            continue
        source_path = source / name
        if not source_path.is_file():
            raise FileNotFoundError(
                f"manifest-bound source asset is missing: {source_path}"
            )
        digest = sha256_file(source_path)
        expected = contract.get("sha256")
        if expected is not None and digest != expected:
            raise ValueError(f"manifest hash mismatch for {source_path}")
        shutil.copy2(source_path, temporary / name)
        copied[name] = digest
    return copied


def _csv_rows(path):
    with path.open(encoding="ascii", newline="") as stream:
        return list(csv.DictReader(stream))


def derive(
    source,
    output,
    *,
    version,
    maximum_speed_mps,
    maximum_lateral_acceleration_mps2,
    maximum_acceleration_mps2,
    maximum_deceleration_mps2,
    wheel_base_m,
    maximum_steering_angle_rad,
    maximum_steering_rate_radps,
    maximum_combined_acceleration_mps2=None,
    maximum_curvature_gradient_lateral_jerk_mps3=None,
    maximum_discrete_lateral_jerk_mps3=None,
    maximum_longitudinal_jerk_mps3=None,
    speed_zones=(),
):
    for name, value in (
        ("combined-acceleration", maximum_combined_acceleration_mps2),
        ("discrete-lateral-jerk", maximum_discrete_lateral_jerk_mps3),
        ("longitudinal-jerk", maximum_longitudinal_jerk_mps3),
    ):
        if value is not None and not (math.isfinite(value) and value > 0.0):
            raise ValueError(f"{name} limit must be finite and positive")
    if output.exists():
        raise FileExistsError(f"refusing to replace existing asset: {output}")
    source_course = source / "course.csv"
    source_manifest_path = source / "manifest.json"
    source_manifest = json.loads(source_manifest_path.read_text(encoding="utf-8"))
    samples = load_course_csv(source_course)
    normalized_speed_zones = _normalize_speed_zones(
        speed_zones,
        route_start_m=samples[0].s,
        route_end_m=samples[-1].s,
    )
    combined_limit = (
        maximum_combined_acceleration_mps2
        if maximum_combined_acceleration_mps2 is not None
        else math.hypot(
            maximum_lateral_acceleration_mps2,
            max(maximum_acceleration_mps2, maximum_deceleration_mps2),
        )
    )
    speeds, steering_angles, steering_rates, rate_limited = _bounded_speed_profile(
        samples,
        maximum_speed_mps=maximum_speed_mps,
        maximum_lateral_acceleration_mps2=maximum_lateral_acceleration_mps2,
        maximum_acceleration_mps2=maximum_acceleration_mps2,
        maximum_deceleration_mps2=maximum_deceleration_mps2,
        wheel_base_m=wheel_base_m,
        maximum_steering_angle_rad=maximum_steering_angle_rad,
        maximum_steering_rate_radps=maximum_steering_rate_radps,
        maximum_combined_acceleration_mps2=combined_limit,
        maximum_curvature_gradient_lateral_jerk_mps3=(
            maximum_curvature_gradient_lateral_jerk_mps3
        ),
        speed_zones=normalized_speed_zones,
    )
    longitudinal_optimizer = None
    if maximum_longitudinal_jerk_mps3 is not None:
        speeds, longitudinal_optimizer = _longitudinal_jerk_limited_profile(
            samples,
            speeds,
            maximum_acceleration_mps2=maximum_acceleration_mps2,
            maximum_deceleration_mps2=maximum_deceleration_mps2,
            maximum_longitudinal_jerk_mps3=maximum_longitudinal_jerk_mps3,
            maximum_combined_acceleration_mps2=combined_limit,
        )
    points = [(sample.x, sample.y, sample.z) for sample in samples]
    accelerations = _accelerations(points, speeds)
    derived = [
        replace(
            sample,
            target_velocity=speeds[index],
            target_acceleration=accelerations[index],
        )
        for index, sample in enumerate(samples)
    ]

    temporary = output.with_name(f".{output.name}.tmp")
    if temporary.exists():
        raise FileExistsError(f"temporary output already exists: {temporary}")
    temporary.mkdir(parents=True)
    write_course_csv(temporary / "course.csv", derived)
    copied = _copy_manifest_assets(source, temporary, source_manifest.get("assets", {}))
    if not (temporary / "road_extents.csv").is_file():
        raise ValueError("source manifest does not bind road_extents.csv")

    source_rows = _csv_rows(source_course)
    derived_rows = _csv_rows(temporary / "course.csv")
    geometry_equal = len(source_rows) == len(derived_rows) and all(
        left[field] == right[field]
        for left, right in zip(source_rows, derived_rows)
        for field in GEOMETRY_FIELDS
    )
    if not geometry_equal:
        raise ValueError("speed reprofiling changed course geometry")

    lateral_accelerations = [
        speed * speed * abs(sample.curvature) for speed, sample in zip(speeds, samples)
    ]
    combined_accelerations = [
        math.hypot(lateral_acceleration, acceleration)
        for lateral_acceleration, acceleration in zip(
            lateral_accelerations, accelerations
        )
    ]
    discrete_lateral_jerks = _discrete_lateral_jerks(samples, speeds)
    discrete_longitudinal_jerks = _discrete_longitudinal_jerks(
        samples, speeds, accelerations
    )
    discrete_jerk_limit = (
        maximum_discrete_lateral_jerk_mps3
        if maximum_discrete_lateral_jerk_mps3 is not None
        else max(discrete_lateral_jerks, default=0.0)
    )
    ideal_time_sec = sum(
        2.0
        * (samples[index + 1].s - samples[index].s)
        / (speeds[index] + speeds[index + 1])
        for index in range(len(samples) - 1)
        if speeds[index] + speeds[index + 1] > 1.0e-12
    )
    checks = {
        "geometry_fields_byte_equal": geometry_equal,
        "speed_bounded": max(speeds) <= maximum_speed_mps + 1.0e-6,
        "lateral_acceleration_bounded": max(lateral_accelerations)
        <= maximum_lateral_acceleration_mps2 + 1.0e-6,
        "combined_acceleration_bounded": max(combined_accelerations)
        <= combined_limit + 1.0e-6,
        "discrete_lateral_jerk_bounded": max(discrete_lateral_jerks, default=0.0)
        <= discrete_jerk_limit + 1.0e-6,
        "longitudinal_acceleration_bounded": max(accelerations)
        <= maximum_acceleration_mps2 + 1.0e-6
        and min(accelerations) >= -maximum_deceleration_mps2 - 1.0e-6,
        "longitudinal_jerk_bounded": maximum_longitudinal_jerk_mps3 is None
        or max(discrete_longitudinal_jerks, default=0.0)
        <= maximum_longitudinal_jerk_mps3 + 1.0e-6,
        "steering_angle_bounded": max(abs(value) for value in steering_angles)
        <= maximum_steering_angle_rad + 1.0e-9,
        "steering_rate_bounded": max(steering_rates)
        <= maximum_steering_rate_radps + 1.0e-9,
        "terminal_stop_preserved": speeds[0] == 0.0 and speeds[-1] == 0.0,
        "speed_zones_bounded": all(
            speed <= zone_speed_mps + 1.0e-6
            for speed, sample in zip(speeds, samples)
            for start_m, end_m, zone_speed_mps in normalized_speed_zones
            if start_m <= sample.s <= end_m
        ),
    }
    if not all(checks.values()):
        raise ValueError(f"derived profile failed static validation: {checks}")

    manifest = json.loads(source_manifest_path.read_text(encoding="utf-8"))
    manifest["version"] = version
    manifest["speed_profile"] = {
        "mode": "competition_vehicle_feasible",
        "non_binding_ceiling_mps": maximum_speed_mps,
        "max_lateral_accel_mps2": maximum_lateral_acceleration_mps2,
        "max_accel_mps2": maximum_acceleration_mps2,
        "max_decel_mps2": -maximum_deceleration_mps2,
        "wheel_base_m": wheel_base_m,
        "max_steering_angle_rad": maximum_steering_angle_rad,
        "max_steering_rate_radps": maximum_steering_rate_radps,
        "max_combined_accel_mps2": combined_limit,
        "max_curvature_gradient_lateral_jerk_mps3": (
            maximum_curvature_gradient_lateral_jerk_mps3
        ),
        "max_discrete_lateral_jerk_mps3": discrete_jerk_limit,
        "max_longitudinal_jerk_mps3": maximum_longitudinal_jerk_mps3,
        "ideal_time_sec": ideal_time_sec,
    }
    if longitudinal_optimizer is not None:
        manifest["speed_profile"]["longitudinal_optimizer"] = longitudinal_optimizer
    if normalized_speed_zones:
        manifest["speed_profile"]["speed_zones"] = [
            {
                "route_progress_start_m": start_m,
                "route_progress_end_m": end_m,
                "maximum_speed_mps": zone_speed_mps,
            }
            for start_m, end_m, zone_speed_mps in normalized_speed_zones
        ]
    manifest["source"]["speed_profile_source"] = {
        "course_sha256": sha256_file(source_course),
        "manifest_sha256": sha256_file(source_manifest_path),
    }
    manifest["assets"]["course.csv"] = {
        "sha256": sha256_file(temporary / "course.csv"),
        "rows": len(derived),
    }
    manifest["validation"]["checks"].update(checks)
    manifest["validation"]["metrics"].update(
        {
            "target_speed_max_mps": max(speeds),
            "target_acceleration_max_mps2": max(accelerations),
            "target_acceleration_min_mps2": min(accelerations),
            "lateral_acceleration_max_mps2": max(lateral_accelerations),
            "combined_acceleration_max_mps2": max(combined_accelerations),
            "discrete_lateral_jerk_max_mps3": max(discrete_lateral_jerks, default=0.0),
            "discrete_longitudinal_jerk_max_mps3": max(
                discrete_longitudinal_jerks, default=0.0
            ),
            "required_steering_angle_max_rad": max(
                abs(value) for value in steering_angles
            ),
            "required_steering_rate_max_radps": max(steering_rates),
            "ideal_time_sec": ideal_time_sec,
        }
    )
    manifest["validation"]["status"] = "PASS"

    evidence = {
        "schema_version": 1,
        "status": "PASS",
        "source": {
            "path": str(source_course),
            "sha256": sha256_file(source_course),
            "manifest_sha256": sha256_file(source_manifest_path),
        },
        "derived": {
            "path": str(output / "course.csv"),
            "sha256": sha256_file(temporary / "course.csv"),
            "row_count": len(derived),
        },
        "geometry_fields_byte_equal": geometry_equal,
        "constraints": manifest["speed_profile"],
        "metrics": {
            "ideal_time_sec": ideal_time_sec,
            "target_speed_max_mps": max(speeds),
            "lateral_acceleration_max_mps2": max(lateral_accelerations),
            "combined_acceleration_max_mps2": max(combined_accelerations),
            "discrete_lateral_jerk_max_mps3": max(discrete_lateral_jerks, default=0.0),
            "discrete_longitudinal_jerk_max_mps3": max(
                discrete_longitudinal_jerks, default=0.0
            ),
            "longitudinal_acceleration_max_mps2": max(accelerations),
            "longitudinal_acceleration_min_mps2": min(accelerations),
            "required_steering_angle_max_rad": max(
                abs(value) for value in steering_angles
            ),
            "required_steering_rate_max_radps": max(steering_rates),
            "steering_rate_limited_segment_count": rate_limited,
        },
        "checks": checks,
        "preserved_assets": copied,
    }
    (temporary / "profile_derivation.json").write_text(
        json.dumps(evidence, indent=2, sort_keys=True) + "\n", encoding="utf-8"
    )
    # A sliced source course already contains profile_derivation.json in its
    # asset table.  Reprofiling replaces that file, so bind the manifest only
    # after the final profile bytes exist.  Otherwise fixed_course correctly
    # rejects the course even though course.csv itself is unchanged.
    manifest["assets"]["profile_derivation.json"] = {
        "sha256": sha256_file(temporary / "profile_derivation.json")
    }
    (temporary / "manifest.json").write_text(
        json.dumps(manifest, indent=2, sort_keys=True) + "\n", encoding="utf-8"
    )
    temporary.replace(output)
    return evidence


def main():
    parser = argparse.ArgumentParser(
        description="Derive the frozen TM99 competition speed profile"
    )
    parser.add_argument("--source", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--version", required=True)
    parser.add_argument("--maximum-speed-mps", type=float, default=100.0)
    parser.add_argument("--maximum-lateral-acceleration-mps2", type=float, default=1.0)
    parser.add_argument("--maximum-acceleration-mps2", type=float, default=0.8)
    parser.add_argument("--maximum-deceleration-mps2", type=float, default=1.5)
    parser.add_argument("--wheel-base-m", type=float, default=2.537)
    parser.add_argument("--maximum-steering-angle-rad", type=float, default=0.605)
    parser.add_argument(
        "--maximum-steering-rate-radps", type=float, default=0.6283185307179586
    )
    parser.add_argument("--maximum-combined-acceleration-mps2", type=float)
    parser.add_argument("--maximum-curvature-gradient-lateral-jerk-mps3", type=float)
    parser.add_argument("--maximum-discrete-lateral-jerk-mps3", type=float)
    parser.add_argument("--maximum-longitudinal-jerk-mps3", type=float)
    parser.add_argument(
        "--speed-zone",
        type=_parse_speed_zone,
        action="append",
        default=[],
        metavar="START_M:END_M:MAXIMUM_SPEED_MPS",
        help="repeatable route-progress speed cap applied before dynamic limits",
    )
    args = parser.parse_args()
    print(
        json.dumps(
            derive(
                args.source,
                args.output,
                version=args.version,
                maximum_speed_mps=args.maximum_speed_mps,
                maximum_lateral_acceleration_mps2=(
                    args.maximum_lateral_acceleration_mps2
                ),
                maximum_acceleration_mps2=args.maximum_acceleration_mps2,
                maximum_deceleration_mps2=args.maximum_deceleration_mps2,
                wheel_base_m=args.wheel_base_m,
                maximum_steering_angle_rad=args.maximum_steering_angle_rad,
                maximum_steering_rate_radps=args.maximum_steering_rate_radps,
                maximum_combined_acceleration_mps2=(
                    args.maximum_combined_acceleration_mps2
                ),
                maximum_curvature_gradient_lateral_jerk_mps3=(
                    args.maximum_curvature_gradient_lateral_jerk_mps3
                ),
                maximum_discrete_lateral_jerk_mps3=(
                    args.maximum_discrete_lateral_jerk_mps3
                ),
                maximum_longitudinal_jerk_mps3=(args.maximum_longitudinal_jerk_mps3),
                speed_zones=args.speed_zone,
            ),
            indent=2,
            sort_keys=True,
        )
    )


if __name__ == "__main__":
    main()
