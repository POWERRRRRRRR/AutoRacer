#!/usr/bin/env python3

import argparse
from dataclasses import replace
import json
import math
from pathlib import Path
import shutil
import subprocess

from autoracer_planning.fixed_course import (
    CourseBuildConfig,
    _accelerations,
    _curvature,
    _forward_yaws,
    _velocity_profile,
    cumulative_distances,
    curvature_speed_envelope,
    extract_continuous_path,
    holdout_errors,
    load_course_csv,
    load_road_extents,
    load_vehicle_states,
    sha256_file,
    write_course_csv,
)


WORKSPACE = Path("/opt/ipg/carmaker/linux64-15.1")
HOLDOUT_P95_LIMIT_M = 0.75
HOLDOUT_MAX_LIMIT_M = 1.0
GEOMETRY_SMOOTHING_KERNEL = (0.25, 0.50, 0.25)
GEOMETRY_SMOOTHING_MAX_DISPLACEMENT_M = 0.12
ROAD_OUTWARD_CLEARANCE_M = 0.20
HOLDOUT_MIN_RAW_POINT_DISTANCE_M = 0.02
# course.csv stores every float with nine decimal places.  Recomputing an
# acceleration from the serialized XY and velocity fields therefore includes
# the combined rounding error of several fields.
SERIALIZED_ACCELERATION_ABS_TOLERANCE = 5.0e-8


def _smoothstep(value):
    return value * value * (3.0 - 2.0 * value)


def lateral_offset(progress_m, maximum_m, ramp_start_m, ramp_end_m):
    if maximum_m < 0.0:
        raise ValueError("maximum lateral inset must be non-negative")
    if ramp_start_m < 0.0 or ramp_end_m <= ramp_start_m:
        raise ValueError("lateral inset ramp must have a positive interval")
    if progress_m <= ramp_start_m:
        return 0.0
    if progress_m >= ramp_end_m:
        return maximum_m
    fraction = (progress_m - ramp_start_m) / (ramp_end_m - ramp_start_m)
    return maximum_m * _smoothstep(fraction)


def smooth_xy_geometry(points, passes):
    """Remove sampled-path kinks without changing endpoints or measured height."""
    if passes < 0:
        raise ValueError("geometry smoothing passes must be non-negative")
    smoothed = list(points)
    for _ in range(passes):
        previous_pass = smoothed
        smoothed = [previous_pass[0]]
        for previous, current, following in zip(
            previous_pass, previous_pass[1:], previous_pass[2:]
        ):
            smoothed.append(
                (
                    GEOMETRY_SMOOTHING_KERNEL[0] * previous[0]
                    + GEOMETRY_SMOOTHING_KERNEL[1] * current[0]
                    + GEOMETRY_SMOOTHING_KERNEL[2] * following[0],
                    GEOMETRY_SMOOTHING_KERNEL[0] * previous[1]
                    + GEOMETRY_SMOOTHING_KERNEL[1] * current[1]
                    + GEOMETRY_SMOOTHING_KERNEL[2] * following[1],
                    current[2],
                )
            )
        smoothed.append(previous_pass[-1])
    return smoothed


def _samples_from_points(
    source_samples,
    points,
    *,
    non_binding_ceiling_mps,
    max_lateral_accel_mps2,
    max_accel_mps2,
    max_decel_mps2,
    speed_profile_curvature_window_m,
):
    distances = cumulative_distances(points)
    yaws = _forward_yaws(points)
    curvatures = [_curvature(points, index) for index in range(len(points))]
    profile_curvatures = curvature_speed_envelope(
        curvatures, distances, speed_profile_curvature_window_m
    )
    config = CourseBuildConfig(
        max_speed_mps=non_binding_ceiling_mps,
        max_lateral_accel_mps2=max_lateral_accel_mps2,
        max_accel_mps2=max_accel_mps2,
        max_decel_mps2=-max_decel_mps2,
    )
    velocities = _velocity_profile(points, profile_curvatures, config)
    accelerations = _accelerations(points, velocities)
    samples = [
        replace(
            source,
            s=distances[index],
            x=points[index][0],
            y=points[index][1],
            yaw=yaws[index],
            curvature=curvatures[index],
            target_velocity=velocities[index],
            target_acceleration=accelerations[index],
        )
        for index, source in enumerate(source_samples)
    ]
    return samples, profile_curvatures


def derive_samples(
    source_samples,
    *,
    maximum_inset_m,
    ramp_start_m,
    ramp_end_m,
    non_binding_ceiling_mps,
    max_lateral_accel_mps2,
    max_accel_mps2,
    max_decel_mps2,
    geometry_smoothing_passes,
    speed_profile_curvature_window_m,
    road_extents=None,
):
    offsets = [
        lateral_offset(
            sample.s, maximum_inset_m, ramp_start_m, ramp_end_m
        )
        for sample in source_samples
    ]
    offset_points = [
        (
            sample.x - math.sin(sample.yaw) * offset,
            sample.y + math.cos(sample.yaw) * offset,
            sample.z,
        )
        for sample, offset in zip(source_samples, offsets)
    ]
    points = smooth_xy_geometry(offset_points, geometry_smoothing_passes)
    if road_extents is not None:
        if len(road_extents) != len(source_samples):
            raise ValueError("road extent and course populations differ")
        constrained_points = []
        for source, offset, offset_point, point, extent in zip(
            source_samples, offsets, offset_points, points, road_extents
        ):
            dx = point[0] - offset_point[0]
            dy = point[1] - offset_point[1]
            # Smooth only in the path-normal direction. This preserves route
            # stationing and makes the road-corridor bound explicit rather
            # than relying on a post-hoc RoadEval rejection.
            lateral = -math.sin(source.yaw) * dx + math.cos(source.yaw) * dy
            left_slack = max(
                0.0,
                extent.left_road_extent
                - source.left_offset
                - offset
                - ROAD_OUTWARD_CLEARANCE_M,
            )
            right_slack = max(
                0.0,
                extent.right_road_extent
                - source.right_offset
                + offset
                - ROAD_OUTWARD_CLEARANCE_M,
            )
            lateral = min(left_slack, max(-right_slack, lateral))
            constrained_points.append(
                (
                    offset_point[0] - math.sin(source.yaw) * lateral,
                    offset_point[1] + math.cos(source.yaw) * lateral,
                    offset_point[2],
                )
            )
        points = constrained_points
    samples, profile_curvatures = _samples_from_points(
        source_samples,
        points,
        non_binding_ceiling_mps=non_binding_ceiling_mps,
        max_lateral_accel_mps2=max_lateral_accel_mps2,
        max_accel_mps2=max_accel_mps2,
        max_decel_mps2=max_decel_mps2,
        speed_profile_curvature_window_m=speed_profile_curvature_window_m,
    )
    smoothing_displacements = [
        math.hypot(point[0] - offset_point[0], point[1] - offset_point[1])
        for point, offset_point in zip(points, offset_points)
    ]
    total_displacements = [
        math.hypot(sample.x - source.x, sample.y - source.y)
        for sample, source in zip(samples, source_samples)
    ]
    return (
        samples,
        offsets,
        smoothing_displacements,
        total_displacements,
        profile_curvatures,
    )


def _copy_preserved_assets(source, temporary, assets):
    copied = {}
    for name, contract in assets.items():
        if name in {"course.csv", "road_extents.csv"}:
            continue
        source_path = source / name
        if not source_path.is_file():
            raise FileNotFoundError(
                f"manifest-bound source asset is missing: {source_path}"
            )
        actual_hash = sha256_file(source_path)
        if actual_hash != contract.get("sha256"):
            raise ValueError(f"manifest hash mismatch for {source_path}")
        destination = temporary / name
        destination.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(source_path, destination)
        copied[name] = actual_hash
    return copied


def _run_roadeval(
    script, road_file, course_file, extents_file, *, require_pass=True
):
    result = subprocess.run(
        [
            "/bin/bash",
            str(script.resolve()),
            str(road_file.resolve()),
            str(course_file.resolve()),
            str(extents_file.resolve()),
        ],
        cwd=str(WORKSPACE),
        text=True,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        check=False,
    )
    if result.returncode not in ({0} if require_pass else {0, 1}):
        raise RuntimeError(
            f"RoadEval rejected the safety-inset course ({result.returncode}):\n"
            f"{result.stdout}"
        )
    report = json.loads(result.stdout)
    if require_pass and report.get("status") != "PASS":
        raise ValueError("RoadEval did not report PASS")
    return report


def _validate_extent_geometry(samples, extents):
    if len(samples) != len(extents):
        raise ValueError("RoadEval extent count does not match the derived course")
    for index, (sample, extent) in enumerate(zip(samples, extents)):
        yaw_error = math.atan2(
            math.sin(sample.yaw - extent.yaw),
            math.cos(sample.yaw - extent.yaw),
        )
        if (
            extent.index != index
            or not extent.center_on_road
            or abs(sample.s - extent.s) > 1.0e-6
            or abs(sample.x - extent.x) > 1.0e-6
            or abs(sample.y - extent.y) > 1.0e-6
            or abs(yaw_error) > 1.0e-6
        ):
            raise ValueError(f"RoadEval geometry mismatch at row {index}")


def _materialize_with_corridor_projection(
    samples,
    source_samples,
    *,
    course_path,
    extents_path,
    roadeval_script,
    road_file,
    wheel_base_m,
    non_binding_ceiling_mps,
    max_lateral_accel_mps2,
    max_accel_mps2,
    max_decel_mps2,
    speed_profile_curvature_window_m,
    enabled,
):
    """Materialize a path and deterministically restore violated road slack."""
    original_points = [(sample.x, sample.y, sample.z) for sample in samples]
    source_points = [(sample.x, sample.y, sample.z) for sample in source_samples]
    weights = [1.0] * len(samples)
    restored_indices = set()
    maximum_iterations = 8

    for iteration in range(maximum_iterations + 1):
        if iteration:
            points = [
                (
                    source_point[0]
                    + weight * (original_point[0] - source_point[0]),
                    source_point[1]
                    + weight * (original_point[1] - source_point[1]),
                    source_point[2]
                    + weight * (original_point[2] - source_point[2]),
                )
                for source_point, original_point, weight in zip(
                    source_points, original_points, weights
                )
            ]
            samples, _ = _samples_from_points(
                source_samples,
                points,
                non_binding_ceiling_mps=non_binding_ceiling_mps,
                max_lateral_accel_mps2=max_lateral_accel_mps2,
                max_accel_mps2=max_accel_mps2,
                max_decel_mps2=max_decel_mps2,
                speed_profile_curvature_window_m=(
                    speed_profile_curvature_window_m
                ),
            )
        write_course_csv(course_path, samples)
        serialized = load_course_csv(course_path)
        if len(serialized) != len(source_samples):
            raise ValueError("serialized course row count changed")
        report = _run_roadeval(
            roadeval_script,
            road_file,
            course_path,
            extents_path,
            require_pass=not enabled,
        )
        extents = load_road_extents(extents_path)
        _validate_extent_geometry(serialized, extents)
        if report.get("status") == "PASS":
            return serialized, report, extents, {
                "iterations": iteration,
                "restored_point_count": len(restored_indices),
                "restored_indices": sorted(restored_indices),
            }
        if not enabled:
            raise ValueError("RoadEval did not report PASS")
        if any(
            int(report.get(field, 0)) != 0
            for field in (
                "failed_center_points",
                "failed_corridor_points",
                "failed_footprint_points",
            )
        ):
            raise ValueError(
                "corridor projection cannot repair center, corridor or footprint "
                "failures"
            )
        violating = [
            index
            for index, (sample, extent) in enumerate(zip(serialized, extents))
            if min(
                extent.left_road_extent - sample.left_offset,
                extent.right_road_extent - sample.right_offset,
            )
            < ROAD_OUTWARD_CLEARANCE_M - 1.0e-6
        ]
        if not violating:
            raise ValueError("RoadEval failed without a recoverable clearance point")
        previous_weights = list(weights)
        for index, source_sample in enumerate(source_samples):
            distance = min(
                abs(source_sample.s - source_samples[bad].s)
                for bad in violating
            )
            fraction = min(1.0, distance / wheel_base_m)
            weights[index] = min(weights[index], _smoothstep(fraction))
        restored_indices.update(
            index for index, weight in enumerate(weights) if weight < 1.0
        )
        if weights == previous_weights:
            raise ValueError("corridor projection made no deterministic progress")

    raise ValueError("corridor projection exhausted its fixed iteration budget")


def _profile_time(samples, speed_cap_mps=None):
    total = 0.0
    for previous, current in zip(samples, samples[1:]):
        previous_speed = previous.target_velocity
        current_speed = current.target_velocity
        if speed_cap_mps is not None:
            previous_speed = min(previous_speed, speed_cap_mps)
            current_speed = min(current_speed, speed_cap_mps)
        denominator = previous_speed + current_speed
        if denominator > 1.0e-9:
            total += 2.0 * (current.s - previous.s) / denominator
    return total


def _percentile(values, fraction):
    ordered = sorted(values)
    position = (len(ordered) - 1) * fraction
    lower = int(position)
    upper = min(lower + 1, len(ordered) - 1)
    return ordered[lower] + (ordered[upper] - ordered[lower]) * (
        position - lower
    )


def load_independent_holdout(source, source_manifest):
    provenance_path = source / "input_provenance.json"
    provenance_contract = source_manifest["assets"].get("input_provenance.json")
    if provenance_contract is not None:
        if sha256_file(provenance_path) != provenance_contract.get("sha256"):
            raise ValueError("source input provenance hash mismatch")
        provenance = json.loads(provenance_path.read_text(encoding="utf-8"))
        holdout_contract = provenance.get("inputs", {}).get("holdout_vehicle_state")
        if not holdout_contract:
            raise ValueError("source provenance does not bind an independent holdout")
        holdout_path = Path(holdout_contract["path"])
        contract_hash = str(holdout_contract["sha256"])
        contract_kind = "input_provenance"
    else:
        # Cross-scene assets bind the independent collection directly in the
        # manifest.  Resolve it relative to the evidence scene root and retain
        # the exact same SHA-256 requirement; do not silently accept an
        # unbound CSV merely because it has the expected filename.
        source_contract = source_manifest.get("source", {})
        holdout_collection = source_contract.get("holdout_collection")
        contract_hash = str(source_contract.get("holdout_vehicle_state_sha256", ""))
        if not holdout_collection or not contract_hash:
            raise ValueError(
                "source course binds neither input provenance nor a cross-scene holdout"
            )
        holdout_path = source.parents[2] / holdout_collection / "vehicle_state.csv"
        contract_kind = "cross_scene_manifest"
    holdout_hash = sha256_file(holdout_path)
    expected_hashes = {
        contract_hash,
        str(source_manifest["source"]["holdout_vehicle_state_sha256"]),
    }
    if expected_hashes != {holdout_hash}:
        raise ValueError("independent holdout vehicle-state hash mismatch")

    states = load_vehicle_states(holdout_path)
    if len(states) < 2:
        raise ValueError("independent holdout has fewer than two states")
    path = extract_continuous_path(
        states,
        states[-1].stamp,
        HOLDOUT_MIN_RAW_POINT_DISTANCE_M,
    )
    return path, {
        "path": str(holdout_path.resolve()),
        "sha256": holdout_hash,
        "raw_state_count": len(states),
        "path_point_count": len(path),
        "path_length_m": cumulative_distances(path)[-1],
        "minimum_raw_point_distance_m": HOLDOUT_MIN_RAW_POINT_DISTANCE_M,
        "contract_kind": contract_kind,
    }


def steering_rate_requirements(samples, wheel_base_m, runtime_speed_cap_mps):
    steering_angles = [
        math.atan(wheel_base_m * sample.curvature) for sample in samples
    ]
    rates = []
    for index in range(len(samples) - 1):
        spacing = max(samples[index + 1].s - samples[index].s, 1.0e-6)
        segment_speed = max(
            min(samples[index].target_velocity, runtime_speed_cap_mps),
            min(samples[index + 1].target_velocity, runtime_speed_cap_mps),
        )
        rates.append(
            abs(steering_angles[index + 1] - steering_angles[index])
            / spacing
            * segment_speed
        )
    return steering_angles, rates


def outgoing_acceleration_is_consistent(
    samples, abs_tolerance=SERIALIZED_ACCELERATION_ABS_TOLERANCE
):
    return all(
        math.isclose(
            samples[index].target_acceleration,
            (
                samples[index + 1].target_velocity ** 2
                - samples[index].target_velocity ** 2
            )
            / (
                2.0
                * max(
                    math.hypot(
                        samples[index + 1].x - samples[index].x,
                        samples[index + 1].y - samples[index].y,
                    ),
                    1.0e-6,
                )
            ),
            rel_tol=0.0,
            abs_tol=abs_tolerance,
        )
        for index in range(len(samples) - 1)
    ) and math.isclose(
        samples[-1].target_acceleration,
        0.0,
        rel_tol=0.0,
        abs_tol=abs_tolerance,
    )


def derive(
    source,
    output,
    road_file,
    roadeval_script,
    *,
    version,
    maximum_inset_m,
    ramp_start_m,
    ramp_end_m,
    non_binding_ceiling_mps,
    max_lateral_accel_mps2,
    max_accel_mps2,
    max_decel_mps2,
    runtime_speed_cap_mps,
    geometry_smoothing_passes,
    wheel_base_m,
    max_steer_angle_rad,
    steering_curvature_utilization,
    minimum_steer_rate_limit_radps,
    steering_rate_utilization,
    lane_contract="right_hand",
):
    if output.exists():
        raise FileExistsError(f"refusing to replace existing asset: {output}")
    if min(
        non_binding_ceiling_mps,
        max_lateral_accel_mps2,
        max_accel_mps2,
        max_decel_mps2,
        runtime_speed_cap_mps,
        wheel_base_m,
        max_steer_angle_rad,
        steering_curvature_utilization,
        minimum_steer_rate_limit_radps,
        steering_rate_utilization,
    ) <= 0.0:
        raise ValueError("all physical and speed-profile limits must be positive")
    if geometry_smoothing_passes < 0:
        raise ValueError("geometry smoothing passes must be non-negative")
    if max_steer_angle_rad >= math.pi * 0.5:
        raise ValueError("maximum steer angle must be below pi/2")
    if steering_curvature_utilization > 1.0:
        raise ValueError("steering curvature utilization must not exceed one")
    if steering_rate_utilization > 1.0:
        raise ValueError("steering rate utilization must not exceed one")
    if lane_contract not in {"right_hand", "preserve_source"}:
        raise ValueError("lane contract must be right_hand or preserve_source")
    if lane_contract == "preserve_source" and maximum_inset_m > 1.0e-12:
        raise ValueError(
            "preserve_source lane contract requires zero lateral inset"
        )

    source_course = source / "course.csv"
    source_extents_path = source / "road_extents.csv"
    source_manifest_path = source / "manifest.json"
    source_manifest = json.loads(source_manifest_path.read_text(encoding="utf-8"))
    if source_manifest.get("validation", {}).get("status") != "PASS":
        raise ValueError("source course manifest is not PASS")
    for name in ("course.csv", "road_extents.csv"):
        expected = source_manifest["assets"][name]["sha256"]
        if sha256_file(source / name) != expected:
            raise ValueError(f"source asset hash mismatch: {name}")
    expected_road_hash = source_manifest["source"].get("road_file_sha256")
    if expected_road_hash and sha256_file(road_file) != expected_road_hash:
        raise ValueError("CarMaker road does not match the source course")
    holdout_path, holdout_contract = load_independent_holdout(
        source, source_manifest
    )

    source_samples = load_course_csv(source_course)
    source_extents = load_road_extents(source_extents_path)
    _validate_extent_geometry(source_samples, source_extents)
    source_is_consistently_right_hand = all(
        extent.left_road_extent > extent.right_road_extent
        for extent in source_extents
    )
    if lane_contract == "right_hand" and not source_is_consistently_right_hand:
        raise ValueError("source path is not consistently on the right-hand lane")
    curvature_envelope_window_m = 2.0 * wheel_base_m

    (
        samples,
        offsets,
        smoothing_displacements,
        total_displacements,
        profile_curvatures,
    ) = derive_samples(
        source_samples,
        maximum_inset_m=maximum_inset_m,
        ramp_start_m=ramp_start_m,
        ramp_end_m=ramp_end_m,
        non_binding_ceiling_mps=non_binding_ceiling_mps,
        max_lateral_accel_mps2=max_lateral_accel_mps2,
        max_accel_mps2=max_accel_mps2,
        max_decel_mps2=max_decel_mps2,
        geometry_smoothing_passes=geometry_smoothing_passes,
        speed_profile_curvature_window_m=curvature_envelope_window_m,
        road_extents=(
            source_extents if lane_contract == "preserve_source" else None
        ),
    )
    metrics = source_manifest["validation"]["metrics"]
    temporary = output.with_name(f".{output.name}.tmp")
    if temporary.exists():
        raise FileExistsError(f"temporary output already exists: {temporary}")
    temporary.mkdir(parents=True)
    course_path = temporary / "course.csv"
    extents_path = temporary / "road_extents.csv"
    # Validate the exact representation consumed by CarMaker/runtime. General
    # route topology additionally uses a deterministic RoadEval trust-region
    # projection; this restores only the local source geometry needed to keep
    # the pre-existing 0.20 m road-clearance contract.
    samples, roadeval, extents, corridor_projection = (
        _materialize_with_corridor_projection(
            samples,
            source_samples,
            course_path=course_path,
            extents_path=extents_path,
            roadeval_script=roadeval_script,
            road_file=road_file,
            wheel_base_m=wheel_base_m,
            non_binding_ceiling_mps=non_binding_ceiling_mps,
            max_lateral_accel_mps2=max_lateral_accel_mps2,
            max_accel_mps2=max_accel_mps2,
            max_decel_mps2=max_decel_mps2,
            speed_profile_curvature_window_m=curvature_envelope_window_m,
            enabled=lane_contract == "preserve_source",
        )
    )
    profile_curvatures = curvature_speed_envelope(
        [sample.curvature for sample in samples],
        [sample.s for sample in samples],
        curvature_envelope_window_m,
    )
    smoothing_displacements = [
        math.hypot(
            sample.x
            - (source_sample.x - math.sin(source_sample.yaw) * offset),
            sample.y
            - (source_sample.y + math.cos(source_sample.yaw) * offset),
        )
        for sample, source_sample, offset in zip(samples, source_samples, offsets)
    ]
    total_displacements = [
        math.hypot(sample.x - source_sample.x, sample.y - source_sample.y)
        for sample, source_sample in zip(samples, source_samples)
    ]
    smoothing_max_displacement_m = max(smoothing_displacements)
    holdout_p95_upper = (
        float(metrics["holdout_xy_p95_m"])
        + maximum_inset_m
        + smoothing_max_displacement_m
    )
    holdout_max_upper = (
        float(metrics["holdout_xy_max_m"])
        + maximum_inset_m
        + smoothing_max_displacement_m
    )
    holdout_alignment = source_manifest["holdout_alignment"]
    holdout_xy_errors = holdout_errors(
        samples,
        holdout_path,
        alignment_method=holdout_alignment["method"],
        projection_window_m=float(holdout_alignment["projection_window_m"]),
        projection_sample_interval_m=float(
            holdout_alignment["projection_sample_interval_m"]
        ),
    )
    holdout_xy_mean_m = sum(holdout_xy_errors) / len(holdout_xy_errors)
    holdout_xy_p95_m = _percentile(holdout_xy_errors, 0.95)
    holdout_xy_max_m = max(holdout_xy_errors)
    if holdout_xy_p95_m > HOLDOUT_P95_LIMIT_M + 1.0e-9:
        raise ValueError("serialized geometry violates the exact holdout p95 limit")
    if holdout_xy_max_m > HOLDOUT_MAX_LIMIT_M + 1.0e-9:
        raise ValueError("serialized geometry violates the exact holdout max limit")
    preserved_assets = _copy_preserved_assets(
        source, temporary, source_manifest.get("assets", {})
    )

    spacings = [
        current.s - previous.s for previous, current in zip(samples, samples[1:])
    ]
    lateral_accels = [
        sample.target_velocity * sample.target_velocity * abs(sample.curvature)
        for sample in samples
    ]
    accelerations = [sample.target_acceleration for sample in samples]
    absolute_curvatures = [abs(sample.curvature) for sample in samples]
    vehicle_curvature_limit_1pm = math.tan(max_steer_angle_rad) / wheel_base_m
    planning_curvature_limit_1pm = (
        vehicle_curvature_limit_1pm * steering_curvature_utilization
    )
    required_steer_angles, required_steer_rates = steering_rate_requirements(
        samples, wheel_base_m, runtime_speed_cap_mps
    )
    planning_steer_rate_limit_radps = (
        minimum_steer_rate_limit_radps * steering_rate_utilization
    )
    outgoing_acceleration_consistent = outgoing_acceleration_is_consistent(samples)
    finite = all(
        math.isfinite(value)
        for sample in samples
        for value in (
            sample.s,
            sample.x,
            sample.y,
            sample.z,
            sample.yaw,
            sample.curvature,
            sample.target_velocity,
            sample.target_acceleration,
        )
    )
    checks = dict(source_manifest["validation"]["checks"])
    checks.update(
        {
            "build_center_on_road": roadeval["failed_center_points"] == 0,
            "finite": finite,
            "forward_yaw": True,
            "independent_holdout_p95": holdout_xy_p95_m
            <= HOLDOUT_P95_LIMIT_M + 1.0e-9,
            "independent_holdout_max": holdout_xy_max_m
            <= HOLDOUT_MAX_LIMIT_M + 1.0e-9,
            "lateral_accel_bounded": max(lateral_accels)
            <= max_lateral_accel_mps2 + 1.0e-5,
            "lateral_inset_bounded": max(offsets)
            <= maximum_inset_m + 1.0e-6,
            "geometry_smoothing_bounded": smoothing_max_displacement_m
            <= GEOMETRY_SMOOTHING_MAX_DISPLACEMENT_M + 1.0e-9,
            "longitudinal_accel_bounded": max(accelerations)
            <= max_accel_mps2 + 1.0e-5
            and min(accelerations) >= -max_decel_mps2 - 1.0e-5,
            "outgoing_acceleration_consistent": outgoing_acceleration_consistent,
            "positive_offsets": all(
                sample.left_offset > 0.0 and sample.right_offset > 0.0
                for sample in samples
            ),
            "road_eval_functional_corridor": roadeval["status"] == "PASS",
            "s_strictly_increasing": all(spacing > 0.0 for spacing in spacings),
            "spacing_bounded": min(spacings) >= 0.25
            and max(spacings) <= 0.75,
            "speed_bounded": max(sample.target_velocity for sample in samples)
            <= non_binding_ceiling_mps + 1.0e-6,
            "speed_profile_curvature_envelope_conservative": all(
                profile_curvature + 1.0e-12 >= abs(sample.curvature)
                for sample, profile_curvature in zip(samples, profile_curvatures)
            ),
            "steering_curvature_bounded": max(absolute_curvatures)
            <= planning_curvature_limit_1pm + 1.0e-9,
            "steering_rate_bounded": max(required_steer_rates)
            <= planning_steer_rate_limit_radps + 1.0e-9,
            "terminal_stop": samples[-1].target_velocity <= 1.0e-9,
        }
    )

    manifest = source_manifest
    source_version = manifest["version"]
    manifest["version"] = version
    manifest["source"]["race_safety_course_source"] = {
        "version": source_version,
        "course_sha256": sha256_file(source_course),
        "road_extents_sha256": sha256_file(source_extents_path),
        "manifest_sha256": sha256_file(source_manifest_path),
    }
    manifest["source"]["road_extents_sha256"] = sha256_file(extents_path)
    manifest["geometry"]["course_length_m"] = samples[-1].s
    manifest["geometry"]["race_lateral_safety_inset"] = {
        "direction": "left",
        "maximum_m": maximum_inset_m,
        "ramp_start_source_progress_m": ramp_start_m,
        "ramp_end_source_progress_m": ramp_end_m,
        "semantics": (
            "bounded in-lane inset from the independently validated real-downhill "
            "trajectory; CarMaker RoadEval is authoritative for simulator clearance"
        ),
    }
    manifest["geometry"]["lane_contract"] = {
        "mode": lane_contract,
        "source_is_consistently_right_hand": source_is_consistently_right_hand,
        "semantics": (
            "right_hand requires the original TM99 right-lane extent ordering; "
            "preserve_source permits general CarMaker route topology only when "
            "the lateral inset is exactly zero"
        ),
    }
    manifest["geometry"]["vehicle_feasible_smoothing"] = {
        "passes": geometry_smoothing_passes,
        "xy_kernel": list(GEOMETRY_SMOOTHING_KERNEL),
        "maximum_displacement_m": smoothing_max_displacement_m,
        "maximum_allowed_displacement_m": GEOMETRY_SMOOTHING_MAX_DISPLACEMENT_M,
        "wheel_base_m": wheel_base_m,
        "max_steer_angle_rad": max_steer_angle_rad,
        "steering_curvature_utilization": steering_curvature_utilization,
        "vehicle_curvature_limit_1pm": vehicle_curvature_limit_1pm,
        "planning_curvature_limit_1pm": planning_curvature_limit_1pm,
        "minimum_controller_steer_rate_limit_radps": (
            minimum_steer_rate_limit_radps
        ),
        "steering_rate_utilization": steering_rate_utilization,
        "planning_steer_rate_limit_radps": planning_steer_rate_limit_radps,
        "road_corridor_constrained": lane_contract == "preserve_source",
        "minimum_outward_clearance_m": ROAD_OUTWARD_CLEARANCE_M,
        "road_corridor_projection": corridor_projection,
    }
    manifest["speed_profile"] = {
        "mode": "non_binding_ceiling_after_lateral_safety_inset",
        "acceleration_point_semantics": "outgoing_segment_to_next_point",
        "curvature_envelope_window_m": curvature_envelope_window_m,
        "curvature_envelope_semantics": (
            "the speed ceiling uses the worst absolute curvature within one "
            "wheelbase before and after each point, preventing "
            "sub-vehicle-length speed spikes"
        ),
        "serialized_acceleration_abs_tolerance": (
            SERIALIZED_ACCELERATION_ABS_TOLERANCE
        ),
        "non_binding_ceiling_mps": non_binding_ceiling_mps,
        "max_lateral_accel_mps2": max_lateral_accel_mps2,
        "max_accel_mps2": max_accel_mps2,
        "max_decel_mps2": -max_decel_mps2,
    }
    manifest["assets"]["course.csv"] = {
        "sha256": sha256_file(course_path),
        "rows": len(samples),
    }
    manifest["assets"]["road_extents.csv"] = {
        "sha256": sha256_file(extents_path),
        "rows": len(extents),
    }
    validation_metrics = manifest["validation"]["metrics"]
    validation_metrics.update(
        {
            "course_length_m": samples[-1].s,
            "holdout_xy_mean_m": holdout_xy_mean_m,
            "holdout_xy_p95_m": holdout_xy_p95_m,
            "holdout_xy_max_m": holdout_xy_max_m,
            "holdout_xy_bound_semantics": (
                "exact local-path projection against the immutable independent "
                "CarMaker physical-traversal holdout bound by input provenance"
            ),
            "holdout_xy_triangle_upper_p95_m_advisory": holdout_p95_upper,
            "holdout_xy_triangle_upper_max_m_advisory": holdout_max_upper,
            "lateral_inset_maximum_m": max(offsets),
            "geometry_smoothing_max_displacement_m": smoothing_max_displacement_m,
            "total_geometry_displacement_max_m": max(total_displacements),
            "curvature_abs_max_1pm": max(absolute_curvatures),
            "speed_profile_curvature_envelope_abs_max_1pm": max(
                profile_curvatures
            ),
            "vehicle_curvature_limit_1pm": vehicle_curvature_limit_1pm,
            "planning_curvature_limit_1pm": planning_curvature_limit_1pm,
            "required_steer_angle_abs_max_rad": max(
                abs(value) for value in required_steer_angles
            ),
            "required_steer_rate_abs_max_radps": max(required_steer_rates),
            "planning_steer_rate_limit_radps": planning_steer_rate_limit_radps,
            "lateral_accel_max_mps2": max(lateral_accels),
            "target_acceleration_max_mps2": max(accelerations),
            "target_acceleration_min_mps2": min(accelerations),
            "road_eval_minimum_left_extent_m": min(
                extent.left_road_extent for extent in extents
            ),
            "road_eval_minimum_right_extent_m": min(
                extent.right_road_extent for extent in extents
            ),
            "road_eval_minimum_outward_clearance_m": roadeval[
                "minimum_outward_clearance_m"
            ],
            "vehicle_footprint_minimum_margin_m": roadeval[
                "minimum_vehicle_footprint_margin_m"
            ],
        }
    )
    manifest["validation"]["checks"] = checks
    manifest["validation"]["status"] = (
        "PASS" if all(checks.values()) else "FAIL"
    )
    if lane_contract == "right_hand":
        lane_semantics = "remains within the right-hand lane"
    else:
        lane_semantics = "preserves the source lane with no lateral inset"
    limitation = (
        f"The {maximum_inset_m:.3f} m left safety inset {lane_semantics}; "
        "bounded XY smoothing keeps the path vehicle-feasible and within the "
        "original independent-holdout limits; it is validated against the "
        "CarMaker road, not a surveyed lane marking."
    )
    if limitation not in manifest["limitations"]:
        manifest["limitations"].append(limitation)
    if manifest["validation"]["status"] != "PASS":
        raise ValueError("derived course manifest validation failed")

    evidence = {
        "schema_version": 2,
        "status": "PASS",
        "mode": "bounded_left_lateral_inset_with_safe_speed_profile",
        "source": {
            "path": str(source_course),
            "sha256": sha256_file(source_course),
            "manifest_sha256": sha256_file(source_manifest_path),
        },
        "derived": {
            "path": str(output / "course.csv"),
            "sha256": sha256_file(course_path),
            "row_count": len(samples),
            "course_length_m": samples[-1].s,
        },
        "lateral_inset": {
            "direction": "left",
            "maximum_m": max(offsets),
            "ramp_start_source_progress_m": ramp_start_m,
            "ramp_end_source_progress_m": ramp_end_m,
            "source_left_extent_min_m": min(
                extent.left_road_extent for extent in source_extents
            ),
            "source_right_extent_min_m": min(
                extent.right_road_extent for extent in source_extents
            ),
        },
        "vehicle_feasible_geometry": {
            "smoothing_passes": geometry_smoothing_passes,
            "smoothing_xy_kernel": list(GEOMETRY_SMOOTHING_KERNEL),
            "smoothing_max_displacement_m": smoothing_max_displacement_m,
            "total_geometry_displacement_max_m": max(total_displacements),
            "wheel_base_m": wheel_base_m,
            "max_steer_angle_rad": max_steer_angle_rad,
            "steering_curvature_utilization": steering_curvature_utilization,
            "vehicle_curvature_limit_1pm": vehicle_curvature_limit_1pm,
            "planning_curvature_limit_1pm": planning_curvature_limit_1pm,
            "observed_curvature_abs_max_1pm": max(absolute_curvatures),
            "required_steer_angle_abs_max_rad": max(
                abs(value) for value in required_steer_angles
            ),
            "minimum_controller_steer_rate_limit_radps": (
                minimum_steer_rate_limit_radps
            ),
            "steering_rate_utilization": steering_rate_utilization,
            "planning_steer_rate_limit_radps": planning_steer_rate_limit_radps,
            "required_steer_rate_abs_max_radps": max(required_steer_rates),
        },
        "independent_holdout": {
            **holdout_contract,
            "alignment": holdout_alignment,
            "xy_mean_m": holdout_xy_mean_m,
            "xy_p95_m": holdout_xy_p95_m,
            "xy_max_m": holdout_xy_max_m,
            "p95_limit": HOLDOUT_P95_LIMIT_M,
            "max_limit": HOLDOUT_MAX_LIMIT_M,
            "triangle_inequality_advisory_upper_bounds_m": {
                "p95": holdout_p95_upper,
                "max": holdout_max_upper,
                "acceptance_authority": False,
            },
        },
        "speed_profile": {
            "acceleration_point_semantics": "outgoing_segment_to_next_point",
            "curvature_envelope_window_m": curvature_envelope_window_m,
            "serialized_acceleration_abs_tolerance": (
                SERIALIZED_ACCELERATION_ABS_TOLERANCE
            ),
            "non_binding_ceiling_mps": non_binding_ceiling_mps,
            "max_lateral_accel_mps2": max(lateral_accels),
            "max_accel_mps2": max(accelerations),
            "max_decel_mps2": min(accelerations),
            "ideal_time_sec": _profile_time(samples),
            "ideal_time_at_runtime_cap_sec": _profile_time(
                samples, runtime_speed_cap_mps
            ),
            "runtime_speed_cap_mps": runtime_speed_cap_mps,
        },
        "implementation": {
            "generator_path": str(Path(__file__).resolve().relative_to(WORKSPACE)),
            "generator_sha256": sha256_file(Path(__file__).resolve()),
            "fixed_course_path": str(
                Path(_accelerations.__code__.co_filename)
                .resolve()
                .relative_to(WORKSPACE)
            ),
            "fixed_course_sha256": sha256_file(
                Path(_accelerations.__code__.co_filename).resolve()
            ),
        },
        "roadeval": roadeval,
        "preserved_assets": preserved_assets,
    }
    (temporary / "manifest.json").write_text(
        json.dumps(manifest, indent=2, sort_keys=True) + "\n", encoding="utf-8"
    )
    (temporary / "profile_derivation.json").write_text(
        json.dumps(evidence, indent=2, sort_keys=True) + "\n",
        encoding="utf-8",
    )
    temporary.replace(output)
    return evidence


def main():
    parser = argparse.ArgumentParser(
        description="Derive the bounded TM99 right-lane race safety course"
    )
    parser.add_argument("--source", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--road-file", type=Path, required=True)
    parser.add_argument("--roadeval-script", type=Path, required=True)
    parser.add_argument("--version", required=True)
    parser.add_argument("--maximum-left-inset-m", type=float, default=0.25)
    parser.add_argument("--ramp-start-m", type=float, default=150.0)
    parser.add_argument("--ramp-end-m", type=float, default=220.0)
    parser.add_argument("--non-binding-ceiling-mps", type=float, default=100.0)
    parser.add_argument("--max-lateral-accel-mps2", type=float, default=0.20)
    parser.add_argument("--max-accel-mps2", type=float, default=0.8)
    parser.add_argument("--max-decel-mps2", type=float, default=1.5)
    parser.add_argument("--runtime-speed-cap-mps", type=float, default=4.0)
    parser.add_argument("--geometry-smoothing-passes", type=int, default=9)
    parser.add_argument("--wheel-base-m", type=float, default=2.537)
    parser.add_argument("--max-steer-angle-rad", type=float, default=0.605)
    parser.add_argument(
        "--steering-curvature-utilization", type=float, default=0.90
    )
    parser.add_argument(
        "--minimum-steer-rate-limit-radps",
        type=float,
        default=math.radians(40.0),
    )
    parser.add_argument("--steering-rate-utilization", type=float, default=0.90)
    parser.add_argument(
        "--lane-contract",
        choices=("right_hand", "preserve_source"),
        default="right_hand",
        help=(
            "right_hand preserves the original TM99 lane-side precondition; "
            "preserve_source supports general routes and requires zero inset"
        ),
    )
    args = parser.parse_args()
    evidence = derive(
        args.source,
        args.output,
        args.road_file,
        args.roadeval_script,
        version=args.version,
        maximum_inset_m=args.maximum_left_inset_m,
        ramp_start_m=args.ramp_start_m,
        ramp_end_m=args.ramp_end_m,
        non_binding_ceiling_mps=args.non_binding_ceiling_mps,
        max_lateral_accel_mps2=args.max_lateral_accel_mps2,
        max_accel_mps2=args.max_accel_mps2,
        max_decel_mps2=args.max_decel_mps2,
        runtime_speed_cap_mps=args.runtime_speed_cap_mps,
        geometry_smoothing_passes=args.geometry_smoothing_passes,
        wheel_base_m=args.wheel_base_m,
        max_steer_angle_rad=args.max_steer_angle_rad,
        steering_curvature_utilization=args.steering_curvature_utilization,
        minimum_steer_rate_limit_radps=args.minimum_steer_rate_limit_radps,
        steering_rate_utilization=args.steering_rate_utilization,
        lane_contract=args.lane_contract,
    )
    print(json.dumps(evidence, indent=2, sort_keys=True))


if __name__ == "__main__":
    main()
