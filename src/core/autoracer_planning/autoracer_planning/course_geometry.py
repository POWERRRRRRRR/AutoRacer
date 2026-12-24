"""Adjust open fixed courses from measured road extents and vehicle limits.

All geometry is in metres. Acceleration and deceleration limits are positive
magnitudes. A corridor evaluator supplies the measured extents of each candidate.
"""

from dataclasses import replace
import math

from .fixed_course import (
    CourseBuildConfig,
    _accelerations,
    _curvature,
    _forward_yaws,
    _velocity_profile,
    cumulative_distances,
    curvature_speed_envelope,
)


GEOMETRY_SMOOTHING_KERNEL = (0.25, 0.50, 0.25)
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
    if len(smoothed) < 3:
        return smoothed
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


def samples_from_points(
    source_samples,
    points,
    *,
    non_binding_ceiling_mps,
    max_lateral_accel_mps2,
    max_accel_mps2,
    max_decel_mps2,
    speed_profile_curvature_window_m,
):
    """Recompute station, yaw, curvature and speed while preserving source widths and height."""
    if len(points) < 2 or len(source_samples) != len(points):
        raise ValueError("course and point populations must match and contain at least two points")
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
    minimum_clearance_m=CourseBuildConfig.road_edge_margin_m,
):
    """Apply a smooth left inset and optionally bound smoothing along each local normal."""
    if not math.isfinite(minimum_clearance_m) or minimum_clearance_m < 0.0:
        raise ValueError("minimum road clearance must be finite and non-negative")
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
            # stationing and makes the road-corridor bound explicit before
            # measuring the derived corridor.
            lateral = -math.sin(source.yaw) * dx + math.cos(source.yaw) * dy
            left_slack = max(
                0.0,
                extent.left_road_extent
                - source.left_offset
                - offset
                - minimum_clearance_m,
            )
            right_slack = max(
                0.0,
                extent.right_road_extent
                - source.right_offset
                + offset
                - minimum_clearance_m,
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
    samples, profile_curvatures = samples_from_points(
        source_samples,
        points,
        non_binding_ceiling_mps=non_binding_ceiling_mps,
        max_lateral_accel_mps2=max_lateral_accel_mps2,
        max_accel_mps2=max_accel_mps2,
        max_decel_mps2=max_decel_mps2,
        speed_profile_curvature_window_m=speed_profile_curvature_window_m,
    )
    smoothing_displacements, total_displacements = sample_displacements(
        samples, source_samples, offsets
    )
    return (
        samples,
        offsets,
        smoothing_displacements,
        total_displacements,
        profile_curvatures,
    )


def sample_displacements(samples, source_samples, offsets):
    """Separate smoothing displacement from total displacement, also after CSV rounding."""
    if len(samples) != len(source_samples) or len(samples) != len(offsets):
        raise ValueError("course and offset populations differ")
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
    return smoothing_displacements, total_displacements


def project_corridor(
    samples,
    source_samples,
    *,
    evaluate,
    minimum_clearance_m,
    wheel_base_m,
    non_binding_ceiling_mps,
    max_lateral_accel_mps2,
    max_accel_mps2,
    max_decel_mps2,
    speed_profile_curvature_window_m,
    maximum_iterations=8,
):
    """Restore the original geometry locally around insufficient clearance.

    evaluate(candidate) returns measured samples, extents, acceptance and an
    opaque report. It must reject any failure that cannot be repaired by
    reducing displacement. Recompute the speed profile on every new candidate.
    """
    if len(samples) < 2 or len(samples) != len(source_samples):
        raise ValueError("course populations differ or have fewer than two points")
    if not math.isfinite(wheel_base_m) or wheel_base_m <= 0.0:
        raise ValueError("wheel base must be finite and positive")
    if not math.isfinite(minimum_clearance_m) or minimum_clearance_m < 0.0:
        raise ValueError("minimum road clearance must be finite and non-negative")
    original_points = [(sample.x, sample.y, sample.z) for sample in samples]
    source_points = [(sample.x, sample.y, sample.z) for sample in source_samples]
    weights = [1.0] * len(samples)
    restored_indices = set()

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
            samples, _ = samples_from_points(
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
        serialized, extents, accepted, report = evaluate(samples)
        if len(serialized) != len(samples) or len(extents) != len(samples):
            raise ValueError("measured course and extent populations differ")
        if accepted:
            return serialized, report, extents, {
                "iterations": iteration,
                "restored_point_count": len(restored_indices),
                "restored_indices": sorted(restored_indices),
            }
        violating = [
            index
            for index, (sample, extent) in enumerate(zip(serialized, extents))
            if min(
                extent.left_road_extent - sample.left_offset,
                extent.right_road_extent - sample.right_offset,
            )
            < minimum_clearance_m - 1.0e-6
        ]
        if not violating:
            raise ValueError("corridor evaluation failed without a recoverable clearance point")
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


def profile_time(samples, speed_cap_mps=None):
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
    """Check serialized acceleration against each outgoing XY segment and terminal stop."""
    expected = _accelerations(
        [(sample.x, sample.y, sample.z) for sample in samples],
        [sample.target_velocity for sample in samples],
    )
    return bool(samples) and all(
        math.isclose(sample.target_acceleration, value, rel_tol=0.0, abs_tol=abs_tolerance)
        for sample, value in zip(samples, expected)
    )
