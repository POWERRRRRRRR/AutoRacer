"""Fixed-course geometry and speed derivations with no simulator dependencies."""

from dataclasses import replace
import math

import pytest

from autoracer_planning.course_geometry import (
    derive_samples,
    lateral_offset,
    outgoing_acceleration_is_consistent,
    profile_time,
    project_corridor,
    sample_displacements,
    smooth_xy_geometry,
    steering_rate_requirements,
)
from autoracer_planning.fixed_course import CourseSample, RoadExtentSample, load_course_csv, write_course_csv


LIMITS = dict(
    non_binding_ceiling_mps=100.0,
    max_lateral_accel_mps2=0.2,
    max_accel_mps2=0.8,
    max_decel_mps2=1.5,
    speed_profile_curvature_window_m=2.0,
)


def line():
    return [
        CourseSample(float(i), float(i), 0.0, 0.1 * i, 0.0, 0.0, 1.0, 1.0, 0.0, 0.0)
        for i in range(7)
    ]


def edges(samples, left=2.0, right=2.0):
    return [
        RoadExtentSample(i, s.s, s.x, s.y, s.yaw, True, left, right)
        for i, s in enumerate(samples)
    ]


def test_ramp_and_smoothing_preserve_endpoints_and_height():
    assert [lateral_offset(s, 0.4, 1, 5) for s in (0, 1, 2, 3, 5, 6)] == pytest.approx(
        [0.0, 0.0, 0.0625, 0.2, 0.4, 0.4]
    )
    xyz = [(0, 0, 0), (1, 1, 2), (2, 0, 1)]
    assert smooth_xy_geometry(xyz, 2) == [xyz[0], (1, 0.25, 2), xyz[2]]
    with pytest.raises(ValueError, match="interval"):
        lateral_offset(0, 1, 2, 2)
    with pytest.raises(ValueError, match="non-negative"):
        smooth_xy_geometry(xyz, -1)


def test_corridor_limits_only_normal_displacement_and_preserves_source():
    source = line()
    source[3] = replace(source[3], x=3.1, y=0.6)
    settings = dict(maximum_inset_m=0, ramp_start_m=1, ramp_end_m=5,
                    geometry_smoothing_passes=1, **LIMITS)
    widths = edges(source, right=1.25)
    samples, offsets, smoothed, total, profile = derive_samples(source, road_extents=widths, **settings)
    assert source[3].y == 0.6
    assert samples[3].x == 3.1
    assert samples[3].y == pytest.approx(0.55)
    assert smoothed[3] == pytest.approx(0.05)
    assert smoothed == total
    assert [s.z for s in samples] == [s.z for s in source]
    assert all(k >= abs(s.curvature) for k, s in zip(profile, samples))
    assert sample_displacements(samples, source, offsets) == (smoothed, total)
    with pytest.raises(ValueError, match="populations differ"):
        derive_samples(source, road_extents=widths[1:], **settings)


def test_profile_serialization_steering_and_outgoing_acceleration(tmp_path):
    source = line()
    samples, offsets, _, _, profile = derive_samples(
        source, maximum_inset_m=0.25, ramp_start_m=1, ramp_end_m=5,
        geometry_smoothing_passes=0, **LIMITS
    )
    assert [s.y for s in samples] == offsets
    assert samples[0].target_velocity == samples[-1].target_velocity == 0
    assert all(s.target_velocity**2 * k <= 0.2 + 1e-12 for s, k in zip(samples, profile))
    path = tmp_path / "course.csv"
    write_course_csv(path, samples)
    rounded = load_course_csv(path)
    assert outgoing_acceleration_is_consistent(rounded)
    assert profile_time(rounded, 0.25) > profile_time(rounded)
    angles, rates = steering_rate_requirements(rounded, 1.9, 0.25)
    assert angles[2] == pytest.approx(math.atan(1.9 * rounded[2].curvature))
    assert rates[1] == pytest.approx(abs(angles[2] - angles[1]) * 0.25 / (rounded[2].s - rounded[1].s))
    for index in (1, -1):
        damaged = rounded.copy()
        damaged[index] = replace(rounded[index], target_acceleration=99.0)
        assert not outgoing_acceleration_is_consistent(damaged)


def test_corridor_restoration_is_local_and_rejects_stalled_iterations():
    source = line()
    proposed = [replace(s, y=0.4) for s in source]

    def measure(samples, stuck=False):
        widths = edges(samples)
        accepted = not stuck and samples[3].y == 0.0
        if not accepted:
            widths[3] = replace(widths[3], left_road_extent=1.1)
        return samples, widths, accepted, {"accepted": accepted}

    options = dict(minimum_clearance_m=0.2, wheel_base_m=2.0, **LIMITS)
    restored, report, _, progress = project_corridor(proposed, source, evaluate=measure, **options)
    assert report["accepted"]
    assert progress == {"iterations": 1, "restored_point_count": 3, "restored_indices": [2, 3, 4]}
    assert [s.y for s in restored] == pytest.approx([0.4, 0.4, 0.2, 0.0, 0.2, 0.4, 0.4])
    assert restored[3].target_velocity > 0.0
    assert outgoing_acceleration_is_consistent(restored)
    with pytest.raises(ValueError, match="no deterministic progress"):
        project_corridor(proposed, source, evaluate=lambda rows: measure(rows, True), **options)
    with pytest.raises(ValueError, match="exhausted"):
        project_corridor(proposed, source, evaluate=measure, maximum_iterations=0, **options)
