"""Regression checks for the open-course speed planner, independent of a simulator."""

from dataclasses import replace

import pytest

from autoracer_planning.fixed_course import CourseSample
from autoracer_planning.speed_constraints import constrained_speed_profile


LIMITS = dict(
    maximum_speed_mps=5.,
    maximum_lateral_acceleration_mps2=1.8,
    maximum_acceleration_mps2=1.2,
    maximum_deceleration_mps2=1.7,
    wheel_base_m=1.9,
    maximum_steering_angle_rad=.7,
    maximum_steering_rate_radps=.5,
)
ZONE = dict(speed_zones=[(12., 14., 1.2)], maximum_combined_acceleration_mps2=2.)


@pytest.fixture
def course():
    return [
        CourseSample(.5*i, .5*i, 0., 0., 0., .14 if 10 <= i <= 14 else 0., 2., 2., 9., 0.)
        for i in range(41)
    ]


def test_open_course_profile_and_zone_transitions(course):
    profile = constrained_speed_profile(course, **LIMITS, **ZONE)
    speeds = [p.target_velocity for p in profile.samples]
    # Frozen samples from the pre-extraction tool at a6d47d9.
    assert [speeds[i] for i in (5, 9, 12, 15, 23, 29, 35)] == pytest.approx(
        [2.449489743, .961612869, 1.633480605, .961612869, 1.772004515, 1.624807681, 2.915475947]
    )
    assert speeds[0] == speeds[-1] == 0.
    assert speeds[24:29] == [1.2] * 5
    assert profile.metrics["ideal_time_sec"] == pytest.approx(13.0554613344)
    assert profile.steering_rate_limited_segments == 2
    assert profile.metrics["required_steering_rate_max_radps"] == pytest.approx(.5)
    assert all(profile.checks.values())
    for before, after in zip(course, profile.samples):
        assert before == replace(after, target_velocity=9., target_acceleration=0.)
    for i, (v, following) in enumerate(zip(speeds, speeds[1:])):
        acceleration = (following**2 - v**2) / (2 * .5)
        assert profile.samples[i].target_acceleration == pytest.approx(acceleration)
        assert -1.700001 <= acceleration <= 1.200001
        assert (v**2 * course[i].curvature)**2 + acceleration**2 <= 2.**2 + 1.e-6


def test_jerk_solver_limits_actual_acceleration_changes(course):
    profile = constrained_speed_profile(course, **LIMITS, **ZONE, maximum_longitudinal_jerk_mps3=.8)
    assert profile.constraints["longitudinal_optimizer"]["solver_status"] == 0
    assert profile.metrics["ideal_time_sec"] == pytest.approx(15.98465304155)
    speeds = [p.target_velocity for p in profile.samples]
    times = [1. / (v + w) for v, w in zip(speeds, speeds[1:])]
    for i in range(1, len(times)):
        change = profile.samples[i].target_acceleration - profile.samples[i-1].target_acceleration
        assert abs(change) <= .8 * .5 * (times[i] + times[i-1]) + 1.e-6


def test_curvature_gradient_cap_and_discrete_jerk_gate_are_distinct(course):
    args = dict(**LIMITS, maximum_curvature_gradient_lateral_jerk_mps3=.1)
    profile = constrained_speed_profile(course, **args)
    for i in (9, 10, 14, 15):
        assert profile.samples[i].target_velocity == pytest.approx(.709491706)
    assert profile.metrics["discrete_lateral_jerk_max_mps3"] == pytest.approx(.522141025)
    with pytest.raises(ValueError, match="discrete_lateral_jerk_bounded"):
        constrained_speed_profile(course, **args, maximum_discrete_lateral_jerk_mps3=.5)


@pytest.mark.parametrize("override, reason", [
    (dict(speed_zones=[(3., 5., 1.), (2., 4., 2.)]), "overlap"),
    (dict(speed_zones=[(-1., 1., 1.)]), "inside"),
    (dict(speed_zones=[(1., 2., float("nan"))]), "finite"),
    (dict(maximum_steering_angle_rad=.2), "steering-angle"),
    (dict(maximum_longitudinal_jerk_mps3=0.), "longitudinal-jerk"),
    (dict(maximum_combined_acceleration_mps2=-1.), "combined-acceleration"),
])
def test_invalid_limits(course, override, reason):
    with pytest.raises(ValueError, match=reason):
        constrained_speed_profile(course, **{**LIMITS, **override})


def test_invalid_geometry(course):
    with pytest.raises(ValueError, match="two samples"):
        constrained_speed_profile([], **LIMITS)
    with pytest.raises(ValueError, match="strictly increasing"):
        constrained_speed_profile(course[::-1], **LIMITS)
    course[3] = replace(course[3], curvature=float("nan"))
    with pytest.raises(ValueError, match="finite"):
        constrained_speed_profile(course, **LIMITS)
