"""Numerical checks for standalone open-course racing algorithms."""

import numpy as np
import pytest

from autoracer_planning import racing


def test_previous_open_course_results():
    # Samples from a6d47d9, evaluated before moving the implementation.
    s = np.arange(0, 120, .5)
    xy = np.c_[s, .50 * np.sin(s * .35)]
    elevation = .03 * s + .1 * np.sin(s * .15)
    bounds = np.full_like(xy, 3.)
    params = dict(width=1.7, max_speed=15., rough=np.zeros(len(s), dtype=bool))
    first = racing.racing_line(xy, bounds, **params)
    line = racing.racing_line(xy, bounds, corridor=bounds, seed=xy, **params)
    limits = np.full(len(s), 15.)
    reference = racing.envelope(
        line, elevation, limits, bank=.02 * np.sin(.31 * s),
        requested=np.where((s > 40) & (s < 55), 6., 15.),
    )
    simple = racing.profile(line, elevation, limits, max_speed=15.)
    adaptive = racing.adaptive(xy, elevation, limits, max_speed=15.)
    values = np.c_[first[:, 1], line[:, 1], reference[:, 2:], simple[:, 2], adaptive[:, 2]]
    np.testing.assert_allclose(
        values[[28, 48, 79, 114, 161, 211]],
        [
            [-.168264046, -.160466437, 6.435745283, .022915955, 7.013550929, 6.900492684],
            [.042868232, .057979571, 8.645042764, .017171123, 9.171730511, 7.631416842],
            [.038066156, .088454463, 6.409223898, .043676862, 11.771203262, 7.655398050],
            [.019955532, .020871821, 6.639167532, .020891649, 14.137064159, 7.634641979],
            [-.007735203, .015949735, 10.961282445, .042164797, 13.552826341, 8.339152037],
            [.284309126, .247584764, 8.576471525, .015919325, 8.153722132, 7.891130662],
        ],
        atol=2e-7, rtol=0,
    )


def test_vehicle_and_road_constraints_are_inputs():
    xy = np.c_[np.arange(200), np.zeros(200)]
    bounds = np.full_like(xy, 1.1)
    rough = np.zeros(len(xy), dtype=bool)
    permitted = racing.racing_line(xy, bounds, width=.5, max_speed=6., rough=rough)
    np.testing.assert_allclose(permitted, xy)
    with pytest.raises(ValueError, match="insufficient road"):
        racing.racing_line(xy, bounds, width=1.7, max_speed=6., rough=rough)
    with pytest.raises(ValueError, match="rough road"):
        racing.racing_line(xy, bounds, width=.5, max_speed=6., rough=rough[:-1])


@pytest.mark.parametrize("maximum", [10 / 3.6, 20 / 3.6, 60 / 3.6])
def test_restriction_changes_braking_before_and_after_station(maximum):
    xy = np.c_[np.arange(450), np.zeros(450)]
    limits = np.full(len(xy), maximum)
    limits[220] = .5
    speed = racing.envelope(xy, np.zeros(len(xy)), limits)[:, 2]
    assert speed.max() == maximum
    assert speed[0] == speed[-1] == 0.
    assert speed[220] == .5
    assert speed[219] < maximum and speed[221] < maximum
    for invalid in (-1., np.nan, np.inf):
        limits[220] = invalid
        with pytest.raises(ValueError, match="invalid speed limits"):
            racing.envelope(xy, np.zeros(len(xy)), limits)


def test_track_bounds_keep_signs_and_narrow_sections():
    axis = np.arange(5.)
    center = np.c_[axis, np.zeros_like(axis)]
    s = np.arange(.5, 4.)
    xy = np.c_[s, [.5, -.5, 0., .25]]
    bounds = np.array([[4., 3.], [4., 1.], [5., 3.], [3., 2.5]])
    limits = np.c_[3 + .5 * axis, 2 - .1 * axis]
    params = dict(road_bounds=(4., 2.), window=3)
    edges, corridor = racing.track_bounds(xy, bounds, center, s, limits, **params)
    np.testing.assert_allclose(edges, [[3.5, 2.5], [4., 1.], [4., 2.], [3., 2.25]])
    np.testing.assert_allclose(corridor, [[2.75, 1.35], [2.75, 1.35], [4.25, 1.35], [4.25, 1.75]])
    fixed, missing = racing.track_bounds(xy, bounds, center, s, None, **params)
    np.testing.assert_array_equal(fixed, edges)
    assert missing is None
    with pytest.raises(ValueError, match="projection"):
        racing.track_bounds(xy, bounds, center, s + 1, limits, **params)
    with pytest.raises(ValueError, match="limits"):
        racing.track_bounds(xy, bounds, center, s, limits[:-1], **params)


def test_response_fit_preserves_validation_split():
    # Numerical reference computed before the extraction with the same uniform trace.
    dt = .02
    t = dt * np.arange(5000)
    speed = 10 + 2 * np.sin(.4 * t)
    k = .05 * np.sin(1.6 * t)
    rate = k * speed
    yaw = np.cumsum(rate) * dt
    beta = (.4 - .006 * speed * speed) * k
    xy = np.cumsum(np.c_[speed * np.cos(yaw + beta), speed * np.sin(yaw + beta)], axis=0) * dt
    command = (1 + .00025 * speed * speed) * k + (.13 + .003 * speed) * np.gradient(k, dt)
    args = dict(period_s=dt, baseline=(.00032, .145, .005, .34, -.0085))
    before = racing.identify_response(t, xy, yaw, speed, rate, command, **args)
    assert (before["train"], before["test"]) == (2567, 1713)
    np.testing.assert_allclose(
        before["response"] + before["transient"] + before["slip_validation_rad"],
        [.000268917975, .130525563233, .003014112581, .448740072113, -.005498875332,
         .446702622338, -.005485391708, .000468384598, .001727728858, -.000096406787,
         .000414622985, .000053573696], atol=1e-10, rtol=0,
    )
    command[3200:] += 1.
    after = racing.identify_response(t, xy, yaw, speed, rate, command, **args)
    assert before["response"] == after["response"]
    assert before["inverse_per_m"][1] < .001 and after["inverse_per_m"][1] > .8
    with pytest.raises(ValueError, match="excitation"):
        racing.identify_response(t, xy, yaw, speed, np.zeros_like(rate), command, **args)
    t[10] = t[9]
    with pytest.raises(ValueError, match="observations"):
        racing.identify_response(t, xy, yaw, speed, rate, command, **args)
