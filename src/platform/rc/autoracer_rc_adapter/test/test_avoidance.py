"""Metric scenarios independent of camera appearance or the optimizer internals."""
from dataclasses import replace
import math

import numpy as np
import pytest

from autoracer_rc_adapter.avoidance import Grid, GridTracker, Limits, Obstacle, Planner


def limits(**kwargs):
    # Correctness tests do not enforce shared-machine wall-clock scheduling.
    return replace(Limits(2., 1., 1., 1., .2, .2, budget=1.), **kwargs)


def grid():
    return Grid(np.zeros((100, 200), dtype=np.int8), .1, (-2., -5.), 10.)


def reference():
    x = np.arange(0., 16., .25)
    return np.column_stack([x, x*0, x*0+2.])


def run(g=None, r=None, speed=.5, objects=(), **kwargs):
    return Planner(limits(**kwargs)).plan(g or grid(), reference() if r is None else r,
        (0., 0., 0.), speed, 0., 10.05, objects)


def dynamics(result, c=None):
    c = c or limits()
    assert len(result.xy) >= 4, result.reason
    assert np.isfinite(result.xy).all()
    assert result.speed[-1] == 0
    assert np.all(result.speed >= 0) and max(result.speed) <= c.speed+1e-6
    ds = np.linalg.norm(np.diff(result.xy, axis=0), axis=1)
    a = np.diff(result.speed**2)/(2*ds)
    assert min(a) >= -c.decel-1e-5
    assert max(a) <= c.accel+1e-5
    k = np.gradient(np.unwrap(result.yaw), np.r_[0, np.cumsum(ds)])
    assert np.max(abs(np.arctan(c.wheelbase*k))) <= c.steering+.01
    assert np.max(result.speed**2*abs(k)) <= c.lateral+.01
    assert np.all(np.diff(result.times) > 0)


def test_clear_follows_reference_and_preserves_inputs():
    g, r = grid(), reference()
    before = g.cells.copy(), r.copy()
    out = run(g, r)
    assert out.state == 'FOLLOW'
    assert max(abs(out.xy[:, 1])) < .01
    dynamics(out)
    np.testing.assert_array_equal(g.cells, before[0])
    np.testing.assert_array_equal(r, before[1])


@pytest.mark.parametrize('obstacle_y', [-.3, 0., .3])
def test_static_obstacle_continuous_bypass(obstacle_y):
    g = grid()
    yc = int((obstacle_y+5)/.1)
    g.cells[yc-3:yc+3, 80:86] = 100
    out = run(g)
    assert out.state == 'BYPASS', out.reason
    dynamics(out)
    # Independent conservative axis-aligned check through the obstacle station.
    near = (out.xy[:, 0] >= 5.2) & (out.xy[:, 0] <= 6.9)
    assert np.all(abs(out.xy[near, 1]-obstacle_y) > .60)
    assert abs(out.xy[-1, 1]) < .10


def test_whole_vehicle_not_only_center_is_checked():
    g = grid()
    g.cells[50:52, 80:86] = 100
    out = run(g)
    assert out.state == 'BYPASS'
    near = (out.xy[:, 0] >= 5.3) & (out.xy[:, 0] <= 6.8)
    assert np.min(abs(out.xy[near, 1])) > .35


def test_blocked_road_stops_before_vehicle_front_hits_wall():
    g = grid()
    g.cells[:, 80:86] = 100
    out = run(g)
    assert out.state == 'STOP', out.reason
    dynamics(out)
    assert out.xy[-1, 0]+limits().front < 6.-limits().stopping_margin


def test_unknown_is_not_free_and_does_not_invent_route():
    g = grid()
    g.cells[:, 80:] = -1
    out = run(g)
    assert out.state == 'STOP'
    assert out.xy[-1, 0]+limits().front < 6.
    assert run(replace(g, cells=np.full_like(g.cells, -1))).state == 'UNAVAILABLE'


def test_higher_speed_cannot_claim_impossible_stop():
    g = grid()
    g.cells[:, 40:] = 100
    out = run(g, speed=2.)
    assert out.state == 'UNAVAILABLE'
    assert len(out.xy) == 0


def test_pedestrian_crossing_changes_speed_or_stops():
    obj = Obstacle((4., 2.), (0., -.6), .3)
    out = run(objects=(obj,))
    assert out.state == 'STOP', out.reason
    dynamics(out)
    assert out.xy[-1, 0] < 3.
    # Check actual time-indexed body centers against the independent motion model.
    for xy, yaw, t in zip(out.xy, out.yaw, out.times):
        obstacle_xy = np.array(obj.xy)+np.array(obj.velocity)*(t+.25)
        for along in np.linspace(-.13, .75, 10):
            center = xy+along*np.array([np.cos(yaw), np.sin(yaw)])
            assert np.linalg.norm(center-obstacle_xy) > .6


def test_stopped_vehicle_waits_with_known_free_footprint():
    g = grid()
    g.cells[:, 34:] = 100
    out = run(g, speed=0.)
    assert out.state == 'STOP', out.reason
    assert np.all(out.speed == 0)


@pytest.mark.parametrize('value', [float('nan'), float('inf'), -1., 5.])
def test_invalid_speed_rejected(value):
    assert run(speed=value).state == 'UNAVAILABLE'


@pytest.mark.parametrize('stamp', [9., 10.1, float('nan')])
def test_stale_future_and_nonfinite_stamp(stamp):
    assert run(replace(grid(), stamp=stamp)).state == 'UNAVAILABLE'


def test_bad_grid_and_bad_reference_fail_closed():
    g = grid()
    g.cells[0, 0] = 50
    assert run(g).state == 'UNAVAILABLE'
    r = reference()
    r[4] = r[3]
    assert run(r=r).state == 'UNAVAILABLE'
    r = reference()
    r[4, 1] = np.nan
    assert run(r=r).state == 'UNAVAILABLE'


def test_deadline_discards_output():
    out = run(budget=1e-8)
    assert out.reason == 'PLANNING_DEADLINE'
    assert not len(out.xy)


def test_explicit_stop_in_reference_is_never_raised():
    r = reference()
    r[30:, 2] = 0
    out = run(r=r)
    assert out.state != 'UNAVAILABLE'
    assert np.all(out.speed[30:] == 0)


def test_tracker_world_motion_and_missed_observation():
    tracker = GridTracker()
    g = grid()
    g.cells[40:44, 80:84] = 100
    tracker.update(g)
    g2 = replace(g, cells=np.roll(g.cells, 1, axis=0), stamp=10.1)
    objects = tracker.update(g2)
    assert len(objects) == 1
    assert objects[0].velocity[1] > .1
    empty = replace(g, cells=np.zeros_like(g.cells), stamp=10.2)
    assert len(tracker.update(empty)) == 1
    with pytest.raises(ValueError):
        tracker.update(empty)


def test_stationary_wall_not_replaced_by_prediction_disk():
    tracker = GridTracker()
    g = grid()
    g.cells[10:12, 30:180] = 100
    tracker.update(g)
    assert tracker.update(replace(g, stamp=10.1))
    for i in range(2, 7): objects = tracker.update(replace(g, stamp=10.+i*.1))
    assert objects == ()


def test_same_scene_does_not_flip_bypass_side():
    g = grid()
    g.cells[47:53, 80:86] = 100
    planner = Planner(limits())
    outs = [planner.plan(g, reference(), (0., 0., 0.), .5, 0., 10.05) for _ in range(4)]
    assert all(o.state == 'BYPASS' for o in outs)
    signs = [np.sign(o.xy[np.argmax(abs(o.xy[:, 1])), 1]) for o in outs]
    assert len(set(signs)) == 1


def test_measured_dynamics_is_consumed_without_scalar_override():
    class RestrictiveDynamics:
        max_speed = 1.
        def curvature_speed(self, k, ceiling): return min(.6, ceiling)
        def longitudinal_limit(self, low, high, k, acceleration, bound): return min(.3, bound)
    p = Planner(limits(), RestrictiveDynamics())
    out = p.plan(grid(), reference(), (0., 0., 0.), .3, 0., 10.05)
    assert len(out.xy)
    assert max(out.speed) <= .6
    assert max(out.acceleration) <= .3+1e-5


def test_bicycle_closed_loop_passes_obstacle_and_returns_to_route():
    """A simple test follower, not evidence for the production MPC or vehicle."""
    cells = np.zeros((100, 240), np.int8)
    cells[46:54, 95:103] = 100
    xx = np.arange(0., 21., .25)
    ref = np.column_stack([xx, xx*0, xx*0+1.])
    p = Planner(limits(speed=1., accel=.6, decel=.8, lateral=.8))
    x = y = yaw = v = steer = 0.
    for i in range(400):
        t = 10.+i*.05
        out = p.plan(Grid(cells, .1, (-2., -5.), t), ref, (x, y, yaw), v, steer, t+.02)
        assert len(out.xy), (i, out.reason)
        s = np.r_[0., np.cumsum(np.linalg.norm(np.diff(out.xy, axis=0), axis=1))]
        look = min(.7, s[-1])
        gx, gy = [np.interp(look, s, out.xy[:, k]) for k in (0, 1)]
        ly = -math.sin(yaw)*(gx-x)+math.cos(yaw)*(gy-y)
        target = math.atan2(2*.6*ly, max(.01, (gx-x)**2+(gy-y)**2))
        vv = float(np.interp(.2, out.times, out.speed))
        steer += float(np.clip(target-steer, -.85*.05, .85*.05))
        steer = float(np.clip(steer, -.349, .349))
        v += float(np.clip(vv-v, -.8*.05, .6*.05))
        v = max(0., v)
        yaw += v/.6*math.tan(steer)*.05
        x += v*math.cos(yaw)*.05
        y += v*math.sin(yaw)*.05
        for along in np.linspace(-.13, .75, 10):
            cx, cy = x+along*math.cos(yaw), y+along*math.sin(yaw)
            dx, dy = max(7.5-cx, 0., cx-8.3), max(-.4-cy, 0., cy-.4)
            assert math.hypot(dx, dy) >= .3, ('collision', i)
        if x > 14.:
            break
    assert x > 14. and abs(y) < .25, ('failed to rejoin', x, y)
