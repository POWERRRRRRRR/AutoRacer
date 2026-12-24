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


@pytest.mark.parametrize('side', [-1., 1.])
def test_open_preview_rejoins_after_successive_bypasses(side):
    """A second obstruction may leave only a short clear stretch to recover."""
    def approach(scene, objects=(), enable=True):
        pl = Planner(limits(horizon=4.5))
        if enable:
            pl._preview_target = 1.155
            pl._correction_band = .8
        pose = (0., side*.32, -side*.1)
        return pl.plan(scene, reference(), pose, 1.155, 0., 10.05, objects)

    result = approach(grid())
    assert result.reason == 'VERIFIED'
    x, y = result.xy.T
    assert x[-1] > 4. and np.max(abs(y[x >= 2.])) < .03
    assert min(y*side) > -.04
    # A forecast and a physical obstruction must retain priority.
    dynamic = approach(grid(), (Obstacle((3., 2.), (0., -.1), .1),))
    assert dynamic.state == 'STOP' and dynamic.xy[-1, 0] < 2.
    distant = approach(grid(), (Obstacle((3., 4.), (0., .1), .1),))
    assert distant.reason == 'VERIFIED' and abs(distant.xy[8, 1]) > .05
    assert abs(approach(grid(), enable=False).xy[8, 1]) > .05
    blocked = grid()
    blocked.cells[49:51, 46:49] = 100
    assert approach(blocked).reason == 'NO_VERIFIED_STOPPING_PATH'
    obstacle = grid()
    obstacle.cells[49:51, 56:59] = 100
    detour = approach(obstacle)
    assert detour.reason == 'VERIFIED'
    assert min(abs(detour.xy[13:16, 1])) > .45


@pytest.mark.parametrize('side', [-1., 1.])
def test_exit_recovery_keeps_the_fixed_arc_beside_the_rear_wheel(side):
    pl = Planner(limits(horizon=4.5))
    pl._preview_target = 1.155
    pl._correction_band = 1.2
    cells = np.zeros((240, 240), np.int8)
    cells[128:132, 118:123] = 100
    if side > 0.:
        cells = np.flipud(cells).copy()
    g = Grid(cells, .05, (-6., -6.), 10.)
    result = pl.plan(g, reference(), (0., side*.10, side*.03), 1.155, 0., 10.05)
    assert result.reason == 'VERIFIED'
    assert np.all(result.xy[:3, 1]*side >= .099)
    assert max(abs(result.xy[7:, 1])) < .03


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


def test_qp_rejects_infeasible_deadline_and_corrupt_solution(monkeypatch):
    from autoracer_rc_adapter.avoidance import native_algorithms
    import time
    p = Planner(limits())
    lo, hi = -np.ones(19), np.ones(19)
    zeros = np.zeros_like(lo)

    def solve():
        return p._qp(lo, hi, zeros, .25, zeros, zeros[:3])

    assert np.allclose(solve(), 0.)
    lo[3] = hi[3] = 1.  # A one-metre step violates the curvature constraints.
    assert solve() is None
    lo[3], hi[3] = -1., 1.
    assert np.allclose(solve(), 0.)  # Infeasible solve did not poison the cache.
    p.deadline = time.monotonic() - .01
    assert solve() is None
    p.deadline = math.inf
    for bad in (np.nan, 2.0):
        def corrupt(*args):
            args[-1][:] = bad
            return 0
        monkeypatch.setattr(native_algorithms(), 'indoor_qp_solve', corrupt)
        assert solve() is None


def test_crossing_predictions_and_expiry_from_last_measurement():
    tracker = GridTracker()
    g = grid()
    def frame(step, positions):
        cells = np.zeros_like(g.cells)
        for x in positions:
            cells[45:47, x:x+2] = 100
        return tracker.update(replace(g, stamp=10.+step*.1, cells=cells))

    for step in range(4):
        a, b = frame(step, [40+2*step, 56-2*step])
    assert a.velocity[0] > 1.5 and b.velocity[0] < -1.5
    # No observations at the crossing. Keep the two identities when order reverses.
    lost = frame(4, [])
    assert lost[0].uncertainty > a.uncertainty
    a, b = frame(5, [46, 50])
    assert a.xy[0] > b.xy[0] and a.velocity[0] > 0 > b.velocity[0]
    assert len(frame(9, [])) == 2
    assert not frame(10, [])


def test_new_track_after_half_second_gap_is_not_static():
    tracker = GridTracker()
    g = grid()
    g.cells[44:48, 55:59] = 100
    for t in (10., 10.2, 10.4, 10.6):
        result = tracker.update(replace(g, stamp=t))
    assert not result
    assert tracker.update(replace(g, stamp=11.1))[0].growth == .5


def test_departure_rechecks_changed_arrival_and_dwell():
    c = limits(speed=.5, accel=2., horizon=4.5, stopping_margin=.3, departure_speed=.3)
    p = Planner(c)
    route = reference()
    route[:, 2] = .5

    def solve(config, *objects):
        return Planner(config).plan(grid(), route, (0., 0., 0.), 0., 0., 10.05, objects)

    nominal = solve(replace(c, departure_speed=0.))
    launched = solve(c, Obstacle((-4., 0.), (0., 0.), .25))
    assert launched.speed[0] == .3 and launched.times[1] < nominal.times[1]
    # This object clears before the measured-speed trajectory arrives, but
    # intersects the faster departure. Keep the first sample and timing intact.
    crossing = Obstacle((1.85, 3.), (0., -2.), .1, .1, 0.)
    def safe(r):
        return p._clear_in_time(r.xy, r.yaw, r.times, (crossing,), .05)
    assert safe(nominal) and not safe(launched)
    rejected = solve(c, crossing)
    np.testing.assert_array_equal(rejected.speed, nominal.speed)
    np.testing.assert_array_equal(rejected.times, nominal.times)
    np.testing.assert_array_equal(rejected.acceleration, nominal.acceleration)


@pytest.mark.parametrize('resolution', [.05, float(np.float32(.05))])
def test_partial_silhouette_in_moving_raster_and_real_translation(resolution):
    tracker = GridTracker()

    def frame(k, motion=0):
        cells = np.zeros((100, 100), dtype=np.int8)
        # Alternate near returns while retaining the same front surface.
        x = 51-k
        cells[41+motion:45+motion, x] = 100
        cells[40+motion, x+3] = 100
        if k % 2:
            cells[40+motion, x+1] = 100
        return tracker.update(Grid(cells, resolution, (k*.05, 0.), 1.+.05*k))

    for k in range(22):
        predictions = frame(k)
        assert len(tracker.tracks) == 1
        if k >= 12:
            assert not predictions
    moved = frame(22, 2)
    assert len(moved) == 1 and moved[0].velocity[1] > .1
    missed = tracker.update(Grid(np.zeros((100, 100), np.int8), resolution, (0., 0.), 2.15))
    assert missed[0].uncertainty > moved[0].uncertainty


def test_new_long_obstacle_covers_all_hits_without_reaching_ego():
    cells = np.zeros((240, 240), dtype=np.int8)
    cells[80:160, 186] = 100
    g = Grid(cells, float(np.float32(.05)), (-6., -6.), 1.)
    tracker = GridTracker()
    objects = tracker.update(g)
    assert 1 < len(objects) <= 22
    assert all(o.growth == .5 and o.radius < .4 for o in objects)
    for row in range(80, 160):
        point = np.array([186.5, row+.5])*g.resolution+g.origin
        assert any(math.dist(point, o.xy)+g.resolution/math.sqrt(2) <= o.radius+1e-7
                   for o in objects)
    assert min(o.xy[0]-o.radius for o in objects) > 3.
    assert not tracker.update(replace(g, stamp=1.5, cells=np.zeros_like(cells)))


def test_grazing_view_reveals_second_face_then_surface_moves():
    tracker = GridTracker()
    grid = Grid(np.zeros((80, 80), np.int8), .05, (-2., -2.), 1.)

    def advance(k, face, translation=0):
        cells = np.zeros_like(grid.cells)
        cells[30:35, 30+translation] = 100
        cells[34, 31+translation] = 100
        if face:
            cells[29, 30+translation:35+translation] = 100
        return tracker.update(replace(grid, stamp=1.+k*.05, cells=cells))

    for k in range(18):
        advance(k, False)
    for k in range(18, 34):
        assert not advance(k, True)
    assert advance(34, True, 2)[0].growth > 0.


def test_batched_motion_check_matches_explicit_body_and_dwell():
    planner = Planner(limits())
    c = planner.limits
    rng = np.random.default_rng(95)
    along = np.linspace(-c.rear, c.front, 6)
    radius = math.hypot(c.width/2, (along[1]-along[0])/2)+c.clearance
    for n in (1, 12, 150):
        for _ in range(10):
            xy = rng.normal(size=(n, 2))
            yaw = rng.uniform(-np.pi, np.pi, size=n)
            times = np.arange(n)*.04
            objects = [Obstacle(tuple(rng.uniform(-6, 6, 2)), tuple(rng.normal(size=2)), .14)
                       for _ in range(4)]
            explicit = True
            t = np.r_[times, times[-1]+np.arange(1, 5)*.25]+.1+c.latency
            idx = np.minimum(np.arange(len(t)), n-1)
            axis = np.column_stack((np.cos(yaw), np.sin(yaw)))
            disks = (xy[:, None]+axis[:, None]*along[:, None])[idx]
            for o in objects:
                center = np.array(o.xy)+t[:, None]*o.velocity
                gaps = np.linalg.norm(disks-center[:, None], axis=2).min(axis=1)
                if np.any(gaps <= radius+o.radius+o.uncertainty+t*o.growth):
                    explicit = False
            assert planner._dynamic_clear(xy, yaw, times, objects, .1) == explicit


def test_disappearing_part_of_static_surface_and_subsequent_motion():
    tracker = GridTracker()
    g = Grid(np.zeros((60, 60), np.int8), .05, (-1., -1.), 10.)

    def sample(k, occluded, delta=0):
        hits = np.zeros_like(g.cells)
        hits[10:14, 10+delta:12+delta] = 100
        if not occluded:
            hits[12:15, 14:16] = 100
        return tracker.update(replace(g, cells=hits, stamp=g.stamp+.05*k))

    for k in range(16):
        sample(k, False)
    for k in range(16, 29):
        assert not sample(k, True)
    obj, = sample(29, True, 1)
    assert obj.growth > 0 and obj.velocity[0] > 0.


def test_stopping_retry_keeps_reserve_out_of_motion_clock():
    c = limits(speed=.5, accel=2., horizon=4.5, stopping_margin=.3, departure_speed=.3)
    p = Planner(c)
    obstacle = Obstacle((3.37, .33), (0., 0.), .16)
    result = p.plan(grid(), reference(), (0., 0., 0.), .46, 0., 10.05, (obstacle,))
    assert result.state == 'STOP' and result.reason == 'VERIFIED'
    assert len(result.speed) >= 4 and max(result.speed) <= .46001
    assert np.count_nonzero(result.speed == 0.) == 1
    ds = np.linalg.norm(np.diff(result.xy, axis=0), axis=1)
    np.testing.assert_allclose(np.diff(result.times), 2*ds/(result.speed[:-1]+result.speed[1:]))
    assert result.times[-1] < 4.
    assert p._clear_in_time(result.xy, result.yaw, result.times, (obstacle,), .05)
    assert p.plan(grid(), reference(), (0., 0., 0.), 0., 0., 10.05, (obstacle,)).speed[0] == 0.


def test_missed_single_return_cannot_take_over_a_continuous_surface():
    tracker = GridTracker()

    def frame(k, x0=0, stray=None):
        cells = np.zeros((40, 40), np.int8)
        cells[10, 10+x0:15] = 100
        if stray is not None:
            cells[10+stray, 15] = 100
        return tracker.update(Grid(cells, float(np.float32(.05)), (0., 0.), 1.+k*.05))

    for k in range(15):
        frame(k)
    frame(15, stray=6)
    frame(16)
    frame(17)
    # The outer point vanished for two scans. A slightly different face
    # becomes visible, with four of the five original returns unchanged.
    objects = frame(18, x0=1, stray=4)
    assert len(objects) == 1
    assert objects[0].xy[1] > .79
    assert np.linalg.norm(objects[0].velocity) < .05
    assert objects[0].uncertainty > .10


@pytest.mark.parametrize("axis", [0, 1])
def test_grazing_single_hit_requires_a_settled_edge_and_no_moving_match(axis):
    """Site2 at 314 m. Rays skim the front corner and occasionally hit the side."""
    def probe(candidate=True):
        tracker = GridTracker()
        tracker._view_changes = candidate

        def frame(k, extra=(), pose=True, shift=0):
            cells = np.zeros((70, 70), np.int8)
            for x, y in [*((shift, j) for j in range(5)), *extra]:
                cells[(20+x, 20+y) if axis else (20+y, 20+x)] = 100
            sensor = np.array([-4.975+k*.03, -.16])
            objects = tracker.update(Grid(cells, float(np.float32(.05)), (-1., -1.), 1.+k*.05),
                                     (sensor[::-1] if axis else sensor) if pose else None)
            assert np.count_nonzero(cells == 100) == 5 + len(extra)
            return objects

        for k in range(18):
            previous = frame(k)
        assert not previous
        return frame

    step = probe()
    for k, x in enumerate((8, 7, 6, 4, 2, None, 7, None, 8), 18):
        assert not step(k, [] if x is None else [(x, 0)])
    assert step(27, shift=2)
    assert probe(False)(18, [(8, 0)])
    assert probe()(18, [(8, 0)], pose=False)
    assert probe()(18, [(8, -2)])
    assert probe()(18, [(-8, 0)])
    assert probe()(18, [(8, 0), (8, 1)])
    moving = probe()
    for k, y in enumerate((-4, -3, -2, -1, 0), 18):
        tracked = moving(k, [(8, y)])
        assert tracked and tracked[0].growth > 0.
    assert tracked[0].velocity[1-axis] > .3


@pytest.mark.parametrize("axis", [0, 1])
@pytest.mark.parametrize("skip", [None, 18, 19])
def test_grazing_stationary_corner_keeps_its_identity_only_on_the_same_ray(axis, skip):
    """Site2, 410.37 m. The common edge and the distant cell stay fixed."""
    res = float(np.float32(.05))
    edge = [(-1, 7), (0, 7), (1, 7), (1, 8), (2, 8)]

    def replay(extra, last_pose=(-.939, 4.051)):
        tr = GridTracker()
        tr._view_changes = True

        def frame(k, face, point, pose):
            cells = np.zeros((60, 60), np.int8)
            for x, y in face + ([point] if point is not None else []):
                cells[(25+x, 25+y) if axis else (25+y, 25+x)] = 100
            grid = Grid(cells, res, (-25.5*res, -25.5*res), 1.+k*.05)
            observer = None if pose is None else np.array(pose[::-1] if axis else pose)
            objects = tr.update(grid, observer)
            assert np.count_nonzero(cells == 100) == len(face) + int(point is not None)
            return objects

        for k in range(18):
            frame(k, edge, None, (-.950, 4.166))
        if skip != 18:
            assert not frame(18, edge[:2]+edge[3:], (0, 0), (-.950, 4.166))
        if skip != 19:
            assert not frame(19, edge, (0, 0), (-.944, 4.109))
        return frame(20, edge, extra, last_pose)

    assert not replay((0, 0))
    assert replay((-1, 0))
    assert replay((0, 0), None)
    assert replay((0, 0), (-2., 4.051))


def test_unchanged_recent_face_does_not_move_when_oldest_returns_age_out():
    tracker = GridTracker()
    base = {(0, y) for y in range(-1, 4)} | {(1, -1)}
    old = base | {(1, 2), (1, 3)}
    new = base | {(4, -1), (4, 0), (5, -1), (5, 0)}

    def frame(k, points, shift=0):
        cells = np.zeros((40, 40), np.int8)
        for x, y in points:
            cells[20+y, 20+x+shift] = 100
        return tracker.update(Grid(cells, float(np.float32(.05)), (-1., -1.), 1.+k*.05))

    for k in range(20):
        frame(k, old | {(4, 2), (4, 3), (5, 3)} if k < 12 else old)
    for k, points in enumerate([base, new-{(4, 0)}, new, new, new, new], 20):
        assert not frame(k, points)
    assert frame(26, new, 1)[0].growth > 0.
    assert frame(27, new, 2)[0].velocity[0] > 0.


@pytest.mark.parametrize("axis", [0, 1])
def test_field_visible_face_switch_keeps_the_side_but_not_a_translation(axis):
    """Site2 at 24.30 s. The lateral edge remains while the visible face changes."""
    side = {(-1, -5), (-1, -4), *((0, i) for i in range(-4, 1))}
    front = side | {(i, 0) for i in range(1, 5)}
    back = side | {(i, -5) for i in range(4)}

    def trial(view_changes):
        tracker = GridTracker()
        tracker._view_changes = view_changes

        def advance(k, mask):
            cells = np.zeros((48, 48), np.int8)
            for x, y in mask:
                cells[(20+x, 20+y) if axis else (20+y, 20+x)] = 100
            grid = Grid(cells, float(np.float32(.05)), (-1., -1.), 1.+.05*k)
            motion = tracker.update(grid)
            assert (cells == 100).sum() == len(mask)
            return motion

        for k in range(20):
            objects = advance(k, front)
        assert not objects
        for k in range(20, 25):
            assert not advance(k, side)
        changed = advance(25, back)
        if view_changes:
            assert not changed
            assert advance(26, {(x, y+2) for x, y in back})
            assert advance(27, set())  # Extrapolate a missed moving return.
        else:
            assert changed

    trial(False)
    trial(True)


def test_changes_of_viewpoint_do_not_hide_rigid_motion_or_relabel_a_new_object():
    # A 5 cm shift in the same direction as a possible change of view
    # still has a rigidly translated match. The new location must be tracked.
    tracker = GridTracker()
    tracker._view_changes = True
    grid = Grid(np.zeros((72, 72), np.int8), .05, (-1.8, -1.8), 1.)

    def step(k, delta):
        cells = np.zeros_like(grid.cells)
        cells[30:35, 30+delta:35+delta] = 100
        position = np.array([.10*k-1.5, -.8])
        return tracker.update(replace(grid, cells=cells, stamp=1.+.05*k), position)

    for k in range(16):
        objects = step(k, 0)
        if k == 0:
            assert objects and objects[0].growth > 0
    assert not objects
    moved = step(16, 1)
    assert moved and moved[0].velocity[0] > 0.
    assert step(17, 2)


def _oblique_returns():
    edge = {(-8, -6), (-8, -5), (-7, -5), (-6, -5), (-6, -4), (-5, -4), (-4, -4),
            (-4, -3), (-3, -3), (-3, -2), (-2, -2), (-1, -1), (0, -1), (0, 0)}
    front = edge | {(-2, 2), (-2, 3), (-1, -2), (-1, 1), (-1, 2)}
    return edge, front


def test_oblique_face_switch_requires_a_rigid_shared_edge():
    from autoracer_rc_adapter.avoidance import _Track
    edge, front = _oblique_returns()
    rear = edge | {(-10, -3), (-9, -6), (-9, -5), (-9, -4)}
    assert _Track._opposite_faces(front, rear, (-2, -1))
    assert not _Track._opposite_faces(front, edge, (-2, -1))
    assert not _Track._opposite_faces(front, rear | {(-14, -5)}, (-2, -1))
    assert not _Track._opposite_faces(front, {(x-2, y-1) for x, y in front}, (-2, -1))


@pytest.mark.parametrize("moving_at", [3, 8])
@pytest.mark.parametrize("shift", [(1, 0), (-1, 0), (0, -1), (0, 1)])
@pytest.mark.parametrize("skipped", [(), (19,), (27, 30)])
def test_oblique_face_switch_outlives_old_view_but_not_translation(moving_at, shift, skipped):
    """Site2 near 471.95 m, a fixed box followed by a one-cell translation."""
    edge, front = _oblique_returns()
    side = edge | {(-1, -2)}
    back = (side - {(-4, -4), (0, 0)}) | {(-10, -3), (-9, -5), (-9, -4)}
    late = (back - {(-1, -2)}) | {(-10, -4), (-9, -6)}
    switch = [back, back | {(-10, -4)}, back | {(-10, -4), (0, 0), (-4, -4)},
              late, late - {(-8, -5)}, late | {(-4, -4)}, late, late]
    masks = [front]*20 + [side]*10 + switch[:moving_at]
    tracker = GridTracker()
    tracker._view_changes = True

    def advance(k, mask):
        cells = np.zeros((48, 48), np.int8)
        for x, y in mask:
            cells[y+20, x+20] = 100
        return tracker.update(Grid(cells, float(np.float32(.05)), (-1., -1.), 1.+.05*k))

    for k, mask in enumerate(masks):
        if k in skipped:
            continue
        moving = advance(k, mask)
        if k >= 19:
            assert not moving
    dx, dy = shift
    assert advance(len(masks), {(x+dx, y+dy) for x, y in masks[-1]})

@pytest.mark.parametrize("axis", [0, 1])
def test_fixed_edge_can_associate_grazing_returns_without_early_stationary_clearance(axis):
    """A long side glimpsed just before the 0.5 s static confirmation at Site2."""
    res = float(np.float32(.05))

    def stepper():
        tr = GridTracker()
        tr._view_changes = True

        def step(k, stray=None, move=0):
            sensor = np.array([.47-.006*k, -5.65+.057*k])
            cells = np.zeros((64, 64), np.int8)
            cells[30+move, 30:35] = 100
            if stray is not None:
                x, y = stray
                cells[30+y, 30+x] = 100
            grid = Grid(cells.T.copy() if axis else cells, res, (-30.5*res, -30.5*res), 1.+.05*k)
            result = tr.update(grid, sensor[::-1] if axis else sensor)
            assert np.count_nonzero(grid.cells == 100) == 5+int(stray is not None)
            if k < 10:
                assert result
            return result
        return step

    step = stepper()
    for k in range(8):
        step(k)
    assert step(8, (-1, 6))
    for k in range(9, 13):
        step(k)
    for k, depth in enumerate((7, 8, 9, None, None, 8, 6, 9, 6, 8), 13):
        assert not step(k, None if depth is None else (-1, depth))
    # Losing the shared edge, an independent nearby track or a separated
    # return cannot use the ray overlap test to suppress motion.
    assert step(23, move=1)
    for other in ((-2, 6), (-1, 12), (-1, -6)):
        check = stepper()
        for k in range(13):
            check(k)
        assert check(13, other)
    check = stepper()
    for k in range(13):
        check(k)
    for k, x in enumerate((-4, -3, -2, -1), 13):
        assert check(k, (x, 7))


@pytest.mark.parametrize("axis", [0, 1])
def test_grazing_edge_uses_current_observation_time_for_association(axis):
    """Count the current rigid return, without shortening motion confirmation."""
    res = float(np.float32(.05))

    def run(last, offset=-1, missing=None, moved=False):
        tracker = GridTracker()
        tracker._view_changes = True
        for k in range(6):
            stamp = last if k == 5 else .05*k
            cells = np.zeros((64, 64), np.int8)
            if k != missing:
                row = 30 - int(moved and k == 5)
                cells[row, 30:35] = 100
            if k == 5:
                cells[36, 30+offset] = 100
            sensor = np.array([.47-.006*k, -5.65+.057*k])
            grid = Grid(cells.T.copy() if axis else cells, res, (-30.5*res, -30.5*res), 1.+stamp)
            forecasts = tracker.update(grid, sensor[::-1] if axis else sensor)
        assert forecasts and all(o.growth > 0. for o in forecasts)
        assert np.count_nonzero(grid.cells == 100) == 6
        return sorted(len(t.points) for t in tracker.tracks)

    assert run(.250) == [6]
    assert run(.249) == [1, 5]
    assert run(.250, offset=-3) == [1, 5]
    assert run(.250, missing=3) == [1, 5]
    assert run(.250, moved=True) == [1, 5]


@pytest.mark.parametrize("axis", [0, 1])
@pytest.mark.parametrize("mirror", [-1, 1])
@pytest.mark.parametrize("delta", [(1, 0), (-1, 0), (0, 1), (0, -1)])
def test_end_face_change_on_a_quantized_side_preserves_real_motion(axis, mirror, delta):
    """Near Site2 663.7 m the middle of one straight side hits two columns."""
    side = {(0, i) for i in range(6)} | {(1, i) for i in range(5, 11)}
    near = side | {(i, 0) for i in range(1, 5)}
    far = side | {(i, 10) for i in range(2, 5)}
    res = float(np.float32(.05))
    tracker = GridTracker()
    tracker._view_changes = True

    def step(k, mask):
        cells = np.zeros((48, 48), np.int8)
        for x, y in mask:
            cells[16+y, 22+mirror*x] = 100
        hits = cells.T.copy() if axis else cells
        sensor = np.array([22.5-11*mirror, 16.5+11.67+(k-26)*1.15])*res-1.
        return tracker.update(Grid(hits, res, (-1., -1.), 1.+.05*k), sensor[::-1] if axis else sensor)

    for k, mask in enumerate([near]*20 + [side]*5 + [side-{(1, 5)}, far]):
        result = step(k, mask)
        if k >= 16:
            assert not result
    dx, dy = delta
    assert step(k+1, {(x+dx, y+dy) for x, y in far})
    assert step(k+2, set())


@pytest.mark.parametrize("change", ["visible", "fixed", "missing", "gap"])
def test_occlusion_requires_a_continuous_edge_and_distinct_views(change):
    side = {(0, i) for i in range(6)} | {(1, i) for i in range(5, 11)}
    near = side | {(i, 0) for i in range(1, 5)}
    far = side | {(i, 10) for i in range(2, 5)}
    if change == "visible":
        far.add((-2, 9))  # In front of the shared edge even in the old view.
    tracker = GridTracker()
    tracker._view_changes = True
    for k, points in enumerate([near]*20 + [side]*6 + [far]):
        hits = np.zeros((48, 48), np.int8)
        if change != "gap" or k != 24:
            for x, y in points:
                hits[16+y, 22+x] = 100
        view = np.array([-11., 11.67+(k-26)*1.15 if change != "fixed" else 0.])*.05
        output = tracker.update(Grid(hits, .05, (-1.125, -.825), 1.+.05*k),
                                None if change == "missing" else view)
    assert output


@pytest.mark.parametrize("shift", [(1, 0), (0, 1), (0, -1), (-1, 0)])
def test_loss_of_an_oblique_end_does_not_hide_the_next_translation(shift):
    # Two cells at a shallow corner are covered on their centre rays.
    # Other hits on the same end are visible up to part of a raster cell.
    side = {(-3, 2), (-3, 3), *((-2, i) for i in range(3, 8)),
            *((-1, i) for i in range(7, 11)), (0, 10), (0, 11)}
    near = side | {(-3, 1), (-2, 1), (-1, 1), (0, 0), (0, 1), (1, 0)}
    last = side | {(-2, 1), (-1, 1), (1, 0)}
    tracker = GridTracker()
    tracker._view_changes = True

    def step(k, points):
        hits = np.zeros((48, 48), np.int8)
        for x, y in points:
            hits[16+y, 22+x] = 100
        view = (np.array([-14.67, 5.]) + (k-21)*np.array([.25, .84]))*.05
        return tracker.update(Grid(hits, .05, (-1.125, -.825), 1.+.05*k), view)

    for k, mask in enumerate([near]*20 + [last, side]):
        result = step(k, mask)
        if k >= 15:
            assert not result
    dx, dy = shift
    assert step(22, {(x+dx, y+dy) for x, y in side})


@pytest.mark.parametrize("transpose", [False, True])
@pytest.mark.parametrize("change", ["edge", "outside", "moving", "unknown"])
def test_compact_silhouette_after_a_skipped_scan(transpose, change):
    # Site2: a sloping surface seen at several heights. Two rays in the
    # horizontal projection crossed a cell that later acquires a return.
    # One missing scan must not turn an entire stationary face into a mover.
    tracker = GridTracker()
    tracker._view_changes = True
    res = float(np.float32(.05))
    front = {(-1, -1), (-1, 0), (2, 0), (2, 1), (2, 2)} | {
        (x, y) for x in (0, 1) for y in range(-2, 3)}
    side = {(-1, y) for y in range(-2, 2)} | {(0, y) for y in range(-3, 2)}
    side |= {(1, y) for y in range(-3, 1)} | {(2, y) for y in range(-3, 0)} | {(3, -3), (3, -2)}
    core = side - {(-1, -2), (-1, 1), (0, -3), (3, -3), (3, -2)}
    turn = core | {(1, 1)}
    last = side - {(-1, -2)}
    views = [front]*16 + [
        front-{(2, 2)}, turn-{(2, -3), (2, -2)} | {(1, 2)}, turn-{(2, -3)} | {(1, 2)},
        turn | {(1, 2)}, turn | {(0, 2)}, turn | {(1, 2)}, turn, turn, turn, turn | {(3, -3)}, last, last]

    def step(k, mask):
        cells = np.zeros((40, 40), np.int8)
        for x, y in mask:
            cells[y+20, x+20] = 100
        at = np.array([-12.28+.06*k, -14.65-1.15*k])*res
        # Bracket the 250–650 ms baseline despite millisecond jitter.
        stamp = 2.+k*.05+{-13: .002, -5: -.002}.get(k, 0.)
        g = Grid(cells.T.copy() if transpose else cells, res, (-20.5*res, -20.5*res), stamp)
        sensor = at[::-1] if transpose else at
        result = tracker.update(g, None if change == "unknown" else sensor)
        assert int(np.count_nonzero(g.cells == 100)) == len(mask)
        return result

    for k, mask in enumerate(views, -len(views)-1):
        active = step(k, mask)
    assert not active
    current = side
    if change == "outside":
        current = side | {(-2, -3)}
    elif change == "moving":
        current = {(x, y-1) for x, y in last} - {(1, -1)}
    assert bool(step(0, current)) == (change != "edge")
    assert step(1, {(x, y-1) for x, y in current})


def test_slow_motion_is_visible_across_the_longer_baseline():
    # The latest pair overlaps better in place than after a one-cell
    # shift. Individual earlier scans consistently support that shift.
    tracker = GridTracker()
    tracker._view_changes = True
    core = {(x, y) for x in (0, 1) for y in range(-1, 3)} | {(2, y) for y in range(-2, 2)}
    early = core | {(-2, 2), (-1, 0), (-1, 1), (-1, 2)}
    last = core | {(-1, 1), (-1, 2), (1, -2), (2, 2)}
    now = (last - {(-1, 1), (0, -1)}) | {(3, -1), (3, 0)}
    for i, mask in enumerate([early]*18 + [last, last, now], -20):
        cells = np.zeros((36, 36), np.int8)
        for x, y in mask:
            cells[y+18, x+18] = 100
        view = .05*np.array([16.38+i*.91, 9.29-i*.28])
        moving = tracker.update(Grid(cells, .05, (-.925, -.925), 2.+i*.05), view)
        if i >= -4:
            assert bool(moving) == (i == 0)


def test_occlusion_rejects_touching_rays_and_cells_behind_the_return():
    from autoracer_rc_adapter.avoidance import _Track
    targets = np.array([[8, 0], [8, 2]])
    cells = np.array([[3, 0], [9, 0], [3, 1]])
    hits = _Track._sight_lines(np.zeros(2), targets, cells)
    assert hits.shape == (2, 5, 3)
    assert hits[0, :, 0].all() and not hits[:, :, 1].any()
    assert not hits[0, :, 2].any() and hits[1, 0, 2]
    # Exactly on the boundary y=0.5, the centre ray sees neither half.
    assert not _Track._sight_lines(
        np.array([0., .5]), np.array([[8., .5]]), cells)[0, 0].any()


def test_face_switch_accepts_one_corner_cell_but_rejects_split_ends():
    from autoracer_rc_adapter.avoidance import _Track
    # On a 5 cm raster a continuous side can include a single hit on
    # the other side of the corner while both visible end faces turn left.
    side = {(3, y) for y in range(-10, 1)}
    near = side | {(x, 0) for x in range(5)}
    far = side | {(x, -10) for x in range(-1, 4)}
    assert _Track._opposite_faces(near, far, (0, -2))
    assert not _Track._opposite_faces(near | {(4, -1)}, far, (0, -2))
    assert not _Track._opposite_faces(near, far | {(5, -10)}, (0, -2))
    assert not _Track._opposite_faces(near, side | {(4, -10), (5, -10)}, (0, -2))


@pytest.mark.parametrize("axis", [0, 1])
@pytest.mark.parametrize("shift", [(1, 0), (-1, 0), (0, 1), (0, -1)])
@pytest.mark.parametrize("missing", [False, True])
def test_viewpoint_passage_keeps_partial_returns_and_rejects_motion(axis, shift, missing):
    """Compact returns at Wangu near 138 m, followed by real translation."""
    tracker = GridTracker()
    tracker._view_changes = True
    res = float(np.float32(.05))
    support = {(x, y) for x in range(-2, 3) for y in (-2, -1)} | {(1, 0), (2, 0)}

    def step(k, points):
        at = np.array([.247-.0573*k, -.696-.007*k])
        cells = np.zeros((48, 48), np.int8)
        for x, y in points:
            cells[24+y, 24+x] = 100
        grid = Grid(cells.T.copy() if axis else cells, res, (-24*res, -24*res), 2.+.05*k)
        result = tracker.update(grid, at[::-1] if axis else at)
        assert np.count_nonzero(grid.cells == 100) == len(points)
        return result

    for k in range(-16, 0):
        step(k, support)
    for k in range(16):
        if k == 1:
            support.add((-1, 0))
        if k == 5:
            support.remove((2, 0))
            support.add((-2, 0))
        if k == 8:
            support.remove((1, 0))
        if k == 11:
            support.update({(-3, 0), (-2, 1), (0, -3), (0, 0)})
        if k == 12:
            support.add((1, -3))
        if k == 13:
            support.remove((2, -1))
            support.add((-1, -3))
        if k == 14:
            support.add((-3, -1))
        if k == 15:
            support.add((-1, 1))
        assert not step(k, support)
    if missing:
        support.remove((-1, 1))
    first = step(16, {(x+shift[0], y+shift[1]) for x, y in support})
    if not missing:
        assert first
    # With a partial scan the first 5 cm can also be a change of shape.
    # A second consistent step must register as motion.
    assert step(17, {(x+2*shift[0], y+2*shift[1]) for x, y in support})


@pytest.mark.parametrize("axis", [0, 1])
@pytest.mark.parametrize("skip", [(), (16,), (18,), (14, 16), (16, 18)])
def test_grazing_side_needs_corresponding_recent_returns(axis, skip):
    """A shadow opens along a fixed edge 4 m before passing a box."""
    res = float(np.float32(.05))

    def trial(depths, final=(0, 9), pose=True):
        tr = GridTracker()
        tr._view_changes = True

        def frame(k, point):
            cells = np.zeros((64, 64), np.int8)
            cells[30, 27:31] = 100
            if point is not None:
                x, depth = point
                cells[30-depth, 30+x] = 100
            grid = Grid(cells.T.copy() if axis else cells, res, (-30.5*res, -30.5*res), 1.+.05*k)
            sensor = np.array([.466+.004*(k-21), 3.382-.058*(k-21)])
            result = tr.update(grid, (sensor[::-1] if axis else sensor) if pose or k < 21 else None)
            assert np.count_nonzero(grid.cells == 100) == 4 + (point is not None)
            return result

        for k in range(13):
            frame(k, None)
        for k, depth in enumerate(depths, 13):
            if k not in skip:
                assert not frame(k, None if depth is None else (0, depth))
        return frame(21, final)

    side = (1, 6, None, None, 2, 7, None, 4)
    assert not trial(side)
    assert trial(side, pose=False)
    assert trial(side, (1, 9))
    assert trial(side, (0, 11))
    assert trial([None]*8)
    assert trial([4]*8)


@pytest.mark.parametrize("clock", [0., .0003])
@pytest.mark.parametrize("axis", [0, 1])
@pytest.mark.parametrize("shift", [(1, 0), (0, 1), (-1, 0), (0, -1)])
def test_grazing_sparse_to_dense_side_returns_retains_translation(clock, axis, shift):
    """Azimuth samples fill a side, with the baseline on either side of 0.25 s."""
    tracker = GridTracker()
    tracker._view_changes = True
    res = float(np.float32(.05))
    depths = [()]*14 + [(4,), (), (), (3,), (), (), (7,), (), (6,), (1,), (4,), (7,),
                       (9, 2), (4,), (5,), (6, 1), (7, 2), (8, 3), (8, 4), (9, 5, 1),
                       (10, 6, 2), (7, 4, 1), (8, 5, 2), (8, 5, 3), (9, 6, 4, 1),
                       (10, 7, 5, 3), (8, 6, 4, 2), (9, 7, 5, 3, 1)]

    def observe(k, hits, movement=(0, 0)):
        dx, dy = movement
        cells = np.zeros((64, 64), np.int8)
        cells[30+dy, 27+dx:31+dx] = 100
        for depth in hits:
            cells[30+dy-depth, 30+dx] = 100
        at = np.array([.48+.0046*(k-26), 3.227-.0576*(k-26)])
        stamp = 1.+k*.05+(k % 2)*clock
        grid = Grid(cells.T.copy() if axis else cells, res, (-30.5*res, -30.5*res), stamp)
        return tracker.update(grid, at[::-1] if axis else at)

    for k, hits in enumerate(depths):
        moving = observe(k, hits)
        if k >= 12:
            assert not moving
    assert observe(len(depths), depths[-1], shift)


@pytest.mark.parametrize("axis", [0, 1])
def test_grazing_rear_edge_uses_its_corner_for_range(axis):
    """A full-length side seen again from behind, at the association radius."""
    res = float(np.float32(.05))

    def trial(tip):
        tracker = GridTracker()
        tracker._view_changes = True
        depths = [(0, 4, 8)]*14 + [(0, 5, 10), (1, 6), (3, 8), (0, 4, 9),
                                   (1, 6), (3, 8), (0, 4, tip)]
        for k, hits in enumerate(depths):
            cells = np.zeros((64, 64), np.int8)
            cells[30, 26:30] = 100
            for y in hits:
                cells[30+y, 30] = 100
            sensor = np.array([-.0494-.0023*(k-20), -4.6612-.0577*(k-20)])
            grid = Grid(cells.T.copy() if axis else cells, res, (-30.5*res, -30.5*res), 1.+.05*k)
            moving = tracker.update(grid, sensor[::-1] if axis else sensor)
            if 12 <= k < 20:
                assert not moving
        return moving

    assert not trial(10)
    assert trial(11)


def test_shortened_paths_match_second_order_derivatives_including_wrap():
    from autoracer_rc_adapter.avoidance import _geometry

    rng = np.random.default_rng(7211)
    for count in (4, 8, 19, 121):
        lengths = rng.uniform(.04, .32, size=count)
        heading = np.pi+np.cumsum(rng.uniform(-.12, .12, size=count))
        headings = np.column_stack([np.cos(heading), np.sin(heading)])
        bend = np.cumsum(lengths[:, None]*headings, axis=0)
        straight = np.column_stack((np.arange(count)*.125, np.zeros(count)))
        for path in (straight, bend):
            for n in range(4, count+1):
                cut = path[:n]
                arc = np.r_[0., np.cumsum(np.linalg.norm(np.diff(cut, axis=0), axis=1))]
                dx, dy = np.gradient(cut, arc, axis=0, edge_order=2).T
                yaw = np.unwrap(np.arctan2(dy, dx))
                expected = arc, yaw, np.gradient(yaw, arc, edge_order=2)
                np.testing.assert_allclose(_geometry(cut), expected, atol=1e-12, rtol=1e-12)
        bend[-1] = bend[-2]
        with pytest.raises(ValueError, match="degenerate"):
            _geometry(bend)


@pytest.mark.parametrize("axis", [0, 1])
@pytest.mark.parametrize("mirror", [-1, 1])
def test_grazing_track_size_is_independent_of_prediction_error(axis, mirror):
    """A sparse long side, then only the same front. Identity must survive."""
    tracker = GridTracker()
    tracker._view_changes = True
    res = float(np.float32(.05))
    depths = [()]*16 + [(1,), (7,), (), (), (3,), (9,), (), (7,), (1,), (5,),
                       (9,), (3,), (5,), (6,), (7, 1)]
    for k, hits in enumerate(depths):
        cells = np.zeros((64, 64), np.int8)
        for j in range(-3, 1+(k == 26)):
            cells[30, 30+mirror*j] = 100
        for depth in hits:
            cells[30-depth, 30] = 100
        at = np.array([mirror*(.447+.00425*(k-21)), 3.657-.0575*(k-21)])
        grid = Grid(cells.T.copy() if axis else cells, res, (-30.5*res, -30.5*res), 1.+k*.05)
        result = tracker.update(grid, at[::-1] if axis else at)
        if k == 12:
            original, = tracker.tracks
        if k >= 12:
            assert not result and tracker.tracks == [original]
            # Identity matching must never shrink the safety envelope.
            o = original.obj
            assert np.max(np.linalg.norm(original.points-o.xy, axis=1))+res/math.sqrt(2) <= o.radius+1e-8
    # A completely different extent must still create a new prediction.
    cells[30, 10:51] = 100
    large = replace(grid, cells=cells.T.copy() if axis else cells, stamp=grid.stamp+.05)
    assert tracker.update(large, at[::-1] if axis else at)
    assert len(tracker.tracks) == 2


@pytest.mark.parametrize("axis", [0, 1])
@pytest.mark.parametrize("mirror", [-1, 1])
def test_grazing_partial_end_requires_evidence_for_the_missing_corner(axis, mirror):
    """A fixed surface loses the end cell as the observer moves away."""
    res = float(np.float32(.05))

    def observe(visible, last):
        tr = GridTracker()
        tr._view_changes = True
        for k in range(20):
            cells = np.zeros((64, 64), np.int8)
            for j in range(1, 5):
                cells[30+mirror*j, 30] = 100
            if k < 19 and visible:
                for col in (0, -1, -2, -3, -4):
                    cells[30, 30+col] = 100
            if k == 19:
                cells[30+mirror*last, 24] = 100
            at = np.array([4.87+.0576*k, -.18*mirror])
            grid = Grid(cells.T.copy() if axis else cells, res, (-30.5*res, -30.5*res), 1.+k*.05)
            objects = tr.update(grid, at[::-1] if axis else at)
        return objects

    assert not observe(True, 0)
    assert observe(False, 0)
    assert observe(True, -1)


@pytest.mark.parametrize("axis", [0, 1])
def test_stationary_oblique_edge_cannot_translate_only_in_the_union_of_old_scans(axis):
    """Three fixed returns plus a fourth sampling the side at changing depths."""
    tr = GridTracker()
    tr._view_changes = True
    res = float(np.float32(.05))
    fixed = {(5, 9), (6, 8), (7, 7)}
    side = [[(4, 4), (4, 10)]]*13 + [
        [(6, 5)], [(5, 10)], [(0, 0), (4, 10), (7, 8)], [(1, 1)], [(2, 2), (6, 9)],
        [(3, 3), (5, 10)], [(4, 3), (4, 10)], [(4, 4), (4, 10)], [(4, 4), (4, 10)],
        [(5, 4)], [(4, 4)], [(4, 4)], [(3, 3)], [(3, 2)], [(2, 2)], [(1, 1)]]

    def frame(k, points):
        cells = np.zeros((64, 64), np.int8)
        for x, y in points:
            cells[24+y, 24+x] = 100
        grid = Grid(cells.T.copy() if axis else cells, res, (-24.5*res, -24.5*res), 1.+.05*k)
        sensor = np.array([.39, 0.])+(3.+.04*k)
        return tr.update(grid, sensor[::-1] if axis else sensor)

    for k, more in enumerate(side):
        mask = fixed.union(more)
        active = frame(k, mask)
        if k >= 11:
            assert not active
    # A coherent displacement of the same four returns is motion.
    assert frame(k+1, {(x+1, y) for x, y in mask})


@pytest.mark.parametrize("axis", [0, 1])
@pytest.mark.parametrize("mirror", [-1, 1])
def test_grazing_adjacent_ranges_remain_independent_on_a_slant(axis, mirror):
    """The two cells bridging a side can be adjacent along one grid axis."""
    res = float(np.float32(.05))

    def replay(history, tip=(8, -1), shift=0, sensor=True, moving=False):
        tracker = GridTracker()
        tracker._view_changes = True
        depths = [None]*16+list(history)+[2]
        last = len(depths)-1
        for k, depth in enumerate(depths):
            now = k == last
            hits = {(0, y) for y in range(4)}
            if depth is not None:
                hits.add((depth, 0))
            if now:
                hits.add(tip)
            elif moving and k >= last-3:
                hits.add((tip[0], tip[1]+k-last))
            cells = np.zeros((64, 64), np.int8)
            for x, y in hits:
                cells[30+mirror*y, 30+x+(shift if now else 0)] = 100
            grid = Grid(cells.T.copy() if axis else cells, res, (-30.5*res, -30.5*res), 1.+k*.05)
            observer = np.array([-3.47+.057*(k-22), -.18*mirror])
            result = tracker.update(grid, (observer[::-1] if axis else observer) if sensor else None)
            assert np.count_nonzero(grid.cells == 100) == len(hits)
        return result, tracker

    # From (2, 0) to (8, -1), the two supported depths at columns 4
    # and 5 differ by 6 / sqrt(37) cells along the edge.
    history = (2, 5, 1, 5, 2, 6, 4)
    objects, tracker = replay(history)
    assert not objects and len(tracker.tracks) == 1
    assert len(tracker.tracks[0].points) == 6
    assert replay([4]*7)[0]
    assert replay(history, tip=(8, -2))[0]
    assert replay(history, shift=1)[0]
    assert replay(history, sensor=False)[0]
    approaching, = replay(history, moving=True)[0]
    assert approaching.growth > 0. and mirror*approaching.velocity[1-axis] > .3


@pytest.mark.parametrize("axis", [0, 1])
@pytest.mark.parametrize("mirror", [-1, 1])
def test_partial_beam_at_corner_requires_concurrent_support(axis, mirror):
    """A single oblique return is ambiguous until the corner has been observed."""
    res = float(np.float32(.05))

    def trial(extra, tip=(8, -1), distance=5.15, moving=False, hidden=False, end_hits=()):
        tr = GridTracker()
        tr._view_changes = True
        for k in range(21):
            face = {(0, y) for y in range(4)}
            if k in end_hits or k == extra:
                face.add((0, -1) if k in end_hits else (1, 0))
                if hidden:
                    face.remove((0, 0))
            if k == 20:
                face.add(tip)
            elif moving and k >= 16:
                face.add((tip[0], tip[1]+k-20))
            cells = np.zeros((64, 64), np.int8)
            for x, y in face:
                cells[30+mirror*y, 30+x] = 100
            grid = Grid(cells.T.copy() if axis else cells, res, (-30.5*res, -30.5*res), 1.+k*.05)
            observer = np.array([-distance+.054*(k-20), -.102*mirror])
            result = tr.update(grid, observer[::-1] if axis else observer)
            assert np.count_nonzero(grid.cells == 100) == len(face)
        return result, tr

    objects, tracker = trial(14)
    assert not objects and len(tracker.tracks) == 1
    assert len(tracker.tracks[0].points) == 5
    assert trial(None)[0]
    assert trial(6)[0]
    assert trial(14, hidden=True)[0]
    assert trial(14, distance=2.5)[0]
    assert trial(14, (8, -2))[0]
    # A corner cell across the face, with no side sample, must be
    # corroborated in two recent observations alongside the endpoint.
    assert not trial(None, end_hits=(12, 14))[0]
    assert trial(None, end_hits=(14,))[0]
    assert trial(None, end_hits=(6, 14))[0]
    assert trial(None, hidden=True, end_hits=(12, 14))[0]
    assert trial(None, distance=2.5, end_hits=(12, 14))[0]
    assert trial(None, (8, -2), end_hits=(12, 14))[0]
    assert trial(None, moving=True, end_hits=(12, 14))[0]
    independent, = trial(14, moving=True)[0]
    assert independent.growth > 0. and mirror*independent.velocity[1-axis] > .3


@pytest.mark.parametrize("axis", [0, 1])
@pytest.mark.parametrize("mirror", [-1, 1])
def test_slanted_side_requires_a_single_line_and_a_recent_tip(axis, mirror):
    res = float(np.float32(.05))

    def replay(history, final=(8, -1), sensor_range=3.8):
        tr = GridTracker()
        tr._view_changes = True
        for k in range(27):
            hits = [(0, j) for j in range(4)]
            if k in history:
                hits.append(history[k])
            if k == 26:
                hits.append(final)
            cells = np.zeros((64, 64), np.int8)
            for x, y in hits:
                cells[30+mirror*y, 30+x] = 100
            grid = Grid(cells.T.copy() if axis else cells, res, (-30.5*res, -30.5*res), 1.+k*.05)
            sensor = np.array([-sensor_range+.054*(k-26), -.165*mirror])
            active = tr.update(grid, sensor[::-1] if axis else sensor)
            if 16 <= k < 26:
                assert not active
        return active

    # An offset line intersects all the cell footprints. The line
    # through the bin centres misses both of the deeper returns.
    side = {13: (1, 0), 19: (6, 0), 23: (7, 0)}
    assert not replay(side)
    assert replay({13: (1, 0), 19: (6, 0)})
    assert replay({13: (1, 0), 14: (7, 0), 19: (6, 0)})
    assert replay({13: (1, 0), 19: (5, 1), 23: (7, 0)})
    assert replay(side, final=(8, -2))
    assert replay(side, sensor_range=2.)


@pytest.mark.parametrize("axis", [0, 1])
@pytest.mark.parametrize("mirror", [-1, 1])
def test_grazing_diagonal_uses_the_width_of_the_persistent_hits(axis, mirror):
    """Three diagonal hits can subtend as much of the face as four axial hits."""
    res = float(np.float32(.05))

    def trial(last=.25, axial=False, outside=False, missing=False):
        tr = GridTracker()
        tr._view_changes = True
        for k in range(6):
            if axial:
                face = {(0, 0), (0, 1), (0, 2)}
                extra, tip, at = (0, 3), (8, 0), (-5., .02)
            else:
                face = {(0, 0), (1, -1), (2, -2)}
                extra, tip, at = (0, -1), (-7, -7), (4.127, 5.197)
            if k % 2:
                face.add(extra)
            if k == 5:
                face.add(tip if not outside else (-7, -4))
            cells = np.zeros((64, 64), np.int8)
            if k != 3 or not missing:
                for x, y in face:
                    cells[30+mirror*y, 30+x] = 100
            grid = Grid(cells.T.copy() if axis else cells, res, (-30.5*res, -30.5*res),
                        1.+(last if k == 5 else .05*k))
            view = np.array([at[0], mirror*at[1]])
            predictions = tr.update(grid, view[::-1] if axis else view)
        assert predictions and all(o.growth > 0. for o in predictions)
        assert np.count_nonzero(grid.cells == 100) == len(face)
        return sorted(len(t.points) for t in tr.tracks)

    assert trial() == [5]
    assert trial(.249) == [1, 4]
    assert trial(axial=True) == [1, 4]
    assert trial(outside=True) == [1, 4]
    assert trial(missing=True) == [1, 4]


@pytest.mark.parametrize("axis", [0, 1])
def test_initial_singleton_reassociation_keeps_the_old_forecast(axis):
    """A grazing ray can appear before there is enough history to explain it."""
    res = float(np.float32(.05))

    def trial(change=None):
        tr = GridTracker()
        tr._view_changes = True
        for k in range(15):
            cells = np.zeros((64, 64), np.int8)
            if change != 'older' or k:
                cells[30:35, 30] = 100
            if k >= (0 if change == 'older' else 2):
                x, y = 8, 0
                if change == 'crossing':
                    y = min(0, k-6)
                if change == 'radial':
                    x = max(7, 12-k)
                if change == 'multi' and k == 2:
                    cells[31, 38] = 100
                cells[30+y, 30+x] = 100
            view = np.array([-5.+.05*k, .02])
            if change == 'different' and k == 2:
                view[1] = 1.8
            grid = Grid(cells.T.copy() if axis else cells, res, (-30.5*res, -30.5*res), 1.+.05*k)
            predictions = tr.update(grid, None if change == 'unknown' and k == 2
                                    else view[::-1] if axis else view)
            if k == 6:
                if change:
                    assert len(tr.tracks) == 2
                    assert all(t.last_seen == grid.stamp for t in tr.tracks)
                    assert sorted(len(t.points) for t in tr.tracks) == [1, 5]
                    single = next(t.obj for t in tr.tracks if len(t.points) == 1)
                    assert single in predictions
                    return single.velocity
                assert sorted(len(t.points) for t in tr.tracks) == [1, 6]
                assert np.count_nonzero(grid.cells == 100) == 6
            if change is None and 5 <= k < 14:
                old = next(t for t in tr.tracks if len(t.points) == 1)
                assert old.last_seen == pytest.approx(1.2)
                assert old.obj in predictions and old.obj.uncertainty > .10
        assert not predictions and len(tr.tracks) == 1
        assert len(tr.tracks[0].points) == 6

    trial()
    assert trial('crossing')[1-axis] > .3
    assert trial('radial')[axis] < -.3
    for change in ('multi', 'unknown', 'older', 'different'):
        trial(change)


@pytest.mark.parametrize("axis", [0, 1])
def test_fixed_front_is_not_a_new_velocity_measurement_for_a_missed_singleton(axis):
    """A wider side changes the centroid while all four front hits stay put."""
    tr = GridTracker()
    tr._view_changes = True
    for k in range(19):
        cells = np.zeros((64, 64), np.int8)
        cells[30:34, 30] = 100
        if k == 12:
            cells[35, 37] = 100
        if 15 <= k < 18:
            cells[30, [34, 37, 38]] = 100
        observer = np.array([-6., 0.])
        grid = Grid(cells.T.copy() if axis else cells, .05, (-1.525, -1.525), k*.05)
        predictions = tr.update(grid, observer[::-1] if axis else observer)
        if k == 0:
            front, = tr.tracks
        elif k == 12:
            fragment, = (t for t in tr.tracks if t is not front)
    assert len(tr.tracks) == 2 and front.last_seen == grid.stamp
    assert len(front.points) == 4 and fragment.last_seen == pytest.approx(.60)
    assert fragment.obj in predictions and fragment.obj.velocity == (0., 0.)

    # Without a competing persistent surface a one-cell object can
    # legitimately gain more returns and retain its measured motion.
    tr = GridTracker()
    tr._view_changes = True
    for k in range(5):
        cells = np.zeros((64, 64), np.int8)
        cells[30:31+int(k >= 2), 30+k] = 100
        grid = Grid(cells.T.copy() if axis else cells, .05, (-1.525, -1.525), k*.05)
        moving, = tr.update(grid, observer[::-1] if axis else observer)
    assert moving.velocity[axis] > .3


def _side_scan(tracker, k, hits, sensor, axis=0, visible=True):
    res = float(np.float32(.05))
    cells = np.zeros((64, 64), np.int8)
    for x, y in hits:
        cells[30+y, 30+x] = 100
    grid = Grid(cells.T.copy() if axis else cells, res, (-30.5*res, -30.5*res), 1.+k*.05)
    pose = np.array(sensor, dtype=float)
    result = tracker.update(grid, (pose[::-1] if axis else pose) if visible else None)
    assert np.count_nonzero(grid.cells == 100) == len(set(hits))
    return result


@pytest.mark.parametrize('axis', [0, 1])
def test_depth_jump_on_grazing_beam_keeps_the_return_and_transverse_motion(axis):
    """Two sparse depths behind a stationary face are a weak speed measurement."""
    def run(face=True, lateral=0, enabled=True, hidden=False):
        tr = GridTracker()
        tr._view_changes = enabled
        for k in range(13):
            mask = [(i, 0) for i in range(4)] if face else []
            if k >= 11:
                mask.append((-1-lateral, 10) if k == 11 else (-1, 7))
            objects = _side_scan(tr, k, mask, (-.045, -7.), axis, not hidden or k != 11)
        tip = next(t for t in tr.tracks if len(t.points) == 1)
        assert tip.obj in objects and tip.obj.growth > 0.
        assert np.linalg.norm(tip.points[0]-tip.obj.xy) + .05/math.sqrt(2) <= tip.obj.radius+1e-7
        last = tip.obj
        for k in range(13, 20):
            future = _side_scan(tr, k, [], (-.045, -7.), axis)
            assert tip.obj in future
        assert tip.obj.uncertainty > last.uncertainty
        return last, tip.obj.uncertainty

    estimated, sigma = run()
    assert abs(estimated.velocity[1-axis]) < .5
    assert run(face=False)[0].velocity[1-axis] < -1.
    assert run(enabled=False)[0].velocity[1-axis] < -1.
    assert run(hidden=True)[0].velocity[1-axis] < -1.
    assert run(lateral=3)[0].velocity[axis] > 1.
    assert sigma > .3


@pytest.mark.parametrize('axis', [0, 1])
@pytest.mark.parametrize('interval', [1., 1.2, 2.])
def test_depth_jump_repeated_approach_restores_radial_speed(axis, interval):
    """A radial approach at 2 m/s, with raster rounding and a possible merge."""
    tr = GridTracker()
    tr._view_changes = True
    face = [(i, 0) for i in range(4)]
    for k in range(11):
        _side_scan(tr, k, face, (-.045, -7.), axis)
    for i in (0, 1, 1+interval):
        objects = _side_scan(tr, 11+i, face+[(-1, round(10-2*i))], (-.045, -7.), axis)
        tip = next(t for t in tr.tracks if len(t.points) == 1)
        assert tip.obj in objects
        if i == 3:
            # At four cells the original component labelling connects the
            # two shapes. The separate prediction must still be present.
            assert tip.last_seen == pytest.approx(1.6)
            assert any(len(t.points) == 5 for t in tr.tracks)
            return
        assert tip.last_seen == tr.stamp
        if i == 1:
            assert tip._anisotropic
    assert tip.obj.velocity[1-axis] < -1.5


@pytest.mark.parametrize('axis', [0, 1])
def test_partial_surface_growth_stays_fixed_until_a_true_translation(axis):
    # Quantized close pass from a side view. Each tuple lists the visible
    # rows in five/six consecutive columns. Two asynchronous scans are
    # skipped as the visible side turns towards the sensor.
    def mask(*columns):
        return [(i-2, int(y)) for i, rows in enumerate(columns) for y in rows]
    front = mask('', '', '134', '01234', '01234')
    turn = mask('', '', '34', '01234', '01234')
    middle = mask('', '34', '34', '1234', '1234')
    prev = mask('4', '34', '2345', '234', '1234', '2')
    current = mask('34', '345', '2345', '2345', '234', '123')
    tr = GridTracker()
    tr._view_changes = True
    for k in range(12):
        _side_scan(tr, k, front, (.8, .15), axis)
    for k, x, y, hits in (
            (12, .773, .200, front), (14, .725, .305, front),
            (15, .701, .358, turn), (16, .676, .410, turn),
            (17, .652, .462, mask('', '4', '34', '1234', '01234')),
            (19, .601, .566, middle), (20, .576, .618, middle),
            (21, .550, .669, middle),
            (23, .498, .773, mask('4', '34', '345', '234', '1234', '2')),
            (24, .472, .824, prev)):
        _side_scan(tr, k, hits, (x, y), axis)
    assert len(tr.tracks) == 1 and tr.tracks[0].obj.growth == 0.
    assert len(set(prev) & set(current)) == 14
    assert not _side_scan(tr, 26.05, current, (.418, .927), axis)
    moving = [(x, y+1) for x, y in current]
    assert _side_scan(tr, 27.05, moving, (.39, .98), axis)


@pytest.mark.parametrize('axis', [0, 1])
def test_grazing_uncertainty_covers_one_beam_and_one_followup_only(axis):
    from types import SimpleNamespace
    def point(x, y):
        return np.array([x, y] if axis == 0 else [y, x])
    face = np.array([point(0., y*.05) for y in range(4)])
    observer = point(-5., -.1)
    def span(steps, ambiguous=True):
        history = [(.05*k, point(x, y), observer) for k, (x, y) in enumerate(steps)]
        track = SimpleNamespace(_single_views=history, _anisotropic=ambiguous)
        return GridTracker._depth_span(track, point(.35, 0.)[None], [face],
                                       observer, .05, .05*len(steps))
    # One raster row plus parallax at the same edge. Two rows of
    # transverse travel must never qualify for the same discount.
    assert span([(.45, -.05)], False) is not None
    assert span([(.45, -.10)], False) is None
    # Following a large jump, the next one-cell correction is uncertain
    # only if the prior range was ambiguous. Two equal steps restore it.
    assert span([(.50, 0.), (.40, 0.)]) is not None
    assert span([(.50, 0.), (.40, 0.)], False) is None
    assert span([(.45, 0.), (.40, 0.)]) is None
    assert span([(.40, 0.)]) is None


@pytest.mark.parametrize('axis', [0, 1])
def test_side_revisit_requires_a_stationary_face_and_observed_depth_reversals(axis):
    """A real target crossing the silhouette must retain its own observations."""
    def run(sequence, hidden=None, spread=False):
        tr = GridTracker()
        tr._view_changes = True
        for k, x in enumerate(sequence):
            points = [(0, y) for y in range(5)] + [(x, 0)]
            if spread and k == 2:
                points.append((x, -1))
            _side_scan(tr, k, points, (-5., .02), axis, k != hidden)
        return tr

    flicker = [9, 7, 8, 9, 7, 8, 9, 7, 8, 9, 7, 8]
    tr = run(flicker)
    assert sorted(len(t.points) for t in tr.tracks) == [1, 6]
    prior = next(t for t in tr.tracks if len(t.points) == 1)
    assert prior.last_seen < tr.stamp and prior.obj.growth > 0.
    for other in (run(flicker, hidden=2), run(flicker, spread=True),
                  run([10, 10, 10, 10, 10, 10, 10, 10, 10, 9, 8, 7])):
        assert sorted(len(t.points) for t in other.tracks) == [1, 5]
        assert all(t.last_seen == other.stamp for t in other.tracks)


@pytest.mark.parametrize('axis', [0, 1])
def test_partial_side_needs_real_intermediate_hits_in_the_same_direction(axis):
    """An oblique ray can graze a cell on the inside of a front endpoint."""
    face = {(0, 0), (0, 1), (0, 2), (0, 3)}
    def run(history, tip=(-7, -1)):
        tr = GridTracker()
        tr._view_changes = True
        for k in range(21):
            points = face.copy()
            if k in history:
                points.update(history[k])
            if k == 20:
                points.update({(-1, -1), tip})
            objects = _side_scan(tr, k, points, (3.16, .27), axis)
        return objects, tr

    sampled = {12: [(-1, -1), (-4, -1)], 15: [(-2, -1), (-6, -1)], 18: [(-3, -1), (-7, -1)]}
    ok, tr = run(sampled)
    assert not ok and len(tr.tracks) == 1
    assert run({})[0]
    assert run({12: [(-1, -1), (-4, -1)]})[0]
    assert run(sampled, (-7, -4))[0]
