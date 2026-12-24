"""Golden measurements captured before extracting the online front end (a6d47d9)."""

import math

import numpy as np
import pytest
from scipy.spatial import cKDTree

from autoracer_localization.online import (
    Inertial,
    OnlineLocalization,
    RollingScale,
    ScanPrior,
    motion,
    prepare_scan,
    refine_translation,
    structural_points,
    voxel,
)

TIMED = np.dtype([("xyz", "<f4", 3), ("offset_ns", "<i4")])


def test_inertial_projection_and_nonuniform_scan_times():
    history = Inertial()
    for k in range(5):
        frame = history.level(dict(
            imu=[.013*k, -.07*k, .17, 2., 1.2, 9.45],
            wheels=[k+.1, k+.2, k-.1, k-.15],
            steer=[.07, -.2, .1, .3],
        ))
        speed, rate = motion(frame)
        rays = np.zeros(3 if k == 4 else 0, TIMED)
        if k == 4:
            rays["xyz"] = [[1., 2., 3.], [4., 5., 6.], [-3., 16., .34]]
            rays["offset_ns"] = [-93839000, -45000000, 0]
        xyz = history.deskew(rays, frame["imu"], speed)
    np.testing.assert_allclose(
        [*frame["imu"][:2], speed, rate],
        [.12620969033181756, -.22031230236790939, 3.888911481809878, .13670718620765698],
        atol=1e-12, rtol=0,
    )
    np.testing.assert_allclose(xyz, [
        [.8744203039670011, 1.9923692221150964, 2.981615924479394],
        [3.951448602296448, 4.981201939356481, 5.948507070253164],
        [-3., 16., .3400000035762787],
    ], atol=1e-12, rtol=0)


def test_bad_inertial_frames_and_scan_times():
    history = Inertial()
    imu = [0., 0., 0., 0., 0., 9.81]
    frame = dict(steer=[0.]*4, wheels=[0.]*4, imu=imu)
    with pytest.raises(ValueError, match="stationary"):
        history.level(dict(frame, wheels=[2.]*4))
    for raw in ([0., 0., *imu], [math.nan, *imu[1:]]):
        with pytest.raises(ValueError, match="finite"):
            history.level(dict(frame, imu=raw))
    attitude = history.level(frame)["imu"]
    scan = np.zeros(1, TIMED)
    scan["offset_ns"] = -1
    with pytest.raises(ValueError, match="insufficient"):
        history.deskew(scan, attitude, 0.)
    for _ in range(4):
        history.deskew(scan[:0], attitude, 0.)
    for offset in (-100000000, 1):
        scan["offset_ns"] = offset
        with pytest.raises(ValueError, match="outside scan"):
            history.deskew(scan, attitude, 0.)


def test_ratio_uses_only_complete_accepted_windows():
    good, rejected = RollingScale(), RollingScale()
    for tick in range(801):
        point = [.198*tick, 0.] if tick % 5 == 0 else None
        flags = dict(fix=True, scan=point is not None, fix_fault=0)
        good.validated(tick, 10., 0., point, flags)
        if tick % 100 == 95:
            flags["scan"] = False
        rejected.validated(tick, 10., 0., point, flags)
        if tick <= 300:
            assert good.value == 1.
    assert (rejected.windows, rejected.value) == (0, 1.)
    assert good.windows == 8
    assert good.value == pytest.approx(.9900657048304259, abs=1e-12)


def test_registration_translation_and_inadequate_support():
    points = np.column_stack([
        np.full(225, 2.), np.repeat(np.arange(-7, 8)/10, 15), np.tile(np.arange(-7, 8)/10, 15)
    ])
    tree = cKDTree(points + np.array([.13, 0., 0.]))
    pose = [0., 0., 0., 0.]
    np.testing.assert_allclose(
        refine_translation(tree, points, pose), [.12999706295821006, 0., 0.], atol=1e-8,
    )
    assert refine_translation(tree, points[:119], pose) is None
    assert refine_translation(tree, points + 10., pose) is None
    assert prepare_scan(points[:149], 0., 0.) is None
    rays, level = prepare_scan(points, .3, .1, lidar_only=True)
    filtered = structural_points(rays, level)
    assert len(filtered) and np.all(filtered[:, 2] > .28)
    np.testing.assert_allclose(level.as_matrix(), np.eye(3))


def test_predict_seed_then_propagate_only_accepted_observations():
    prior = ScanPrior(max_age=1)
    assert not prior.predict(0, 0., 0., 0., [0, 1, 0., 0., 0., 0.])
    assert not prior.predict(1, 0., 0., 0., [2, 0, 0., 0., 0., 0.])
    assert not prior.predict(2, 0., 0., 0., [0, 0, 0., 0., 0., 0.])
    assert prior.estimate is None
    assert prior.predict(3, 0., 0., 0., [3, 0, 1., 2., 3., 0.])
    scan = [1., 2., 0., 3.]
    assert prior.blocked_start(scan, None)
    assert not prior.blocked_start(scan, [1., 2., 3.])
    prior.correct([1., 2., 0.], scan)
    assert not prior.predict(4, 10., .1, .3, [4, 0, 8., 8., 8., 0.])
    np.testing.assert_allclose(prior.estimate, [
        1.+.2*math.cos(.001), 2.+.2*math.sin(.001), 3.-.2*math.tan(.3), .002,
    ])
    with pytest.raises(ValueError, match="nonconsecutive"):
        prior.predict(6, 0., 0., 0., None)


def test_lidar_only_extrapolates_accepted_scans_across_angle_wrap():
    prior = ScanPrior(max_age=8, lidar_only=True)
    start = [0., 0., 1., math.pi-.01]
    assert prior.predict(0, 0., 0., 0., None, start)
    prior.correct([0., 0., start[3]], [0., 0., start[3], 1.])
    for tick in range(1, 6):
        prior.predict(tick, 10., .5, .2, None)
        np.testing.assert_allclose(prior.estimate, start)
    yaw = -math.pi+.01
    prior.correct([1., 0., yaw], [1., 0., yaw, .95])
    prior.predict(6, 10., .5, .2, None)
    np.testing.assert_allclose(prior.estimate, [1.2, 0., .94, yaw+.004])


@pytest.mark.parametrize("mode", [0, 1, 2])
def test_online_cycle_admits_only_a_confirmed_seed(mode):
    events = []
    hints = []

    class Feedback:
        seed = [1., 2., 3., 0.]
        ndt_mode = mode
        calibrate = True

        def update(self, tick, speed, rate, fix, ndt, refined):
            assert (ndt is not None) == (tick in (5, 10))
            assert (refined is not None) == (mode == 0 and tick in (5, 10))
            self.decisions = dict(fix=False, fix_fault=0, scan=ndt is not None, scan_fault=0)
            events.append(("feedback", tick))
            return [1., 2., 0., tick >= 5]

    def match(tick, xyz, size, prior, speed):
        events.append(("match", tick))
        assert len(xyz) == 200 and size == 1.
        assert (speed is None) == (mode == 2)
        return [1., 2., 0., 3.]

    def refine(points, pose):
        events.append(("refine", len(points)))
        return None if events.count(("refine", len(points))) == 1 else [1., 2., 3.]

    online = OnlineLocalization(
        Feedback(), max_fix_age=8, seed_map=hints.append, match=match, refine=refine,
        emit=lambda tick, *_: events.append(("emit", tick)),
    )
    frame = dict(imu=[0., 0., 0., 0., 0., 9.81], wheels=[0.]*4, steer=[0.]*4, fix=None)
    cloud = np.zeros(200, TIMED)
    cloud["xyz"] = [3., 0., .8]
    out = [online.step(t, frame, cloud if not t % 5 else cloud[:0]) for t in range(11)]
    assert len(hints) == 1 and out[0].initial_hint == Feedback.seed
    assert events[:4] == [("emit", 0), ("match", 0), ("refine", 200), ("feedback", 0)]
    assert events.count(("refine", 200)) == (2 if mode else 3)
    assert out[0].blocked_start and out[0].decisions["scan_fault"] == 4
    assert not out[0].output[3] and out[5].output[3] and out[10].output[3]
    assert out[5].ndt == [1., 2., 0., 3.]
    assert out[5].refined == (None if mode else [1., 2., 3.])
    assert all(x.initial_hint is None for x in out[1:])


def test_online_cycle_rejects_foreign_state_and_bad_epochs_before_callbacks():
    class Feedback:
        seed = None
        ndt_mode = 0
        calibrate = False

        def update(self, *args):
            self.decisions = dict(fix=False, fix_fault=0, scan=False, scan_fault=0)
            return [0., 0., 0., False]

    def unexpected(*args):
        pytest.fail("callbacks must not receive invalid measurements")

    online = OnlineLocalization(
        Feedback(), max_fix_age=8, seed_map=unexpected, match=unexpected, refine=unexpected
    )
    frame = dict(imu=[0., 0., 0., 0., 0., 9.81], wheels=[0.]*4, steer=[0.]*4, fix=None)
    cloud = np.zeros(0, TIMED)
    for override in (
        dict(pose=[0., 0., 0.]), dict(station=0.), dict(tick=1), dict(n=1),
        dict(imu=[0.]*8), dict(wheels=[math.nan]*4), dict(fix=[1, 0, 0., 0., 0., 0.]),
    ):
        with pytest.raises(ValueError):
            online.step(0, frame | override, cloud)
    assert online.prior.tick == -1 and online.inertial.gravity is None
    assert not online.step(0, frame, cloud).output[3]
    for t in (0, 2):
        with pytest.raises(ValueError, match="nonconsecutive"):
            online.step(t, frame, cloud)
    assert online.step(1, frame, cloud).tick == 1


def test_scan_voxels_are_centroids_and_repeatable_when_capped():
    points = np.array([[1.125, 0, 0], [1.375, 0, 0], [-.25, 0, 0]])
    np.testing.assert_array_equal(voxel(points, 1., 5), [[-.25, 0, 0], [1.25, 0, 0]])
    dense = np.arange(5100.).reshape((-1, 3))
    selected = voxel(dense, 1., 5)
    assert selected.shape == (1500, 3)
    np.testing.assert_array_equal(voxel(dense, 1., 5), selected)
