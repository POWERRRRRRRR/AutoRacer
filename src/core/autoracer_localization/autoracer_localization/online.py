"""Causal localization from wheel, steering, inertial and point cloud measurements.

The input contract is a normalized 50 Hz body stream and a 10 Hz scan.
Wheels are in m/s, steering and attitude in radians, gyros in rad/s, and
accelerations in m/s². Each scan has xyz and signed offset_ns fields,
with offsets measured from the end of its acquisition interval.
"""

import math
from typing import NamedTuple

import numpy as np
from scipy.spatial.transform import Rotation


STEP_NS = 20_000_000
STEP_S = STEP_NS / 1e9
SCAN_STEPS = 5


class Inertial:
    """Causal tilt and scan history. Gravity initialization requires a stationary start."""

    def __init__(self):
        self.gravity = None
        self.previous = 0.
        self.steps = []

    def level(self, m):
        # Initial gravity normalization must not mutate the caller's sample.
        imu = np.array(m["imu"], dtype=float, copy=True)
        if imu.shape != (6,) or not np.isfinite(imu).all():
            raise ValueError("expected six finite inertial channels")
        gyro, force = imu[:3], imu[3:]
        step = Rotation.from_rotvec(STEP_S * gyro)
        v = float(np.median(np.array(m["wheels"]) * np.cos(m["steer"])))
        if self.gravity is None:
            if not (abs(v) < .2 and 8 < np.linalg.norm(force) < 12):
                raise ValueError("stationary IMU start required")
            self.gravity = force
        else:
            expected = step.inv().apply(self.gravity)
            # Subtract tangential and centripetal acceleration before
            # slowly correcting gyro drift. Retain dynamic pitch and roll.
            residual = force - [(v-self.previous)/STEP_S, v*gyro[2], -v*gyro[1]]
            self.gravity = expected + np.array([.003, .0015, .003]) * np.clip(residual - expected, -2., 2.)
        self.gravity *= 9.80665 / np.linalg.norm(self.gravity)
        x, y, z = self.gravity
        self.previous = v
        return dict(m, imu=[math.atan2(y,z), math.atan2(-x, math.hypot(y,z)), *imu])

    def deskew(self, cloud, imu, speed):
        # Each gyro interval maps the current body frame to the previous
        # one. Integrate backwards from the end of the scan.
        rotation = Rotation.from_rotvec(np.array(imu[2:5])*STEP_S).as_matrix()
        self.steps = (self.steps + [(rotation, speed / math.cos(imu[1]))])[-SCAN_STEPS:]
        if not len(cloud) or not np.any(cloud["offset_ns"]):
            return cloud["xyz"]
        if len(self.steps) != SCAN_STEPS:
            raise ValueError("insufficient motion history")
        transforms = [np.eye(3)]
        translations = [np.zeros(3)]
        for step, v in reversed(self.steps):
            prev = transforms[-1] @ step.T
            translations.append(translations[-1] - (.5 * STEP_S) * v*(prev[:,0]+transforms[-1][:,0]))
            transforms.append(prev)
        xyz = np.ascontiguousarray(cloud["xyz"], dtype=float)
        age = cloud["offset_ns"] / -STEP_NS
        if not np.all((age >= 0) & (age < SCAN_STEPS)):
            raise ValueError("point time outside scan history")
        left = age.astype(int)
        weight = (age - left)[:, None]
        def at(i):
            return np.einsum("nij,nj->ni", np.take(transforms, i, axis=0), xyz) + np.take(translations, i, axis=0)
        return (1-weight)*at(left) + weight*at(left+1)


def motion(m):
    roll, pitch, _, gy, gz = m["imu"][:5]
    yaw_rate = (math.sin(roll) * gy + math.cos(roll) * gz) / math.cos(pitch)
    speed = float(np.median(np.array(m["wheels"]) * np.cos(m["steer"]))) * math.cos(pitch)
    return speed, yaw_rate


class RollingScale:
    """Calibrate effective circumference from past NDT chords and raw odometry only."""

    def __init__(self, *, adaptive=True):
        self.adaptive = adaptive
        self.value = self.target = 1.0
        self.anchor = None
        self.ratios = []
        self.windows = 0
        self.last_fix = -1000

    def validated(self, tick, speed, rate, ndt, decisions):
        if decisions["fix"]:
            self.last_fix = tick
        if (tick - self.last_fix > 30 or decisions["fix_fault"]
                or (tick % SCAN_STEPS == 0 and not decisions["scan"])):
            self.anchor = None
            return
        self.observe(tick, speed, rate, ndt if decisions["scan"] else None)

    def observe(self, tick, speed, rate, ndt):
        # Apply corrections gradually on future cycles using raw odometry.
        self.value += 0.01 * (self.target - self.value)
        if speed < (2 if self.adaptive else 6) or abs(rate) > 0.22 or (tick % SCAN_STEPS == 0 and ndt is None):
            self.anchor = None
            return
        if self.anchor is not None:
            yaw = self.yaw + rate * (.5 * STEP_S)
            self.dx += speed * math.cos(yaw) * STEP_S
            self.dy += speed * math.sin(yaw) * STEP_S
            self.yaw += rate * STEP_S
            elapsed = tick - self.start
            baseline = math.hypot(self.dx, self.dy)
            # Maintain the original minimum odometry baseline (6 m/s x 2 s)
            # at low speeds. Discard loops, stale windows and incomplete arcs.
            if elapsed < 100 or (self.adaptive and elapsed < 400 and baseline < 12.):
                return
            if ndt is None and elapsed < 400:
                return
            if ndt is not None and (not self.adaptive or baseline >= 12.):
                dist = math.hypot(ndt[0] - self.anchor[0], ndt[1] - self.anchor[1])
                ratio = dist / baseline
                if 0.96 <= ratio <= 1.04:
                    self.windows += 1
                    self.ratios = (self.ratios + [ratio])[-9:]
                    if len(self.ratios) >= 3:
                        self.target = min(1.02, max(0.98, float(np.median(self.ratios))))
        self.anchor = ndt
        self.start = tick
        self.yaw = self.dx = self.dy = 0.0


def structural_points(xyz, level):
    # Exclude near-ground points from translation verification.
    keep = xyz[(xyz[:, 2] > .28) & (np.sum(xyz**2, axis=1) < 26**2)]
    return level.apply(keep[np.linspace(0, len(keep)-1, min(len(keep),1500), dtype=int)])


def initial_agreement(seed, scan, refined):
    """Independent scan fit is required before authorizing the first command."""
    return (refined is not None
            and math.dist(seed[:2], scan[:2]) <= .48
            and math.dist(seed[:2], refined[:2]) <= .48
            and abs(math.remainder(seed[3] - scan[2], 2 * math.pi)) <= .12
            and abs(seed[2] - scan[3]) <= 1.)


def refine_translation(tree, samples, measured):
    """Re-register structural returns with a bounded, translation-only ICP."""
    if len(samples) < 120:
        return None
    x, y, yaw, z = measured
    center = np.array([x, y, z], dtype=float)
    cs, sn = math.cos(yaw), math.sin(yaw)
    rotated = samples[::3] @ np.array([[cs, sn, 0], [-sn, cs, 0], [0, 0, 1]])
    direction = rotated / np.maximum(1., np.linalg.norm(rotated, axis=1))[:, None]
    # Point-to-plane alignment. Grazing rays on foliage or the road edge
    # otherwise pull a translation systematically towards the scanner.
    for _ in range(3):
        query = rotated + center
        d, indices = tree.query(query, k=10, distance_upper_bound=.65)
        keep = d[:, -1] < .65
        if keep.sum() < max(40, .40 * len(d)):
            return None
        near = tree.data[indices[keep]]
        mean = near.mean(axis=1)
        offsets = near - mean[:, None]
        vals, axes = np.linalg.eigh(offsets.transpose(0,2,1) @ offsets)
        n = axes[:, :, 0]
        incidence = np.abs(np.sum(n * direction[keep], axis=1))
        weights = incidence**2 * np.clip(1 - vals[:, 0] / (vals[:, 1]+1e-8), 0, 1)
        residual = np.sum(n * (mean-query[keep]), axis=1)
        weights *= np.minimum(1., .16 / (abs(residual) + 1e-6))
        normal = n.T * weights
        info = normal @ n
        if np.trace(info) < 8:
            return None
        delta = np.linalg.solve(info + np.eye(3)*2, normal @ residual)
        center += delta
    return center.tolist()


def prepare_scan(xyz, roll, pitch, *, lidar_only=False):
    """Return selected rays and the measured leveling transform for registration."""
    radius2 = np.sum(xyz**2, axis=1)
    selected = xyz[(radius2 > 4) & (radius2 < 60**2)]
    if len(selected) < 150:
        return None
    level = Rotation.identity() if lidar_only else Rotation.from_euler("xy", [roll, pitch])
    return selected, level


class ScanPrior:
    """Predict NDT seeds and consume accepted updates in time order.

    The state is [x, y, z, yaw]. NDT returns [x, y, yaw, z]. GNSS input is
    [acquisition_tick, quality, x, y, z, yaw], with 0 denoting a fixed solution.
    """

    def __init__(self, max_age, *, lidar_only=False):
        self.max_age = max_age
        self.lidar_only = lidar_only
        self.last_lidar = None
        self.increment = np.zeros(4)
        self.estimate = None
        self.armed = False
        self.seed_stamp = -1
        self.tick = -1

    def predict(self, tick, speed, yaw_rate, pitch, fix, manual_seed=None):
        """Return True only for the first map request, before scan matching."""
        if tick != self.tick + 1:
            raise ValueError("nonconsecutive prediction tick")
        self.tick = tick
        if tick == 0 and manual_seed is not None:
            if not (abs(speed) < .2 and fix is None):
                raise ValueError("manual initialization requires rest")
            self.estimate = list(manual_seed)
            self.seed_stamp = tick
            return True
        if (not self.armed and fix and fix[1] == 0
                and 0 <= tick - fix[0] <= self.max_age and fix[0] > self.seed_stamp):
            first_seed = self.estimate is None
            self.estimate = list(fix[2:])
            self.seed_stamp = fix[0]
            return first_seed
        if self.lidar_only and self.last_lidar is not None:
            stamp, pose = self.last_lidar
            self.estimate = (pose + self.increment * (tick - stamp)).tolist()
        elif self.estimate is not None and not self.lidar_only:
            da = yaw_rate * STEP_S
            self.estimate[0] += speed * STEP_S * math.cos(self.estimate[3] + da / 2)
            self.estimate[1] += speed * STEP_S * math.sin(self.estimate[3] + da / 2)
            self.estimate[2] -= speed * STEP_S * math.tan(pitch)
            self.estimate[3] += da
        return False

    def blocked_start(self, measured, refined):
        return bool(measured is not None and not self.armed and (
            self.estimate is None or self.tick - self.seed_stamp > self.max_age
            or not initial_agreement(self.estimate, measured, refined)
        ))

    def correct(self, pose, accepted_scan):
        """Only accepted scan heights and accepted planar estimates enter the next prior."""
        self.armed = pose is not None
        if accepted_scan is not None:
            x, y, yaw, height = accepted_scan
            self.estimate[2] = height
            if self.lidar_only:
                current = np.array([x, y, height, yaw])
                if self.last_lidar is not None:
                    stamp, previous = self.last_lidar
                    delta = current - previous
                    delta[3] = math.remainder(delta[3], 2 * math.pi)
                    self.increment = delta / (self.tick - stamp)
                self.last_lidar = self.tick, current
        if pose is not None:
            self.estimate[0], self.estimate[1], self.estimate[3] = pose


class LocalizationStep(NamedTuple):
    """One cycle of estimator diagnostics and the feedback controller output."""

    tick: int
    blocked_start: bool
    initial_hint: list | None
    speed: float
    wheel_scale: float
    rate: float
    ndt: list | None
    refined: list | None
    decisions: dict
    tilt: list
    output: list


class OnlineLocalization:
    """Drive one normalized observation cycle at a time, independent of any transport.

    The feedback adapter exposes the controller's seed, ndt_mode (0 fused,
    1 direct, 2 lidar motion), calibrate, update() and acceptance decisions.
    A matcher receives tick, leveled points, voxel size, prior and optional
    speed. The caller owns map storage, measurement publication and clocks.
    """

    def __init__(self, feedback, *, max_fix_age, seed_map, match, refine, emit=None):
        if feedback.ndt_mode not in (0, 1, 2):
            raise ValueError("unknown localization mode")
        self.feedback = feedback
        self.seed_map = seed_map
        self.match = match
        self.refine = refine
        self.emit = emit
        self.scale = RollingScale()
        self.inertial = Inertial()
        self.prior = ScanPrior(max_fix_age, lidar_only=feedback.ndt_mode == 2)

    def step(self, tick, measurements, cloud):
        """Consume one sequential tick. An empty cloud denotes no scan this cycle."""
        prior = self.prior
        if type(tick) is not int or tick != prior.tick + 1:
            raise ValueError("nonconsecutive prediction tick")
        required = {"imu", "wheels", "steer", "fix"}
        if (not required <= measurements.keys() <= required | {"tick", "n"}
                or measurements.get("tick", tick) != tick
                or measurements.get("n", len(cloud)) != len(cloud)):
            raise ValueError("unexpected measurement frame")
        for key in ("wheels", "steer"):
            if np.shape(measurements[key]) != (4,) or not np.isfinite(measurements[key]).all():
                raise ValueError("expected four finite " + key + " readings")
        fix = measurements["fix"]
        if fix is not None and not (
            np.shape(fix) == (6,) and np.isfinite(fix).all()
            and type(fix[0]) is int and 0 <= fix[0] <= tick
            and type(fix[1]) is int and 0 <= fix[1] <= 6
        ):
            raise ValueError("invalid receiver measurement")
        if len(cloud):
            if (tick % SCAN_STEPS or not np.isfinite(cloud["xyz"]).all()
                    or not np.all((cloud["offset_ns"] <= 0)
                                  & (cloud["offset_ns"] > -STEP_NS * SCAN_STEPS))):
                raise ValueError("invalid scan time or data")

        frame = self.inertial.level(measurements)
        roll, pitch = frame["imu"][:2]
        raw, yaw_rate = motion(frame)
        applied_scale = self.scale.value
        speed = raw * applied_scale
        xyz = (cloud["xyz"] if prior.lidar_only
               else self.inertial.deskew(cloud, frame["imu"], speed))
        drive = self.feedback
        if prior.predict(tick, speed, yaw_rate, pitch, fix, drive.seed):
            self.seed_map(prior.estimate)
        if self.emit is not None:
            self.emit(tick, frame, cloud, speed, yaw_rate)

        measured = refined = None
        if prior.estimate is not None and len(cloud):
            scan = prepare_scan(xyz, roll, pitch, lidar_only=prior.lidar_only)
            if scan is not None:
                xyz, level = scan
                leveled = xyz @ level.as_matrix().T
                measured = self.match(tick, leveled, 1.0, prior.estimate,
                                      None if prior.lidar_only else speed)
                if measured is not None and (not drive.ndt_mode or not prior.armed):
                    refined = self.refine(structural_points(xyz, level), measured)

        blocked = prior.blocked_start(measured, refined)
        if drive.ndt_mode:
            refined = None  # The independent fit can veto startup, never correct a direct pose.
        result = drive.update(tick, speed, yaw_rate, fix, None if blocked else measured,
                              None if blocked else refined)
        if blocked:
            drive.decisions["scan_fault"] = 4
        if drive.calibrate:
            self.scale.validated(tick, raw, yaw_rate, measured, drive.decisions)
        prior.correct(result[:3] if result[3] else None,
                      measured if drive.decisions["scan"] else None)
        return LocalizationStep(
            tick, blocked, drive.seed if tick == 0 else None, speed, applied_scale,
            yaw_rate, measured, refined, drive.decisions.copy(), [roll, pitch], result,
        )


def voxel(xyz, size, seed):
    """Centroids of occupied cells, then a reproducible subset shared by all estimators."""
    k = np.floor(xyz / size).astype(np.int64)
    index = (k[:, 0] * 2048 + k[:, 1]) * 2048 + k[:, 2]
    _, inv, n = np.unique(index, return_inverse=True, return_counts=True)
    m = np.column_stack([np.bincount(inv.ravel(), weights=x) / n for x in xyz.T])
    if len(m) > 1500:
        m = m[np.random.default_rng(seed).choice(len(m), 1500, replace=False)]
    return m.astype("<f4")
