"""Measurement-only side of the isolated TM99 lockstep test."""

import ctypes as ct
import json
import math
import sys
import time

import numpy as np
from scipy.spatial.transform import Rotation

from .pix_cloud import check
from .pix_world import XYZIRC, TIMED, COLUMNS, bind
from .pix_validation import cloud
from .pix_gnss import MAX_AGE


class MapTiles:
    """Load by the NDT node's map request. Never select a tile from simulator position."""

    def __init__(self, path):
        from scipy.spatial import cKDTree

        p = cloud(path)
        # pix_scene.scenery samples only indices divisible by six. Exclude
        # ALL of those vertices, including any discarded by the support mask.
        cells = np.floor(p[:, :2] / 40.0).astype(np.int32)
        keys = cells[:, 0] * 10000 + cells[:, 1]
        keys[::6] = np.iinfo(np.int32).max
        order = keys.argsort(kind="stable")
        labels, starts = np.unique(keys[order], return_index=True)
        self.tiles = {
            str(k): p[order[i:j], :3] for k, i, j in zip(labels[:-1], starts[:-1], starts[1:])
        }
        # Build before announcing readiness. Rebuilding the verification tree
        # on the driving thread used to stall a scan at every tile transition.
        self.tree = cKDTree(p[order[:starts[-1]], :3], balanced_tree=False, compact_nodes=False)

    def available(self, area):
        r = area.radius
        x, y = area.center_x, area.center_y
        return {
            str(i * 10000 + j)
            for i in range(math.floor((x - r) / 40), math.floor((x + r) / 40) + 1)
            for j in range(math.floor((y - r) / 40), math.floor((y + r) / 40) + 1)
        } & self.tiles.keys()

    def refine(self, samples, measured):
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
            d, indices = self.tree.query(query, k=10, distance_upper_bound=.65)
            keep = d[:, -1] < .65
            if keep.sum() < max(40, .40 * len(d)):
                return None
            near = self.tree.data[indices[keep]]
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


class Feedback:
    def __init__(self, root):
        lib = ct.CDLL(str(root / "pix_feedback.so"))
        ptr = ct.c_void_p
        self.calibrate = bool(bind(lib, "calibrate", ct.c_int)())
        self.ndt_mode = bind(lib, "ndt_mode", ct.c_int)()
        hint = bind(lib, "manual_seed", ct.POINTER(ct.c_double))()
        self.seed = hint[:4] if hint else None
        self.drive = bind(lib, "create", ptr, ct.c_char_p)(bytes(root / "reference.csv"))
        self.step = bind(lib, "feedback_v3", ct.c_int, ptr, ct.c_int, ct.c_int, ptr, ptr)
        self.dispose = bind(lib, "dispose", None, ptr)

    def close(self):
        self.dispose(self.drive)

    def update(self, tick, v, rate, fix, ndt, refined=None, *, scan_stamp=None):
        if scan_stamp is None:
            scan_stamp = tick if ndt is not None else -1
        check(type(scan_stamp) is int and -1 <= scan_stamp <= tick, "bad scan epoch")
        check(refined is None or ndt is not None, "refinement without scan")
        values = np.asarray(
            [
                v,
                rate,
                *(fix[:4] if fix else [-1, -1, 0, 0]),
                int(ndt is not None),
                *(ndt[:3] if ndt else [0, 0, 0]),
                int(refined is not None),
                *(refined[:2] if refined is not None else [0, 0]),
            ],
            dtype="d",
        )
        check(values.shape == (13,) and np.isfinite(values).all(), "bad measurement")
        out = np.empty(19)
        check(
            self.step(self.drive, tick, scan_stamp, values.ctypes.data, out.ctypes.data) == 0,
            "invalid feedback",
        )
        self.decisions = dict(fix=bool(out[15]), scan=bool(out[16]),
                              fix_fault=int(out[17]), scan_fault=int(out[18]))
        return out[:15].tolist()


def read_frame(source, tick):
    header = source.readline(2048)
    if header == b"END\n":
        return None
    d = json.loads(header)
    check(
        set(d) == {"tick", "wheels", "steer", "imu", "fix", "n"}
        and type(d["tick"]) is int
        and d["tick"] == tick,
        "unexpected measurement frame",
    )
    n = d["n"]
    check(type(n) is int and 0 <= n <= 48000 and (tick % 5 == 0 or n == 0), "invalid lidar frame")
    timed = isinstance(d["imu"], list) and len(d["imu"]) == 6
    for k, size in (("wheels", 4), ("steer", 4), ("imu", 6 if timed else 8), ("fix", 6)):
        if k == "fix" and d[k] is None:
            continue
        check(np.shape(d[k]) == (size,) and np.isfinite(d[k]).all(), "bad " + k)
    fix = d["fix"]
    if fix is not None:
        check(
            type(fix[0]) is int
            and 0 <= fix[0] <= tick
            and type(fix[1]) is int
            and 0 <= fix[1] <= 6,
            "bad receiver timestamp",
        )
    dtype = TIMED if timed else XYZIRC
    raw = source.read(n * dtype.itemsize)
    check(len(raw) == n * dtype.itemsize, "truncated lidar")
    pts = np.frombuffer(raw, dtype=dtype)
    if timed:
        offset = pts["offset_ns"]
        check(np.all((offset >= COLUMNS[0]) & (offset <= 0)), "invalid lidar timestamp")
    check(np.isfinite(pts["xyz"]).all() and (pts["channel"] < 40).all(), "invalid lidar data")
    return d, pts


class Inertial:
    """Causal tilt and scan history. Gravity initialization requires a stationary start."""

    def __init__(self):
        self.gravity = None
        self.previous = 0.
        self.steps = []

    def level(self, m):
        imu = np.asarray(m["imu"])
        gyro, force = imu[:3], imu[3:]
        step = Rotation.from_rotvec(.02 * gyro)
        v = float(np.median(np.array(m["wheels"]) * np.cos(m["steer"])))
        if self.gravity is None:
            check(abs(v) < .2 and 8 < np.linalg.norm(force) < 12, "stationary IMU start required")
            self.gravity = force
        else:
            expected = step.inv().apply(self.gravity)
            # Subtract tangential and centripetal acceleration before
            # slowly correcting gyro drift. Retain dynamic pitch and roll.
            residual = force - [(v-self.previous)/.02, v*gyro[2], -v*gyro[1]]
            self.gravity = expected + np.array([.003, .0015, .003]) * np.clip(residual - expected, -2., 2.)
        self.gravity *= 9.80665 / np.linalg.norm(self.gravity)
        x, y, z = self.gravity
        self.previous = v
        return dict(m, imu=[math.atan2(y,z), math.atan2(-x, math.hypot(y,z)), *imu])

    def deskew(self, cloud, imu, speed):
        # Each gyro interval maps the current body frame to the previous
        # one. Integrate backwards from the end of the scan.
        rotation = Rotation.from_rotvec(np.array(imu[2:5])*.02).as_matrix()
        self.steps = (self.steps + [(rotation, speed / math.cos(imu[1]))])[-5:]
        if not len(cloud) or not np.any(cloud["offset_ns"]):
            return cloud["xyz"]
        check(len(self.steps) == 5, "insufficient motion history")
        transforms = [np.eye(3)]
        translations = [np.zeros(3)]
        for step, v in reversed(self.steps):
            prev = transforms[-1] @ step.T
            translations.append(translations[-1] - .01*v*(prev[:,0]+transforms[-1][:,0]))
            transforms.append(prev)
        xyz = np.ascontiguousarray(cloud["xyz"], dtype=float)
        age = -cloud["offset_ns"] / 20000000.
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
                or (tick % 5 == 0 and not decisions["scan"])):
            self.anchor = None
            return
        self.observe(tick, speed, rate, ndt if decisions["scan"] else None)

    def observe(self, tick, speed, rate, ndt):
        # Apply corrections gradually on future cycles. The actual measured
        # speed and yaw rate never come from the scoring trace.
        self.value += 0.01 * (self.target - self.value)
        if speed < (2 if self.adaptive else 6) or abs(rate) > 0.22 or (tick % 5 == 0 and ndt is None):
            self.anchor = None
            return
        if self.anchor is not None:
            yaw = self.yaw + rate * 0.01
            self.dx += speed * math.cos(yaw) * 0.02
            self.dy += speed * math.sin(yaw) * 0.02
            self.yaw += rate * 0.02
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


def run(root, seed_map, match, emit, advance, maps):
    scale = RollingScale()
    inertial = Inertial()
    drive = Feedback(root)
    lidar_only = drive.ndt_mode == 2
    last_lidar = None
    increment = np.zeros(4)
    tick = 0
    estimate = None
    armed = False
    seed_stamp = -1
    print("READY", flush=True)
    try:
        while True:
            frame = read_frame(sys.stdin.buffer, tick)
            if frame is None:
                break
            m, cloud = frame
            started_at = time.monotonic_ns()
            check(len(m["imu"]) == 6, "unexpected orientation channel")
            m = inertial.level(m)
            fix = m["fix"]
            roll, pitch = m["imu"][:2]
            raw, yaw_rate = motion(m)
            applied_scale = scale.value
            speed = raw * applied_scale
            xyz = cloud["xyz"] if lidar_only else inertial.deskew(cloud, m["imu"], speed)
            if tick == 0 and drive.seed is not None:
                check(abs(speed) < .2 and fix is None, "manual initialization requires rest")
                estimate = drive.seed.copy()
                seed_stamp = tick
                seed_map(estimate)
            elif (not armed and fix and fix[1] == 0 and tick - fix[0] <= MAX_AGE
                    and fix[0] > seed_stamp):
                first_seed = estimate is None
                estimate = fix[2:].copy()
                seed_stamp = fix[0]
                if first_seed:
                    seed_map(estimate)
            elif lidar_only and last_lidar is not None:
                estimate = (last_lidar[1] + increment * (tick - last_lidar[0])).tolist()
            elif estimate is not None and not lidar_only:
                da = yaw_rate * 0.02
                estimate[0] += speed * 0.02 * math.cos(estimate[3] + da / 2)
                estimate[1] += speed * 0.02 * math.sin(estimate[3] + da / 2)
                estimate[2] -= speed * 0.02 * math.tan(pitch)
                estimate[3] += da
            measured = None
            refined = None
            match_ms = None
            emit(tick, m, cloud, speed, yaw_rate)
            if estimate is not None and len(cloud):
                # Use the measured attitude, not the simulator pose, to level rays.
                xyz = xyz[(np.sum(xyz**2, axis=1) > 4) & (np.sum(xyz**2, axis=1) < 60**2)]
                if len(xyz) >= 150:
                    level = Rotation.identity() if lidar_only else Rotation.from_euler("xy", [roll, pitch])
                    leveled = xyz @ level.as_matrix().T
                    before = time.monotonic_ns()
                    measured = match(tick, leveled, 1.0, estimate, None if lidar_only else speed)
                    match_ms = (time.monotonic_ns() - before) / 1e6
                    if measured and (not drive.ndt_mode or not armed):
                        refined = maps.refine(structural_points(xyz, level), measured)
            blocked = bool(measured and not armed and
                           (tick - seed_stamp > MAX_AGE or not initial_agreement(estimate, measured, refined)))
            if drive.ndt_mode:
                refined = None  # Only a startup veto. Never correct a direct NDT pose.
            result = drive.update(tick, speed, yaw_rate, fix, None if blocked else measured,
                                  None if blocked else refined)
            armed = bool(result[3])
            if blocked:
                drive.decisions["scan_fault"] = 4
            if drive.calibrate:
                scale.validated(tick, raw, yaw_rate, measured, drive.decisions)
            if drive.decisions["scan"]:
                estimate[2] = measured[3]
                if lidar_only:
                    current = np.array([measured[0], measured[1], measured[3], measured[2]])
                    if last_lidar is not None:
                        delta = current - last_lidar[1]
                        delta[3] = math.remainder(delta[3], 2 * math.pi)
                        increment = delta / (tick - last_lidar[0])
                    last_lidar = tick, current
            if result[3]:
                estimate[0], estimate[1], estimate[3] = result[:3]
            # The reference estimate is passive. Let the plant apply the
            # command while ROS computes the reference for the same stamp.
            print(
                json.dumps(
                    dict(
                        tick=tick,
                        blocked_start=blocked,
                        initial_hint=drive.seed if tick == 0 else None,
                        speed=speed,
                        wheel_scale=applied_scale,
                        rate=yaw_rate,
                        ndt=measured,
                        refined=refined,
                        decisions=drive.decisions,
                        tilt=[roll, pitch],
                        match_ms=match_ms,
                        compute_ms=(time.monotonic_ns()-started_at)/1e6,
                        output=result,
                    ),
                    allow_nan=False,
                ),
                flush=True,
            )
            ref = advance(tick, speed, yaw_rate, measured, result)
            print(
                json.dumps(
                    dict(
                        tick=tick,
                        ekf=ref["pose"] if ref else None,
                        ekf_gnss=bool(ref and ref["gnss"]),
                    ),
                    allow_nan=False,
                ),
                flush=True,
            )
            tick += 1
    finally:
        drive.close()
