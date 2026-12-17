"""Bounded CPU local planning; no ROS, device access or actuator commands.

The immutable input grid is an observation, not an inferred road boundary:
0 = observed free, 100 = occupied, -1 = unknown. Unknown is never traversed.
Search selects left/right corridors; a constrained quadratic program computes
the actual lateral offsets. Every candidate is checked again in metric space.
"""
from dataclasses import dataclass, field
import math
import time

import numpy as np
from scipy import sparse
from scipy.ndimage import distance_transform_edt, label
from scipy.optimize import linear_sum_assignment
from scipy.sparse.linalg import factorized


@dataclass(frozen=True)
class Limits:
    speed: float
    accel: float
    decel: float
    lateral: float
    latency: float
    stopping_margin: float
    wheelbase: float = .600
    steering: float = .349
    steering_rate: float = .85
    width: float = .600
    front: float = .750
    rear: float = .130
    clearance: float = .10
    max_age: float = .20
    horizon: float = 16.
    step: float = .25
    budget: float = .045
    departure_speed: float = 0.

    def __post_init__(self):
        for k, v in vars(self).items():
            if not math.isfinite(v) or v < 0 or (v == 0 and k not in ('latency', 'stopping_margin', 'clearance', 'departure_speed')):
                raise ValueError('invalid limit: ' + k)
        if self.steering >= math.pi / 2 or self.horizon / self.step > 120:
            raise ValueError('invalid steering or excessive planning size')


@dataclass(frozen=True)
class Grid:
    cells: np.ndarray
    resolution: float
    origin: tuple
    stamp: float

    def distance(self):
        a = np.asarray(self.cells)
        if (a.ndim != 2 or min(a.shape) < 3 or a.size > 250000
                or not np.isin(a, [-1, 0, 100]).all()
                or not np.isfinite([self.resolution, *self.origin, self.stamp]).all()
                or len(self.origin) != 2 or not .025 <= self.resolution <= .25):
            raise ValueError('invalid grid')
        # Padding makes outside-of-map space explicitly unavailable.
        return distance_transform_edt(np.pad(a == 0, 1))[1:-1, 1:-1] * self.resolution

    def lookup(self, field, xy):
        ij = np.floor((np.asarray(xy) - self.origin) / self.resolution).astype(int)
        x, y = ij[..., 0], ij[..., 1]
        valid = (x >= 0) & (y >= 0) & (x < field.shape[1]) & (y < field.shape[0])
        return np.where(valid, field[y.clip(0, field.shape[0]-1), x.clip(0, field.shape[1]-1)], 0.)


@dataclass(frozen=True)
class Obstacle:
    xy: tuple
    velocity: tuple
    radius: float
    uncertainty: float = .10
    growth: float = .15

    def valid(self):
        return (len(self.xy) == len(self.velocity) == 2
                and np.isfinite([*self.xy, *self.velocity, self.radius, self.uncertainty, self.growth]).all()
                and min(self.radius, self.uncertainty, self.growth) >= 0)


@dataclass
class Result:
    state: str
    reason: str
    xy: np.ndarray = field(default_factory=lambda: np.empty((0, 2)))
    speed: np.ndarray = field(default_factory=lambda: np.empty(0))
    yaw: np.ndarray = field(default_factory=lambda: np.empty(0))
    acceleration: np.ndarray = field(default_factory=lambda: np.empty(0))
    times: np.ndarray = field(default_factory=lambda: np.empty(0))
    elapsed: float = 0.
    side: int = 0


def _geometry(xy):
    ds = np.linalg.norm(np.diff(xy, axis=0), axis=1)
    s = np.r_[0., np.cumsum(ds)]
    if len(xy) < 4 or np.any(ds < 1e-5):
        raise ValueError('degenerate trajectory')
    dx = np.gradient(xy[:, 0], s, edge_order=2)
    dy = np.gradient(xy[:, 1], s, edge_order=2)
    yaw = np.unwrap(np.arctan2(dy, dx))
    return s, yaw, np.gradient(yaw, s, edge_order=2)


class Planner:
    def __init__(self, limits, dynamics=None):
        self.limits = limits
        self.dynamics = dynamics
        self.previous = None
        self.side = 0
        self._qp_cache = {}
        self.deadline = math.inf

    def _qp(self, low, high, target, ds, curvature, initial):
        """ADMM for a strictly convex QP with offset and curvature bounds.

        Linearized curvature is only a search constraint. Exact steering and
        swept-footprint checks below are mandatory acceptance conditions.
        """
        n = len(low)
        key = (n, round(ds, 6))
        if key not in self._qp_cache:
            d1 = sparse.diags([-np.ones(n-1), np.ones(n-1)], [0, 1], shape=(n-1, n)) / ds
            d2 = sparse.diags([np.ones(n-2), -2*np.ones(n-2), np.ones(n-2)], [0, 1, 2], shape=(n-2, n)) / ds**2
            p = sparse.eye(n) + 1.5*d1.T@d1 + 4.*d2.T@d2
            a = sparse.vstack([sparse.eye(n), d2], format='csc')
            solve = factorized((p + 12.*a.T@a).tocsc())
            # The short indoor corridor has fewer than 20 knots. Avoid sparse
            # dispatch on every iteration of these small matrix products.
            self._qp_cache[key] = ((a.toarray(order='C'), a.T.toarray(order='C'), solve)
                                   if n <= 32 else (a, a.T.tocsr(), solve))
            if len(self._qp_cache) > 8:
                self._qp_cache.pop(next(iter(self._qp_cache)))
        a, transpose, solve = self._qp_cache[key]
        kmax = math.tan(self.limits.steering) / self.limits.wheelbase * .93
        lo = np.r_[low, -kmax-curvature[1:-1]]
        hi = np.r_[high, kmax-curvature[1:-1]]
        lo[:3] = hi[:3] = initial
        if np.any(lo > hi):
            return None
        x = np.clip(target, low, high)
        z = np.clip(a@x, lo, hi)
        u = np.zeros_like(z)
        for iteration in range(180):
            if iteration % 16 == 0 and time.monotonic() > self.deadline:
                return None
            x = solve(target + 12.*(transpose@(z-u)))
            ax = a@x
            old = z
            # Elementwise projection onto the same ordered bounds. Reuse the
            # temporary vector instead of dispatching np.clip at every step.
            z = ax + u
            np.maximum(z, lo, out=z)
            np.minimum(z, hi, out=z)
            u += ax-z
            if np.abs(ax-z).max() < .001 and np.abs(z-old).max() < .001:
                break
        if np.max(np.maximum(lo-a@x, a@x-hi)) > .008:
            return None
        return x

    def _distance_field(self, grid):
        return grid.distance()

    def _footprint(self, grid, distance, xy, yaw):
        c = self.limits
        # Overlapping disks cover the full rectangular vehicle including corners.
        centers = np.linspace(-c.rear, c.front, 6)
        radius = math.hypot(c.width/2, (centers[1]-centers[0])/2)
        sample = xy[:, None, :] + np.stack([np.cos(yaw), np.sin(yaw)], -1)[:, None, :]*centers[None, :, None]
        # Include cell quantization and between-sample swept-motion clearance.
        gap = grid.lookup(distance, sample).min(axis=1)
        return gap > radius + c.clearance + grid.resolution*math.sqrt(2)

    def _velocity(self, xy, current_speed, cap, age):
        c = self.limits
        s, yaw, k = _geometry(xy)
        steer = np.arctan(c.wheelbase*k)
        if np.max(np.abs(steer)) > c.steering + 1e-5:
            return None
        lateral = np.sqrt(c.lateral/np.maximum(abs(k), 1e-7))
        rate = c.steering_rate / np.maximum(abs(np.gradient(steer, s)), 1e-7)
        v = np.minimum(np.minimum(cap, lateral), rate)
        if self.dynamics is None and np.max(abs(k)) < 1e-6:
            available = s[-1]-c.stopping_margin
            if available <= 0 or current_speed*(c.latency+age)+current_speed**2/(2*c.decel) > available:
                return None
            lag = c.latency+age
            remain = np.maximum(0., s[-1]-s-c.stopping_margin)
            v = np.minimum(v, -c.decel*lag+np.sqrt((c.decel*lag)**2+2*c.decel*remain))
            v[-1] = 0.
            b = v*v+2*c.decel*s
            v = np.sqrt(np.maximum(0., np.minimum.accumulate(b[::-1])[::-1]-2*c.decel*s))
            if current_speed > v[0]+.02:
                return None
            start_limit = v[0]
            v[0] = current_speed
            b = v*v-2*c.accel*s
            v = np.sqrt(np.maximum(0., np.minimum.accumulate(b)+2*c.accel*s))
            times = np.r_[0., np.cumsum(2*np.diff(s)/np.maximum(v[:-1]+v[1:], .01))]
            accel = np.r_[np.diff(v*v)/(2*np.diff(s)), 0.]
            return v, yaw, times, accel, start_limit
        if self.dynamics is not None:
            if current_speed > self.dynamics.max_speed:
                return None
            v = np.array([self.dynamics.curvature_speed(float(kk), float(vv)) for kk, vv in zip(k, v)])
        # Shared longitudinal/lateral friction budget; conservative scalar ellipse.
        def braking(i, speed):
            fraction = min(.98, abs(k[i])*speed**2/c.lateral)
            bound = c.decel*math.sqrt(max(.01, 1.-fraction**2))
            if self.dynamics is not None:
                bound = self.dynamics.longitudinal_limit(0., max(speed, current_speed), float(k[i]), False, bound)
            return bound
        v[-1] = 0.
        for i in range(len(v)-2, -1, -1):
            v[i] = min(v[i], math.sqrt(v[i+1]**2 + 2*braking(i, v[i])*(s[i+1]-s[i])))
        # Delayed brake onset must fit; no claim of emergency collision avoidance.
        available = s[-1] - c.stopping_margin
        stop_bound = min(braking(i, min(current_speed, v[i])) for i in range(len(v)))
        if stop_bound <= 1e-6:
            return None
        if available <= 0 or current_speed*(c.latency+age) + current_speed**2/(2*stop_bound) > available:
            return None
        # Every future point, not just the current state, must retain a delayed
        # stopping envelope inside observed space.
        lag = c.latency+age
        remain = np.maximum(0., s[-1]-s-c.stopping_margin)
        v = np.minimum(v, -stop_bound*lag+np.sqrt((stop_bound*lag)**2+2*stop_bound*remain))
        for i in range(len(v)-2, -1, -1):
            v[i] = min(v[i], math.sqrt(v[i+1]**2+2*braking(i, v[i])*(s[i+1]-s[i])))
        if current_speed > v[0] + .02:
            return None
        start_limit = v[0]
        v[0] = current_speed
        for i in range(1, len(v)):
            fraction = min(.98, abs(k[i-1])*v[i-1]**2/c.lateral)
            accel = c.accel*math.sqrt(max(.01, 1.-fraction**2))
            if self.dynamics is not None:
                accel = self.dynamics.longitudinal_limit(0., float(max(v[i-1], v[i])), float(k[i-1]), True, accel)
            v[i] = min(v[i], math.sqrt(v[i-1]**2+2*accel*(s[i]-s[i-1])))
        dt = 2*np.diff(s)/np.maximum(v[:-1]+v[1:], .01)
        times = np.r_[0., np.cumsum(dt)]
        accel = np.r_[(v[1:]**2-v[:-1]**2)/(2*np.diff(s)), 0.]
        return v, yaw, times, accel, start_limit

    def _departure_reference(self, result, start_limit, remaining_s, reference_speed):
        """Autoware interprets a zero target at the ego pose as a stop."""
        c = self.limits
        v = result.speed
        if (not c.departure_speed or result.state != 'FOLLOW' or result.reason != 'VERIFIED'
                or len(v) < 4 or v[0] != 0. or v[1] <= 0. or start_limit <= 0.):
            return
        # The first segment and all downstream caps were solved from measured
        # standstill. Preserve those samples. Require a clear, non-braking
        # initial corridor in both the original and the resampled reference.
        reserve = c.front + c.stopping_margin + c.speed*(c.latency+c.max_age) + c.speed**2/(2*c.decel)
        arc = np.r_[0., np.cumsum(np.linalg.norm(np.diff(result.xy, axis=0), axis=1))]
        for distance, speeds in ((remaining_s, reference_speed), (arc[1:], v[1:])):
            end = np.searchsorted(distance, reserve)
            if end >= len(speeds) or np.any(speeds[:end+1] <= 0.) or np.any(np.diff(speeds[:end+1]) < -1e-8):
                return
        v[0] = min(c.departure_speed, start_limit, v[1])
        result.times[1:] += 2*arc[1]/(v[0]+v[1]) - result.times[1]
        result.acceleration[0] = (v[1]**2-v[0]**2)/(2*arc[1])

    def _clear_in_time(self, path, yaw, times, objects, age):
        # A rejected endpoint or dwell invalidates the entire stopped prefix.
        # Test it before allocating up to 4000 samples for each retry. Passing
        # this check never replaces the full space-time collision check.
        if not self._dynamic_clear(path[-1:], yaw[-1:], times[-1:], objects, age):
            return False
        samples = np.linspace(0, times[-1], min(4000, max(2, int(times[-1]/.04)+2)))
        xy = np.column_stack([np.interp(samples, times, path[:, k]) for k in (0, 1)])
        return self._dynamic_clear(xy, np.interp(samples, times, yaw), samples, objects, age)

    def _dynamic_clear(self, xy, yaw, times, objects, age):
        c = self.limits
        centers = np.linspace(-c.rear, c.front, 6)
        radius = math.hypot(c.width/2, (centers[1]-centers[0])/2)+c.clearance
        body = xy[:, None, :] + np.stack([np.cos(yaw), np.sin(yaw)], -1)[:, None, :]*centers[None, :, None]
        for obj in objects:
            if time.monotonic() > self.deadline:
                return False
            # Long predictions become broad unknowns, never confident extrapolations.
            t = times+age+c.latency
            position = np.asarray(obj.xy) + t[:, None]*obj.velocity
            gap = np.linalg.norm(body-position[:, None, :], axis=2).min(axis=1)
            bound = radius+obj.radius+obj.uncertainty+obj.growth*t
            if np.any(gap <= bound):
                return False
            # Also check a one-second stopped dwell at the trajectory endpoint.
            for extra in (.25, .5, .75, 1.):
                pt = np.asarray(obj.xy)+(t[-1]+extra)*np.asarray(obj.velocity)
                if np.linalg.norm(body[-1]-pt, axis=1).min() <= bound[-1]+extra*obj.growth:
                    return False
        return True

    def plan(self, grid, reference, pose, speed, steering, now, objects=()):
        start = time.monotonic()
        c = self.limits
        self.deadline = start+c.budget
        def fail(reason):
            self.previous = None
            self.side = 0
            return Result('UNAVAILABLE', reason, elapsed=time.monotonic()-start)
        try:
            ref = np.asarray(reference, dtype=float)
            if (ref.ndim != 2 or ref.shape[1] != 3 or len(ref) < 4 or len(ref) > 5000
                    or not np.isfinite(ref).all() or not np.isfinite([*pose, speed, steering, now]).all()
                    or len(pose) != 3 or speed < 0 or speed > c.speed+.02
                    or abs(steering) > c.steering or np.any(ref[:, 2] < 0)
                    or not all(o.valid() for o in objects)):
                return fail('INVALID_INPUT')
            age = now-grid.stamp
            if not 0 <= age <= c.max_age:
                return fail('STALE_GRID')
            distance = self._distance_field(grid)
            rs, ryaw, _ = _geometry(ref[:, :2])
            # Restrict to the supplied local route, project onto its nearest segment.
            seg = np.diff(ref[:, :2], axis=0)
            q = np.clip(np.sum((np.asarray(pose[:2])-ref[:-1, :2])*seg, axis=1)/np.sum(seg*seg, axis=1), 0, 1)
            proj = ref[:-1, :2]+q[:, None]*seg
            j = int(np.argmin(np.linalg.norm(proj-pose[:2], axis=1)))
            s0 = rs[j]+q[j]*(rs[j+1]-rs[j])
            length = min(c.horizon, rs[-1]-s0)
            n = int(length/c.step)+1
            if n < 8:
                return fail('SHORT_REFERENCE')
            ss = np.linspace(s0, s0+length, n)
            base = np.column_stack([np.interp(ss, rs, ref[:, k]) for k in (0, 1)])
            _, yaw, curvature = _geometry(base)
            normal = np.column_stack([-np.sin(yaw), np.cos(yaw)])
            d0 = float(np.dot(np.asarray(pose[:2])-base[0], normal[0]))
            angle = math.atan2(math.sin(pose[2]-yaw[0]), math.cos(pose[2]-yaw[0]))
            if abs(d0) > 2. or abs(angle) > .6:
                return fail('REFERENCE_MISMATCH')
            ds = length/(n-1)
            initial = d0 + math.tan(angle)*ds*np.arange(3) + .5*(math.tan(steering)/c.wheelbase-curvature[0])*(ds*np.arange(3))**2
            cap = np.minimum(c.speed, np.interp(ss, rs, ref[:, 2]))
            offsets = np.arange(-3., 3.001, .10)
            probes = base[:, None, :] + normal[:, None, :]*offsets[None, :, None]
            # The corridor must accommodate the front and rear, not just the
            # rear-axle center. Otherwise replanning beside an obstacle tries to
            # merge back before the nose has cleared it and deadlocks at rest.
            probe_yaw = yaw + angle*np.exp(-(ss-ss[0])/2.)
            allowed = self._footprint(grid, distance, probes.reshape(-1, 2),
                                      np.repeat(probe_yaw, len(offsets))).reshape(n, -1)
            # Padding closes every interval within its row, so the paired
            # transitions retain exactly the original left-to-right order.
            padded = np.zeros((n, len(offsets) + 2), dtype=np.int8)
            padded[:, 1:-1] = allowed
            changes = np.diff(padded, axis=1)
            rows, starts = np.nonzero(changes == 1)
            _, ends = np.nonzero(changes == -1)
            intervals = [[] for _ in range(n)]
            for row, a, b in zip(rows, starts, ends):
                if b - a >= 2:
                    intervals[row].append((offsets[a], offsets[b-1]))
            target = np.zeros(n)
            if self.previous is not None:
                # Reproject prior world path; reset implicitly when spatially unrelated.
                prev = self.previous
                nearest = np.argmin(np.sum((base[:, None, :]-prev[None, :, :])**2, axis=2), axis=1)
                delta = prev[nearest]-base
                target = .35*np.sum(delta*normal, axis=1)
                target[np.linalg.norm(delta, axis=1) > 1.] = 0.
            best = None
            visited = set()
            for side in (0, self.side or 1, -(self.side or 1)):
                if time.monotonic()-start > c.budget:
                    break
                low, high = [], []
                for row in intervals:
                    if not row:
                        break
                    desired = 0. if side == 0 else side*1.5
                    bounds = min(row, key=lambda ab: abs(min(ab[1], max(ab[0], desired))-desired))
                    low.append(bounds[0]); high.append(bounds[1])
                m = len(low)
                if m < 8:
                    continue
                low, high = np.asarray(low), np.asarray(high)
                signature = (low.tobytes(), high.tobytes())
                if signature in visited:
                    continue
                visited.add(signature)
                # Raster corridor samples must not quantize the measured start
                # state onto the wrong side of a bound. Accept at most one probe
                # spacing; the dense metric footprint check remains authoritative.
                if np.any(initial < low[:3]-.10) or np.any(initial > high[:3]+.10):
                    continue
                low[:3] = np.minimum(low[:3], initial)
                high[:3] = np.maximum(high[:3], initial)
                d = self._qp(low, high, target[:m], ds, curvature[:m], initial)
                if d is None:
                    continue
                path = base[:m]+normal[:m]*d[:, None]
                # Dense collision checks ensure obstacles between optimizer knots count.
                ps, pyaw, _ = _geometry(path)
                dense_s = np.linspace(0, ps[-1], int(ps[-1]/.04)+2)
                dense = np.column_stack([np.interp(dense_s, ps, path[:, k]) for k in (0, 1)])
                dense_yaw = np.interp(dense_s, ps, pyaw)
                safe = self._footprint(grid, distance, dense, dense_yaw)
                bad = np.flatnonzero(~safe)
                if len(bad):
                    end = max(0., dense_s[bad[0]]-.06)
                    m = int(np.searchsorted(ps, end, side='right'))
                    path = path[:m]
                if m < 8:
                    continue
                solution = self._velocity(path, speed, cap[:m], age)
                if solution is None:
                    continue
                clear_corridor = m == n and not objects
                v, pyaw, times, accel, start_limit = solution
                stops = np.flatnonzero(v[1:] < 1e-5)
                if len(stops):
                    end = int(stops[0])+2
                    path, v, pyaw, times, accel = path[:end], v[:end], pyaw[:end], times[:end], accel[:end]
                    m = end
                if len(path) < 4:
                    continue
                # Dynamic checks at dense space-time samples, including short crossing.
                if objects and not self._clear_in_time(path, pyaw, times, objects, age):
                    # Retry a stopped prefix, never steer into an uncertain crossing.
                    found = False
                    for cut in range(m-2, 7, -2):
                        sv = self._velocity(path[:cut], speed, cap[:cut], age)
                        if sv is not None:
                            vv, yy, tt, aa, _ = sv
                            if self._clear_in_time(path[:cut], yy, tt, objects, age):
                                path, v, pyaw, times, accel = path[:cut], vv, yy, tt, aa
                                found = True
                                break
                        if time.monotonic()-start > c.budget:
                            break
                    if not found:
                        continue
                progress = np.linalg.norm(np.diff(path, axis=0), axis=1).sum()
                deviation = np.mean(abs(d[:len(path)]))
                score = progress-.8*deviation-.15*(side != self.side)
                if best is None or score > best[0]:
                    state = 'STOP' if progress < length-1. else ('BYPASS' if np.max(abs(d[:len(path)])) > .20 else 'FOLLOW')
                    best = score, Result(state, 'VERIFIED', path, v, pyaw, accel, times, side=side)
                    # No moving-object timings may be shifted. All provisional
                    # candidates still go through the ordinary deadline check.
                    if clear_corridor:
                        self._departure_reference(best[1], start_limit, rs[j:]-s0, ref[j:, 2])
            elapsed = time.monotonic()-start
            if elapsed > c.budget:
                return fail('PLANNING_DEADLINE')
            if best is None:
                if speed < .01:
                    # A verified standstill, not an invented emergency trajectory.
                    hold = np.asarray(pose[:2])+np.arange(4)[:, None]*.05*np.array([math.cos(pose[2]), math.sin(pose[2])])
                    angles = np.full(4, pose[2])
                    if (self._footprint(grid, distance, hold, angles).all()
                            and self._dynamic_clear(hold, angles, np.linspace(0, 1, 4), objects, age)):
                        self.previous = None
                        return Result('STOP', 'VERIFIED_HOLD', hold, np.zeros(4), angles,
                                      np.zeros(4), np.linspace(0, 1, 4), elapsed)
                return fail('NO_VERIFIED_STOPPING_PATH')
            result = best[1]
            result.elapsed = elapsed
            self.previous = result.xy.copy()
            self.side = result.side
            return result
        except (ValueError, IndexError, FloatingPointError):
            return fail('INVALID_INPUT')


class GridTracker:
    """World-frame occupied components, constant-velocity association with uncertainty.

    This does not classify people or infer vehicle heading. Unmatched old objects
    persist briefly so a single missed observation cannot clear a moving object.
    """
    def __init__(self):
        self.tracks = []
        self.stamp = None

    def update(self, grid):
        if self.stamp is not None and grid.stamp <= self.stamp:
            raise ValueError('non-monotonic grid')
        components, count = label(np.asarray(grid.cells) == 100)
        if count > 256:
            raise ValueError('excessive obstacle components')
        detections = []
        for i in range(1, count+1):
            yy, xx = np.where(components == i)
            points = np.column_stack([xx+.5, yy+.5])*grid.resolution+grid.origin
            center = points.mean(axis=0)
            radius = float(np.linalg.norm(points-center, axis=1).max()+grid.resolution*math.sqrt(2)/2)
            detections.append((center, radius))
        dt = 0 if self.stamp is None else grid.stamp-self.stamp
        old = self.tracks if 0 < dt < .5 else []
        matches = {}
        if old and detections:
            predicted = np.array([o.xy for o, _, _ in old])+dt*np.array([o.velocity for o, _, _ in old])
            cost = np.linalg.norm(predicted[:, None, :]-np.array([d[0] for d in detections])[None, :, :], axis=2)
            rows, cols = linear_sum_assignment(cost)
            matches = {j: i for i, j in zip(rows, cols) if cost[i, j] < .5+2*dt}
        tracks = []
        for j, (xy, radius) in enumerate(detections):
            velocity = np.zeros(2)
            growth = .5  # An untracked component is not certified static.
            first_seen = grid.stamp
            if j in matches:
                obj, last_seen, first_seen = old[matches[j]]
                velocity = .5*np.asarray(obj.velocity)+.5*(xy-np.asarray(obj.xy))/dt
                growth = (0. if np.linalg.norm(velocity) < .10 and grid.stamp-first_seen >= .5
                          else .15 + .25*np.linalg.norm(velocity))
            tracks.append((Obstacle(tuple(xy), tuple(velocity), radius, .10, growth), grid.stamp, first_seen))
        matched_old = set(matches.values())
        for i, (obj, seen, first_seen) in enumerate(old):
            if i not in matched_old and grid.stamp-seen < .5:
                xy = np.asarray(obj.xy)+dt*np.asarray(obj.velocity)
                tracks.append((Obstacle(tuple(xy), obj.velocity, obj.radius, obj.uncertainty+obj.growth*dt, obj.growth), seen, first_seen))
        self.tracks, self.stamp = tracks, grid.stamp
        # Stationary geometry is already checked in the occupancy grid. Do not
        # replace a long wall by a huge prediction disk across the entire road.
        return tuple(o for o, _, _ in tracks if o.growth > 0)
