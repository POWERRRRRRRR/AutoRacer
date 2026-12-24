"""Bounded CPU local planning; no ROS, device access or actuator commands.

The immutable input grid is an observation, not an inferred road boundary:
0 = observed free, 100 = occupied, -1 = unknown. Unknown is never traversed.
Search selects left/right corridors; a constrained quadratic program computes
the actual lateral offsets. Every candidate is checked again in metric space.
"""
from dataclasses import dataclass, field
import math
import time
import weakref

import cv2
import numpy as np
from scipy.ndimage import distance_transform_edt, label, find_objects
from scipy.optimize import linear_sum_assignment
from .indoor_contract import SIM_C32_COLUMNS, native_algorithms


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
    ds = np.linalg.norm(xy[1:]-xy[:-1], axis=1)
    if len(xy) < 4 or (ds < 1e-5).any():
        raise ValueError('degenerate trajectory')
    s = np.empty(len(xy), dtype=ds.dtype)
    s[0] = 0.
    np.cumsum(ds, out=s[1:])
    # These three nonuniform, second-order derivatives share one arc.
    # Form the three-point stencil once. Use differences of the actual
    # cumulative arc (also used for steering rates and stopping distance).
    step = s[1:]-s[:-1]
    uniform = (step == step[0]).all()
    if uniform:
        h = step[0]
        first = -1.5/h, 2./h, -.5/h
        last = .5/h, -2./h, 1.5/h
    else:
        left, right = step[:-1], step[1:]
        a = -right/(left*(left+right))
        b = (right-left)/(left*right)
        c = left/(right*(left+right))
        x, y = step[0], step[1]
        first = -(2.*x+y)/(x*(x+y)), (x+y)/(x*y), -x/(y*(x+y))
        x, y = step[-2], step[-1]
        last = y/(x*(x+y)), -(x+y)/(x*y), (2.*y+x)/(y*(x+y))

    def slope(v):
        out = np.empty_like(v, dtype=s.dtype)
        if uniform:
            out[1:-1] = (v[2:]-v[:-2])/(2.*h)
        else:
            out[1:-1] = a*v[:-2]+b*v[1:-1]+c*v[2:]
        out[0] = first[0]*v[0]+first[1]*v[1]+first[2]*v[2]
        out[-1] = last[0]*v[-3]+last[1]*v[-2]+last[2]*v[-1]
        return out

    yaw = np.arctan2(slope(xy[:, 1]), slope(xy[:, 0]))
    if (abs(yaw[1:]-yaw[:-1]) >= np.pi).any():
        yaw = np.unwrap(yaw)
    return s, yaw, slope(yaw)


class _Workspace:
    def __init__(self, n, step):
        lib = native_algorithms()
        self.ptr = lib.indoor_qp_create(n, step)
        if not self.ptr:
            raise ValueError('OSQP setup failed')
        weakref.finalize(self, lib.indoor_qp_free, self.ptr)


class Planner:
    def __init__(self, limits, dynamics=None):
        self.limits = limits
        # Only stationary FOLLOW may request a departure on the vehicle.
        # The isolated test can evaluate a different range per instance.
        self._launch_speed_bound = math.inf
        self._preview_target = math.inf
        self._course_end = None
        self._departure_speed_ceiling = {'FOLLOW': 0.}
        self._probe_offsets = np.arange(-3., 3.001, .10)
        self._correction_band = math.inf
        self._standstill_noise = 0.
        self._braking_for_tracks = False
        self.dynamics = dynamics
        self.previous = None
        self.side = 0
        native_algorithms()
        self._qp_cache = {}
        self.deadline = math.inf

    def _qp_curvature_limit(self):
        return math.tan(self.limits.steering) / self.limits.wheelbase * .93

    def _qp(self, low, high, target, ds, curvature, initial):
        """Minimize offset and its first two differences under corridor and curvature bounds."""
        n = len(low)
        if (not 8 <= n <= 121 or not math.isfinite(ds) or ds <= 0
                or any(np.shape(v) != (n,) for v in (low, high, target, curvature))
                or np.shape(initial) != (3,) or time.monotonic() >= self.deadline):
            return None
        kmax = self._qp_curvature_limit()
        lo = np.r_[low, -kmax-curvature[1:-1]].astype(np.float64, copy=False)
        hi = np.r_[high, kmax-curvature[1:-1]].astype(np.float64, copy=False)
        q = np.ascontiguousarray(-target, dtype=np.float64)
        lo[:3] = hi[:3] = initial
        if np.any(lo > hi) or not all(np.isfinite(v).all() for v in (q, lo, hi)):
            return None
        key = (n, ds)
        if key not in self._qp_cache:
            if len(self._qp_cache) >= 8:
                self._qp_cache.pop(next(iter(self._qp_cache)))
            self._qp_cache[key] = _Workspace(n, ds)
        remaining = min(self.limits.budget, self.deadline - time.monotonic())
        x = np.empty(n)
        if (remaining <= 0 or native_algorithms().indoor_qp_solve(
                self._qp_cache[key].ptr, n, remaining, q, lo, hi, x)
                or time.monotonic() > self.deadline or not np.isfinite(x).all()):
            return None
        # Validate the returned primal independently. Exact swept-body, steering
        # and stopping checks still run on the resulting path.
        ax = np.r_[x, np.diff(x, n=2) / ds**2]
        if np.max(np.maximum(lo-ax, ax-hi)) > .008:
            return None
        return x

    def _distance_field(self, grid):
        return grid.distance()

    def _repair_corridor(self, grid, base, normal, initial, low, high, ds):
        return None

    def _hold_clear(self, hold, angles, objects, age):
        return self._dynamic_clear(hold, angles, np.linspace(0, 1, 4), objects, age)

    def _footprint(self, grid, distance, xy, yaw):
        c = self.limits
        # Overlapping disks cover the full rectangular vehicle including corners.
        centers = np.linspace(-c.rear, c.front, 6)
        radius = math.hypot(c.width/2, (centers[1]-centers[0])/2)
        sample = xy[:, None, :] + np.stack([np.cos(yaw), np.sin(yaw)], -1)[:, None, :]*centers[None, :, None]
        # Include cell quantization and between-sample swept-motion clearance.
        gap = grid.lookup(distance, sample).min(axis=1)
        return gap > radius + c.clearance + grid.resolution*math.sqrt(2)

    def _velocity(self, xy, current_speed, cap, age, geometry=None):
        c = self.limits
        s, yaw, k = _geometry(xy) if geometry is None else geometry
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
        step = s[1:]-s[:-1]
        dt = 2*step/np.maximum(v[:-1]+v[1:], .01)
        times = np.empty_like(s)
        times[0] = 0.
        np.cumsum(dt, out=times[1:])
        accel = np.empty_like(s)
        accel[:-1] = (v[1:]**2-v[:-1]**2)/(2*step)
        accel[-1] = 0.
        return v, yaw, times, accel, start_limit

    def _departure_reference(self, result, start_limit, remaining_s, reference_speed,
                             objects=(), age=0.):
        """Autoware interprets a zero target at the ego pose as a stop."""
        c = self.limits
        v = result.speed
        ceiling = self._departure_speed_ceiling.get(result.state, -1.)
        if (not c.departure_speed or result.reason != 'VERIFIED' or len(v) < 4
                or not 0. <= v[0] <= ceiling or v[0] >= min(c.departure_speed, start_limit, v[1])):
            return
        # The first segment and downstream caps were solved from measured
        # speed. Preserve downstream samples. Require a clear, non-braking
        # initial corridor in both the original and the resampled reference.
        guard = min(c.speed, self._launch_speed_bound)
        reserve = c.front + c.stopping_margin + guard*(c.latency+c.max_age) + guard**2/(2*c.decel)
        arc = np.r_[0., np.cumsum(np.linalg.norm(np.diff(result.xy, axis=0), axis=1))]
        launch = min(c.departure_speed, start_limit, v[1])
        for distance, speeds in ((remaining_s, reference_speed), (arc[1:], v[1:])):
            end = np.searchsorted(distance, reserve)
            if end >= len(speeds) or np.any(speeds[:end+1] <= 0.):
                return
            if speeds is reference_speed or guard == c.speed:
                if np.any(np.diff(speeds[:end+1]) < -1e-8):
                    return
            # In the isolated rolling-horizon trial the stop at the sensor
            # horizon may already constrain a later, much higher speed.
            # The entire reserve must still support the launch command.
            elif np.any(speeds[:end+1] < launch):
                return
        times = result.times.copy()
        times[1:] += 2*arc[1]/(launch+v[1]) - times[1]
        # A faster first segment changes every subsequent arrival and the
        # stopped dwell. Check the entire range between both schedules.
        if objects:
            delay = result.times[1]-times[1]
            envelope = tuple(Obstacle(o.xy, o.velocity, o.radius,
                                      o.uncertainty+delay*(math.hypot(*o.velocity)+o.growth),
                                      o.growth) for o in objects)
            if not self._clear_in_time(result.xy, result.yaw, times, envelope, age):
                return
        v[0] = launch
        result.times = times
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

    @staticmethod
    def _stopped_samples(speed):
        # Geometry beyond the first stop is a reserve. Interpolating a
        # further 25 cm at zero speed invents 50 s of motion and removes
        # valid braking options as prediction uncertainty grows.
        stops = np.flatnonzero(speed[1:] < 1e-5)
        return int(stops[0])+2 if len(stops) else len(speed)

    def _dynamic_clear(self, xy, yaw, times, objects, age):
        if not objects:
            return True
        c = self.limits
        # Include the same four dwell samples in the vectorized check. The
        # closest of the six equally spaced body disks is obtained by rounding
        # the projection onto the longitudinal axis and clipping to the ends.
        spacing = (c.front+c.rear)/5
        radius = math.hypot(c.width/2, spacing/2)+c.clearance
        t = np.empty(len(times)+4)
        t[:-4] = times
        t[-4:] = times[-1]+np.array([.25, .5, .75, 1.])
        t += age+c.latency
        if len(times) == 1:
            # The endpoint and its dwell have one pose. Broadcast it
            # over the five different prediction times.
            x, y = xy[0]
            a = yaw[0]
        else:
            idx = np.minimum(np.arange(len(t)), len(times)-1)
            x, y = xy[idx].T
            a = yaw[idx]
        cos, sin = np.cos(a), np.sin(a)
        # Bound temporary memory for long trajectories and many tracks.
        block = max(1, min(64, 8192//len(t)))
        for start in range(0, len(objects), block):
            if time.monotonic() >= self.deadline:
                return False
            group = objects[start:start+block]
            ox, oy, vx, vy, width, growth = np.asarray([
                (*o.xy, *o.velocity, o.radius+o.uncertainty, o.growth) for o in group
            ], dtype=float).T[:, :, None]
            dx, dy = ox+t*vx-x, oy+t*vy-y
            index = np.minimum(5., np.maximum(0., np.rint((dx*cos+dy*sin+c.rear)/spacing)))
            along = spacing*index-c.rear
            gap2 = (dx-along*cos)**2+(dy-along*sin)**2
            if np.any(gap2 <= (radius+width+t*growth)**2):
                return False
        return True

    def _restricted_lane(self, allowed, offsets, ds):
        """Require a body length with very little lateral freedom on either side."""
        c = self.limits
        rows = allowed.any(axis=1) & ~allowed[:, abs(offsets) > c.clearance + 1e-6].any(axis=1)
        count = 1 + math.ceil((c.front + c.rear)/ds)
        return (len(rows) >= count and np.count_nonzero(rows) >= count
                and np.any(np.convolve(rows, np.ones(count, np.int32), 'valid') == count))

    def _restricted_footprint(self, grid, distance, xy, yaw):
        return self._footprint(grid, distance, xy, yaw)

    def _fit_bend_entry(self, base, normal, low, high, target, ds, curvature, d0, yaw, steering):
        """Match the measured steering when a linearised offset is infeasible."""
        c = self.limits
        k = math.tan(steering)/c.wheelbase
        heading, arc = yaw, k
        # Intersect each of the next two road normals with the vehicle
        # circle. In vehicle coordinates the circle is 2*y = k*(x²+y²).
        # Use its near root, which stays well conditioned at zero curvature.
        origin = base[0]+normal[0]*d0
        offset = base[1:3]-origin
        side = normal[1:3]
        bound = self._qp_curvature_limit()
        for _ in range(3):
            if time.monotonic() >= self.deadline:
                return None
            left = np.array([-math.sin(heading), math.cos(heading)])
            b = side@left - arc*np.sum(offset*side, axis=1)
            a = arc*np.sum(offset*offset, axis=1) - 2*(offset@left)
            disc = b*b - arc*a
            if np.min(b) <= 1e-6 or np.min(disc) < 0.:
                return None
            start = np.r_[d0, a/(b+np.sqrt(disc))]
            # All three entry knots are fixed. Project their second
            # difference onto the QP bound without rotating the initial
            # tangent. The actual steering is checked on the output below.
            initial_k = curvature[1] + (d0-2*start[1]+start[2])/ds**2
            projection = min(bound, max(-bound, initial_k))-initial_k
            delta = projection*ds**2
            start[1] += .5*delta
            start[2] += 2.*delta
            if np.any(start < low[:3]) or np.any(start > high[:3]):
                return None
            forward = (offset + side*start[1:, None]) @ [math.cos(yaw), math.sin(yaw)]
            if not 0. < forward[0] < forward[1]:
                return None
            d = self._qp(low, high, target, ds, curvature, start)
            if d is None:
                return None
            path = base+normal*d[:, None]
            geometry = _geometry(path)
            _, angles, turn = geometry
            error = math.remainder(angles[0]-yaw, 2*math.pi)
            actual = math.atan(c.wheelbase*turn[0])
            if abs(error) <= .005 and abs(actual-steering) <= .005 and abs(actual) <= c.steering:
                return d, path, geometry
            # Endpoint derivatives also depend on the first free QP knot.
            # Dampen the correction and remeasure on the actual output.
            arc += projection + .75*(k-turn[0])
            heading -= error
        return None

    def _restricted_shift(self, low, high, target, ds, curvature, initial, resolution):
        # On a shallow intrusion a partial return can place the edge
        # inside a cell. Prefer a cell of extra space towards that edge
        # while leaving one fine sample before the opposite bound.
        room = np.clip(high-low-resolution/10, 0., resolution)
        left, right = low > 0., high < 0.
        # In a curve the front sweeps outside the reference tangent,
        # even on a perfectly centred road. Split that sagitta between
        # the nose and the axle instead of biasing both into the bend.
        reach = self.limits.front + self.limits.clearance
        sag = .5 * curvature * reach**2
        turning = ((abs(sag) > resolution/2)
                   & (np.maximum(abs(low), abs(high)) <= self.limits.clearance+resolution))
        if not np.any(left | right | turning):
            return None
        # The nose may already be travelling towards the inside of
        # the bend. Compensate the lateral motion over one front reach
        # and reserve the inner half of the opening for tracking error.
        carry = np.clip(reach*(initial[1]-initial[0])/ds, -resolution, resolution)
        # Blend the smooth tangent estimate with the free interval centre.
        # In tight bends the outside corners sweep a larger radius than
        # the axle and a rasterised road need not be centred on the route.
        mid = .5*np.clip(.5*(sag-carry), low, high) + .25*(low+high)
        lo = np.where(turning, np.maximum(low, mid-resolution/4), low + left*room)
        hi = np.where(turning, np.minimum(high, mid+resolution/4), high - right*room)
        lo[:3], hi[:3] = low[:3], high[:3]
        return self._qp(lo, hi, target, ds, curvature, initial)

    def _preview_shift(self, low, high, target, ds, curvature, initial, inward, padding,
                       *, clear_ahead=False):
        c, m = self.limits, len(low)
        # In a narrow corridor, repeated loss of free space on
        # just one side can put the sensor blind spot under the
        # car before the next scan. Bias towards the wider half
        # using only currently observed clearances. Never relax
        # the original bounds or the subsequent sweep.
        right, left = -low, high
        near, far = np.minimum(right, left), np.maximum(right, left)
        narrow = ((near >= 0.) & (near <= c.width/2+c.clearance)
                  & (far >= c.width-c.clearance) & (far <= c.width+c.clearance))
        # A shadow behind a box also looks like a missing shoulder. Only
        # consider observations before the first blocked centreline row.
        if np.any(narrow):
            # Require the narrowing to persist over a body length.
            run = max(2, int(math.ceil((c.front+c.rear)/ds)))
            if run <= m:
                right_edge = narrow & (right < left)
                left_edge = narrow & (left < right)
                blocked = np.flatnonzero(near < 0.)
                if len(blocked):
                    # A later obstruction on the opposite side should not
                    # pull the rear axle into the blind area. Reserve a body
                    # length for the transition.
                    end = blocked[0]
                    prefix = np.arange(m) < end-run
                    right_edge &= prefix & (left[end] < 0.)
                    left_edge &= prefix & (right[end] < 0.)
                kernel = np.ones(run, np.int32)

                def persistent(edge):
                    starts = np.convolve(edge, kernel, 'valid') == run
                    return np.convolve(starts, kernel, 'full') > 0

                # A newly visible edge must not command an abrupt change
                # of steering. Introduce the preference over two body
                # lengths, starting at the last fixed knot. Only tighten
                # the measured bounds, never extend them.
                u = np.clip((np.arange(m)-2)*ds/(2*(c.front+c.rear)), 0., 1.)
                blend = u*u*(3-2*u)

                def preference(limit, start):
                    goal = .4*limit
                    return np.minimum(goal, start*(1-blend)+goal*blend)

                lo = np.where(persistent(right_edge), np.maximum(low, preference(left, initial[2])), low)
                hi = np.where(persistent(left_edge), np.minimum(high, -preference(right, -initial[2])), high)
                lo[:3], hi[:3] = low[:3], high[:3]
                if np.any(lo > low) or np.any(hi < high):
                    return self._qp(lo, hi, target, ds, curvature, initial)
        # The first three knots are fixed by the measured pose and
        # steering. A box beside the rear wheel can still block those
        # centreline probes while the entire adjustable part is free.
        # Plan recovery before the car drifts to the opposite shoulder.
        offset = abs(initial[2])
        # Losing just one supporting row is not evidence that the
        # shoulder is clear. Do not reverse the shift into a remaining
        # narrow segment even if it is too short to justify a new shift.
        # Outward motion may itself be the response to a narrowing.
        # Only initiate an early reversal alongside an actual obstruction
        # of the reference. Otherwise wait for the measured return.
        leaving = inward or np.any(near[:3] < 0.)
        if (clear_ahead and leaving and offset > c.clearance/2 and not np.any(narrow[3:])
                and np.all(near[3:] > padding)):
            # Two opposite curvatures give an approximate lateral shift
            # k*length**2/4. This only locates the preferred return. The
            # path must pass the usual steering, sweep and braking checks.
            band = c.clearance/4
            length = max(c.front+c.rear, math.sqrt(4*(offset-band)/self._qp_curvature_limit()))
            start = 2 + math.ceil(length/ds)
            if start < m:
                lo, hi = low.copy(), high.copy()
                lo[start:], hi[start:] = -band, band
                d = self._qp(lo, hi, np.zeros(m), ds, curvature, initial)
                if d is not None:
                    return d
        if inward and np.all(near > padding):
            return self._qp(low, high, np.zeros(m), ds, curvature, initial)
        return None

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
                    or len(pose) != 3 or speed < -self._standstill_noise or speed > c.speed+.02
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
            terminal = (self._course_end is not None and ref[-1, 2] == 0.
                        and np.linalg.norm(ref[-1, :2]-self._course_end) < 1e-4)
            # The isolated full-route trial binds its goal to the real
            # final course sample. Never extend or smooth a truncated path.
            if terminal and length >= .35:
                n = max(n, 8)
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
            if self._preview_target < c.speed:
                # Advisory preview speed. Preserve a half-deceleration ramp
                # from an overshoot. Never raise a route speed or evade the
                # hard speed, braking, delay and dynamic checks in _velocity.
                ramp = np.sqrt(np.maximum(0., speed**2 - c.decel * (ss - s0)))
                desired = self._preview_target
                if terminal:
                    reserve = c.stopping_margin + c.front/2
                    approach = np.sqrt(c.decel * np.maximum(0., rs[-1] - ss - reserve))
                    desired = np.minimum(desired, approach)
                cap = np.minimum(cap, np.maximum(desired, ramp))
            offsets = self._probe_offsets
            probes = base[:, None, :] + normal[:, None, :]*offsets[None, :, None]
            # The corridor must accommodate the front and rear, not just the
            # rear-axle center. Otherwise replanning beside an obstacle tries to
            # merge back before the nose has cleared it and deadlocks at rest.
            probe_yaw = yaw + angle*np.exp(-(ss-ss[0])/2.)
            check = self._footprint
            allowed = check(grid, distance, probes.reshape(-1, 2),
                            np.repeat(probe_yaw, len(offsets))).reshape(n, -1)
            restricted = self._preview_target < c.speed and self._restricted_lane(allowed, offsets, ds)
            if restricted:
                # The nominal probe spacing can skip the whole remaining
                # gap. Only refine the centre, without dropping side routes.
                step = grid.resolution/10
                count = math.ceil(c.clearance/step)
                fine = np.round(np.arange(-count, count+1)*step, 6)
                check = self._restricted_footprint
                offsets = np.union1d(fine, offsets)
                probes = base[:, None, :] + normal[:, None, :]*offsets[None, :, None]
                allowed = check(grid, distance, probes.reshape(-1, 2),
                                np.repeat(probe_yaw, len(offsets))).reshape(n, -1)
                # Limit the lateral displacement of a turning axle over
                # the delayed stop to half a cell at maximum curvature.
                # The hard footprint and brake checks stay independent.
                turn = math.tan(c.steering)/c.wheelbase
                travel = math.sqrt(grid.resolution/turn)
                lag = c.decel*(c.latency+c.max_age+c.budget)
                crawl = math.sqrt(lag*lag + 2*c.decel*travel) - lag
                cap = np.minimum(cap, np.maximum(ramp, max(c.departure_speed, crawl)))
            if math.isfinite(self._correction_band):
                local = abs(offsets) <= self._correction_band+grid.resolution+1e-6
                allowed[~allowed[:, local].any(axis=1)] = False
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
            if self._preview_target < c.speed and not restricted:
                # An off-centre passage may have very little steering
                # room even when the centre probes are all blocked. Ask
                # for a delayed stop within a body length there. Require
                # adjacent rows, no wider alternative and a displacement
                # larger than the clearance. Brief loss of sight beside
                # the rear axle can otherwise induce braking as the car
                # passes a shallow intrusion. This advisory cannot raise
                # a cap or replace the full _velocity check.
                tight = np.array([len(row) == 1 and max(row[0][0], -row[0][1]) > c.clearance
                                  and row[0][1]-row[0][0] <= 2*c.clearance+1e-6
                                  for row in intervals])
                pinch = np.flatnonzero(tight[1:] & tight[:-1])
                if len(pinch):
                    lag = c.decel*(c.latency+c.max_age+c.budget)
                    room = max(0., c.front+c.rear-c.stopping_margin)
                    entry = max(c.departure_speed, math.sqrt(lag*lag+2*c.decel*room)-lag)
                    approach = np.sqrt(entry**2 + c.decel*np.maximum(0., ss[pinch[0]]-ss))
                    cap = np.minimum(cap, np.maximum(approach, ramp))
            target = np.zeros(n)
            if self.previous is not None:
                # Reproject prior world path; reset implicitly when spatially unrelated.
                prev = self.previous
                nearest = np.argmin(np.sum((base[:, None, :]-prev[None, :, :])**2, axis=2), axis=1)
                delta = prev[nearest]-base
                target = .35*np.sum(delta*normal, axis=1)
                target[np.linalg.norm(delta, axis=1) > 1.] = 0.
            best = None
            best_clipped = False
            steady_stop = None
            cut_stride = 2
            visited = set()
            ranking_distance = length
            rolling = self._preview_target < c.speed and bool(objects) and speed >= .01
            if rolling:
                # During a rolling encounter, rank forward progress up to
                # one vehicle length plus the delayed braking distance. A
                # new track can shorten a distant tail for a few frames.
                # Do not change sides just to gain that tail. This is a
                # utility limit only: each candidate still needs its own
                # complete footprint, stopping and prediction checks.
                cruise = max(speed, self._preview_target)
                ranking_distance = (c.front + c.rear + c.stopping_margin
                                    + cruise*(c.latency+c.max_age) + cruise**2/(2*c.decel))
            for side in (0, self.side or 1, -(self.side or 1)):
                # No motion may be authorized from a negative measurement.
                if speed < 0.:
                    break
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
                d = None
                padding = c.clearance+1.5*grid.resolution
                if restricted:
                    d = self._restricted_shift(low, high, target[:m], ds, curvature[:m],
                                               initial, grid.resolution)
                if d is None and self._preview_target < c.speed and speed >= .01:
                    d = self._preview_shift(low, high, target[:m], ds, curvature[:m],
                                            initial, d0*angle < 0., padding,
                                            clear_ahead=not objects and m == n and not terminal)
                if d is None and math.isfinite(self._correction_band) and (np.any(low > -padding) or np.any(high < padding)):
                    # Allow room for return quantization and tracking error
                    # beside a flank. Smoothly introduce the preference ahead
                    # of the fixed initial state. Narrow passages retain the
                    # original bounds and full independent footprint checks.
                    u = np.clip((ss[:m]-s0-2*ds)/1.5, 0., 1.)
                    width = high-low
                    room = width*.25
                    unconstrained_exit = None
                    if self._preview_target < c.speed:
                        # When an obstacle blocks the centreline, prefer the
                        # middle of a tight gap. Keep equal spare room on
                        # both sides for tracking and quantisation error.
                        incursion = np.maximum(low, -high)
                        tight = (incursion > 0.) & (width <= 2*padding)
                        # On a narrow road, allow for lateral motion already
                        # present over the wheelbase. A shallow intrusion
                        # can put the opposite flank in a blind spot. Once
                        # aligned, the hard clearance and raster rounding
                        # already separate the body from the occupied cells.
                        reach = c.wheelbase * math.tan(angle)
                        carrying = ((low > 0.) & (reach > grid.resolution)
                                    | (high < 0.) & (reach < -grid.resolution))
                        shallow = (incursion > 0.) & (incursion <= padding) & (width < c.width)
                        aligned = ((low > 0.) & (d0 > 0.)) | ((high < 0.) & (d0 < 0.))
                        room = np.where(shallow & carrying, grid.resolution, room)
                        room = np.where(shallow & aligned, grid.resolution/2, room)
                        continuing = target[:m]*(low+high) > 0.
                        room = np.where(shallow & continuing & aligned, grid.resolution/4, room)
                        room = np.where(tight, width/2, room)
                        # After changing sides, the front can already be
                        # travelling across the next gap. Use the previous
                        # path as evidence for the chosen side. Start planning
                        # the exit as well, before the rear reaches the gap.
                        drifting = carrying | (aligned & (abs(reach) > grid.resolution/2))
                        if np.any(shallow & continuing & drifting):
                            end = np.flatnonzero(incursion > 0.)[-1]
                            exit_at = end + 1 + math.ceil(c.wheelbase/ds)
                            if (exit_at < m and np.all(low[exit_at:] < -c.clearance)
                                    and np.all(high[exit_at:] > c.clearance)):
                                # Keep the exit through both the padded and
                                # unpadded solve. If neither fits, retry the
                                # measured corridor without the preference.
                                unconstrained_exit = low.copy(), high.copy()
                                low[exit_at:] = -c.clearance/4
                                high[exit_at:] = c.clearance/4
                    extra = np.minimum(padding*u*u*(3-2*u), np.maximum(0., room))
                    # Avoid turning a close wall into a steering request on
                    # an otherwise straight narrow corridor at standstill.
                    buffer = np.where(width > c.width, padding, 0.)
                    lo = low+extra*(low > -buffer)
                    hi = high-extra*(high < buffer)
                    if speed >= .01:
                        # Reserve up to a cell on the inside of a narrow
                        # bend, where the rear axle cuts in. This is a
                        # preference only. Retain the measured start and
                        # retry the original bounds if it cannot be met.
                        turn = np.clip(-curvature[:m]*c.wheelbase/math.tan(c.steering), -1., 1.)
                        margin = np.minimum(abs(turn)*grid.resolution, width*.6)
                        margin[width >= c.width] = 0.
                        margin[:3] = 0.
                        lo = np.maximum(lo, low+margin*(turn > 0.))
                        hi = np.minimum(hi, high-margin*(turn < 0.))
                    d = self._qp(lo, hi, target[:m], ds, curvature[:m], initial)
                    if d is None and unconstrained_exit is not None:
                        d = self._qp(low, high, target[:m], ds, curvature[:m], initial)
                        if d is None:
                            low, high = unconstrained_exit
                if d is None:
                    d = self._qp(low, high, target[:m], ds, curvature[:m], initial)
                geometry = None
                if d is not None:
                    path = base[:m]+normal[:m]*d[:, None]
                    geometry = _geometry(path)
                # A rolling preview with a clear centreline can fail solely
                # at the join in a tight bend. Retry the boundary conditions,
                # then apply all the same sweep, rate and stopping checks.
                fitted = False
                if (self._preview_target < c.speed and speed >= .01 and not objects
                        and m == n and not terminal and not restricted
                        and (geometry is None or abs(geometry[2][0]) > math.tan(c.steering)/c.wheelbase)
                        and np.all(low <= -padding) and np.all(high >= padding)):
                    fit = self._fit_bend_entry(base, normal, low, high, target, ds, curvature,
                                               d0, pose[2], steering)
                    if fit is not None:
                        d, path, geometry = fit
                        fitted = True
                if geometry is None:
                    continue
                # Dense collision checks ensure obstacles between optimizer knots count.
                ps, pyaw, _ = geometry
                dense_s = np.linspace(0, ps[-1], int(ps[-1]/.04)+2)
                dense = np.column_stack([np.interp(dense_s, ps, path[:, k]) for k in (0, 1)])
                dense_yaw = np.interp(dense_s, ps, pyaw)
                safe = check(grid, distance, dense, dense_yaw)
                bad = np.flatnonzero(~safe)
                if len(bad):
                    # Repaired and shortened paths have a new endpoint
                    # stencil. Only the unchanged path can reuse geometry.
                    geometry = None
                # A bend can obscure the end of the horizon. A rolling
                # car may still have a smoother verified stopping path.
                # Preserve the original interval count and departure gate.
                if len(bad) and (m == n or (speed >= .01 and not objects)):
                    repaired = self._repair_corridor(grid, base[:m], normal[:m], initial, low, high, ds)
                    if repaired is not None:
                        d = repaired
                        path = base[:m]+normal[:m]*d[:, None]
                        bad = ()
                if len(bad):
                    end = max(0., dense_s[bad[0]]-.06)
                    m = int(np.searchsorted(ps, end, side='right'))
                    path = path[:m]
                if m < 8:
                    continue
                solution = self._velocity(path, speed, cap[:m], age, geometry)
                if solution is None:
                    continue
                clear_corridor = m == n
                v, pyaw, times, accel, start_limit = solution
                end = self._stopped_samples(v)
                # Removing the last knot can put the endpoint derivative
                # outside the steering limit. In a fitted, static bend keep
                # that verified zero-speed geometry for MPC only. It earns
                # no progress and cannot move the first stop or a prediction.
                support = (fitted and clear_corridor and end == len(v)-1
                           and v[-2] == v[-1] == 0.
                           and np.max(abs(_geometry(path[:-1])[2])) > math.tan(c.steering)/c.wheelbase)
                if support:
                    times[-1] = times[-2]+.1
                elif end < len(v):
                    path, v, pyaw, times, accel = path[:end], v[:end], pyaw[:end], times[:end], accel[:end]
                    m = end
                if len(path) < 4:
                    continue
                # Dynamic checks at dense space-time samples, including short crossing.
                clipped = False
                if objects and not self._clear_in_time(path, pyaw, times, objects, age):
                    # A short prefix must not cancel an immediate brake on
                    # the next frame. Recheck that brake until rest or a
                    # complete conflict-free trajectory becomes available.
                    if self._braking_for_tracks:
                        continue
                    # Retry a stopped prefix, never steer into an uncertain crossing.
                    cuts = list(range(m-2, 7, -cut_stride))
                    # A rolling car can have a verified braking solution
                    # closer than the minimum lateral search length. Do not
                    # accelerate, depart or shorten the initial search here.
                    if speed >= .01 and all(o.growth < .5 for o in objects):
                        cuts.extend(range(min(m-2, 7), 5, -1))
                    for cut in cuts:
                        ceilings = cap[:cut] if cut >= 8 else np.minimum(cap[:cut], speed)
                        sv = self._velocity(path[:cut], speed, ceilings, age)
                        if sv is not None:
                            vv, yy, tt, aa, _ = sv
                            end = self._stopped_samples(vv)
                            if end >= 4 and self._clear_in_time(path[:end], yy[:end], tt[:end], objects, age):
                                path, v = path[:end], vv[:end]
                                pyaw, times, accel = yy[:end], tt[:end], aa[:end]
                                clear_corridor = False
                                clipped = True
                                break
                        if time.monotonic()-start > c.budget:
                            break
                    if not clipped:
                        continue
                # Each knot corresponds to a reference station. A longer
                # sideways arc earns no extra forward progress. Penalize
                # departures from a still feasible world-frame path.
                count = len(path)-int(support)
                progress = ds*(count-1)
                deviation = np.mean(abs(d[:count]))
                change = np.mean(abs(d[:count]-target[:count]/.35))
                credit = min(progress, ranking_distance)
                score = credit-.8*deviation-.15*(side != self.side)-.25*change
                if not clear_corridor and progress >= length-1. and speed < .01:
                    # Do not publish a truncated FOLLOW/BYPASS as a launch.
                    # Keep an already verified STOP with its braking geometry.
                    continue
                state = 'STOP' if progress < length-1. else ('BYPASS' if np.max(abs(d[:len(path)])) > .20 else 'FOLLOW')
                candidate = Result(state, 'VERIFIED', path, v, pyaw, accel, times, side=side)
                if (rolling and clipped and state == 'STOP' and self.previous is not None
                        and side == self.side and v[1] >= speed):
                    steady_stop = score, candidate
                if best is None or score > best[0]:
                    best = score, candidate
                    best_clipped = clipped
                    if clear_corridor:
                        self._departure_reference(best[1], start_limit, rs[j:]-s0, ref[j:, 2],
                                                  objects, age)
            # Two prediction-limited stops are sampled in steps of cut_stride
            # knots. A one-step score gain can be pure quantisation of the
            # stop position. Keep the verified side only if it can still
            # maintain speed at the next knot. Never override a through path,
            # an immediate slowdown or a failed clearance check.
            if (steady_stop is not None and best_clipped and best[1].state == 'STOP'
                    and best[0]-steady_stop[0] < cut_stride*ds):
                best = steady_stop
            elapsed = time.monotonic()-start
            if elapsed > c.budget:
                return fail('PLANNING_DEADLINE')
            if best is None:
                if speed < .01:
                    # A verified standstill, not an invented emergency trajectory.
                    hold = np.asarray(pose[:2])+np.arange(4)[:, None]*.05*np.array([math.cos(pose[2]), math.sin(pose[2])])
                    angles = np.full(4, pose[2])
                    if (self._footprint(grid, distance, hold, angles).all()
                            and self._hold_clear(hold, angles, objects, age)):
                        elapsed = time.monotonic()-start
                        if elapsed > c.budget:
                            return fail('PLANNING_DEADLINE')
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


class _Track:
    """Constant-velocity filter in world metres. Retain the measured extent."""
    def __init__(self, xy, radius, points, stamp, sigma):
        self.kf = cv2.KalmanFilter(4, 2, 0, cv2.CV_64F)
        self.kf.measurementMatrix = np.eye(2, 4)
        self.kf.measurementNoiseCov = np.eye(2)*sigma**2
        self.kf.statePost = np.array([*xy, 0., 0.]).reshape(4, 1)
        self.kf.errorCovPost = np.diag([sigma**2, sigma**2, 1., 1.])
        self.last_seen = self.stationary_since = stamp
        self.resolution = sigma*math.sqrt(12)
        self.points = points
        self.anchor = points[0]
        self.residual = 0.
        self.history = [(stamp, xy, self._support(points))]
        # A single pixel can be seen before there is enough history to
        # associate its grazing ray. Keep its original viewpoints across
        # missed scans, independently of the motion filter.
        self._single_views = [] if len(points) == 1 else None
        self._fixed_single = True
        self._anisotropic = False
        self.obj = Obstacle(tuple(xy), (0., 0.), radius, .10, .5)

    def predict(self, dt):
        transition = np.eye(4)
        transition[0, 2] = transition[1, 3] = dt
        self.kf.transitionMatrix = transition
        # White acceleration uncertainty, 2 m/s² per axis.
        g = np.vstack((np.eye(2)*(.5*dt*dt), np.eye(2)*dt))
        self.kf.processNoiseCov = 4.*g@g.T
        return self.kf.predict()[:2, 0]

    def _support(self, points):
        # The world raster can move by whole cells. Anchor to the same
        # origin for the lifetime of this track, including negative positions.
        return frozenset(map(tuple, np.rint((points-self.anchor)/self.resolution).astype(int)))

    def record_view(self, observer):
        views = self._single_views
        if views is None:
            return
        if observer is None or len(self.points) != 1:
            self._single_views = None
            return
        # A change of cell permanently rules out the initial fixed-pixel
        # test. Keep a bounded motion baseline for repeated side returns.
        if (self._fixed_single and (len(views) >= 32 or (views and self.last_seen-views[0][0] >= .5)
                                    or self._support(self.points) != {(0, 0)})):
            self._fixed_single = False
        views.append((self.last_seen, self.points[0], np.array(observer)))
        del views[:-32]

    def _fixed_edge(self, cells, association=False, observed_at=None):
        """Intersect a measured surface with uninterrupted prior observations."""
        # Before static confirmation, a three-cell edge is usable only
        # when its persistent span is measured on the current ray.
        measured = observed_at is not None or self.obj.growth == 0.
        needed = 3 if association and measured else 4
        # A candidate face already includes this scan. Its matching cells
        # extend the time baseline through this observation. For tests of
        # previously settled geometry use the last accepted observation.
        end = self.last_seen if observed_at is None else observed_at
        for n, (stamp, _, mask, *_) in enumerate(reversed(self.history), 1):
            cells &= mask
            if len(cells) < needed:
                break
            if n >= 3 and end-stamp >= .25-1e-9:
                return cells
        return frozenset()

    def _side_returns(self, start, tip, ray=None, beam_gap=math.inf, *, interior=False):
        """Recent hits must bridge the gap along the same straight edge."""
        seen = frozenset().union(*(h[2] for h in self.history if self.last_seen-h[0] <= .5))
        if beam_gap <= .5 and ray is not None:
            # With a directly observed corner the last sample of the
            # front face can miss its edge by up to half an azimuth step.
            corner, adjacent = tuple(start), tuple(start+np.rint(ray))
            if any(corner in mask and adjacent in mask
                   for stamp, _, mask, *_ in self.history if self.last_seen-stamp <= .5):
                return True
            # A missing end of the front face is weaker evidence than
            # two hits along the ray. Require it beside this corner in
            # two recent scans, on the same side as the new hit.
            normal = np.array([-ray[1], ray[0]])
            end = tuple(start+np.rint(normal*np.sign((tip-start) @ normal)))
            if end != corner and sum(corner in mask and end in mask
                                     for stamp, _, mask, *_ in self.history
                                     if self.last_seen-stamp <= .5) >= 2:
                return True
        origin = start
        if ray is not None and self.obj.growth == 0.:
            # With increasing range, a beam may skip the corner. Use an
            # adjacent, previously observed cell only when the side is
            # consistent with that corner. Fit the old edge independently
            # of this hit: a point off that line remains a new obstacle.
            normal = np.array([-ray[1], ray[0]])
            corner = start + np.rint(normal*np.sign((tip-start) @ normal))
            if tuple(corner) in seen:
                samples = np.array(sorted(seen))-corner
                other = samples[(samples @ ray) > .5]
                if len(other) >= 2:
                    cross = np.linalg.eigh(other.T @ other)[1][:, 0]
                    tolerance = .5*np.sum(abs(cross))
                    if np.max(abs(other @ cross)) <= tolerance:
                        if abs((tip-corner) @ cross) > tolerance:
                            return False
                        origin = corner
        length = np.linalg.norm(tip-origin)
        if length <= 1.:
            return False
        along = (tip-origin)/length
        cross = np.array([-along[1], along[0]])
        width = np.sum(abs(cross))

        def bridged(depth):
            # Project one major-axis cell onto this edge. Keep the
            # five-cell gap limit and two distinct intermediate ranges.
            between = depth[(depth > .5) & (depth < length-.5)]
            return (len(between) >= 2 and np.ptp(between) >= max(abs(along))-1e-6
                    and np.diff(np.sort(np.r_[0., between, length])).max() <= 5.+1e-6)

        relative = np.array(sorted(seen))-origin
        if bridged((relative @ along)[abs(relative @ cross) <= .5*width]):
            return True
        if beam_gap > 1. or self.obj.growth != 0.:
            return False

        # For adjacent beams, test if one straight line cuts both
        # endpoint cells, the measured side and a recent return at
        # the far end. A line through the centres can miss a slanted
        # side. Each square projects to an interval of the same width.
        # Slide the interval only to an observed extremum, retaining
        # zero (both endpoints). History is never collision evidence.
        stable = frozenset().union(*(mask for stamp, _, mask, *_ in self.history
                                     if stamp >= self.stationary_since))
        if not stable:
            return False
        points = np.array(sorted(stable))
        depth = (points-origin) @ along
        lateral = (points-origin) @ cross
        # For an interior ray the independently checked tip can be one
        # square farther down the same side. Project that square too.
        end = ((np.max(abs(points-tip), axis=1) <= 1.) & (depth <= length+(width if interior else .5))
               & np.array([tuple(p) in seen for p in points]))
        if not end.any():
            return False
        for low in np.unique(np.r_[0., lateral[(lateral < 0.) & (lateral >= -width)]]):
            hit = (lateral >= low-1e-6) & (lateral <= low+width+1e-6)
            if np.any(hit & end) and bridged(depth[hit]):
                return True
        return False

    def _sparse_side(self, cells, observer):
        """A constant front and a sparsely sampled side can bias the centroid."""
        if observer is None:
            return False
        fixed = self._fixed_edge(cells)
        if not fixed or cells == fixed:
            return False
        edge = np.array(sorted(fixed))
        side = np.array(sorted(cells-fixed))
        # Fit an end face and a perpendicular side. Both must be thin
        # enough to correspond to a line on the same raster.
        centered = edge-edge.mean(axis=0)
        normal, tangent = np.linalg.eigh(centered.T @ centered)[1].T
        transverse = edge @ tangent
        if np.ptp(edge @ normal) > np.abs(normal).sum() or np.ptp(transverse) < 2.75:
            return False
        start = edge[min((transverse.argmin(), transverse.argmax()),
                         key=lambda i: abs((side.mean(axis=0)-edge[i]) @ tangent))]
        if np.max(abs((side-start) @ tangent)) > .5*np.abs(tangent).sum():
            return False
        ray = self.anchor+start*self.resolution-observer
        if np.linalg.norm(ray) < 1. or np.any((side-start) @ ray <= 0.):
            return False
        tip = side[np.argmax((side-start) @ ray)]
        return (np.linalg.norm(tip-start)*self.resolution <= .50+1e-6
                and self._side_returns(start, tip))

    @staticmethod
    def _opposite_faces(support, cells, shift):
        """A rigid extended edge remains while the visible end face switches.

        Require both ends of the same side, stable world bounds and an
        exchange of returns at opposite ends. A shifted or expanding outline
        or a shrinking segment alone is not enough evidence.
        """
        common = support & cells
        added, lost = cells - support, support - cells
        if len(common) < 5 or min(len(added), len(lost)) < 2:
            return False
        # Measure the two end faces in the frame of their shared edge.
        # A fixed oblique rectangle can change its axis-aligned bounds
        # by several cells when the observer passes its midpoint.
        core = np.array(sorted(common), float)
        centered = core-core.mean(axis=0)
        basis = np.linalg.eigh(centered.T @ centered)[1]
        if np.dot(basis[:, 1], shift) < 0.:
            basis[:, 1] *= -1
        transverse, along = (core @ basis).T
        cell = np.abs(basis).sum(axis=0)
        if np.ptp(transverse) > 1.5*cell[0] or np.ptp(along) < 4.:
            return False
        old, new = (np.array(sorted(mask)) @ basis for mask in (support, cells))
        if (np.any(abs(old.min(axis=0)-new.min(axis=0)) > cell)
                or np.any(abs(old.max(axis=0)-new.max(axis=0)) > cell)):
            return False

        def end_face(points, at_high_end):
            cross, longitudinal = (np.array(sorted(points)) @ basis).T
            # A missing raster cell on the edge is not an end face.
            # Quantisation can scatter points along both sides of the
            # fitted line. Count only protrusions beyond the common band.
            off_edge = ((cross < transverse.min()-cell[0]/2) |
                        (cross > transverse.max()+cell[0]/2))
            if np.count_nonzero(off_edge) < 2:
                return 0
            end = along.max() if at_high_end else along.min()
            if np.any(abs(longitudinal[off_edge]-end) > cell[1]):
                return 0
            # At a raster corner a single hit in the next cell can
            # straddle the shared side. It cannot establish a face. Two
            # opposite hits or a full extension beyond that cell can.
            ends = cross[off_edge]
            left = np.count_nonzero(ends < transverse.min())
            right = len(ends)-left
            if left >= 2 and right <= 1 and ends.max() <= transverse.max()+cell[0]:
                return -1
            return int(right >= 2 and left <= 1 and ends.min() >= transverse.min()-cell[0])

        return end_face(added, True)*end_face(lost, False) == 1

    @staticmethod
    def _sight_lines(view, targets, blockers):
        """Which unit cells intersect each ray before it reaches a target?

        Work in the same world raster as _support. A return can be anywhere
        in its cell. Keep its centre and four corner rays separate. Boundary
        contact alone cannot establish occlusion or free space.
        """
        corners = np.array([[0., 0.], [-.5, -.5], [-.5, .5], [.5, -.5], [.5, .5]])
        points = np.asarray(targets)[:, None, None, :] + corners[:, None, :]
        direction = view - points
        relative = np.asarray(blockers)-points
        denom = np.where(abs(direction) < 1e-12, 1e-12, direction)
        half = .5-1e-9
        a, b = (relative-half)/denom, (relative+half)/denom
        enter = np.maximum(np.minimum(a, b).max(axis=-1), 0.)
        leave = np.minimum(np.maximum(a, b).min(axis=-1), 1.)
        return leave > enter+1e-9

    @staticmethod
    def _surface_overlap(a, b, shared):
        # A newly exposed rim changes the size of the visible mask without
        # translating the object. Use the Sørensen–Dice coefficient so that
        # a changed cell contributes once and a shared return twice. This
        # score cannot override a better rigid-motion match.
        return 8*shared >= 3*(len(a)+len(b))

    def _viewpoint_drift(self, prior, cells, xy, radius, observer, shift):
        """Check a change of visible surface against earlier lines of sight."""
        bias = self._centroid_bias(prior, cells, xy, radius, observer, shift)
        # Bound the ray comparisons per track. Large surfaces or incomplete
        # histories cannot acquire a new motion exemption from this test.
        if observer is None or not 5 <= len(cells) <= 32 or max(abs(shift)) > 3:
            return bias
        previous = self.history[-1][2]
        shared = len(cells & previous)
        if shared*2 < len(cells):
            return False
        if shared < len(cells):
            # A translated copy, even with a missing hit, can explain more
            # of the last scan than a static surface. Respect that evidence.
            translated = max(sum((x-u, y-v) in previous for x, y in cells)
                             for u in (-1, 0, 1) for v in (-1, 0, 1) if u or v)
            if translated > shared:
                return False
            # A horizontal ray can pass above a sloping surface. A new
            # return on its rim need not mean that the whole face moved.
            # Require the change of view to explain the centroid, a strict
            # in-place registration peak and a sub-cell change since the
            # last scan. An isolated foreground hit still needs the ray test.
            if (bias and max(abs(shift)) == 1 and translated < shared
                    and self._surface_overlap(cells, previous, shared)
                    and max(abs(xy-self.history[-1][1])) < .5*self.resolution
                    and all(any(p in previous for p in ((x-1, y), (x+1, y), (x, y-1), (x, y+1)))
                            for x, y in cells-previous)):
                # Slow translation may still look fixed from one scan to
                # the next. A net gain of two matching cells per earlier
                # view supports motion beyond a single quantized return.
                dx, dy = shift
                shifted = {(x-dx, y-dy) for x, y in cells}
                gain = sum(len(h[2] & shifted)-len(h[2] & cells) for h in prior)
                if gain < 2*len(prior):
                    return True

        views = [h for h in self.history if len(h) == 4 and h[3] is not None
                 and h[0] >= self.stationary_since and len(h[2]) <= 32]
        if not views:
            return bias
        fresh = cells.difference(*(h[2] for h in views))
        if fresh:
            # Two prior observations saw through a newly occupied cell to a
            # still visible surface. Require all four rays to a single farther
            # cell to cross that same foreground cell, even after rounding.
            foreground = np.array(sorted(fresh))
            seen = np.zeros(len(foreground), bool)
            for _, _, mask, sensor in reversed(views):
                fixed = mask & cells
                if len(fixed) < 5:
                    continue
                past = (sensor-self.anchor)/self.resolution
                hits = self._sight_lines(past, np.array(sorted(fixed)), foreground)
                through = hits[:, 1:].all(axis=1).any(axis=0)
                if np.any(through & seen):
                    return False
                seen |= through
        if bias:
            return True

        now = (observer-self.anchor)/self.resolution
        centre = np.mean(list(cells), axis=0)
        matches = 0
        for _, xy, mask, sensor in reversed(views):
            common = cells & mask
            if mask == cells or len(common) < 5 or 2*len(common) < max(len(cells), len(mask)):
                continue
            fixed = np.array(sorted(common))
            mid = fixed.mean(axis=0)
            past = (sensor-self.anchor)/self.resolution
            a, b = now-mid, past-mid
            # Two cells of transverse observer motion, in both views.
            if (a[0]*b[1]-a[1]*b[0])**2 < 4.*max(a@a, b@b):
                continue
            u, v = np.rint(centre-(xy-self.anchor)/self.resolution).astype(int)
            if (u or v) and sum((x-u, y-v) in mask for x, y in cells) >= len(common):
                continue

            # Every lost return must be behind the shared surface now.
            # Every added return must have been hidden in the old view.
            # Normally require centre rays for half the changed cells.
            covered = 0
            for targets, view in ((mask-cells, now), (cells-mask, past)):
                if not targets:
                    continue
                hits = self._sight_lines(view, np.array(sorted(targets)), fixed).any(axis=2)
                if not hits.any(axis=1).all():
                    break
                covered += np.count_nonzero(hits[:, 0])
            else:
                # A disappearing face can graze several cell edges at
                # once. If every current cell is fixed in both the last
                # and earlier view, two distinct centre rays suffice.
                # This cannot explain any newly occupied cell.
                shrinking = len(common) == shared == len(cells)
                if covered*2 < len(mask ^ cells) and not (shrinking and covered >= 2):
                    continue
                matches += 1
                if matches >= 2 or common == cells:
                    return True
        return False

    def _centroid_bias(self, prior, cells, xy, radius, observer, shift):
        """Test the centroid bias of a compact, partially visible surface.

        Its visible side lies towards the sensor. As the sensor passes, the
        centroid can rotate through a fraction of the measured radius. Only
        consider this for a settled track with a stable core. Never suppress
        a translated copy, a new track or the underlying occupancy.
        """
        views = [h for h in prior if len(h) == 4 and h[3] is not None]
        if (observer is None or len(views) < 3 or len(cells) < 6
                or max(map(abs, shift)) > 3):
            return False
        dx, dy = shift
        translated = {(x-dx, y-dy) for x, y in cells}
        if any(translated == h[2] for h in views):
            return False
        stable = max(len(cells & h[2]) for h in views)
        if stable < 5 or 2*stable < len(cells):
            return False
        mean = np.mean([h[1] for h in views], axis=0)
        old = np.mean([h[3] for h in views], axis=0) - mean
        new = observer - xy
        if min(np.linalg.norm(old), np.linalg.norm(new)) < .25:
            return False
        delta = new/np.linalg.norm(new) - old/np.linalg.norm(old)
        span = delta @ delta
        if span < .22**2:
            return False
        displacement = xy - mean
        bias = displacement @ delta / span
        error = np.linalg.norm(displacement-bias*delta)
        if not 0. < bias <= radius or error > self.resolution/math.sqrt(2):
            return False
        if radius <= .30 and 5*stable >= 3*len(cells) and error <= .5*self.resolution:
            return True

        # A partial silhouette can have a very off-centre centroid. Bound
        # the actual group of cells in a common world frame instead. For
        # this case require a second, short-baseline observation that fits in
        # place strictly better than any neighbouring one-cell translation.
        # The maximum raster error above is half the cell diagonal.
        previous = self.history[-1][2]
        shared = len(previous & cells)
        if not self._surface_overlap(cells, previous, shared):
            return False
        surface = cells.union(previous, *(h[2] for h in views))
        _, extent = cv2.minEnclosingCircle(np.array(list(surface), np.float32))
        if extent * self.resolution > .30:
            return False
        return all(sum((x-u, y-v) in previous for x, y in cells) < shared
                   for u in (-1, 0, 1) for v in (-1, 0, 1) if u or v)

    def correct(self, xy, radius, points, stamp, view_changes=False, observer=None, depth_span=None):
        if depth_span is None:
            state = self.kf.correct(xy.reshape(2, 1))[:, 0]
        else:
            # The return can land anywhere along the visible length of
            # a grazing side. Keep the transverse measurement precise.
            self._anisotropic = True
            noise = self.kf.measurementNoiseCov
            try:
                self.kf.measurementNoiseCov = noise + np.outer(depth_span, depth_span)/12.
                state = self.kf.correct(xy.reshape(2, 1))[:, 0]
            finally:
                self.kf.measurementNoiseCov = noise
        speed = np.linalg.norm(state[2:])
        # Test translation of the occupied *surface*. Visible silhouettes
        # change at grazing angles even with a stationary world surface.
        self.points = points
        cells = self._support(points)
        # Retain a second baseline for an oblique end face that has
        # already left the 0.25–0.65 s motion window. This does not
        # prolong the lifetime of tracks or occupied cells.
        horizon = 1.0 if view_changes else .65
        self.history = [h for h in self.history[-31:] if stamp-h[0] <= horizon]
        prior = [h for h in self.history if .25 <= stamp-h[0] <= .65]
        stationary = False
        if prior:
            support = frozenset().union(*(h[2] for h in prior))
            same = len(cells & support)
            shift = np.rint((xy-np.mean([h[1] for h in prior], axis=0))/self.resolution).astype(int)
            dx, dy = shift
            translated = sum((x-dx, y-dy) in support for x, y in cells) if dx or dy else same
            if (view_changes and observer is not None and self.obj.growth == 0.
                    and translated > same and 4*same >= 3*len(cells)):
                # Never infer a rigid translation of a settled surface
                # solely by assembling different speckles across time.
                # If most of the current face persisted, compare the
                # translated silhouette against individual observations,
                # including the last one so a new displacement wins.
                fixed = self._fixed_edge(cells, association=True)
                if fixed and 4*len(fixed) >= 3*len(cells):
                    shifted = {(x-dx, y-dy) for x, y in cells}
                    paired = max(len(shifted & h[2]) for h in self.history)
                    if paired < len(fixed):
                        translated = paired
            # Seeing a second face can move the centroid by several cells
            # without moving the first face. Require strong support for that
            # explanation: retained hits must dominate the translated match.
            # An older view aging out can move the reference centroid
            # while current returns have not moved at all. Require three
            # identical world masks and no support for the displacement.
            unchanged = (self.obj.growth == 0. and translated == 0 and len(self.history) >= 2
                         and cells == self.history[-1][2] == self.history[-2][2])
            retained = (same >= 4 and 2*same >= len(cells) and same > 2*translated
                        and (unchanged or same == len(cells) or same >= min(len(h[2]) for h in prior)))
            if (view_changes and self.obj.growth == 0. and not retained and same > translated
                    and 2*same >= max(len(cells), len(support)) and max(abs(dx), abs(dy)) >= 2):
                retained = self._opposite_faces(support, cells, shift)
                if not retained:
                    older = [h for h in self.history if stamp-h[0] >= .50]
                    if len(older) >= 2:
                        previous = frozenset().union(*(h[2] for h in older))
                        delta = (xy - np.mean([h[1] for h in older], axis=0))/self.resolution
                        u, v = np.rint(delta).astype(int)
                        overlap = len(previous & cells)
                        shifted = sum((x-u, y-v) in previous for x, y in cells)
                        retained = (overlap > shifted and 2*overlap >= max(len(previous), len(cells))
                                    and self._opposite_faces(previous, cells, (u, v)))
            moved = (same*2 < len(cells) or translated > same or
                     (max(abs(dx), abs(dy)) >= 2 and not retained))
            if (moved and view_changes and self.obj.growth == 0.
                    and ((same > translated and self._sparse_side(cells, observer))
                         or self._viewpoint_drift(prior, cells, xy, radius, observer, shift))):
                moved = False
            # The delayed baseline can straddle two different views.
            # An exact displacement of the most recent multi-cell
            # surface is direct motion evidence and overrides that vote.
            if view_changes and not moved and len(cells) >= 5:
                _, last_xy, last_mask = self.history[-1][:3]
                if len(cells) == len(last_mask) and cells != last_mask:
                    u, v = np.rint((xy-last_xy)/self.resolution).astype(int)
                    if u or v:
                        moved = all((x-u, y-v) in last_mask for x, y in cells)
            if moved:
                self.stationary_since = stamp
            stationary = not moved and stamp-self.stationary_since >= .5
        elif speed >= .10 and self.history:
            delta = xy-self.history[0][1]
            if np.linalg.norm(delta) >= self.resolution:
                self.stationary_since = stamp
        self.history.append((stamp, xy, cells, observer))
        growth = 0. if stationary else .15+.25*speed
        # The filtered disk must enclose the actual observation even during a turn.
        self.residual = np.linalg.norm(xy-state[:2])
        radius += self.residual
        self.obj = Obstacle(tuple(state[:2]), tuple(state[2:]), radius, .10, growth)
        self.last_seen = stamp

    def miss(self, stamp, dt):
        self.stationary_since = stamp
        self.history.clear()
        state = self.kf.statePost[:, 0]
        obj = self.obj
        covariance = self.kf.errorCovPost
        variance = covariance[0, 0]
        if self._anisotropic:
            # A circular bound must cover the largest principal variance
            # regardless of the orientation of the world grid.
            a, b = covariance[0, :2]
            d = covariance[1, 1]
            variance = .5*(a+d+math.hypot(a-d, 2*b))
        sigma = math.sqrt(max(0., variance))
        self.obj = Obstacle(tuple(state[:2]), tuple(state[2:]), obj.radius,
                            max(.10+2*sigma, obj.uncertainty+dt*obj.growth), obj.growth)

    def predictions(self):
        # Enclose every measured cell in a moving disk without covering
        # a long fence with one disk reaching back to the vehicle.
        obj = self.obj
        if obj.radius <= .33:
            yield obj
            return
        shift = np.asarray(obj.xy)-self.points.mean(axis=0)
        groups = np.floor(self.points/.20).astype(int)
        _, idx = np.unique(groups, axis=0, return_inverse=True)
        for i in range(int(idx.max())+1):
            part = self.points[idx == i]
            center = part.mean(axis=0)
            radius = np.linalg.norm(part-center, axis=1).max()+self.resolution/math.sqrt(2)
            yield Obstacle(tuple(center+shift), obj.velocity, radius+self.residual,
                           obj.uncertainty, obj.growth)


class GridTracker:
    """Associate gated predictions before correcting them with current hits."""
    _association_radius = .50

    def __init__(self):
        self.tracks = []
        self.stamp = None
        self._view_changes = False

    @staticmethod
    def _extent(points, resolution):
        # Compare the size of the measured surface, independently of its
        # sampling density and the filter innovation. Centre locally before
        # the float32 conversion. Prediction disks retain their full margin.
        _, radius = cv2.minEnclosingCircle(np.asarray(points-points[0], np.float32))
        return radius + resolution/math.sqrt(2)

    @classmethod
    def _corner_gap(cls, face, xy, ray, distance, normal, res, min_width, *, interior=False):
        """Nearest projected endpoint and any angular gap in scan columns."""
        depth = (xy-face) @ ray
        side = (face-xy) @ normal
        if depth.min() <= 0. or np.ptp(side) < min_width:
            return None
        end = min((side.argmin(), side.argmax()), key=lambda k: abs(side[k]))
        # Measure the distance between square cells at the grazing corner.
        # The opposite end of the face depends on raster orientation.
        gap = np.maximum(0., abs(xy-face[end])-res)
        if gap @ gap >= cls._association_radius**2:
            return None
        # Project the far cell onto the foreground edge. A ray through
        # the interior cannot use the outside-cell allowance.
        half_cell = .5*res*np.sum(abs(normal))
        tolerance = half_cell
        outside = side.min() > 0. or side.max() < 0.
        if outside:
            tolerance += half_cell * (1. - depth[end] / distance)
        if abs(side[end]) <= tolerance:
            return face[end], 0.
        if not outside:
            # A narrow overlap from the inside is ambiguous. It cannot
            # use the angular allowance. Require measured side geometry.
            if interior and abs(side[end]) <= 2*half_cell:
                return face[end], None
            return None
        angle = math.atan2(abs(side[end])-tolerance, distance-depth[end])
        return face[end], angle*SIM_C32_COLUMNS/(2*math.pi)

    @classmethod
    def _aligned(cls, face, hit, view, res, width):
        ray = hit-view
        distance = np.linalg.norm(ray)
        if distance < 1.:
            return None
        ray /= distance
        return cls._corner_gap(face, hit, ray, distance, np.array([-ray[1], ray[0]]), res, width)

    @classmethod
    def _same_side(cls, fragment, face, corner, hit):
        """Test a fixed pixel or a revisited depth on a stationary side."""
        views = fragment._single_views
        if not views or not face.history:
            return False
        res = face.resolution
        if fragment._fixed_single:
            if not 0. <= views[0][0]-face.history[0][0] <= .5:
                return False
            # A previously fixed return can start moving while its old
            # prediction is still coasting. Let it take the new observation.
            if np.linalg.norm(hit-views[-1][1]) > .5*res:
                return False
        else:
            # A sustained approach or transverse crossing is independent.
            # Only a singleton repeatedly sampling the same depth, with
            # reversals along the ray, may be explained by this surface.
            if face.obj.growth != 0.:
                return False
            since = max(face.history[0][0], fragment.last_seen-.65)
            views = [v for v in views if v[0] >= since]
            if len(views) < 4:
                return False
            xy = np.stack([v[1] for v in views])
            if np.min(np.linalg.norm(xy[:-1]-xy[-1], axis=1)) >= .5*res:
                return False
            changes = np.diff(np.linalg.norm(xy-corner, axis=1))
            if changes.min() >= -.5*res or changes.max() <= .5*res:
                return False
            beam = corner-views[-1][2]
            length = np.linalg.norm(beam)
            if length < res:
                return False
            lateral = (xy-corner) @ np.array([-beam[1], beam[0]])/length
            if max(np.ptp(lateral), np.max(abs(lateral))) > 1.5*res:
                return False
        masks = {h[0]: h[2] for h in face.history}
        for stamp, sample, origin in views:
            hits = masks.get(stamp)
            if not hits or len(hits) < 2:
                return False
            points = face.anchor + np.array(sorted(hits))*res
            match = cls._aligned(points, sample, origin, res, 0. if fragment._fixed_single else 2*res)
            if match is None:
                return False
            if fragment._fixed_single:
                if match[1] > 0. or max(abs(match[0]-corner)) > res+1e-6:
                    return False
            elif match[1] > 1.:
                return False
        return True

    @classmethod
    def _depth_span(cls, track, points, faces, observer, res, stamp):
        """Bound range ambiguity only on a jump along a shared grazing beam."""
        if not faces or not track._single_views or len(points) != 1:
            return None
        hit = points[0]
        last, previous, old_view = track._single_views[-1]
        jump = hit-previous
        # The range after a grazing jump is not a precise reference for
        # the very next measurement. A one-cell return towards the old
        # depth can otherwise be treated as a precise radial acceleration.
        # Carry ambiguity for just that pair. The corroboration and
        # same-face checks below still apply to both measured rays.
        diagonal = res*math.sqrt(2)+1e-6
        recent_jump = (len(track._single_views) >= 2 and track._anisotropic
                       and np.linalg.norm(previous-track._single_views[-2][1]) > diagonal)
        if np.linalg.norm(jump) <= diagonal and not recent_jump:
            return None
        if len(track._single_views) >= 2:
            then, earlier, _ = track._single_views[-2]
            # A second displacement at the same velocity corroborates
            # radial motion, even with unequal intervals between scans.
            if last > then and (previous-earlier) @ jump > 0.:
                expected = (previous-earlier)*((stamp-last)/(last-then))
                if np.linalg.norm(jump-expected) <= .5*res:
                    return None
        ray = hit-observer
        distance = np.linalg.norm(ray)
        if distance < 1.:
            return None
        ray /= distance
        normal = np.array([-ray[1], ray[0]])
        # The two samples can each be half a beam from the silhouette.
        # Add their projected angular separation to the raster uncertainty
        # for the association test only. Never discount transverse speed.
        sampling = distance*math.sin(2*math.pi/SIM_C32_COLUMNS)
        if abs(jump @ normal) > res*np.sum(abs(normal))+sampling+1e-6:
            return None
        for face in faces:
            now = cls._corner_gap(face, hit, ray, distance, normal, res, 2.75*res)
            if now is not None and now[1] <= 1.:
                old = cls._aligned(face, previous, old_view, res, 2.75*res)
                if old is not None and old[1] <= 1.:
                    return ray*cls._association_radius
        return None

    @classmethod
    def _grazing_edges(cls, detections, tracks, observer, res, stamp):
        """Associate a lone, grazing side return with a persistent front edge.

        The ray must skim the end of a rigid face that is present in both
        scans. Do not merge independent moving tracks or change occupancy.
        """
        if observer is None or not 1 < len(detections) <= 32:
            return detections, ()
        moving = [t for t in tracks if t.obj.growth > 0.]
        edges = []
        for i, (xy, radius, points) in enumerate(detections):
            if len(points) < 3 or radius > .33:
                continue
            for track in tracks:
                if not track.history or np.linalg.norm(track.obj.xy-xy) >= .15:
                    continue
                # Association and static confirmation are different tests.
                # A rigid core across the motion baseline can explain a
                # fragment. Keep predicting the whole observation until the
                # usual 0.5 s stationary test passes in _Track.correct.
                fixed = track._fixed_edge(track._support(points), association=True, observed_at=stamp)
                if fixed:
                    edges.append((i, points, track, fixed))
        links = {}
        for i, (xy, _, points) in enumerate(detections):
            if len(points) != 1:
                continue
            ray = xy - observer
            distance = np.linalg.norm(ray)
            if distance < 1.:
                continue
            ray /= distance
            normal = np.array([-ray[1], ray[0]])
            matches = []
            for j, face, track, fixed in edges:
                if (len(fixed) == 3 and track.obj.growth > 0.
                        and np.ptp(np.asarray(list(fixed)) @ normal) < 2.75):
                    continue
                match = cls._corner_gap(face, xy, ray, distance, normal, res, 2.75*res,
                                        interior=track.obj.growth == 0.)
                if match is None:
                    continue
                corner, gap = match
                # Independent tracks veto association. Even after a
                # positive match the old prediction coasts normally.
                if any(t is not track and np.linalg.norm(t.obj.xy-xy) < .6
                       and not cls._same_side(t, track, corner, xy) for t in moving):
                    continue
                if gap == 0.:
                    matches.append(j)
                else:
                    origin, tip = np.rint((np.array([corner, xy])-track.anchor)/track.resolution)
                    if gap is None:
                        if not any(max(abs(tip-q)) <= 1. for ts, _, mask, *_ in track.history
                                   if stamp-ts <= .5 for q in mask):
                            continue
                        if track._side_returns(origin, tip, ray, 1., interior=True):
                            matches.append(j)
                    elif track._side_returns(origin, tip, ray, gap):
                        matches.append(j)
            if len(matches) == 1:
                links.setdefault(matches[0], []).append(i)
        merged = set()
        for j, fragments in links.items():
            if len(fragments) == 1:
                i = fragments[0]
                points = np.vstack((detections[j][2], detections[i][2]))
                xy = points.mean(axis=0)
                radius = float(np.linalg.norm(points-xy, axis=1).max()+res/math.sqrt(2))
                detections[j] = xy, radius, points
                merged.add(i)
        kept = [d for i, d in enumerate(detections) if i not in merged]
        return kept, tuple(face for _, face, _, _ in edges)

    @staticmethod
    def _protect_faces(cost, distance, tracks, detections, stamp):
        # A disappearing side shifts the centroid. An uncertain singleton
        # can then have a lower innovation cost than the front whose hits
        # have not moved. Do not turn that front into a velocity update
        # for the singleton. Keep the normal gates on the front itself.
        singleton = np.array([len(t.points) == 1 for t in tracks])
        if not singleton.any() or singleton.all():
            return
        for j, (_, _, points) in enumerate(detections):
            if len(points) < 3 or not np.any(cost[singleton, j] < 1e12):
                continue
            viable = ~singleton & (cost[:, j] < 1e12)
            for i in np.flatnonzero(viable):
                track = tracks[i]
                fixed = track._fixed_edge(track._support(points), association=True, observed_at=stamp)
                # A large centroid shift needs independent support for
                # every hit, not just a majority of the current face.
                if len(fixed) == len(points) or (distance[i, j] < .15 and 2*len(fixed) >= len(points)):
                    cost[singleton, j] = 1e12
                    break

    def update(self, grid, observer=None):
        if not np.isfinite(grid.stamp) or (self.stamp is not None and grid.stamp <= self.stamp):
            raise ValueError('non-monotonic grid')
        hits = np.asarray(grid.cells) == 100
        # Bridge diagonal hits and small beam gaps on a 5 cm raster for
        # association only. Shapes, radii and collision grids use real hits.
        # OccupancyGrid transports resolution as float32.
        if grid.resolution <= float(np.float32(.05)):
            joined = cv2.dilate(hits.astype(np.uint8), np.ones((5, 5), np.uint8))
            components, count = label(joined)
            components[~hits] = 0
        else:
            components, count = label(hits)
        if count > 256:
            raise ValueError('excessive obstacle components')
        detections = []
        for i, bounds in enumerate(find_objects(components), 1):
            if bounds is None:
                continue
            yy, xx = np.where(components[bounds] == i)
            points = np.column_stack([xx+bounds[1].start+.5, yy+bounds[0].start+.5])
            points = points*grid.resolution+grid.origin
            center = points.mean(axis=0)
            radius = float(np.linalg.norm(points-center, axis=1).max()+grid.resolution*math.sqrt(2)/2)
            detections.append((center, radius, points))
        dt = 0. if self.stamp is None else grid.stamp-self.stamp
        old = [t for t in self.tracks if grid.stamp-t.last_seen < .5]
        faces = ()
        if self._view_changes:
            detections, faces = self._grazing_edges(detections, old, observer, grid.resolution, grid.stamp)
        predicted = np.asarray([t.predict(dt) for t in old])
        matched, assigned = set(), set()
        if old and detections:
            delta = predicted[:, None, :] - np.array([d[0] for d in detections])[None, :, :]
            # Gate before assignment. An impossible match must not steal a
            # valid association. Inflate variance for missed observations.
            distance = np.linalg.norm(delta, axis=2)
            variance = np.array([t.kf.errorCovPre[0, 0]+t.kf.measurementNoiseCov[0, 0]
                                 for t in old])[:, None]
            # Twice the negative log likelihood for isotropic 2-D
            # innovations, up to a constant shared by all assignments.
            # Without log(det(S)) a missed, imprecise point can steal a
            # continuous surface just because its variance has grown.
            variance = np.maximum(variance, 1e-9)
            cost = distance**2 / variance + 2.*np.log(variance/variance.min())
            # After a grazing update the two axes no longer have equal
            # variance. Use the full innovation covariance on those rows.
            for i, track in enumerate(old):
                if not track._anisotropic:
                    continue
                cov = track.kf.errorCovPre[:2, :2]+track.kf.measurementNoiseCov
                a, b = cov[0]
                d = cov[1, 1]
                det = a*d-b*b
                u, v = delta[i].T
                cost[i] = (d*u*u-2*b*u*v+a*v*v)/det + math.log(det/variance.min()**2)
            cost[distance >= self._association_radius+2*dt] = 1e12
            # A merge or split cannot provide a velocity measurement for
            # the original surface. Keep its prediction and start a new one.
            if self._view_changes and observer is not None:
                sizes = np.array([self._extent(t.points, t.resolution) for t in old])[:, None]
                seen = np.array([self._extent(d[2], grid.resolution) for d in detections])[None, :]
            else:
                sizes = np.array([t.obj.radius for t in old])[:, None]
                seen = np.array([d[1] for d in detections])[None, :]
            cost[np.maximum(sizes, seen) > 2*np.minimum(sizes, seen)+.20] = 1e12
            if self._view_changes and observer is not None and 1 < len(old) <= 32:
                self._protect_faces(cost, distance, old, detections, grid.stamp)
            rows, cols = linear_sum_assignment(cost)
            for i, j in zip(rows, cols):
                if cost[i, j] >= 1e12:
                    continue
                span = self._depth_span(old[i], detections[j][2], faces, observer, grid.resolution,
                                        grid.stamp)
                old[i].correct(*detections[j], grid.stamp, self._view_changes, observer, span)
                matched.add(i)
                assigned.add(j)
        for i, track in enumerate(old):
            if i not in matched:
                track.miss(grid.stamp, dt)
        sigma = grid.resolution / math.sqrt(12)
        tracks = old + [_Track(*d, grid.stamp, sigma) for j, d in enumerate(detections)
                        if j not in assigned]
        if self._view_changes:
            for track in tracks:
                if track.last_seen == grid.stamp:
                    track.record_view(observer)
        self.tracks, self.stamp = tracks, grid.stamp
        if len(tracks) > 512:
            self.tracks.clear()
            raise ValueError('excessive tracked objects')
        # Stationary geometry remains in the collision grid, not a wall-sized disk.
        return tuple(obj for t in tracks if t.obj.growth > 0 for obj in t.predictions())
