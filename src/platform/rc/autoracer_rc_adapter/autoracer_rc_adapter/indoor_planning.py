"""Indoor planner with exact footprint and verified braking checks.

Exact rectangle/cell intersection, bounded search and verified braking fallback.
This module does not publish trajectories or establish a second control chain.
"""
import ctypes as c
import gc
import numpy as np
from autoracer_rc_adapter.avoidance import Planner

_FINE_SWEEP_M = .002


def _steerable(paths, max_curvature):
    """Cheap rejection only. Final candidates still pass _geometry and _velocity."""
    step = np.linalg.norm(np.diff(paths, axis=1), axis=2)
    valid = (step >= 1e-5).all(axis=1)
    step = np.maximum(step, 1e-5)

    def derivative(x):
        # Nonuniform three-point derivative, second order at both ends.
        secant = np.diff(x, axis=1)/step
        centre = ((secant[:, :-1]*step[:, 1:] + secant[:, 1:]*step[:, :-1]) /
                  (step[:, :-1]+step[:, 1:]))
        return np.column_stack((2*secant[:, 0]-centre[:, 0], centre,
                                2*secant[:, -1]-centre[:, -1]))

    yaw = np.unwrap(np.arctan2(derivative(paths[:, :, 1]), derivative(paths[:, :, 0])), axis=1)
    return valid & (np.max(abs(derivative(yaw)), axis=1) <= max_curvature + 1e-7)


class IndoorPlanner(Planner):
    def __init__(self,limits,library,dynamics=None):
        super().__init__(limits,dynamics)
        # Require at least one passage within a protected half-width
        # (plus raster rounding) of the route. Stop before a fully blocked
        # band. Retain the entire search width when selecting a side.
        self._correction_band = limits.width/2+limits.clearance
        # Permit the verified stop only for one unit of negative millimetre
        # per second feedback around zero. Never issue a departure from it.
        self._standstill_noise = .001
        self.library=c.CDLL(str(library));self.check=self.library.indoor_footprints
        cells=np.ctypeslib.ndpointer(dtype=np.int8,flags='C_CONTIGUOUS')
        doubles=np.ctypeslib.ndpointer(dtype=np.float64,flags='C_CONTIGUOUS')
        safe=np.ctypeslib.ndpointer(dtype=np.uint8,flags='C_CONTIGUOUS')
        self.check.argtypes=[cells,c.c_int,c.c_int,c.c_double,c.c_double,c.c_double,doubles,doubles,c.c_int,c.c_double,c.c_double,c.c_double,c.c_double,safe]
        self.check.restype=c.c_int
        # Constructed once, before the ROS timer starts. Collect the
        # import/setup graph here so the first generation-2 sweep is not
        # charged to a timed solve. Leave automatic collection enabled.
        gc.collect(2)

    def _distance_field(self, grid):
        # plan() validates all cells before cropping. The exact indoor kernel
        # checks the cells themselves, so it never consumes a distance image.
        return None

    def _hold_clear(self, hold, angles, objects, age):
        # All four MPC geometry samples have zero target. Check the actual
        # stopped body continuously over both seconds, including possible
        # sub-centimetre drift. Static checks still cover the full geometry.
        duration = age+self.limits.latency+self.limits.budget+2.
        return self._brake_clear(hold[:1], angles[:1], objects, duration, .01)

    def _brake_clear(self, xy, yaw, objects, duration, gap):
        """Check the entire reserve against every obstacle position until dwell ends."""
        import math, time
        c = self.limits
        # In each interval a disk at its midpoint, expanded by half the
        # centre travel and maximum growth, covers the continuous prediction.
        # Use the rectangle directly, including front and rear corners.
        steps = max(1, math.ceil(duration/.08))
        step = duration/steps
        mid = (np.arange(steps)+.5)*step
        cos, sin = np.cos(yaw)[:, None], np.sin(yaw)[:, None]
        for obj in objects:
            if time.monotonic() >= self.deadline:
                return False
            vx, vy = obj.velocity
            dx = obj.xy[0]+vx*mid-xy[:, 0, None]
            dy = obj.xy[1]+vy*mid-xy[:, 1, None]
            x = cos*dx+sin*dy
            y = abs(cos*dy-sin*dx)
            margin = c.clearance+gap
            u = np.maximum(0., np.maximum(x-c.front, -c.rear-x)-margin)
            v = np.maximum(0., y-c.width/2-margin)
            r = (obj.radius+obj.uncertainty+obj.growth*(mid+step/2)
                 +math.hypot(vx, vy)*step/2)
            if np.any(u*u+v*v <= r*r):
                return False
        return True

    def _footprint(self,grid,distance,xy,yaw,extra_margin=.01):
        points=np.ascontiguousarray(xy,np.float64);angle=np.ascontiguousarray(yaw,np.float64)
        if points.ndim!=2 or points.shape[1]!=2 or angle.shape!=(len(points),):raise ValueError('footprint shapes')
        cells=np.ascontiguousarray(grid.cells,np.int8);safe=np.zeros(len(points),np.uint8)
        # Expanded rectangle/cell SAT accounts for the cell area directly.
        # Candidate searches use the actual margin; accepted paths receive a
        # separate 1cm swept-path check below.
        lim=self.limits
        rc=self.check(cells,cells.shape[1],cells.shape[0],*grid.origin,grid.resolution,points,angle,len(points),lim.front,lim.rear,lim.width,lim.clearance+extra_margin,safe)
        if rc:raise ValueError('footprint kernel rejected input')
        return safe.astype(bool)

    def _restricted_footprint(self, grid, distance, xy, yaw):
        return self._footprint(grid, distance, xy, yaw, extra_margin=_FINE_SWEEP_M)

    def _fine_sweep(self, grid, path, angles):
        """Bound the motion of every point of the protected body, including corners."""
        c = self.limits
        angle = np.unwrap(angles)
        radius = np.hypot(max(c.front, c.rear)+c.clearance, c.width/2+c.clearance)
        # Between successive interpolated poses, translation plus the arc
        # of the farthest corner bounds all body motion. The nearest sample
        # is at most half a step away. Never consume nominal clearance.
        distance = np.linalg.norm(np.diff(path, axis=0), axis=1) + radius * abs(np.diff(angle))
        if not np.isfinite(distance).all() or np.any(distance <= 0.):
            return False
        arc = np.r_[0., np.cumsum(distance)]
        count = int(np.ceil(arc[-1]/(2*_FINE_SWEEP_M)))+1
        if count > 20000:
            return False
        dense = np.linspace(0., arc[-1], count)
        positions = np.column_stack([np.interp(dense, arc, path[:, j]) for j in (0, 1)])
        return self._restricted_footprint(grid, None, positions, np.interp(dense, arc, angle)).all()

    def _repair_corridor(self, grid, base, normal, initial, low, high, ds):
        """Retry a narrow passage where probe yaw missed the turning nose."""
        import time
        from autoracer_rc_adapter.avoidance import _geometry

        # Hold the measured start exactly as in the QP. Probe headings are
        # approximate, so verify nearby offsets with their actual headings.
        left, right = low[3:].max(), high[3:].min()
        if left <= 0 <= right or left > 0 > right:
            return None
        inc = grid.resolution/2
        edge = left if left > 0 else right
        offsets = edge+np.sign(edge)*inc*np.arange(-2, 4)
        lengths = np.arange(4, min(14, len(base)-2))*ds
        length, end = np.meshgrid(lengths, offsets)
        length = length.reshape(-1, 1)
        end = end.reshape(-1, 1)
        u = np.clip(ds*(np.arange(len(base))-2)/length, 0., 1.)
        slope = (initial[2]-initial[1])/ds
        shift = initial[2]+(end-initial[2])*u*u*(3-2*u)+slope*length*u*(1-u)**2
        shift[:, :3] = initial
        # A constant offset can run out of room at the far end. Try
        # returning half the shift after the last constrained station.
        pinch = np.flatnonzero(high <= right+1e-7 if edge < 0 else low >= left-1e-7)[-1]
        back = np.clip((np.arange(len(base))-pinch-1)*ds/1.75, 0., 1.)
        shift = np.vstack([shift, shift*(1-.5*back*back*(3-2*back))])
        length = np.vstack([length, length])
        paths = base+normal*shift[:, :, None]
        # A path rejected by the curvature screen cannot be used. Run the
        # same swept checks only on survivors, preserving their order.
        valid = _steerable(paths, np.tan(self.limits.steering)/self.limits.wheelbase)
        if not valid.any():
            return None
        survivors = paths[valid]
        direction = np.gradient(survivors, axis=1)
        yaw = np.arctan2(direction[:, :, 1], direction[:, :, 0])
        ok = self._footprint(grid, None, survivors.reshape(-1, 2), yaw.ravel())
        valid[valid] = ok.reshape(yaw.shape).all(axis=1)
        for i in np.argsort(-length[:, 0]):
            if time.monotonic() >= self.deadline:
                break
            if not valid[i]:
                continue
            path = paths[i]
            arc, angles, curvature = _geometry(path)
            if max(abs(np.arctan(curvature*self.limits.wheelbase))) > self.limits.steering:
                continue
            samples = np.linspace(0, arc[-1], int(arc[-1]/.01)+2)
            xy = np.column_stack([np.interp(samples, arc, path[:, j]) for j in (0, 1)])
            if self._footprint(grid, None, xy, np.interp(samples, arc, angles)).all():
                return shift[i]
        return None

    def plan(self,grid,reference,pose,speed,steering,now,objects=()):
        """Keep a verified braking trajectory when lateral optimization fails.

        This is not a fabricated emergency success: the full braking arc, delay,
        endpoint margin and dynamic occupancy must all pass within the deadline.
        """
        import math,time
        from dataclasses import replace
        from autoracer_rc_adapter.avoidance import Result
        start=time.monotonic();original=self.limits
        # Validate the complete supplied grid before cropping; an invalid cell
        # outside the search box must not disappear from the input contract.
        cells=np.asarray(grid.cells)
        try:
            valid=(cells.ndim==2 and min(cells.shape)>=3 and cells.size<=250000
                   and ((cells==-1)|(cells==0)|(cells==100)).all()
                   and len(grid.origin)==2
                   and np.isfinite([grid.resolution,*grid.origin,grid.stamp]).all()
                   and .025<=grid.resolution<=.25)
        except (TypeError,ValueError):valid=False
        if not valid:return Result('UNAVAILABLE','INVALID_INPUT',elapsed=time.monotonic()-start)
        # Crop computation to the candidate search corridor. Cells outside the
        # crop remain unavailable; this never creates free space or resizes data.
        ref=np.asarray(reference,dtype=float)
        if ref.ndim==2 and ref.shape[1]==3 and len(ref)>=4 and np.isfinite(ref).all() and np.isfinite(pose).all() and len(pose)==3:
            j=int(np.argmin(np.linalg.norm(ref[:,:2]-pose[:2],axis=1)))
            local=ref[max(0,j-1):,:2];arc=np.r_[0.,np.cumsum(np.linalg.norm(np.diff(local,axis=0),axis=1))]
            local=local[arc<=original.horizon+1.]
            if len(local)>=2:
                tangent=np.gradient(local,axis=0);length=np.linalg.norm(tangent,axis=1)
                if np.min(length)>1e-6:
                    normal=np.c_[-tangent[:,1],tangent[:,0]]/length[:,None]
                    envelope=np.vstack((local+3*normal,local-3*normal,np.asarray(pose[:2])[None]))
                    padding=math.hypot(max(original.front,original.rear)+original.clearance+.04,original.width/2+original.clearance+.04)+grid.resolution
                    lo=np.floor((envelope.min(0)-padding-grid.origin)/grid.resolution).astype(int)
                    hi=np.ceil((envelope.max(0)+padding-grid.origin)/grid.resolution).astype(int)
                    lo=np.maximum(lo,0);hi=np.minimum(hi,np.array(grid.cells.shape)[::-1])
                    if np.all(hi-lo>=3):
                        grid=replace(grid,cells=grid.cells[lo[1]:hi[1],lo[0]:hi[0]],origin=tuple(np.asarray(grid.origin)+lo*grid.resolution))
        self.limits=replace(original,budget=max(.001,original.budget-.008))
        if not objects or speed < .01:
            self._braking_for_tracks = False
        try:result=super().plan(grid,reference,pose,speed,steering,now,objects)
        finally:self.limits=original
        if len(result.xy) and np.linalg.norm(result.xy[0]-np.asarray(pose[:2]))>.08:
            result=Result('UNAVAILABLE','START_POSITION_MISMATCH')
        if time.monotonic()-start>original.budget:return Result('UNAVAILABLE','PLANNING_DEADLINE',elapsed=time.monotonic()-start)
        if result.state!='UNAVAILABLE':
            arc=np.r_[0.,np.cumsum(np.linalg.norm(np.diff(result.xy,axis=0),axis=1))]
            dense=np.linspace(0,arc[-1],max(2,int(math.ceil(arc[-1]/.01))+1))
            positions=np.column_stack([np.interp(dense,arc,result.xy[:,k]) for k in (0,1)])
            angles=np.interp(dense,arc,np.unwrap(result.yaw))
            # <=1cm translation samples and the nominal curvature bound imply
            # <1cm combined translational/rotational swept displacement.
            safe = self._footprint(grid,None,positions,angles,extra_margin=.01).all()
            if not safe and self._preview_target < original.speed:
                safe = self._fine_sweep(grid, result.xy, result.yaw)
            if not safe:
                result=Result('UNAVAILABLE','NO_VERIFIED_STOPPING_PATH')
            elif time.monotonic()-start<=original.budget:
                self._braking_for_tracks = False
                result.elapsed=time.monotonic()-start
                return result
            else:return Result('UNAVAILABLE','PLANNING_DEADLINE',elapsed=time.monotonic()-start)
        if result.reason not in ('NO_VERIFIED_STOPPING_PATH','PLANNING_DEADLINE','START_POSITION_MISMATCH'):
            return result
        age=now-grid.stamp;c=self.limits
        if not np.isfinite([*pose,speed,steering,age]).all() or speed<.01 or speed>c.speed or abs(steering)>c.steering or not 0<=age<=c.max_age:return result
        self.deadline=start+c.budget
        # Never substitute scalar limits for a measured envelope. With tracks,
        # only retry a failed stopping search, never a mismatch or timeout.
        if self.dynamics is not None or (objects and result.reason != 'NO_VERIFIED_STOPPING_PATH'):
            return result
        # Age was sampled before solving. Account for the whole planning
        # budget both in the vehicle's travel and in obstacle predictions.
        lag = c.latency + age + c.budget
        k = math.tan(steering)/c.wheelbase
        fraction=abs(k)*speed**2/c.lateral
        if fraction>=1:return result
        decel=c.decel*math.sqrt(1-fraction**2);end=speed/decel
        times=np.linspace(0,end,max(4,int(math.ceil(end/.04))+1))
        # Command braking immediately. Delay increases the verified free-space
        # requirement; it must not postpone braking again on every replan.
        s=speed*times-.5*decel*times**2
        v=np.maximum(0,speed-decel*times);v[-1]=0.
        def arc(distance):
            theta=pose[2]+k*distance
            if abs(k)<1e-8:points=np.asarray(pose[:2])+distance[:,None]*np.array([math.cos(pose[2]),math.sin(pose[2])])
            else:points=np.column_stack((pose[0]+(np.sin(theta)-math.sin(pose[2]))/k,pose[1]-(np.cos(theta)-math.cos(pose[2]))/k))
            return points,theta
        path,yaw=arc(s)
        # Cover the exact reserve with at most 1 cm between checks. Do
        # not round the endpoint past the reserve by another whole step.
        reserve = s[-1]+speed*lag+c.stopping_margin
        check_s = np.linspace(0., reserve, math.ceil(reserve/.01)+1)
        check,angles=arc(check_s)
        if not self._footprint(grid,None,check,angles,extra_margin=.01).all():
            if self._preview_target >= c.speed or time.monotonic() >= self.deadline:
                return result
            # The coarse interpolation allowance can be wider than the
            # measured opening. Sample the exact delayed braking arc again.
            # Every point on the protected body moves at most (1 + R|k|)
            # times the axle distance. Cover half a step on either side of
            # every sample, in addition to the entire physical clearance.
            radius = math.hypot(max(c.front, c.rear)+c.clearance, c.width/2+c.clearance)
            count = math.ceil(reserve*(1.+radius*abs(k))/(2*_FINE_SWEEP_M))+1
            if count > 20000:
                return result
            fine, headings = arc(np.linspace(0., reserve, count))
            if not self._restricted_footprint(grid, None, fine, headings).all():
                return result
        if not self._dynamic_clear(path,yaw,times,objects,age):return result
        if objects:
            # Require separation for the *entire* delayed arc and reserve, even
            # if braking starts late. Include the stopped dwell in the sweep.
            duration = lag + end + 1.
            gap = .005 * (1. + abs(k) * math.hypot(max(c.front, c.rear)+c.clearance,
                                                   c.width/2+c.clearance))
            if not self._brake_clear(check, angles, objects, duration, gap):
                return result
            # MPC resamples at 0.1 m. Keep the first stop at its computed
            # position and supply zero-speed geometry within the checked arc.
            if s[-1] < .30:
                if check_s[-1] < .30:
                    return result
                s = np.r_[s, np.linspace(s[-1], .30, 4)[1:]]
                path, yaw = arc(s)
                v = np.r_[v, np.zeros(3)]
                times = np.r_[times, end + np.array([.1, .2, .3])]
        elapsed=time.monotonic()-start
        if elapsed>c.budget:return Result('UNAVAILABLE','PLANNING_DEADLINE',elapsed=elapsed)
        self.previous=path.copy();self.side=0
        self._braking_for_tracks = bool(objects)
        acceleration=np.r_[np.diff(v)/np.diff(times),0.]
        return Result('STOP','VERIFIED_BRAKING_FALLBACK',path,v,yaw,acceleration,times,elapsed)
