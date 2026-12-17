"""Indoor planner with exact footprint and verified braking checks.

Exact rectangle/cell intersection, bounded search and verified braking fallback.
This module does not publish trajectories or establish a second control chain.
"""
import ctypes as c
import numpy as np
from autoracer_rc_adapter.avoidance import Planner

class IndoorPlanner(Planner):
    def __init__(self,limits,library,dynamics=None):
        super().__init__(limits,dynamics)
        self.library=c.CDLL(str(library));self.check=self.library.indoor_footprints
        cells=np.ctypeslib.ndpointer(dtype=np.int8,flags='C_CONTIGUOUS')
        doubles=np.ctypeslib.ndpointer(dtype=np.float64,flags='C_CONTIGUOUS')
        safe=np.ctypeslib.ndpointer(dtype=np.uint8,flags='C_CONTIGUOUS')
        self.check.argtypes=[cells,c.c_int,c.c_int,c.c_double,c.c_double,c.c_double,doubles,doubles,c.c_int,c.c_double,c.c_double,c.c_double,c.c_double,safe]
        self.check.restype=c.c_int

    def _distance_field(self, grid):
        # plan() validates all cells before cropping. The exact indoor kernel
        # checks the cells themselves, so it never consumes a distance image.
        return None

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
            if not self._footprint(grid,None,positions,angles,extra_margin=.01).all():
                result=Result('UNAVAILABLE','NO_VERIFIED_STOPPING_PATH')
            elif time.monotonic()-start<=original.budget:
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
        path,yaw=arc(s);check_s=np.arange(0,s[-1]+speed*lag+c.stopping_margin+.01,.01);check,angles=arc(check_s)
        if not self._footprint(grid,None,check,angles,extra_margin=.01).all():return result
        if not self._dynamic_clear(path,yaw,times,objects,age):return result
        if objects:
            # Require separation for the *entire* delayed arc and reserve, even
            # if braking starts late. Each disk contains the object's swept
            # predictions from observation through one second after the stop.
            from autoracer_rc_adapter.avoidance import Obstacle
            duration = lag + end + 1.
            gap = .005 * (1. + abs(k) * max(c.front, c.rear))
            swept = tuple(Obstacle(obj.xy, (0., 0.), obj.radius,
                                   obj.uncertainty + gap + duration * (obj.growth + math.hypot(*obj.velocity)), 0.)
                          for obj in objects)
            if not self._dynamic_clear(check, angles, np.zeros_like(check_s), swept, age):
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
        acceleration=np.r_[np.diff(v)/np.diff(times),0.]
        return Result('STOP','VERIFIED_BRAKING_FALLBACK',path,v,yaw,acceleration,times,elapsed)
