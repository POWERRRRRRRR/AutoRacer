"""Indoor full-resolution geometry; no devices or actuator access."""
from dataclasses import dataclass
import math
import numpy as np
import cv2

from .indoor_contract import MAX_AGE_NS, NS, native_algorithms

@dataclass(frozen=True)
class GeometryConfig:
    resolution: float = .05
    floor_tolerance: float = .035
    obstacle_min_height: float = .075
    obstacle_max_height: float = .75
    max_range: float = 6.
    wall_cell: float = .05
    wall_min_span: float = .18
    section_half_length: float = .10
    max_boundary_distance: float = 5.
    max_virtual_gap: float = 2.


def fit_floor(points, confidence=None, *, intercept=(-.60, -.12), min_points=180):
    """PCL normal-constrained RANSAC. Subsample only the fit, never the output image."""
    x = np.asarray(points)
    if x.ndim == 3:
        h = x.shape[0]
        roi = np.s_[int(.42*h):int(.82*h):5, ::5]
        v = x[roi].reshape(-1, 3)
        cc = np.asarray(confidence)[roi].reshape(-1)
        good = ((cc >= 0) & (cc < 55) & (v[:, 0] > .55) & (v[:, 0] < 3.5)
                & (v[:, 2] > -.85) & (v[:, 2] < .3))
    else:
        v = x
        good = ((v[:, 0] > .4) & (v[:, 0] < 4.) & (abs(v[:, 1]) < 2.)
                & (v[:, 2] > intercept[0]-.2) & (v[:, 2] < -.1))
    v = v[good & np.isfinite(v).all(1)]
    if len(v) < min_points:
        return None, 0.
    if len(v) > 2500:
        v = v[np.random.default_rng(238).choice(len(v), 2500, False)]
    v = np.ascontiguousarray(v, dtype=np.float32)
    plane = np.empty(3)
    if (native_algorithms().indoor_floor(v, len(v), plane)
            or not intercept[0] < plane[2] < intercept[1]
            or np.linalg.norm(plane[:2]) > .55):
        return None, 0.
    residual = np.abs(v[:, 2] - v[:, :2] @ plane[:2] - plane[2])
    hit = residual < .03 * math.sqrt(1 + plane[:2] @ plane[:2])
    if hit.sum() < max(150, .2*len(v)):
        return None, 0.
    # A line (e.g. one scan ring) is not a supported ground plane.
    if np.linalg.eigvalsh(np.cov(v[hit, :2].T))[0] < .05**2:
        return None, 0.
    return plane, float(hit.mean())


def camera_geometry(x, confidence, bgr, plane, intrinsics):
    """Vectorized full-resolution floor mask and RGB-refined contact observations.

    Contacts may belong to obstacles: they are NOT promoted to static map borders.
    """
    fx,fy,cx,cy=intrinsics;h,w=x.shape[:2];p=plane
    valid=np.isfinite(x).all(2)&(confidence<60)&(x[:,:,0]>.55)&(x[:,:,0]<7)
    with np.errstate(invalid='ignore'):
        height=(x[:,:,2]-p[0]*x[:,:,0]-p[1]*x[:,:,1]-p[2])/math.sqrt(1+sum(p[:2]**2))
    ground=valid&(abs(height)<.035);ground[int(.80*h):]=False;ground[:int(.28*h)]=False
    mask=cv2.morphologyEx(ground.astype(np.uint8),cv2.MORPH_CLOSE,np.ones((5,5),np.uint8))
    count,labels,stats,centers=cv2.connectedComponentsWithStats(mask,8)
    ids=np.arange(1,count);usable=ids[(stats[ids,cv2.CC_STAT_AREA]>500)&(centers[ids,1]>h*.45)]
    empty=(np.empty((0,2),int),np.empty((0,3)),np.empty(0))
    if not len(usable):return np.zeros_like(mask),*empty,height,valid
    keep=usable[np.argmax(stats[usable,cv2.CC_STAT_AREA])];mask=(labels==keep).astype(np.uint8)
    contours,_=cv2.findContours(mask,cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_NONE)
    if not contours:return mask,*empty,height,valid
    edge=contours[0][:,0];j=np.arange(0,len(edge),3);uv=edge[j];u,v=uv.T
    above=valid&(height>.075)&(height<1.7)
    support=cv2.dilate(above.astype(np.uint8),np.ones((41,41),np.uint8))
    good=(u>=12)&(u<w-12)&(v>=.28*h)&(v<.77*h)&(support[v,u]>0)&valid[v,u]
    j=j[good];uv=uv[good]
    tangent=edge[(j+5)%len(edge)]-edge[(j-5)%len(edge)]
    normal=np.column_stack((-tangent[:,1],tangent[:,0])).astype(float)
    length=np.linalg.norm(normal,axis=1);good=length>=1
    uv=uv[good];normal=normal[good]/length[good,None]
    if not len(uv):return mask,*empty,height,valid
    gray=cv2.cvtColor(bgr,cv2.COLOR_BGR2GRAY)
    gradient=np.hypot(cv2.Sobel(gray,cv2.CV_32F,1,0),cv2.Sobel(gray,cv2.CV_32F,0,1))
    delta=np.arange(-12,13)
    candidates=np.rint(uv[:,None,:]+delta[None,:,None]*normal[:,None,:]).astype(int)
    candidates[:,:,0]=np.clip(candidates[:,:,0],0,w-1);candidates[:,:,1]=np.clip(candidates[:,:,1],0,h-1)
    value=gradient[candidates[:,:,1],candidates[:,:,0]];which=(value-abs(delta)*1.5).argmax(1)
    snap=value[np.arange(len(uv)),which]>=25;uv[snap]=candidates[np.arange(len(uv)),which][snap]
    ray=np.column_stack((np.ones(len(uv)),-(uv[:,0]-cx)/fx,-(uv[:,1]-cy)/fy))
    den=ray[:,2]-p[0]*ray[:,0]-p[1]*ray[:,1];good=den<-.015
    ray=ray[good];den=den[good];uv=uv[good];snap=snap[good]
    points=ray*(p[2]/den)[:,None];good=(points[:,0]>.6)&(points[:,0]<6)
    return mask,uv[good],points[good],np.where(snap[good],.8,.5),height,valid


def depth_to_xyz(depth, intrinsics):
    fx,fy,cx,cy=intrinsics;h,w=depth.shape
    x=np.empty((h,w,3),np.float32);x[:,:,0]=depth
    with np.errstate(invalid='ignore'):
        x[:,:,1]=depth*((cx-np.arange(w,dtype=np.float32))/fx)[None,:]
        x[:,:,2]=depth*((cy-np.arange(h,dtype=np.float32))/fy)[:,None]
    return x


def rasterize(points, origin, shape, resolution, minimum_hits=1):
    counts=np.zeros(shape,np.int32)
    if not len(points):return counts.astype(bool)
    ij=np.floor((np.asarray(points)[:,:2]-origin)/resolution).astype(np.int32)
    valid=(ij[:,0]>=0)&(ij[:,0]<shape[1])&(ij[:,1]>=0)&(ij[:,1]<shape[0]);ij=ij[valid]
    if len(ij):counts=np.bincount(ij[:,1]*shape[1]+ij[:,0],minlength=counts.size).reshape(shape)
    return counts>=minimum_hits


def transform(points, matrix):
    return np.asarray(points)@matrix[:3,:3].T+matrix[:3,3]


def camera_grid(x, confidence, bgr, intrinsics, T_map_camera, origin, shape, cfg=GeometryConfig(), *, include_contacts=True, projector=None):
    p,quality=fit_floor(x,confidence);cells=np.full(shape,-1,np.int8)
    if p is None or quality<.5:return dict(cells=cells,status='NO_FLOOR',plane=None,quality=quality)
    if projector is not None and not include_contacts:
        cells,pixels=projector.project(x,confidence,p,T_map_camera,origin,shape,cfg)
        return dict(cells=cells,status='OBSERVED',plane=p,quality=quality,mask=(pixels==1).astype(np.uint8),obstacle_mask=pixels==2,uv=np.empty((0,2),int),contacts=np.empty((0,3)))
    if include_contacts:
        mask,uv,contacts,score,height,valid=camera_geometry(x,confidence,bgr,p,intrinsics)
    else:
        valid=np.isfinite(x).all(2)&(confidence<60)&(x[:,:,0]>.55)&(x[:,:,0]<7)
        with np.errstate(invalid="ignore"):
            height=(x[:,:,2]-p[0]*x[:,:,0]-p[1]*x[:,:,1]-p[2])/math.sqrt(1+sum(p[:2]**2))
        mask=(valid&(abs(height)<.035)).astype(np.uint8)
        uv=np.empty((0,2),int);contacts=np.empty((0,3));score=np.empty(0)
    free=valid&(abs(height)<cfg.floor_tolerance)&(x[:,:,0]<cfg.max_range)
    obstacle=valid&(height>cfg.obstacle_min_height)&(height<cfg.obstacle_max_height)&(x[:,:,0]<cfg.max_range)
    # All eligible pixels contribute; no input resizing or sparse pixel stride.
    free_cells=rasterize(transform(x[free],T_map_camera),origin,shape,cfg.resolution,2)
    occupied=rasterize(transform(x[obstacle],T_map_camera),origin,shape,cfg.resolution,3)
    cells[free_cells]=0;cells[occupied]=100
    return dict(cells=cells,status='OBSERVED',plane=p,quality=quality,mask=mask,uv=uv,contacts=contacts,contact_score=score)


def _lidar_returns(points):
    """Keep the original float64 box comparisons even for float32 clouds."""
    cloud = np.asarray(points)
    x, y, z = cloud.astype(np.float64, copy=False).T
    valid = np.isfinite(x) & np.isfinite(y) & np.isfinite(z)
    body = ((x >= -.410) & (x <= .470) & (abs(y) <= .300)
            & (z >= -.4615) & (z <= .0535))
    valid &= ~body
    return cloud if valid.all() else cloud[valid]


def _lidar_floor(points):
    plane, quality = fit_floor(points, intercept=(-.8, -.15))
    if plane is not None and quality >= .75:
        return plane, quality
    # At close walls many rings have the same horizontal location. Give
    # each 5 cm column one vote (lowest return), then apply the same PCL,
    # inlier, tilt and support tests. Never thin the obstacle projection.
    roi = points[(points[:, 0] > .4) & (points[:, 0] < 4.) &
                 (abs(points[:, 1]) < 2.) & (points[:, 2] > -1.) & (points[:, 2] < -.1)]
    if len(roi) < 180:
        return plane, quality
    x, y = np.floor(roi[:, :2]*20).astype(int).T
    key = x*80 + y
    order = np.lexsort((roi[:, 2], key))
    keep = order[np.r_[True, np.diff(key[order]) != 0]]
    balanced, support = fit_floor(roi[keep], intercept=(-.8, -.15))
    if balanced is not None and support > quality:
        return balanced, support
    return plane, quality


def lidar_grid(points,T_map_lidar,origin,shape,cfg=GeometryConfig()):
    v=_lidar_returns(points);p,quality=_lidar_floor(v);cells=np.full(shape,-1,np.int8)
    if p is None or quality<.35:return dict(cells=cells,status='NO_FLOOR',plane=None,quality=quality)
    height=(v[:,2]-v[:,:2]@p[:2]-p[2])/math.sqrt(1+sum(p[:2]**2))
    near=np.linalg.norm(v[:,:2],axis=1)<cfg.max_range
    free=near&(abs(height)<cfg.floor_tolerance)
    occupied=near&(height>cfg.obstacle_min_height)&(height<cfg.obstacle_max_height)
    cells[rasterize(transform(v[free],T_map_lidar),origin,shape,cfg.resolution,1)]=0
    cells[rasterize(transform(v[occupied],T_map_lidar),origin,shape,cfg.resolution,2)]=100
    return dict(cells=cells,status='OBSERVED',plane=p,quality=quality)


class NativeProjector:
    """Explicitly loaded acceleration artifact; no compilation at runtime."""
    def __init__(self,library,threads=2):
        import ctypes as c
        self.ctypes=c;self.library=c.CDLL(str(library));self.threads=threads
        f=np.ctypeslib.ndpointer(dtype=np.float32,flags='C_CONTIGUOUS')
        d=np.ctypeslib.ndpointer(dtype=np.float64,flags='C_CONTIGUOUS')
        ints=np.ctypeslib.ndpointer(dtype=np.int32,flags='C_CONTIGUOUS')
        pixels=np.ctypeslib.ndpointer(dtype=np.uint8,flags='C_CONTIGUOUS')
        self.call=self.library.indoor_project
        self.call.argtypes=[f,f,c.c_int,d,d,c.c_double,c.c_double,c.c_double,c.c_int,c.c_int,c.c_double,c.c_double,c.c_double,c.c_double,c.c_int,ints,ints,pixels]
        self.call.restype=c.c_int
        self.lidar_call=getattr(self.library,'indoor_lidar_project',None)
        if self.lidar_call is not None:
            self.lidar_call.argtypes=[f,c.c_int,d,d,c.c_double,c.c_double,c.c_double,c.c_int,c.c_int,c.c_double,c.c_double,c.c_double,c.c_double,ints,ints,d,d]
            self.lidar_call.restype=c.c_int

    def project_lidar(self,points,plane,T,origin,shape,cfg):
        if self.lidar_call is None:raise ValueError('library has no lidar projector')
        v=np.ascontiguousarray(points,np.float32);p=np.ascontiguousarray(plane,np.float64);T=np.ascontiguousarray(T,np.float64)
        if v.ndim!=2 or v.shape[1]!=3 or p.shape!=(3,) or T.shape!=(4,4) or not np.isfinite(T).all() or not np.isfinite(p).all():raise ValueError('lidar projection input')
        free=np.zeros(shape,np.int32);occupied=np.zeros(shape,np.int32);far=np.zeros(720);near=np.full(720,np.inf)
        rc=self.lidar_call(v,len(v),p,T,*origin,cfg.resolution,shape[1],shape[0],cfg.floor_tolerance,cfg.obstacle_min_height,cfg.obstacle_max_height,cfg.max_range,free,occupied,far,near)
        if rc:raise ValueError('lidar projector rejected input')
        cells=np.full(shape,-1,np.int8);cells[free>=1]=0;cells[occupied>=2]=100
        return cells,far,near

    def project(self,x,confidence,plane,T,origin,shape,cfg):
        x=np.ascontiguousarray(x,np.float32);confidence=np.ascontiguousarray(confidence,np.float32)
        p=np.ascontiguousarray(plane,np.float64);T=np.ascontiguousarray(T,np.float64)
        if x.ndim!=3 or x.shape[2]!=3 or confidence.shape!=x.shape[:2] or p.shape!=(3,) or T.shape!=(4,4):raise ValueError('projection shapes')
        if not np.isfinite(T).all() or not np.isfinite(p).all() or not np.isfinite(origin).all():raise ValueError('nonfinite geometry')
        free=np.zeros(shape,np.int32);occupied=np.zeros(shape,np.int32);pixels=np.zeros(x.shape[:2],np.uint8)
        rc=self.call(x,confidence,x.shape[0]*x.shape[1],p,T,*origin,cfg.resolution,shape[1],shape[0],cfg.floor_tolerance,cfg.obstacle_min_height,cfg.obstacle_max_height,cfg.max_range,self.threads,free,occupied,pixels)
        if rc:raise ValueError('native projector rejected input')
        cells=np.full(shape,-1,np.int8);cells[free>=2]=0;cells[occupied>=3]=100
        return cells,pixels


def lidar_visibility(points,T_map_lidar,origin,shape,cfg=GeometryConfig(), *, projector=None):
    """Current-scan floor-supported visibility; near occupied returns stop rays.

    No-return sectors stay unknown. This is a local planar-floor hypothesis, not
    evidence that unseen holes or overhangs have been ruled out.
    """
    if projector is not None and projector.lidar_call is not None:
        v=_lidar_returns(points);p,quality=_lidar_floor(v)
        if p is None or quality<.35:return dict(cells=np.full(shape,-1,np.int8),status='NO_FLOOR',plane=None,quality=quality)
        cells,far,near=projector.project_lidar(v,p,T_map_lidar,origin,shape,cfg)
        out=dict(cells=cells,status='OBSERVED',plane=p,quality=quality);bins=720
    else:
        out=lidar_grid(points,T_map_lidar,origin,shape,cfg)
        if out['plane'] is None:return out
        v=_lidar_returns(points)
        p=out['plane'];height=(v[:,2]-v[:,:2]@p[:2]-p[2])/math.sqrt(1+sum(p[:2]**2))
        world=transform(v,T_map_lidar);relative=world[:,:2]-T_map_lidar[:2,3]
        distance=np.linalg.norm(relative,axis=1);bins=720
        sector=np.floor((np.arctan2(relative[:,1],relative[:,0])+np.pi)*bins/(2*np.pi)).astype(int)%bins
        far=np.zeros(bins);near=np.full(bins,np.inf)
        floor=(abs(height)<cfg.floor_tolerance)&(distance<cfg.max_range)
        obstacle=(height>cfg.obstacle_min_height)&(height<cfg.obstacle_max_height)&(distance<cfg.max_range)
        np.maximum.at(far,sector[floor],distance[floor]);np.minimum.at(near,sector[obstacle],distance[obstacle])
    # Neighboring obstacles veto free rays across azimuth bin quantization.
    near=np.minimum(np.minimum(near,np.roll(near,1)),np.roll(near,-1))
    # Interpolate only missing azimuth sectors bracketed by floor returns
    # within 1.5 degrees on BOTH sides, using the shorter supported reach.
    original=far.copy()
    left=np.zeros(bins);right=np.zeros(bins)
    for step in range(1,4):
        before=np.roll(original,step);after=np.roll(original,-step)
        left=np.where((left==0)&(before>0),before,left)
        right=np.where((right==0)&(after>0),after,right)
    bracket=(original==0)&(left>0)&(right>0)
    far[bracket]=np.minimum(left[bracket],right[bracket])
    reach=np.minimum(far,np.maximum(0.,near-.10))
    yy,xx=np.indices(shape,sparse=True)
    dx=origin[0]+(xx+.5)*cfg.resolution-T_map_lidar[0,3]
    dy=origin[1]+(yy+.5)*cfg.resolution-T_map_lidar[1,3]
    ss=np.floor((np.arctan2(dy,dx)+np.pi)*bins/(2*np.pi)).astype(int)%bins;rr=np.hypot(dx,dy)
    observed=(rr<reach[ss])&(rr>.20)
    out['cells'][observed&(out['cells']!=100)]=0
    return out


def fuse_local(camera,lidar,corridor,static_occupied,stamp,*,camera_stamp,lidar_stamp,max_skew=.10):
    """Geometry-only indoor fusion, with immutable mapped corridor constraints.

    Both floor observations can establish local support INSIDE the mapped
    corridor. Either sensor vetoes occupancy. No history is treated as fresh.
    """
    if (not np.isfinite([stamp, camera_stamp, lidar_stamp]).all()
            or round(abs(camera_stamp-lidar_stamp)*NS) > round(max_skew*NS)
            or round((stamp-min(camera_stamp, lidar_stamp))*NS) > MAX_AGE_NS
            or stamp < max(camera_stamp, lidar_stamp)):
        return np.full(corridor.shape, -1, np.int8)
    cells=np.full(corridor.shape,-1,np.int8)
    free=((camera==0)|(lidar==0))&corridor
    cells[free]=0
    occupied=(camera==100)|(lidar==100)|static_occupied
    cells[occupied]=100
    return cells


class CausalLocalMap:
    """Short timestamped observation memory in a fixed world raster.

    Free memory never refreshes itself. New occupancy overrides old free, and
    missing/stale input invalidates output. Ego clearing covers the physical
    vehicle only; it never clears a wall or an observed occupied cell.
    """
    def __init__(self,origin,shape,resolution=.05):
        self.origin=np.asarray(origin);self.resolution=resolution
        self.last_free=np.full(shape,-np.inf);self.last_occupied=np.full(shape,-np.inf)
        self.stamp=None
        self.observations = np.full(shape, -1, np.int8)
        yy,xx=np.indices(shape)
        self.xy=np.stack((xx+.5,yy+.5),axis=-1)*resolution+self.origin

    def recenter(self, origin):
        """Translate the raster by whole cells, preserving observation timestamps."""
        origin=np.asarray(origin,dtype=float)
        delta=(origin-self.origin)/self.resolution
        if not np.isfinite(delta).all() or not np.allclose(delta,np.rint(delta),atol=1e-6,rtol=0):
            raise ValueError('local raster must move by integer cells')
        shift=np.rint(delta).astype(int)
        if not np.any(shift):return
        shape=self.last_free.shape
        for name in ('last_free','last_occupied'):
            old=getattr(self,name);new=np.full(shape,-np.inf)
            lo=np.maximum(shift,0);hi=np.minimum(np.array(shape)[::-1]+shift,np.array(shape)[::-1])
            dst=lo-shift;end=hi-shift
            if np.all(hi>lo):new[dst[1]:end[1],dst[0]:end[0]]=old[lo[1]:hi[1],lo[0]:hi[0]]
            setattr(self,name,new)
        self.xy+=origin-self.origin
        self.origin=origin.copy()

    def update(self, camera, lidar, corridor, static, stamp, pose, *, camera_stamp, lidar_stamp):
        if not np.isfinite(stamp) or (self.stamp is not None and stamp <= self.stamp):
            raise ValueError('non-monotonic local map')
        if any(a.shape != self.last_free.shape for a in (camera, lidar, corridor, static)):
            raise ValueError('inconsistent raster dimensions')
        current = fuse_local(camera, lidar, corridor, static, stamp,
                             camera_stamp=camera_stamp, lidar_stamp=lidar_stamp)
        self.observations = current.copy()
        self.observations[static] = -1
        if not np.any(current == 0):
            self.observations.fill(-1)
            return self.observations.copy()
        self.stamp = stamp

        # A retained cell cannot acquire the newer frame's time merely because
        # the other sensor reported somewhere else. A hit vetoes free in this pair.
        for layer, source_time in ((lidar, lidar_stamp), (camera, camera_stamp)):
            free = (layer == 0) & (current == 0)
            occupied = (layer == 100) & ~static
            np.maximum(self.last_free, source_time, out=self.last_free, where=free)
            np.maximum(self.last_occupied, source_time, out=self.last_occupied, where=occupied)
        # Never resurrect pre-obstacle free space after the obstacle expires.
        self.last_free[current == 100] = -np.inf
        occupied = ((stamp-self.last_occupied <= .4) & (self.last_occupied >= self.last_free))
        dx, dy = self.xy[0, :, 0]-pose[0], self.xy[:, 0, 1:]-pose[1]
        c, s = math.cos(pose[2]), math.sin(pose[2])
        bx, by = dx*c + dy*s, -dx*s + dy*c
        ego = (bx >= -.13) & (bx <= .75) & (abs(by) <= .30) & corridor & ~static
        cells = np.full(current.shape, -1, np.int8)
        cells[((stamp-self.last_free <= .5) & corridor) | ego] = 0
        cells[occupied | static | (current == 100)] = 100
        return cells


class IndoorPerception:
    """Camera/LiDAR geometry on CPU; full-resolution camera is retained.

    The caller owns capture-time transforms and must retain input buffers until
    process() returns. This class neither opens devices nor controls a vehicle.
    """
    def __init__(self,intrinsics,library,cfg=GeometryConfig(), *, parallel=False):
        from concurrent.futures import ThreadPoolExecutor
        self.intrinsics=tuple(intrinsics);self.cfg=cfg;self.projector=NativeProjector(library)
        # Parallel CPU evaluation was slower on this Orin; keep it opt-in for comparison.
        self.pool=ThreadPoolExecutor(max_workers=2,thread_name_prefix='indoor_geometry') if parallel else None

    def process(self,camera_xyz,confidence,lidar_points,T_map_camera,T_map_lidar,origin,shape):
        import time
        def camera():
            start=time.perf_counter()
            out=camera_grid(camera_xyz,confidence,None,self.intrinsics,T_map_camera,origin,shape,self.cfg,include_contacts=False,projector=self.projector)
            return out,1000*(time.perf_counter()-start)
        def lidar():
            start=time.perf_counter()
            out=lidar_visibility(lidar_points,T_map_lidar,origin,shape,self.cfg,projector=self.projector)
            return out,1000*(time.perf_counter()-start)
        if self.pool is None:
            a,ta=camera();b,tb=lidar()
        else:
            first=self.pool.submit(camera);second=self.pool.submit(lidar)
            a,ta=first.result();b,tb=second.result()
        return a,b,{'camera_ms':ta,'lidar_ms':tb}

    def close(self):
        if self.pool is not None:self.pool.shutdown(wait=True)
    def __enter__(self):return self
    def __exit__(self,*args):self.close()


