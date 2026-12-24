"""Offline geometry and multi-view texture optimisation for the TM99 research scene.

Overlapping mesh charts stay in survey metres. Downsampled geometry never limits
the native UV sampling rate. The generating cameras do not ship in the atlas.
"""
from concurrent.futures import ThreadPoolExecutor
import gzip
import json

import numpy as np

from . import pix_fit_distill as fields
from .pix_fit_multiview import LENS


def _geometry(plane, labels, confidence, probes):
    """Combine independent depth evidence. A missing range never creates a near surface."""
    import cv2
    if (plane.shape!=labels.shape or labels.shape!=confidence.shape or
            probes.shape!=labels.shape+(6,) or probes.dtype!=np.uint8 or
            np.any(labels>5) or np.isnan(plane).any() or np.any(plane<0)):
        raise ValueError('inconsistent depth support')
    median = probes[:,:,:2].copy().view('<u2')[:,:,0].astype('f')*.01
    stable = (median>2.)&(median<360.)&(probes[:,:,4]<19)
    measured = (labels>0)&(labels<=3)&(plane>1.5)&(plane<480.)
    protected = (probes[:,:,5]%16)>=2
    # Reject any surface behind an opaque road. Keep upper occluders even
    # when the distant radiance layer has much higher opacity.
    z = np.where(measured,plane,0.).astype('f')
    quality = confidence.astype('f')/255.
    proxy = ~measured&stable&(labels==0)
    z[proxy] = median[proxy]
    quality[proxy] = .38
    sky = labels==4
    z[sky] = 1000.
    distant = (labels==5)&(plane>40)&(plane<1150)
    z[distant] = plane[distant]
    z[protected] = 0.
    quality[protected] = 0.
    kind = np.where(z>0,np.where(sky,2,np.where(z>=45.,1,0)),-1).astype('i1')
    # Suppress isolated depth speckles without filtering the texture or
    # allowing the median to cross the silhouette of a different layer.
    local = cv2.medianBlur(z,5)
    smooth = (abs(local-z)<.075*z+.11)&(kind>=0)&(kind!=2)
    z[smooth] = local[smooth]
    return z,kind,quality


def _regularise(surface, probes):
    """Regularise the visual tessellation without moving the survey or contact mesh.

    Work in log-depth so that a branch cannot drag a remote ridge towards it.
    Keep the narrowest foreground at jumps. Repair only small gaps surrounded
    by samples of the same band, excluding road pixels.
    """
    import cv2
    z,kind,quality = (x.copy() for x in surface)
    hole = (kind<0)&(probes[:,:,5]%16==0)
    for level in (0,1):
        valid = (kind==level)
        depth = np.log(z.clip(1.))
        w = cv2.GaussianBlur(valid.astype('f'),(13,13),2.6)
        centre = cv2.GaussianBlur(depth*valid,(13,13),2.6)/w.clip(.001)
        dev = cv2.GaussianBlur((centre-depth)**2*valid,(13,13),2.6)
        new = hole&(w>.55)&(dev<.006)
        kind[new],quality[new] = level,.44
        depth[new] = centre[new]
        ok = valid|new
        smooth = cv2.bilateralFilter(np.where(ok,depth,-3.).astype('f'),9,.12,3.)
        z[ok] = np.exp(smooth[ok])
    return z,kind,quality


def _mesh(depth, mask, eye, rot, step, lens=LENS):
    """Perspective-correct UVs. Never join disjoint surfaces across an occlusion."""
    if (depth.ndim!=2 or mask.shape!=depth.shape or not np.isfinite(depth).all()
            or not 1<=step<=8 or np.any(depth<0)):
        raise ValueError('mesh depth or pitch')
    y,x = np.mgrid[:depth.shape[0]:step,:depth.shape[1]:step]
    z = depth[y,x]
    visible = mask[y,x]&(z>1.)
    fx,fy,cx,cy = lens
    xyz = np.stack([(x+.5-cx)*z/fx,(y+.5-cy)*z/fy,z],axis=-1).astype('f')@rot+eye
    uv = np.stack([(x+.5)/depth.shape[1],(y+.5)/depth.shape[0]],axis=-1)
    points = np.concatenate([xyz,uv],axis=2).reshape(-1,5)
    a = np.arange(z.size,dtype='i4').reshape(z.shape)[:-1,:-1].ravel()
    b = a+z.shape[1]
    faces = np.column_stack([a,b,a+1,a+1,b,b+1]).reshape(-1,3)
    faces = faces[visible.ravel()[faces].all(1)]
    span = z.ravel()[faces]
    faces = faces[np.ptp(span,axis=1)<.15+.105*span.min(1)]
    used = np.zeros(len(points),bool)
    used[faces] = True
    return np.ascontiguousarray(points[used],'<f4'),(np.cumsum(used)-1)[faces].astype('<u4')


def _project(z, eye, rot, other, basis, sky, lens=LENS):
    """Recover per-texel surface locations, then project from another pose."""
    fx,fy,cx,cy = lens
    y,x = np.indices(z.shape,'f')
    rays = np.stack([(x+.5-cx)/fx,(y+.5-cy)/fy,np.ones_like(x)],2)
    p = (rays@(rot@basis.T))*z[:,:,None]
    p[~sky] += (eye-other)@basis.T
    u = p[:,:,:2]*(fx/p[:,:,2].clip(.1))[:,:,None]
    u += np.array([cx-.5,cy-.5],'f')
    return u,p[:,:,2]


def _agree(z,kind,other,other_kind,xy,pz):
    """Check scene depth after reprojection before using any adjacent colour."""
    import cv2
    here = cv2.remap(other,xy,None,cv2.INTER_NEAREST)
    dest = cv2.remap(other_kind.astype('f'),xy,None,cv2.INTER_NEAREST,borderValue=-1.)
    ok = (kind>=0)&(pz>1.5)&(here>1.)&(dest==kind)
    return ok&((kind==2)|(abs(here-pz)<.14+.028*pz))


def _fuse(k, neighbours, geometry, colours, eye, rot):
    """Solve for one chart across views. Only low frequencies share radiance freely.

    The high-frequency correction minimises a local robust photometric loss,
    with a gradient prior from the anchor. An agreeing neighbouring observation
    can sharpen a texel. Conflicting gradients never cancel a coherent anchor.
    """
    import cv2
    z,kind,_ = geometry[k]
    rgb = colours[k].astype('f')
    base = cv2.GaussianBlur(rgb,(11,11),2.2)
    detail = rgb-base
    low = base.copy()
    high = detail.copy()
    denom = np.ones(z.shape,'f')
    den = np.ones(rgb.shape[:2],'f')
    count = np.zeros_like(z)
    for j in neighbours:
        uv,pz = _project(z,eye[k],rot[k],eye[j],rot[j],kind==2)
        ok = _agree(z,kind,*geometry[j][:2],uv,pz)
        uv = cv2.resize(uv,(rgb.shape[1],rgb.shape[0]))*2.+.5
        view = cv2.remap(colours[j],uv,None,cv2.INTER_LINEAR,borderMode=cv2.BORDER_REPLICATE).astype('f')
        broad = cv2.GaussianBlur(view,(11,11),2.2)
        residual = view-broad
        err = cv2.resize(cv2.absdiff(broad,base),z.shape[::-1],interpolation=cv2.INTER_AREA).mean(2)
        w = ok.astype('f')/(1.+(err/18.)**2)
        count += ok&(err<26.)
        denom += w
        gain = cv2.resize(w,rgb.shape[1::-1])
        low += gain[:,:,None]*broad
        # IRLS update in the detail band. Penalise changes of sign and
        # large displacements more heavily than small contrast differences.
        match = detail.mean(2)*residual.mean(2)
        gain *= (match>0)/(1.+((detail-residual).mean(2)/7.)**2)
        den += gain
        high += gain[:,:,None]*residual
    base = low/cv2.resize(denom,rgb.shape[1::-1])[:,:,None]
    detail = .70*detail+.30*high/den[:,:,None]
    return base,detail,count


def _texel(base,detail,raw,amount,sharp):
    """Preserve measured brightness at large scale while keeping native frequency bands."""
    import cv2
    delta = cv2.resize(raw.astype('f')-base,(240,150),interpolation=cv2.INTER_AREA)
    delta = cv2.GaussianBlur(delta,(13,13),3.)
    tone = cv2.resize(delta,(base.shape[1],base.shape[0]))*amount
    return np.clip(base+tone+detail*sharp,0.,255.).round().astype('u1')


def _page(z,kind,quality,which,votes,eye,rot,rgba,opacity,step,lens=LENS):
    import cv2
    mask = kind==which
    if mask.sum()<500:
        return None
    verts,faces = _mesh(z,mask,eye,rot,step,lens)
    if len(faces)<80:
        return None
    edge = np.ones_like(z)
    edge[:4] = edge[-4:] = edge[:,:4] = edge[:,-4:] = 0.
    taper = np.minimum(cv2.distanceTransform(edge.astype('u1'),cv2.DIST_L2,3)/32.,1.)
    # Avoid a hard cut at depth jumps. Far and sky remain distinct and
    # receive no near-camera translation if their depth is unknown.
    confidence = (.64+.36*quality)*(.72+.28*np.minimum(votes*.5,1.))
    if which==2:
        # An angular sky chart must cover the old background. Fading at a
        # silhouette is handled by the open-edge mask and the depth buffer.
        confidence = np.ones_like(z)
        opacity = 1.
    # A binary texture mask alone misses edges cut by triangle rejection.
    # A full interior vertex touches six faces. Project the open edges back
    # to the chart and taper in texel units before antialiasing the colour.
    border = np.bincount(faces.ravel(),minlength=len(verts))<6
    x,y = np.rint(verts[border,3:]*np.array(z.shape[::-1])-.5).astype('i4').T
    inside = mask.astype('u1')
    inside[y,x] = 0
    dist = cv2.distanceTransform(inside,cv2.DIST_L2,3)
    blend = np.clip((dist-.6*step)/(1.7*step),0.,1.)
    blend = cv2.GaussianBlur(blend,(7,7),1.5)
    alpha = taper*confidence*opacity*blend
    alpha = cv2.GaussianBlur(alpha,(5,5),.8)*mask
    a = cv2.resize(alpha,rgba.shape[1::-1])
    colour = np.dstack([rgba,(a.clip(0,1)*255).round().astype('u1')])
    # Crop only the texture, updating UVs so edge texel centres stay fixed.
    size = np.array([colour.shape[1],colour.shape[0]],'f')
    px = verts[:,3:]*size
    low = np.maximum(0,np.floor(px.min(0)).astype(int)-4)
    hi = np.minimum(size.astype(int),np.ceil(px.max(0)).astype(int)+4)
    colour = colour[low[1]:hi[1],low[0]:hi[0]].copy()
    verts[:,3:] = (px-low)/(hi-low)
    return (verts,faces,colour) if colour[:,:,3].any() else None


def _emit(folder,index,origin,radius,kind,packed):
    import cv2
    name = f'u{index:04d}'
    verts,faces,rgba = packed
    if (verts.shape[1]!=5 or faces.shape[1]!=3 or not np.isfinite(verts).all()
            or len(faces)==0 or faces.max()>=len(verts) or not rgba[:,:,3].any()):
        raise ValueError('bad surface page')
    ok,buf = cv2.imencode('.png',cv2.cvtColor(rgba,cv2.COLOR_RGBA2BGRA),[cv2.IMWRITE_PNG_COMPRESSION,2])
    if not ok:
        raise ValueError('could not encode material')
    mesh = gzip.compress(verts.tobytes()+faces.tobytes(),compresslevel=2,mtime=0)
    sha = fields.world._emit(folder,name,mesh,buf.tobytes())
    return dict(name=name,origin=origin.tolist(),radius=float(radius),sha=sha,
                kind=kind,vertices=len(verts),indices=faces.size)


def bake(production, track, far, probes, native, targets, ids, dest, *,
         offsets=(1,5,9,14), opacity=.94, tone=.34, sharp=1.12, far_only=False,
         shared=True, dense=False, workers=3):
    """Bake indexed native-resolution texture meshes. Inputs are production views only."""
    import cv2
    from .pix_fit_distill import portions
    f = np.load(production/'frames.npy')
    train,_ = portions(f)
    labels,depth,confidence,sky_rgb,poses = [np.load(far/(name+'.npy'),'r')
        for name in ('layer','depth','confidence','rgb','frames')]
    patch = np.load(far/'alpha.npy','r') if (far/'alpha.npy').is_file() else None
    if (not np.array_equal(ids,f[train]) or not np.array_equal(poses,ids)
            or native.shape!=targets.shape or native.shape!=(64,1200,1920,3)
            or targets.dtype!=np.uint8 or native.dtype!=np.uint8
            or depth.shape!=labels.shape or depth.shape!=(64,600,960)
            or confidence.shape!=depth.shape or probes.shape!=depth.shape+(6,)
            or patch is not None and patch.shape!=depth.shape
            or not (0<opacity<=1 and 0<=tone<=1 and .5<=sharp<=2)
            or not offsets or sorted(set(offsets))!=list(offsets)
            or any(k<0 or k>=16 for k in offsets)):
        raise ValueError('invalid production views or surface parameters')
    eye = track['eye'][ids].astype('f')
    rot = track['rot'][ids].astype('f')
    folder = dest/'tiles'
    folder.mkdir(parents=True)
    cv2.setNumThreads(1)
    geometry = [_geometry(depth[k],labels[k],confidence[k],probes[k]) for k in range(64)]
    if dense:
        geometry = [_regularise(frame,q) for frame,q in zip(geometry,probes)]
    def build(clip):
        pages = []
        for pos in sorted(set(offsets)|{8}):
            k = clip*16+pos
            bands = ([1] if dense else [2,1]) if pos==8 else []
            if pos in offsets and not far_only:
                bands.append(0)
            if not bands:
                continue
            neighbours = [k+d for d in (-2,-1,1,2) if 0<=pos+d<16] if shared else []
            base,detail,votes = _fuse(k,neighbours,geometry,targets,eye,rot)
            rgb = _texel(base,detail,native[k],tone,sharp)
            if patch is not None:
                mix = cv2.resize(patch[k].astype('f')/255.,(1920,1200))[:,:,None]
                rgb = np.rint(rgb*(1.-mix)+cv2.resize(sky_rgb[k],(1920,1200))*mix).astype('u1')
            for which in bands:
                if which==0:
                    others = np.linalg.norm(eye[clip*16+np.array(offsets)]-eye[k],axis=1)
                    radius = float(np.clip(others[others>0].min()*1.22,6.,13.)) if len(offsets)>1 else 16.
                else:
                    radius = 34.
                page = _page(*geometry[k],which,votes,eye[k],rot[k],rgb,opacity,
                             2 if dense else (3 if which==0 else 4))
                if page is not None:
                    pages.append((eye[k],radius,which,page))
        if not pages:
            raise ValueError('no surface support')
        return pages
    with ThreadPoolExecutor(workers) as pool:
        pages = [p for group in pool.map(build,range(4)) for p in group]
        # Fixed ordering by geometric layer, independent of camera and time.
        pages.sort(key=lambda p:-p[2])
        rows = list(pool.map(lambda a:_emit(folder,a[0],*a[1]),enumerate(pages)))
    config = dict(relief=rows)
    (dest/'pages.json').write_text(json.dumps(config,indent=2))
    return rows


SIDE = (292.5,292.5,288.,210.)


def observation_depth(image,eye,rot,near,upper,marks):
    """An independent laser z buffer for a rectified side-camera chart."""
    import cv2
    from . import pix_fit_strata_far as far
    if image.shape!=(840,1152,3) or image.dtype!=np.uint8:
        raise ValueError('expected a rectified calibrated view')
    gray = cv2.cvtColor(cv2.resize(image,(576,420),interpolation=cv2.INTER_AREA),cv2.COLOR_RGB2GRAY)
    intensity = cv2.GaussianBlur(gray,(5,5),1.15).astype('f')
    def project(x):
        return far._zbuffer(x,eye,rot,intensity.shape,SIDE)
    above = near[:,8]>.13
    floor = cv2.erode(project(near[~above,:3]),np.ones((11,11),'u1'))
    lower = far._support(project(near[above,:3]),intensity,6,2)
    middle = far._support(project(upper),intensity,10,2)
    distant = far._support(project(marks),intensity,13,3)
    z,kind,q = far._merge(lower,middle,distant)
    z[(floor<z+.15)|(z<1.75)] = 0.
    local = cv2.medianBlur(z,5)
    accept = (abs(z-local)<.12*z+.12)&(z>0.)
    z[accept] = local[accept]
    band = np.where(z<=0,-1,(z>=45.).astype('i1')).astype('i1')
    return z,band,q.astype('f')/255.


def transfer_support(z,kind,eye,rot,road,tree,*,local=True):
    """Protect the lower road envelope and reject grazing depth folds.

    Displaced side-camera textures are particularly unreliable on the two
    sides of a thin roadside barrier. Keep the existing road and front-facing
    texture there. Interpolate bank across a measured 3D road cross section.
    """
    import cv2
    gain = np.ones_like(z)
    y,x = np.nonzero(kind==0)
    if not len(x):
        return gain
    fx,fy,cx,cy = SIDE
    rays = np.column_stack(((x+.5-cx)/fx,(y+.5-cy)/fy,np.ones(len(x))))
    xyz = (rays*z[y,x,None])@rot+eye
    dist,nearest = tree.query(xyz,distance_upper_bound=13.)
    near = np.isfinite(dist)
    a,b = road[nearest[near]].transpose(1,0,2)
    delta = b-a
    u = np.einsum('ij,ij->i',xyz[near]-a,delta)/np.maximum(1.e-6,(delta*delta).sum(1))
    height = xyz[near,2]-a[:,2]-delta[:,2]*u.clip(-.3,1.3)
    gain[y[near],x[near]] = np.clip((height-1.38)/.64,0.,1.)
    # Very close inferred surfaces have little independent viewing support.
    # Measure local relative depth slope only within the same depth band.
    w = (kind==0).astype('f')
    smooth = lambda a:cv2.GaussianBlur(a,(7,7),1.5)
    log_z = np.log(z.clip(1.))
    local_z = smooth(log_z*w)/smooth(w).clip(.01)
    dy,dx = np.gradient(local_z)
    slope = np.hypot(dx,dy)*fx
    angle = np.clip((10.-slope)/6.,0.,1.)
    q = smooth((gain*angle)*w)/smooth(w).clip(.01)
    guard = q[y,x]*np.clip((z[y,x]-2.)/1.8,0.,1.)
    if local:
        # A screen-space slope on distant rock or foliage is not evidence
        # of a road barrier. Restrict the veto to its low roadside envelope.
        inside = np.zeros(len(x),'f')
        inside[near] = np.clip((2.1-height)/.6,0.,1.)
        gain[y,x] *= 1.-inside*(1.-guard)
    else:
        gain[y,x] *= guard
    return gain


def exposure_weight(gain,source,reference):
    """Re-admit low roadside textures only where the frozen field agrees in exposure.

    Both inputs are rendered or sampled at the production pose. Compare at
    the scale of the underlying geometry, leaving individual texels untouched.
    """
    import cv2
    if (source.shape!=gain.shape+(3,) or reference.shape!=source.shape
            or reference.dtype!=np.uint8 or not np.isfinite(source).all()):
        raise ValueError('invalid production radiance')
    def low(rgb):
        return cv2.GaussianBlur(rgb.astype('f'),(9,9),1.7)
    err = np.max(np.abs(low(source)-low(reference)),axis=-1)
    confidence = np.clip((42.-err)/25.,0.,1.)
    return np.maximum(gain,confidence*confidence*(3.-2.*confidence))


def measured_page(i,neighbours,depths,photos,deny,eye,rot,*,road_support=None,local=True,radiance=None):
    """Reject dynamic disagreement and limit each source to a calibrated, visible surface."""
    import cv2
    z,kind,confidence = depths[i]
    rgb = photos[i]
    ref = cv2.resize(rgb,z.shape[::-1],interpolation=cv2.INTER_AREA).astype('f')
    low = cv2.GaussianBlur(ref,(11,11),2.)
    support = np.zeros_like(z)
    for j in neighbours:
        xy,pz = _project(z,eye[i],rot[i],eye[j],rot[j],kind==2,SIDE)
        ok = _agree(z,kind,*depths[j][:2],xy,pz)
        coords = xy*2.+.5
        foreign = cv2.remap(deny[j].astype('u1'),coords,None,cv2.INTER_NEAREST)
        other = cv2.remap(photos[j],coords,None,cv2.INTER_LINEAR).astype('f')
        diff = abs(cv2.GaussianBlur(other,(11,11),2.)-low).mean(2)
        support += ok*(foreign==0)*np.clip((50.-diff)/30.,0.,1.)
    # Avoid painting an unobserved moving foreground onto a measured wall.
    trusted = cv2.GaussianBlur(support,(9,9),2.)>.18
    trusted &= cv2.resize(deny[i].astype('u1'),z.shape[::-1],interpolation=cv2.INTER_NEAREST)==0
    kind = np.where(trusted,kind,-1)
    corrected = np.clip(rgb.astype('f')*1.12-.12*cv2.GaussianBlur(rgb,(7,7),1.1),0,255).astype('u1')
    gain = 1. if road_support is None else transfer_support(z,depths[i][1],eye[i],rot[i],*road_support,local=local)
    if radiance is not None:
        if road_support is None:
            raise ValueError('missing road support for exposure check')
        gain = exposure_weight(gain,ref,radiance[i])
    return [_page(z,kind,confidence,k,support,eye[i],rot[i],corrected,
                  .86 if k else .86*gain,2,SIDE) for k in (1,0)]


def backdrop_consensus(axes,origin,eye,rot,layers,guide):
    """Fill direction-only ridges on a 900 m visual proxy, occluded by finite geometry.

    Each ray must be supported by several independent camera centres. The
    inferred range never enters navigation or collision geometry. Measured
    silhouettes veto a conflicting distant proposal.
    """
    import cv2
    from .pix_fit_strata_far import _dome_mesh
    if (len(eye)!=16 or rot.shape!=(16,3,3) or layers.shape!=(16,600,960)
            or guide.shape!=(16,1200,1920,3) or guide.dtype!=np.uint8):
        raise ValueError('expected one production sweep')
    left,top,density,(h,w) = axes
    vertices,faces = _dome_mesh(origin,axes)
    rgba = np.zeros((h,w,4),'u1')
    fx,fy,cx,cy = LENS
    for start in range(0,h,144):
        part = slice(start,min(start+144,h))
        y,x = np.mgrid[part,0:w].astype('f')
        yaw,elevation = left-(x+.5)/density,top-(y+.5)/density
        ray = np.stack([np.cos(yaw)*np.cos(elevation),np.sin(yaw)*np.cos(elevation),
                        np.sin(elevation)],axis=-1)
        acc = np.zeros(x.shape+(3,),'f')
        marks = np.zeros(x.shape+(3,),'f')
        hi = np.zeros_like(acc)
        best = np.zeros_like(x)
        for i,(camera,r) in enumerate(zip(eye,rot)):
            p = (ray*900.+(origin-camera))@r.T
            uv = p[:,:,:2]*(fx/p[:,:,2].clip(.1))[:,:,None]+np.array([cx-.5,cy-.5],'f')
            ok = (p[:,:,2]>100)&(uv[:,:,0]>3)&(uv[:,:,0]<956)&(uv[:,:,1]>3)&(uv[:,:,1]<596)
            tag = cv2.remap(layers[i],uv,None,cv2.INTER_NEAREST)
            use = (tag==5)&ok
            marks[:,:,0] += use
            marks[:,:,1] += ok&(tag>0)&(tag<4)
            marks[:,:,2] += ok&(tag==4)
            if not use.any():
                continue
            rgb = cv2.remap(guide[i],uv*2+.5,None,cv2.INTER_LINEAR)
            rgb = rgb.astype('f')
            acc += rgb*use[:,:,None]
            quality = np.where(use,p[:,:,2]-.5*abs(i-7.5),0.)
            new = quality>best
            hi[new] = rgb[new]
            best[new] = quality[new]
        n,block,sky = marks.transpose(2,0,1)
        mean = acc/n.clip(1.)[:,:,None]
        residual = (hi-mean).clip(-16.,16.)
        weight = np.clip((n-1.)*.4,0.,1.)*np.clip((n-block*1.4-sky*.4)/n.clip(1.),0.,1.)
        rgba[part,:,:3] = np.rint((mean+.42*residual).clip(0,255)).astype('u1')
        rgba[part,:,3] = np.rint(255.*weight).astype('u1')
    mask = rgba[:,:,3].astype('f')/255.
    if (mask>.65).sum()<800:
        return None
    # Extend edge colours into transparent texels before mip generation.
    norm = cv2.GaussianBlur(mask,(19,19),4.)
    color = rgba[:,:,:3].astype('f')
    fringe = cv2.GaussianBlur(color*mask[:,:,None],(19,19),4.)/norm.clip(.001)[:,:,None]
    rgba[:,:,:3] = np.rint(np.where((mask>.55)[:,:,None],color,fringe).clip(0,255)).astype('u1')
    rgba[:,:,3] = np.rint(255.*np.minimum(norm,mask)).astype('u1')
    return vertices,faces,rgba
