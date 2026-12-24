"""Separate finite and directional visual support for the four TM99 production clips.

The layer is a visibility input for an offline world-space texture fit. Nominal
angular carriers can never be interpreted as measured coordinates. Neither a
camera driver nor a localisation map uses these data.
"""
from concurrent.futures import ThreadPoolExecutor
import hashlib
import json
import numpy as np

from .pix_fit_multiview import LENS
from .pix_fit_distill import portions


UNKNOWN, LOWER, UPPER, LANDMARK, SKY, BACKDROP = range(6)
TRAINING = '76bd6d2a736134541491596ff6610646b400d889df85d903d9b55ffdaaaf332e'
SOURCES = {
    'poses.npz':'6841093033105cf22cebe3a6f35966379557edea994b7fea0c4c5dff7c85e3aa',
    'sync.npy':'6083ae8e55ba497b2d69cbf8976c3fd3ee4ccf6d62a98223958025d89a190a7f',
    'geometry.npz':'5590fcec3458c48c3f584f2a81380fb8bb0acab6ef5ce23cd75c7d35bce37c54',
    'direction.npy':'05c1ee1873682075d2727b29f6a0bfa62a1fc52401e8a27e6b2e0a93b16b05b7',
    'survey.npy':'98379b2b2aab967e32582fe7a6bd1e176d49c94c6522ce379cbaa98ce347e8d9',
    'upper.npy':'b4091d71872be207078f76ebf8fc0b97ca6a9c4f797e1087dc4d86a11556d2c3',
}


def _sha(path):
    h = hashlib.sha256()
    with path.open('rb') as f:
        for part in iter(lambda: f.read(4<<20), b''):
            h.update(part)
    return h.hexdigest()


def _clip_ids(all_ids, published):
    train,_ = portions(all_ids)
    ids = all_ids[train]
    if (hashlib.sha256(ids.astype('<i8')).hexdigest()!=TRAINING
            or not np.array_equal(ids,published)):
        raise ValueError('invalid set or order of production cameras')
    return ids


def _zbuffer(points, eye, rotation, shape, lens=LENS, *, angular=False):
    """Coordinates at pixel edges. Depth is camera Z, including for oblique rays."""
    h,w = shape
    fx,fy,cx,cy = lens
    out = np.full((h,w),np.inf,'f')
    if len(points):
        vec = points if angular else points-eye
        x,y,z = (vec@rotation.T).T
        v = np.floor(fy*y/z.clip(.2)+cy).astype('i')
        u = np.floor(fx*x/z.clip(.2)+cx).astype('i')
        ok = (z>.2)&(u>=0)&(u<w)&(v>=0)&(v<h)
        np.minimum.at(out,(v[ok],u[ok]),z[ok])
    return out


def _support(z, intensity, limit, radius):
    """Extend nearby samples only across like colours, decaying with distance.

    Nearest-depth competition inside the beam precedes interpolation. Distinct
    depth modes never average to a fictitious surface between two objects.
    """
    import cv2 as cv
    valid = np.isfinite(z)
    d = np.zeros_like(z)
    if not valid.any():
        return d,d
    # Round beam footprint. Preserve nearer valid blockers on silhouettes.
    zz = cv.erode(z,cv.getStructuringElement(cv.MORPH_ELLIPSE,(2*radius+1,)*2),
                  borderType=cv.BORDER_REPLICATE)
    dist,labels = cv.distanceTransformWithLabels((~valid).astype('u1'),cv.DIST_L2,5,
                                                  labelType=cv.DIST_LABEL_PIXEL)
    j = np.empty(valid.sum()+1,'i')
    j[labels[valid]] = np.flatnonzero(valid)
    p = j[labels]
    nearest = z.ravel()[p]
    err = abs(intensity.ravel()[p]-intensity)
    inside = np.isfinite(zz)&(zz<=z[valid].max())
    good = inside|((dist<=limit)&(err<42.))
    out = np.where(inside,zz,nearest)
    q = np.where(inside,1.-.06*dist,np.exp(-dist/limit)*(1.-err/52.).clip(.1,1.))
    return np.where(good,out,0.).astype('f'),np.where(good,q,0.).astype('f')


def _merge(near, upper, far):
    """Survey surfaces override ambiguous optical matches within the depth slack."""
    z = np.zeros_like(near[0])
    layer = np.zeros(z.shape,'u1')
    conf = np.zeros_like(z)
    for code,(depth,q),gain in ((LOWER,near,252.),(UPPER,upper,232.),(LANDMARK,far,203.)):
        active = (depth>0)&(q>0)
        if code==LANDMARK:
            active &= (z==0)|(z>depth+np.maximum(1.,.04*depth))
        else:
            active &= (z==0)|(depth<z)
        z[active] = depth[active]
        layer[active] = code
        conf[active] = q[active]*gain
    return z,layer,conf.astype('u1')


def _rays(shape, lens=LENS):
    h,w = shape
    fx,fy,cx,cy = lens
    y,x = np.indices((h,w),dtype='f')
    return np.stack([(x+.5-cx)/fx,(y+.5-cy)/fy,np.ones_like(x)],axis=-1)


def _sphere(rays, offset, radius):
    """Positive intersection with a single clip-fixed, distant visual shell."""
    a = (rays*rays).sum(-1)
    b = rays@offset
    c = float(offset@offset)-radius**2
    if not c<0 or not radius>0 or (a<=0).any():
        raise ValueError('camera must be within the carrier')
    return (np.sqrt(b*b-a*c)-b)/a


def _background(z, layer, confidence, guide, angular, rays, eye, rot, origin):
    """Flat white connected regions are sky candidates, never metric surfaces.

    Preserve an explicit unknown class for rays without angular support.
    The shell for unmatched silhouettes is visual only and uses low confidence.
    """
    import cv2 as cv
    empty = layer==UNKNOWN
    bright = guide.min(2)>202
    support = cv.dilate(np.isfinite(angular).astype('u1'),np.ones((33,33),'u1')).astype(bool)
    height = rays@rot[:,2]
    sky = bright&empty&(height>-.11)
    count,labels = cv.connectedComponents(sky.astype('u1'))
    surface = np.bincount(labels.ravel(),minlength=count)
    accepted = np.bincount(labels[support],minlength=count)>0
    accepted[np.unique(labels[0])] = True
    sky &= (surface[labels]>50)&accepted[labels]
    z[sky] = np.inf
    layer[sky] = SKY
    confidence[sky] = np.where(support[sky],92,48)
    possible = empty&~sky&support&~bright&(height>-.11)
    carrier = _sphere(rays,(eye-origin)@rot.T,900.)
    z[possible] = carrier[possible]
    layer[possible] = BACKDROP
    confidence[possible] = 58


def _local(cloud, centre, radius):
    return cloud[(abs(cloud[:,0]-centre[0])<radius)&(abs(cloud[:,1]-centre[1])<radius)
                 &(abs(cloud[:,2]-centre[2])<radius)]


def _build_clip(poses, images, survey, upper, finite, angular):
    import cv2 as cv
    eyes,rots = poses
    origin = eyes.mean(axis=0)
    low = _local(survey,origin,96.)
    high = _local(upper,origin,250.)
    marks = _local(finite,origin,245.)
    unknown = _local(angular,origin,41.)
    rays = _rays((600,960))
    def one(i):
        image,eye,r = images[i],eyes[i],rots[i]
        lum = cv.GaussianBlur(cv.cvtColor(image,cv.COLOR_RGB2GRAY),(5,5),1.2).astype('f')
        def raster(points,limit,radius):
            z0 = _zbuffer(points,eye,r,lum.shape)
            return _support(z0,lum,limit,radius)
        z,l,q = _merge(raster(low,9,2),raster(high,12,2),raster(marks,7,2))
        nearby = unknown[np.linalg.norm(unknown[:,:3]-eye,axis=1)<14,4:7]
        angle = _zbuffer(nearby,eye,r,lum.shape,angular=True)
        _background(z,l,q,image,angle,rays,eye,r,origin)
        return z,l,q
    with ThreadPoolExecutor(4) as pool:
        return [np.stack(a) for a in zip(*pool.map(one,range(len(eyes))))]


def calculate(inputs, output):
    """Require the declared calibrated production geometry, never held photos."""
    import cv2 as cv
    cv.setNumThreads(1)
    source = {p.name:p for p in inputs}
    if (set(source)!=(set(SOURCES)|{'frames.npy','sync.json'})
            or any(_sha(source[k])!=v for k,v in SOURCES.items())):
        raise ValueError('expected calibrated, production-only inputs')
    frames = _clip_ids(np.load(source['frames.npy']),json.loads(source['sync.json'].read_text())['frames'])
    with np.load(source['poses.npz']) as poses:
        eyes,rots = poses['eye'][frames].astype('f'),poses['rot'][frames].astype('f')
    with np.load(source['geometry.npz']) as geometry:
        marks = geometry['xyz'][geometry['strict']].astype('f')
    guide = np.load(source['sync.npy'],'r')
    survey = np.load(source['survey.npy'],'r')[:,:3]
    upper = np.load(source['upper.npy'],'r')[:,:3]
    angular = np.load(source['direction.npy'],'r')
    output.mkdir(parents=True,exist_ok=True)
    files = {}
    for key,dtype in (('depth','<f4'),('layer','u1'),('confidence','u1')):
        files[key] = np.lib.format.open_memmap(output/(key+'.part.npy'),mode='w+',dtype=dtype,
                                              shape=(64,600,960))
    stats = []
    for k in range(4):
        sl = slice(k*16,k*16+16)
        values = _build_clip((eyes[sl],rots[sl]),guide[sl],survey,upper,marks,angular)
        for f,data in zip(files.values(),values):
            f[sl] = data
        n = np.bincount(values[1].ravel(),minlength=6).tolist()
        stats.append(n)
        print(k,n,flush=True)
    for k,f in files.items():
        f.flush()
        (output/(k+'.part.npy')).replace(output/(k+'.npy'))
    np.save(output/'rgb.npy',guide)
    np.save(output/'frames.npy',frames)
    meta=dict(inputs=SOURCES,frames=frames.tolist(),counts=stats,
              classes=['unknown','lower survey','upper survey','finite optical','sky candidate','directional proxy'],
              shell_radius_m=900.,sky_depth='inf',unknown_depth=0.,units='camera z, metres')
    (output/'layers.json').write_text(json.dumps(meta,indent=2))


def _chart(rays, rot, theta, sky_map, sky_size):
    """Project a subset of camera rays onto a clip-fixed angular chart."""
    b = rays@rot
    b /= np.linalg.norm(b,axis=1,keepdims=True)
    h,w = sky_size
    azimuth = (np.arctan2(b[:,1],b[:,0])-theta+np.pi)%(2*np.pi)-np.pi
    x = np.floor(w/2+sky_map*azimuth).astype('i')
    y = np.floor(sky_map*(.51-np.arcsin(b[:,2].clip(-1,1)))).astype('i')
    ok = (x>=0)&(x<w)&(y>=0)&(y<h)
    return ok, x[ok]+w*y[ok]


def _angular_fit(clip, origin, eye, rot, raw, rgb, layers, depth, confidence):
    """Vote for a common distant texture in world angles, keeping the sky separate."""
    import cv2 as cv
    px = 640.
    h,w = 430,4032
    theta = np.arctan2(rot[:,2,1].sum(),rot[:,2,0].sum())
    rays = _rays(raw.shape[1:3])
    views = []
    for k in range(len(raw)):
        unknown = (layers[k]==UNKNOWN)|(layers[k]>=SKY)
        y,x = np.nonzero(unknown[:316])
        ok,idx = _chart(rays[y,x],rot[k],theta,px,(h,w))
        y,x = y[ok],x[ok]
        lum = cv.cvtColor(raw[k],cv.COLOR_RGB2GRAY).astype('f')
        high = abs(lum-cv.GaussianBlur(lum,(0,0),2.))
        activity = cv.boxFilter(high,-1,(15,15))[y,x]
        # One vote per source and angular texel. Duplicate screen addresses
        # would otherwise double-count a single view near the lens margin.
        _,owner = np.unique(idx,return_index=True)
        views.append((idx,y,x,activity,owner))
    alpha = np.zeros_like(layers)
    ids = np.concatenate([v[a] for v,_,_,_,a in views])
    if not len(ids):
        return alpha
    addr,unique = np.unique(ids,return_inverse=True)
    def values(arr):
        return np.concatenate([arr[k,y[a],x[a]] for k,(_,y,x,_,a) in enumerate(views)])
    colour = values(rgb)
    source = values(raw)
    energy = np.concatenate([hf[a] for _,_,_,hf,a in views])
    labels = values(layers)
    def total(weight):
        return np.bincount(unique,weight,minlength=len(addr)).astype('f')
    def chart(data):
        a = np.zeros((h,w),'f')
        a.ravel()[addr] = data
        return a
    count = total(None)
    source_gray = source.mean(1)
    mean = total(source_gray)/count
    dev = np.sqrt((total(source_gray**2)/count-mean**2).clip(0))
    white = (source.min(1)>204)|(colour.min(1)>211)
    flat = (energy<1.25)&(source.min(1)>95)
    strong = (count>=2)&(total(white)/count>.65)
    bright = chart(strong)>0
    # Fill only smooth, unsupported areas connected to observed overcast sky.
    # Direction-only hill silhouettes have priority, even on a very hazy day.
    proxy = total(labels==BACKDROP)>0
    plateau = (count>=3)&(total(flat)/count>.55)&(mean>120)&~proxy
    mask = chart(strong|plateau).astype('u1')
    mask = cv.morphologyEx(mask,cv.MORPH_CLOSE,np.ones((7,7),'u1'))
    n,regions = cv.connectedComponents(mask)
    votes = np.bincount(regions[bright],minlength=n)
    votes[0] = 0
    sky = (votes[regions]>=580)&(chart((count>=2)&~proxy)>0)
    # Pick a medoid among agreeing non-sky proposals for hazy ridgelines.
    ridge = (count>=3)&(mean<190)&(dev<18)&proxy
    eligible = chart(ridge)>0
    finite = cv.morphologyEx(eligible.astype('u1'),cv.MORPH_CLOSE,np.ones((9,9),'u1'))
    finite = (finite>0)&(chart((count>=2)&(mean<192)&(dev<22))>0)&~sky
    tex = np.zeros((h,w,3),'u1')
    sel = np.lexsort((abs(source_gray-mean[unique]),unique))
    take = sel[np.r_[True,np.diff(unique[sel])!=0]]
    tex.reshape(-1,3)[addr] = colour[take]
    if sky.any():
        tex[sky] = np.median(colour[white&strong[unique]],axis=0)
    np.savez_compressed(clip,theta=theta,density=px,origin=origin,addr=addr,
                        count=count.astype('u1'),sky=sky.ravel()[addr],
                        finite=finite.ravel()[addr],colour=tex.reshape(-1,3)[addr])
    for k,(idx,y,x,texture,_) in enumerate(views):
        pixel = tex.reshape(-1,3)[idx]
        src = rgb[k,y,x]
        cls = layers[k,y,x]
        unlit = (src.min(1)<88)
        sky_here = (sky.ravel()[idx]&(cls!=BACKDROP)&~unlit
                    &(raw[k,y,x].min(1)>100)&(texture<2.6))
        hill_here = finite.ravel()[idx]&(cls!=SKY)&(abs(src.astype('f')-pixel).mean(1)<26.)
        light = np.zeros((600,960),'u1')
        light[y[sky_here],x[sky_here]] = 1
        border = cv.distanceTransform(light,cv.DIST_L2,5)[y,x]
        # Feathers apply within the angular patch only. No measured sample
        # gets a different depth, opacity, colour or label.
        taper = (border/19.).clip(0.,1.)
        change = sky_here*taper*((3.5-texture)/2.2).clip(0.,1.)
        gain = np.maximum(change,hill_here*.53)
        alpha[k,y,x] = np.round(255.*gain).astype('u1')
        sel = gain>0.
        rgb[k,y[sel],x[sel]] = pixel[sel]
        add = sky_here&(cls==UNKNOWN)
        depth[k,y[add],x[add]] = np.inf
        layers[k,y[add],x[add]] = SKY
        confidence[k,y[add],x[add]] = 49
        add = hill_here&(cls==UNKNOWN)
        radius = _sphere(rays[y[add],x[add]],(eye[k]-origin)@rot[k].T,900.)
        depth[k,y[add],x[add]] = radius
        layers[k,y[add],x[add]] = BACKDROP
        confidence[k,y[add],x[add]] = 43
    return alpha


def angular_fit(source, production, track, output):
    """Produce a visibility-preserving texture amendment for the world renderer."""
    if (_sha(track)!=SOURCES['poses.npz'] or _sha(source/'rgb.npy')!=SOURCES['sync.npy']
            or _sha(production/'drive.npy')!='2689142e8d60c56e794daaa7462b8cee6ea88c9769745a61c5ed3b209b561f73'):
        raise ValueError('invalid clip sources')
    all_ids = np.load(production/'frames.npy')
    ids = _clip_ids(all_ids,np.load(source/'frames.npy'))
    train,_ = portions(all_ids)
    raw = np.load(production/'drive.npy','r')[train]
    with np.load(track) as poses:
        eye = poses['eye'][ids].astype('f')
        rot = poses['rot'][ids].astype('f')
    files = {k:np.load(source/(k+'.npy')) for k in ('rgb','layer','depth','confidence','frames')}
    output.mkdir(parents=True,exist_ok=False)
    alpha = []
    for k in range(4):
        sl = slice(16*k,16*k+16)
        vals = [files[name][sl] for name in ('rgb','layer','depth','confidence')]
        a = _angular_fit(output/f'chart-{k}.npz',eye[sl].mean(0),eye[sl],rot[sl],raw[sl],*vals)
        alpha.append(a)
        print('chart',k,int((a>0).sum()),flush=True)
    for k,data in files.items():
        np.save(output/(k+'.npy'),data)
    np.save(output/'alpha.partial.npy',np.concatenate(alpha))
    (output/'alpha.partial.npy').replace(output/'alpha.npy')


def _dome_axes(rot, density=640., padding=.18):
    """One continuous panorama across the yaw wrap. Right is clockwise around +Z."""
    centre = np.arctan2(rot[:,2,1].sum(),rot[:,2,0].sum())
    rays = _rays((600,960))
    sample = rays[np.ix_([0,300,599],[0,475,959])].reshape(-1,3)
    v = (sample@rot).reshape(-1,3)
    az = (centre-np.arctan2(v[:,1],v[:,0])+np.pi)%(2*np.pi)-np.pi
    el = np.arctan2(v[:,2],np.hypot(v[:,0],v[:,1]))
    if np.ptp(az)+2*padding>np.pi*1.8:
        raise ValueError('split a wider azimuth chart')
    w = int(np.ceil((np.ptp(az)+2*padding)*density))
    h = int(np.ceil((np.ptp(el)+2*padding)*density))
    return float(centre-az.min()+padding),float(el.max()+padding),density,(h,w)


def _dome_mesh(origin, axes, pitch=8):
    left,top,density,(h,w) = axes
    y,x = np.meshgrid(np.r_[np.arange(0,h,pitch),h],np.r_[np.arange(0,w,pitch),w],indexing='ij')
    yaw,el = left-x/density,top-y/density
    v = np.stack((np.cos(yaw)*np.cos(el),np.sin(yaw)*np.cos(el),np.sin(el)),axis=-1)
    verts = np.concatenate([origin+900.*v,np.stack([x/w,y/h],axis=-1)],axis=-1)
    a = np.arange(x.size,dtype='u4').reshape(x.shape)[:-1,:-1].ravel()
    b = a+x.shape[1]
    faces = np.column_stack((a,b,a+1,a+1,b,b+1)).reshape(-1,3)
    return np.ascontiguousarray(verts.reshape(-1,5),'<f4'),np.ascontiguousarray(faces,'<u4')


def _dome_lookup(v,axes):
    left,top,density,(_,w) = axes
    mid = .5*w/density
    azimuth = (left-mid-np.arctan2(v[...,1],v[...,0])+np.pi)%(2*np.pi)-np.pi+mid
    el = np.arctan2(v[...,2],np.hypot(v[...,0],v[...,1]))
    return np.stack((azimuth*density-.5,(top-el)*density-.5),axis=-1).astype('f')


def _dome_texture(rot, guide, layers, axes):
    """Estimate angular sky opacity with an open upper boundary and foreground veto."""
    import cv2 as cv
    _,_,density,(h,w) = axes
    rays = _rays((600,960))[:344]
    accum = np.zeros((4,h*w),'f')
    colours = []
    for r,im,labels in zip(rot,guide,layers):
        uv = np.rint(_dome_lookup(rays@r,axes)).astype('i')
        if (uv<0).any() or (uv[:,:,0]>=w).any() or (uv[:,:,1]>=h).any():
            raise ValueError('projected direction outside the sky chart')
        idx = (uv[:,:,1]*w+uv[:,:,0]).ravel()
        lab = labels[:len(rays)].ravel()
        pix = im[:len(rays)].reshape(-1,3)
        # At most one vote per camera and angular cell, including blockers.
        ids,k = np.unique(idx,return_index=True)
        lab,pix = lab[k],pix[k]
        clear = lab==SKY
        obstacle = ((lab>0)&(lab!=SKY))
        hill = (lab==LANDMARK)|(lab==BACKDROP)
        accum[0,ids] += 1.
        accum[1,ids] += clear
        accum[2,ids] += obstacle
        accum[3,ids] += hill
        colours.append(pix[clear&(pix.min(1)>220)])
    samples = np.concatenate(colours)
    if len(samples)<128:
        raise ValueError('insufficient supported sky colours')
    sky = np.median(samples,axis=0)
    maps = accum.reshape(4,h,w)
    # Continue the top row of observed sky beyond the whole view frustum,
    # before smoothing. No camera-edge taper can leak into a production pose.
    blur = lambda a,sigma: cv.GaussianBlur(a,(0,0),sigma)
    area,clear,solid,hill = [blur(m,2.3) for m in maps]
    seen = area>.25
    norm = area.clip(.25)
    clear = clear/norm
    solid = solid/norm
    hill = hill/norm
    col = np.arange(w)
    first = seen.argmax(axis=0)
    valid = seen.any(axis=0)
    seed = np.stack([clear[(first+d).clip(0,h-1),col] for d in (3,7,11,15)]).mean(0)
    top = (np.arange(h)[:,None]<first[None,:])&valid
    clear = np.where(top,seed[None,:],clear)
    solid[top] = 0.
    hill[top] = 0.
    # Soft angular feathering independent of camera crop and raster size.
    broad = blur(clear,12.)
    near = blur(clear,5.)
    mix = .64*broad+.36*near
    alpha = np.minimum(1.,1.18*mix)*np.clip(1.-blur(solid,5.)*.78,0.,1.)
    alpha *= np.clip(1.-blur(hill,3.)*2.,0.,1.)
    alpha = blur(alpha,2.)
    edge = np.minimum(np.minimum(col,w-1-col),np.minimum(np.arange(h),np.arange(h)[::-1])[:,None])
    alpha *= np.clip(edge/42.,0.,1.)
    # A slight overcast-to-horizon falloff, estimated from the source median.
    elevation = axes[1]-np.arange(h)/density
    colour = np.clip(sky[None,:]+(elevation[:,None]-.12)*6.,0,255)
    rgba = np.zeros((h,w,4),'u1')
    rgba[:,:,:3] = np.rint(colour[:,None,:]).astype('u1')
    rgba[:,:,3] = np.rint(255.*alpha).astype('u1')
    return rgba


def dome(revised,track,output,order=(1,3,0,2)):
    """Build independent K=2 world meshes. Never use test camera imagery."""
    if _sha(track)!=SOURCES['poses.npz']:
        raise ValueError('unrecognised camera inventory')
    frames = np.load(revised/'frames.npy')
    if frames.dtype.kind not in 'iu' or hashlib.sha256(frames.astype('<i8')).hexdigest()!=TRAINING:
        raise ValueError('nonproduction poses')
    rgb = np.load(revised/'rgb.npy','r')
    layers = np.load(revised/'layer.npy','r')
    with np.load(track) as p:
        eyes,rot = p['eye'][frames],p['rot'][frames]
    output.mkdir(exist_ok=True,parents=True)
    for k in order:
        sl = slice(16*k,16*k+16)
        origin = eyes[sl].mean(0).astype('f')
        axes = _dome_axes(rot[sl])
        verts,faces = _dome_mesh(origin,axes)
        rgba = _dome_texture(rot[sl].astype('f'),rgb[sl],layers[sl],axes)
        np.savez(output/f'{k}.part.npz',verts=verts,faces=faces,origin=origin,rgba=rgba)
        (output/f'{k}.part.npz').replace(output/f'{k}.npz')
        print('dome',k,rgba.shape,len(verts),len(faces),int((rgba[:,:,3]>0).sum()),flush=True)
