"""Reconcile direction-dependent appearance of the shared TM99 survey levels.

Only training images are projected, in world coordinates, during the bake.
No view-dependent frame filtering or changes to surveyed positions.
"""
from concurrent.futures import ThreadPoolExecutor
import gzip
import json
from pathlib import Path
import time

import cv2
import numpy as np

if __package__:
    from . import pix_fit_world as world
else:
    import pix_fit_world as world


def _pages(scene):
    info = json.loads((scene/'atlas.json').read_text())
    records = [r for r in info['fields'] if r['level'] in (1,2)]
    if not records or len({r['name'] for r in records})!=len(records):
        raise ValueError('missing or duplicate shared spatial pages')
    return records


def _load(scene, row):
    data = gzip.decompress(world._asset(scene/'tiles',row)[0])
    if len(data)!=row['n']*32:
        raise ValueError('unexpected primitive count')
    return np.frombuffer(data,'u1').reshape(-1,32)


def _training(visual, exclusion, stations, pitch=6.):
    with np.load(visual/'atlas.npz') as data:
        rows,poses,names = data['row'],data['poses'],data['names']
    s = np.load(stations)
    held = set(map(tuple,np.load(exclusion)))
    if (not held or len(rows)!=len(s) or len(poses)!=len(s) or
            held.intersection(map(tuple,rows[:,[0,5]]))):
        raise ValueError('invalid or reserved camera identities')
    # Select one exposure per travel interval and per physical imager.
    cells = np.floor(s/pitch).astype('i8')
    err = abs(s/pitch-cells-.5)
    order = np.argsort(err,kind='stable')
    _,ii = np.unique(np.column_stack([cells,rows[:,0]])[order],axis=0,return_index=True)
    ids = order[ii]
    frames = [np.load(visual/name,'r') for name in names]
    return rows,poses.astype('f'),frames,ids


def _catalog(scene,records,workers):
    """Compact broad phase in 4 m world cells, including neighbouring bends."""
    offsets = np.cumsum([0]+[r['n'] for r in records])
    raw = np.empty((offsets[-1],32),'u1')
    with ThreadPoolExecutor(workers) as pool:
        for j,data in enumerate(pool.map(lambda r:_load(scene,r),records)):
            raw[offsets[j]:offsets[j+1]]=data
    xyz = raw.view('<f4')[:,:3].copy()
    if not np.isfinite(xyz).all():
        raise ValueError('nonfinite shared geometry')
    coords = np.floor(xyz/4.).astype('i4')
    if coords.min() < -1024 or coords.max() >= 1024:
        raise ValueError('bad ENU cells')
    # Signed arithmetic fits the TM99 ENU box with 2048 x 2048 x 512 cells.
    key = coords[:,0]+2048*coords[:,1]+2048**2*coords[:,2]
    order = key.argsort(kind='stable').astype('i4')
    labels = key[order]
    split = np.r_[0,np.flatnonzero(labels[1:]!=labels[:-1])+1,len(labels)]
    center = (coords[order[split[:-1]]].astype('f')+.5)*4
    return raw, offsets, (xyz[order],order,split,center)


def _project(camera,catalog,image,near=2.2,far=58.):
    """Project one observation. Reject geometry behind the first depth surface."""
    xyz,order,split,center = catalog
    eye = camera[:3]
    axes = camera[3:12].reshape(3,3)
    x,y,z = ((center-eye)@axes.T).T
    # Sphere radius 3.47 m with sufficient angular padding for the side planes.
    candidate = np.flatnonzero((z>near-3.5)&(z<far+3.5)&
        (abs(x)<.99*z+5.)&(abs(y)<.73*z+4.5))
    if not len(candidate):
        return None
    widths = split[candidate+1]-split[candidate]
    loc = np.repeat(split[candidate]-np.cumsum(widths)+widths,widths)
    loc += np.arange(len(loc))
    view = xyz[loc]-eye
    x,y,z = (view@axes.T).T
    good = (z>1.)&(z<far)&(abs(x)<.97*z)&(abs(y)<.71*z)
    x,y,z = x[good],y[good],z[good]
    if not len(z):
        return None
    x /= z
    y /= z
    r2 = x*x+y*y
    g = np.ones_like(r2)
    for _ in range(4):
        t = r2*g*g
        g -= (g-1.-t*(camera[15]+t*camera[16]))/np.maximum(.15,1.-2.*r2*g*(camera[15]+2.*t*camera[16]))
    u,v = x*g*camera[12]+camera[13],y*g*camera[12]+camera[14]
    # Downsampled nearest-depth test plus a one-pixel guard around occluders.
    keep = (u>5)&(u<506)&(v>5)&(v<378)
    u,v,z = u[keep],v[keep],z[keep]
    k = (v.astype('i4')//3)*171+u.astype('i4')//3
    depth = np.full((128,171),1000.,'f')
    np.minimum.at(depth.ravel(),k,z)
    zmin = cv2.erode(depth,np.ones((3,3),'u1')).ravel()[k]
    ok = (z>near)&(z<=zmin+.45+.017*z)
    if not ok.any():
        return None
    u,v = u[ok],v[ok]
    indices = loc[good][keep][ok]
    delta = view[good][keep][ok]
    d = np.sqrt(np.einsum('ij,ij->i',delta,delta))
    direction = delta/d[:,None]
    # A finite angular footprint prevents aliasing of fine twigs and the sky.
    rgb = cv2.GaussianBlur(image,(5,5),1.12)
    sample = np.concatenate([cv2.remap(rgb,u[i:i+24000,None],v[i:i+24000,None],
                                       cv2.INTER_LINEAR)[:,0] for i in range(0,len(u),24000)])
    return order[indices],direction,sample,d


def measure(scene,visual,exclusion,stations,out,*,pitch=6.,workers=4):
    """Record finite-depth patch measurements; freeze the camera split first."""
    cv2.setNumThreads(1)
    out.mkdir(exist_ok=True,parents=True)
    records = _pages(scene)
    rows,poses,images,ids = _training(visual,exclusion,stations,pitch)
    # Stratify by capture stream and distance. Every eighth image is for
    # checking the calibrated materials only, never for fitting or selection.
    reserve = np.zeros(len(rows),bool)
    for j in range(len(images)):
        stream = ids[rows[ids,0]==j]
        reserve[stream[(j*3)%8::8]] = True
    root = out/'measurements'
    root.mkdir(exist_ok=False)
    np.savez(out/'source.npz',ids=ids,check=reserve[ids],cameras=rows[ids][:,[0,5]],
             pitch=pitch,sha=[r['sha'] for r in records])
    tic = time.monotonic()
    print('sources',len(ids),reserve[ids].sum(),flush=True)
    raw,offsets,catalog = _catalog(scene,records,workers)
    np.save(out/'shared.npy',raw)
    print('catalog',raw.shape,len(catalog[-1]),time.monotonic()-tic,flush=True)
    del raw
    def ray(i):
        cam,seq = rows[i,:2]
        return _project(poses[i],catalog,images[cam][seq])
    count = 0
    with ThreadPoolExecutor(workers) as pool:
        for j in range(0,len(ids),64):
            grp = ids[j:j+64]
            batch = list(pool.map(ray,grp))
            lengths = np.array([len(y[0]) if y is not None else 0 for y in batch])
            hits = int(lengths.sum())
            count += hits
            if hits:
                idx,d,rgb,z = [np.concatenate([q[k] for q in batch if q is not None]) for k in range(4)]
                np.savez(root/f'{j:05d}.npz',i=idx,d=np.rint(d*127).astype('i1'),rgb=rgb,
                         r=np.rint(4.*z).clip(0,255).astype('u1'),cam=np.repeat(grp,lengths).astype('i4'))
            if j%256==0:
                print('measured',j+len(grp),count,round(time.monotonic()-tic,2),flush=True)
    print('done',count,round(time.monotonic()-tic,2),flush=True)
    (out/'measured.json').write_text(json.dumps(dict(count=count)))


def aggregate(out):
    """Accumulate only the fitting subset; keep audit images out of every sum."""
    with np.load(out/'source.npz') as s:
        ids = s['ids']
        reserved = np.zeros(int(ids.max())+1,bool)
        reserved[ids[s['check']]] = True
    n = len(np.load(out/'shared.npy','r'))
    # Effective count, brightness scatter, colour and incidence direction.
    m = np.zeros((n,10),'f')
    total,used = 0,0
    paths = sorted((out/'measurements').glob('*.npz'))
    for j,path in enumerate(paths):
        with np.load(path) as g:
            use = ~reserved[g['cam']]
            i = g['i'][use]
            rgb = g['rgb'][use].astype('f')
            direction = g['d'][use].astype('f')/127.
            r = g['r'][use].astype('f')*.25
        w = 1./(1.+(r/28.)**2)
        samples = np.column_stack([np.ones_like(w),w,w*w,
                     np.einsum('ij,ij->i',rgb,rgb)*w/3.,
                     rgb*w[:,None],direction*w[:,None]])
        np.add.at(m,i,samples)
        total += len(use)
        used += len(i)
        if j%20==0:
            print('accumulated',j,total,used,flush=True)
    if total!=json.loads((out/'measured.json').read_text())['count']:
        raise ValueError('incomplete radiance survey')
    np.save(out/'moments.npy',m)
    print('supported',np.sum(m[:,0]>0),np.sum(m[:,0]>=2),used,total-used,flush=True)


def _shade(raw,direction):
    dc = raw[:,20:23].astype('f')
    sh = (raw[:,23:].reshape(-1,3,3).astype('f')-128.)*(255./700.)
    return (dc+np.einsum('ijk,ik->ij',sh,direction)).clip(0.,255.)


def reconcile(raw,m):
    """Regularize unsupported incidence while preserving true texture and geometry.

    Anchor each lobe to its measured mean viewing direction. A single shot,
    a repeated bearing or strong disagreement leaves the lobe untouched.
    Positions, axes and sizes are always identical to the survey.
    """
    if (raw.ndim!=2 or raw.shape[1]!=32 or raw.dtype!=np.uint8 or m.shape!=(len(raw),10)
            or not np.isfinite(m).all() or (m[:,:3]<0).any()):
        raise ValueError('invalid shared radiance samples')
    result = raw.copy()
    active = np.flatnonzero((m[:,0]>=2)&(m[:,1]>.6))
    if not len(active):
        return result
    values = m[active]
    a = raw[active]
    w = values[:,1]
    effective = np.square(w)/np.maximum(1.e-6,values[:,2])
    color = values[:,4:7]/w[:,None]
    scatter = np.maximum(0.,values[:,3]/w-np.einsum('ij,ij->i',color,color)/3.)
    axis = values[:,7:10]/w[:,None]
    spread = np.maximum(0.,1.-np.einsum('ij,ij->i',axis,axis))
    # The quantized rays have a small unit-length error. Reject near-duplicates.
    conf = (np.clip((effective-1.5)/1.5,0.,1.)*
            np.clip((spread-.012)/.042,0.,1.)*
            np.clip((48.**2-scatter)/(48.**2-16.**2),0.,1.))
    old = a[:,20:23].astype('f')
    sh = (a[:,23:].astype('f').reshape(-1,3,3)-128.)*(255./700.)
    angular = np.einsum('ijk,ik->ij',sh,axis)
    error = color-(old+angular)
    disagreement = np.abs(error).mean(1)
    # Large colour discrepancies can be foreground occlusion. Taper
    # amplitude rather than projecting those foreground pixels into space.
    trust = conf*np.clip((100.-disagreement)/60.,0.,1.)
    shrink = .76*trust
    delta = shrink[:,None]*angular+.74*trust[:,None]*error.clip(-52.,52.)
    new_dc = np.rint(old+delta.clip(-55.,55.)).clip(0.,255.)
    result[active,20:23] = new_dc.astype('u1')
    linear = a[:,23:].astype('f')-128.
    result[active,23:] = np.rint(128.+(1-shrink[:,None])*linear).clip(0.,255.).astype('u1')
    # Fade a severe, repeatedly contradicted angular outlier. The lobe stays
    # present, with no fabricated depth or geometry to replace it.
    saturated = np.mean(np.abs(linear),1)>72.
    outlier = (np.clip((disagreement-60.)/52.,0.,1.)*conf*saturated*
               np.clip((effective-2.)/1.5,0.,1.))
    result[active,15] = np.rint(a[:,15]*(1.-.35*outlier)).astype('u1')
    return result


def bake(scene,out,*,workers=4):
    """Keep names and packed layout. Publish the replacement list only when complete."""
    records = _pages(scene)
    with np.load(out/'source.npz') as s:
        if list(s['sha'])!=[r['sha'] for r in records]:
            raise ValueError('source page mismatch')
    raw = np.load(out/'shared.npy','r')
    m = np.load(out/'moments.npy','r')
    edges = np.cumsum([0]+[r['n'] for r in records])
    if edges[-1]!=len(raw) or len(m)!=len(raw):
        raise ValueError('missing primitive moments')
    dest = out/'tiles'
    dest.mkdir(exist_ok=True)
    new = np.lib.format.open_memmap(out/'candidate.npy','w+',dtype='u1',shape=raw.shape)
    def fit_page(k):
        row = records[k]
        area = slice(edges[k],edges[k+1])
        src = raw[area]
        updated = reconcile(src,m[area])
        if (not np.array_equal(updated[:,:15],src[:,:15]) or
                not np.array_equal(updated[:,16:20],src[:,16:20])):
            raise ValueError('survey geometry or footprint changed')
        new[area] = updated
        changed = int(np.any(src!=updated,axis=1).sum())
        faded = int((src[:,15]!=updated[:,15]).sum())
        packed = gzip.compress(updated.tobytes(),compresslevel=2,mtime=0)
        sha = world._emit(dest,row['name'],packed)
        info = dict(row,sha=sha)
        if not np.array_equal(_load(out,info),updated):
            raise ValueError('page round trip')
        return info,[changed,faded]
    with ThreadPoolExecutor(workers) as pool:
        results = []
        for k,entry in enumerate(pool.map(fit_page,range(len(records)))):
            results.append(entry)
            if k%500==0:
                print('page',k,flush=True)
    new.flush()
    updated,stats = zip(*results)
    report = {}
    for lvl in (1,2):
        idx = [k for k,r in enumerate(records) if r['level']==lvl]
        counts = np.sum(np.asarray(stats)[idx],axis=0)
        report[str(lvl)] = dict(pages=len(idx),total=sum(records[k]['n'] for k in idx),
                                changed=int(counts[0]),faded=int(counts[1]))
    (out/'stats.json').write_text(json.dumps(report,indent=2))
    (out/'fields.json').write_text(json.dumps(updated,separators=(',',':')))
    print(report,flush=True)


def _report(indices,old,new,direction,rgb,depth,level):
    previous = np.mean(abs(_shade(old[indices],direction)-rgb),1)
    current = np.mean(abs(_shade(new[indices],direction)-rgb),1)
    changed = np.any(old[indices]!=new[indices],axis=1)
    band = level[indices]
    hit = ((band==1)&(depth>27.)&(depth<124.))|((band==2)&(depth>79.)&(depth<265.))
    return np.column_stack([previous,current,changed,band,hit])


def audit(scene,visual,exclusion,stations,out,*,workers=3):
    """Check held-out patch radiance separately from full-frame quality.

    Include farther observations than the fitting pass to stress extrapolation.
    The residuals are per ray/primitive, not composited pixel errors.
    """
    cv2.setNumThreads(1)
    records = _pages(scene)
    with np.load(out/'source.npz') as m:
        ids = m['ids'][m['check']]
        rows,poses,frames,original = _training(visual,exclusion,stations,float(m['pitch']))
        np.testing.assert_array_equal(m['ids'],original)
        np.testing.assert_array_equal(m['sha'],[r['sha'] for r in records])
    old,_,catalog = _catalog(scene,records,workers)
    new = np.load(out/'candidate.npy','r')
    level = np.repeat([r['level'] for r in records],[r['n'] for r in records])
    def measure_holdout(i):
        cam,seq = rows[i,:2]
        hit = _project(poses[i],catalog,frames[cam][seq],far=144.)
        if hit is None:
            return np.empty((0,5),'f')
        return _report(hit[0],old,new,hit[1],hit[2],hit[3],level).astype('f')
    details = []
    with ThreadPoolExecutor(workers) as pool:
        for k,batch in enumerate(pool.map(measure_holdout,ids)):
            if k%100==0:
                print('audit',k,flush=True)
            details.append(batch)
    stats = np.concatenate(details)
    report = dict(held=len(ids))
    for name,keep in [('all',np.ones(len(stats),bool)),('changed',stats[:,2]>0),
                      ('visible_1',(stats[:,3]==1)&(stats[:,4]>0)),
                      ('visible_2',(stats[:,3]==2)&(stats[:,4]>0))]:
        a = stats[keep,:2]
        if not len(a):
            report[name] = dict(samples=0)
            continue
        report[name] = dict(samples=len(a),changed=int(stats[keep,2].sum()),
                            mae=a.mean(0,dtype='d').tolist(),p95=np.percentile(a,95,axis=0).tolist(),
                            improved=int((a[:,0]>a[:,1]).sum()),regressed=int((a[:,0]<a[:,1]).sum()))
    np.savez(out/'audit.npz',data=stats,counts=[len(a) for a in details],cameras=ids)
    (out/'audit.json').write_text(json.dumps(report,indent=2))
    print(report,flush=True)
    return report


def _crown_grid(measurements, axis):
    """Visit means are in the shared (station, lateral offset, height) frame."""
    if (measurements.ndim!=3 or measurements.shape[1:]!=(2,5)
            or axis.ndim!=2 or axis.shape[1]!=10 or np.any(np.diff(axis[:,0])<=0)
            or not np.isfinite(axis).all() or not np.isfinite(measurements).all()
            or (measurements[:,:,3]<1).any()
            or (measurements[:,:,4]<measurements[:,:,3]).any()):
        raise ValueError('invalid paired crown observations')
    # Equal weight for the two visits, independent of the scan rates.
    slh=measurements[:,:,:3].mean(1)
    s,d,h=slh.T
    if (s<axis[0,0]).any() or (s>axis[-1,0]).any():
        raise ValueError('observation outside survey')
    p=np.stack([np.interp(s,axis[:,0],axis[:,k]) for k in range(1,10)],axis=1)
    direction=p[:,3:5]
    direction/=np.linalg.norm(direction,axis=1)[:,None]
    xyz=p[:,:3].copy()
    xyz[:,0]-=direction[:,1]*d
    xyz[:,1]+=direction[:,0]*d
    xyz[:,2]+=h
    difference=np.linalg.norm(measurements[:,0,:3]-measurements[:,1,:3],axis=1)
    votes=measurements[:,:,3].sum(1)
    edge=np.where(d>0,p[:,7],p[:,8])
    valid=((votes>=3)&(difference<.33)&(h-d*p[:,5]>1.33)
           &(abs(d)>edge-.45)&(h>1.45))
    return xyz.astype('f'),slh,difference,votes,valid


def _crown_uv(cam, xyz):
    """Calibrated projection onto the undistorted-size survey raster with lens model."""
    view=(xyz-cam[:3])@cam[3:12].reshape(3,3).T
    z=view[:,2]
    use=(z>1.8)&(z<23)&(abs(view[:,0])<1.12*z)&(abs(view[:,1])<.88*z)
    i=np.flatnonzero(use)
    x,y=(view[i,:2]/z[i,None]).T
    r2=x*x+y*y
    g=np.ones_like(r2)
    for _ in range(4):
        t=r2*g*g
        g-=(g-1.-t*(cam[15]+t*cam[16]))/np.maximum(.15,1.-2.*r2*g*(cam[15]+2.*t*cam[16]))
    u=x*g*cam[12]+cam[13]
    v=y*g*cam[12]+cam[14]
    ok=(u>=4)&(u<507)&(v>=4)&(v<379)
    return i[ok],np.column_stack([u[ok],v[ok]]),z[i[ok]]


def _green(rgb):
    """A chromatic prior alone cannot identify vegetation. Reject grey concrete,
    dark tunnel pixels, glare and the sky before testing spatial support.
    """
    r,g,b=rgb.astype('f').transpose(-1,*range(rgb.ndim-1))
    excess=2*g-r-b
    return (np.clip((excess-3.)/13.,0,1)*np.clip((g-b-1.)/7.,0,1)
            *np.clip((g-r+9.)/7.,0,1)*np.clip((g-12.)/16.,0,1)
            *np.clip((242.-g)/30.,0,1))


def _crown_observations(eye, xyz, inside, image):
    i,uv,z=_crown_uv(eye,xyz)
    if not len(i):
        return None
    u,v=uv.T
    tx,ty=(u//6).astype(int),(v//6).astype(int)
    depth=np.full((64,86),1.e4,'f')
    np.minimum.at(depth,(ty,tx),z)
    nearest=cv2.erode(depth,np.ones((3,3),'u1'))
    ok=inside[i]&(z<nearest[ty,tx]+.49+.036*z)
    if not ok.any():
        return None
    i,uv,z=i[ok],uv[ok],z[ok]
    offsets=np.array([[0.,0.],[-2.,0.],[2.,0.],[0.,-2.],[0.,2.]],'f')
    samples=cv2.remap(image,uv[:,None,:]+offsets[None],None,cv2.INTER_LINEAR)
    green=_green(samples)
    score=green.mean(1)*.58+green[:,0]*.42
    usable=score>.24
    if not usable.any():
        return None
    return i[usable],uv[usable],samples[usable].mean(axis=1,dtype='f'),score[usable],z[usable]


def _crown_inputs(visual,stations,exclusion,gains):
    with np.load(visual/'atlas.npz') as data:
        rows,poses,names=data['row'],data['poses'],data['names']
    s=np.load(stations)
    held=np.load(exclusion)
    gain=np.load(gains)
    if (held.ndim!=2 or held.shape[1]!=2 or not len(held)
            or set(map(tuple,rows[:,[0,5]])).intersection(map(tuple,held))
            or len(rows)!=len(s) or gain.shape!=s.shape or (gain<=0).any()
            or poses.shape!=(len(rows),17) or not np.isfinite(poses).all()
            or not np.isfinite(s).all() or not np.isfinite(gain).all()):
        raise ValueError('invalid or reserved crown camera')
    frames=[np.load(visual/name,'r') for name in names]
    if any(f.shape[1:]!=(384,512,3) or f.dtype!=np.uint8 for f in frames):
        raise ValueError('incompatible image layout')
    return rows,poses.astype('f'),frames,s,gain.astype('f')


def crown_evidence(paired,axis,visual,stations,exclusion,gains,out,*,workers=3):
    """Associate greenness and colour votes to actual solid returns before meshing."""
    cv2.setNumThreads(1)
    rows,poses,frames,s,gain=_crown_inputs(visual,stations,exclusion,gains)
    survey=np.fromfile(axis,'d').reshape(-1,10)
    both=np.fromfile(paired,'f').reshape(-1,2,5)
    xyz,slh,error,votes,valid=_crown_grid(both,survey)
    order=slh[:,0].argsort(kind='stable')
    a=slh[order,0]
    out.mkdir(exist_ok=True,parents=True)
    np.savez(out/'scatter.npz',xyz=xyz,slh=slh,error=error,votes=votes,valid=valid)
    def page(j):
        lo,hi=48*j,48*(j+1)
        loc=order[np.searchsorted(a,lo-2.):np.searchsorted(a,hi+2.)]
        cloud=xyz[loc]
        inside=valid[loc]&(slh[loc,0]>=lo)&(slh[loc,0]<hi)
        items=[]
        for k in np.flatnonzero((s>=lo-22.)&(s<hi+22.)):
            cam,seq=rows[k,:2]
            obs=_crown_observations(poses[k],cloud,inside,frames[cam][seq])
            if obs is None:
                continue
            ids,uv,rgb,score,z=obs
            items.append(np.column_stack([loc[ids],np.full(len(ids),k),uv,
                                          rgb*gain[k],score,z]).astype('f'))
        value=np.concatenate(items) if items else np.empty((0,9),'f')
        np.save(out/f'{j:03d}.npy',value)
        if j%10==0:
            print('crown',j,int(inside.sum()),len(value),time.ctime(),flush=True)
        return len(value)
    with ThreadPoolExecutor(workers) as pool:
        counts=list(pool.map(page,range(int(np.ceil(survey[-1,0]/48.)))))
    (out/'counts.json').write_text(json.dumps(counts))
    return counts


def _confirmed(observations,poses):
    """A cluster must be visible with consistent radiance at two distinct centres."""
    if not len(observations):
        return observations
    ids=observations[:,0].astype(int)
    cam=observations[:,1].astype(int)
    _,v=np.unique(ids,return_inverse=True)
    rgb=observations[:,4:7]
    confidence=observations[:,7].astype('d')
    total=np.bincount(v,confidence)
    mean=np.stack([np.bincount(v,channel*confidence)/total for channel in rgb.T],axis=1)
    delta=abs(rgb-mean[v]).mean(1)
    quality=confidence/(1.+(delta/28.)**2)/(1.+observations[:,8]*.08)
    order=np.lexsort([-quality,v])
    first=order[np.r_[True,np.diff(v[order])!=0]]
    top=first[v]
    separation=np.linalg.norm(poses[cam,:3]-poses[cam[top],:3],axis=1)
    ok=(abs(rgb-rgb[top]).mean(1)<36.)&(confidence>.33)&(delta<42.)
    supported=np.bincount(v[ok&(separation>.95)],minlength=len(total))>0
    # Require the chosen principal observation as well as an alternate.
    return observations[ok&supported[v]&ok[top]]


def _branch_faces(xyz,slh):
    """Index neighbouring *measured* centroids, permitting multiple depth layers.
    No corner extrapolation, oriented cards or pivoting geometry.
    """
    if len(xyz)<3:
        return np.empty((0,3),dtype='i')
    cell=np.floor((slh+np.array([0.,20.,0.]))*2.5+1.e-6).astype('i')
    cell[:,0]-=cell[:,0].min()-1
    a,b,c=cell.T
    lattice=np.full((a.max()+2,128,32),-1,dtype='i')
    lattice[a,b,c]=np.arange(len(a))
    def adjacent(dx,dz):
        n=lattice[(a+dx)[:,None],b[:,None]+[-1,0,1],(c+dz)[:,None]]
        sq=np.sum((xyz[n]-xyz[:,None])**2,2)
        sq[n<0]=np.inf
        return n[np.arange(len(a)),np.argmin(sq,axis=1)]
    ids=np.arange(len(a))
    faces=[]
    for direction in (-1,1):
        u,w=adjacent(direction,0),adjacent(0,direction)
        good=(u>=0)&(w>=0)
        faces.append(np.column_stack([ids,u,w])[good])
    faces=np.concatenate(faces)
    x,y,z=xyz[faces].transpose(1,0,2)
    longest=np.maximum.reduce([np.linalg.norm(x-y,axis=1),
                               np.linalg.norm(y-z,axis=1),np.linalg.norm(z-x,axis=1)])
    area=np.linalg.norm(np.cross(y-x,z-x),axis=1)
    keep=(longest<.88)&(area>.25*longest**2)&(area>.038)
    return faces[keep]


def _shared_observation(obs,poses,scatter,lo,hi):
    """A texture patch may use only a camera that sees all three corners."""
    obs=_confirmed(obs,poses)
    if not len(obs):
        return None
    ids,v=np.unique(obs[:,0].astype(int),return_inverse=True)
    order=np.lexsort([obs[:,1],v])
    v=v[order]
    obs=obs[order]
    cam=obs[:,1].astype(int)
    xyz=scatter['xyz'][ids]
    slh=scatter['slh'][ids]
    faces=_branch_faces(xyz,slh)
    center=slh[faces,0].mean(1)
    faces=faces[(center>=lo)&(center<hi)]
    if not len(faces):
        return None
    offsets=np.r_[0,np.bincount(v).cumsum()]
    widths=np.diff(offsets)[faces[:,0]]
    f=np.repeat(np.arange(len(faces)),widths)
    q=np.arange(len(f))+np.repeat(offsets[faces[:,0]]-np.cumsum(widths)+widths,widths)
    stride=len(poses)
    keys=v*stride+cam
    find=faces[f]*stride+cam[q,None]
    idx=keys.searchsorted(find).clip(max=len(keys)-1)
    keep=np.all(keys[idx]==find,axis=1)
    f,idx,cam=f[keep],idx[keep],cam[q[keep]]
    if not len(f):
        return None
    uv=obs[idx,2:4]
    a,b,c=uv.transpose(1,0,2)
    area=abs((b[:,0]-a[:,0])*(c[:,1]-a[:,1])-(b[:,1]-a[:,1])*(c[:,0]-a[:,0]))
    longest2=np.maximum.reduce([np.sum(d*d,1) for d in (a-b,c-a,b-c)])
    aspect=area/np.maximum(1.e-6,longest2)
    quality=obs[idx,7].mean(axis=1)*np.minimum(1.,np.sqrt(area)/14.)
    quality*=np.clip((aspect-.095)/.32,0,1)
    order=np.lexsort([-quality,f])
    chosen=order[np.r_[True,np.diff(f[order])!=0]]
    chosen=chosen[quality[chosen]>.18]
    if not len(chosen):
        return None
    tri=ids[faces[f[chosen]]]
    return tri,cam[chosen],uv[chosen],quality[chosen]


def _patches(tri,cam,uv,quality,inputs,scatter,tile=16):
    """Sample actual calibrated texture. Empty pixels, background and sky transmit."""
    rows,_,frames,_,gain=inputs
    # Two pixels of padding for samples along the chart edge. The alpha mask
    # controls interpolation and is mip-filtered premultiplied by the renderer.
    v,u=np.mgrid[:tile,:tile].astype('f')
    u=(u-1.5)/(tile-4)
    v=(v-1.5)/(tile-4)
    weights=np.stack([1.-u-v,u,v],axis=2)
    bary=np.maximum(weights,0.)
    bary/=bary.sum(2,keepdims=True)
    st=np.array([[1.5,1.5],[tile-2.5,1.5],[1.5,tile-2.5]],'f')
    rgb=np.empty((len(cam),tile,tile,3),'u1')
    for key in np.unique(cam):
        where=np.flatnonzero(cam==key)
        channel,j=rows[key,:2]
        for start in range(0,len(where),512):
            selected=where[start:start+512]
            coord=(bary.reshape(-1,3)@uv[selected]).reshape(-1,tile,2)
            sampled=cv2.remap(frames[channel][j],coord,None,cv2.INTER_LINEAR)
            rgb[selected]=sampled.reshape(-1,tile,tile,3)
    leaf=_green(rgb)
    valid=weights.min(2)>=-.06
    ratio=leaf[:,valid].mean(1)
    # Weakly constrained depth and very different viewing angles receive
    # little alpha, never an opaque leaf-shaped cut in the background.
    geom=np.clip(1.-scatter['error'][tri].mean(1)/.4,.28,1.)
    supported=np.minimum(1.,scatter['votes'][tri].mean(1)/7.)
    opacity=leaf*(.18+.48*np.sqrt(quality*geom*supported))[:,None,None]
    opacity[:,~valid]=0
    alpha=np.rint(opacity*255).astype('u1')
    keep=(ratio>.25)&(np.max(alpha,axis=(1,2))>=30)
    if not keep.any():
        return None
    rgb=np.rint(rgb[keep]*gain[cam[keep],None,None,None]).clip(0,255).astype('u1')
    rgba=np.concatenate([rgb,alpha[keep,...,None]],axis=3)
    rgba[rgba[...,3]==0]=0
    n=len(rgba)
    nx=int(np.ceil(np.sqrt(n)))
    ny=int(np.ceil(n/nx))
    if max(nx,ny)*tile>4096:
        raise ValueError('oversized crown chart')
    x,y=np.arange(n)%nx,np.arange(n)//nx
    texture=np.zeros((ny,nx,tile,tile,4),'u1')
    texture[y,x]=rgba
    texture=texture.transpose(0,2,1,3,4).reshape(ny*tile,nx*tile,4)
    corners=(np.stack([x,y],axis=1)[:,None,:]*tile+st+.5)/[nx*tile,ny*tile]
    points=scatter['xyz'][tri[keep]]
    packed=np.concatenate([points,corners],axis=2).reshape(-1,5).astype('<f4')
    return (packed,np.arange(3*n,dtype='<u4').reshape(-1,3),texture),keep


def crown_pages(samples,axis,visual,stations,exclusion,gains,out,*,workers=3):
    from . import pix_fit_strata as surfaces
    cv2.setNumThreads(1)
    inputs=_crown_inputs(visual,stations,exclusion,gains)
    survey=np.fromfile(axis,'d').reshape(-1,10)
    counts=json.loads((samples/'counts.json').read_text())
    n=len(counts)
    if n!=int(np.ceil(survey[-1,0]/48.)):
        raise ValueError('missing crown measurements')
    with np.load(samples/'scatter.npz') as data:
        scatter={k:data[k] for k in data.files}
    out.mkdir(exist_ok=True,parents=True)
    for directory in ('tiles','supports'):
        (out/directory).mkdir(exist_ok=True)
    def page(i):
        lo,hi=i*48.,(i+1)*48.
        parts=[]
        for j in range(max(i-1,0),min(i+2,n)):
            a=np.load(samples/f'{j:03d}.npy')
            if len(a)!=counts[j] or a.shape[1]!=9 or not np.isfinite(a).all():
                raise ValueError('incorrect view count')
            s=scatter['slh'][a[:,0].astype(int),0]
            parts.append(a[(s>=lo-1.)&(s<hi+1.)])
        obs=np.concatenate(parts)
        scored=_shared_observation(obs,inputs[1],scatter,lo,hi)
        if scored is None:
            return None
        tri,cam,uv,quality=scored
        result=_patches(tri,cam,uv,quality,inputs,scatter)
        if result is None:
            return None
        packed,keep=result
        np.savez_compressed(out/'supports'/f'{i:03d}.npz',tri=tri[keep],cam=cam[keep],
                            uv=uv[keep],quality=quality[keep])
        center=survey[np.argmin(abs(survey[:,0]-(lo+24.))),1:4]
        row=surfaces._emit(out/'tiles',i,center,78.,4,packed)
        if i%10==0:
            print('page',i,len(cam),int(keep.sum()),time.ctime(),flush=True)
        return row
    with ThreadPoolExecutor(workers) as pool:
        records=list(pool.map(page,range(n)))
    pages=[r for r in records if r is not None]
    if not pages:
        raise ValueError('no spatially corroborated foliage')
    (out/'pages.json').write_text(json.dumps(dict(relief=pages)))
    return pages
