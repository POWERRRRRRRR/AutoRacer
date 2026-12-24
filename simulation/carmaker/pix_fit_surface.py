"""Bake continuous appearance corrections in the TM99 road's measured UV frame.

The input support channel and the paint geometry never change.  Train rays
are rectified by pix_fit.course_inputs.  Corrections use road points seen by
multiple images, discounting distant rays and inconsistent projections.
"""
from concurrent.futures import ThreadPoolExecutor
import gzip
import json

import cv2
import numpy as np

if __package__:
    from . import pix_fit as fit, pix_fit_world as world
else:
    import pix_fit as fit, pix_fit_world as world


def observations(work, visual, station_path, scene, out):
    """Sample the directional road shader at each training camera centre."""
    out.mkdir(parents=True,exist_ok=True)
    cv2.setNumThreads(1)
    with np.load(visual/'atlas.npz') as atlas:
        axis, road = atlas['s'], atlas['road']
        cams, rows = atlas['poses'], atlas['row']
    with np.load(work/'inputs/poses.npz') as data:
        if set(map(tuple, data['ids'])) & set(map(tuple, rows[:, [0,5]])):
            raise ValueError('held-out photo in training')
    cs = np.load(station_path)
    if len(cams)!=len(cs):
        raise ValueError('missing station')
    m = json.loads((scene/'atlas.json').read_text())
    light = np.frombuffer(gzip.decompress(world._asset(scene/'tiles',m['appearance'])[0]),'u1')
    lamp = light.reshape(-1,195,32,4)[:,1:193].reshape(-1,32,4)[:len(road)].astype('f')
    lamp = (lamp-128)*(255./480.)
    # Texel centre every 10 cm along the survey, ~9 cm across the lanes.
    iy = np.arange(0,10*(len(road)-1),4)
    a = iy//10
    edges = road[a]+(road[a+1]-road[a])*(iy%10)[:,None,None]*.1
    xx = (np.arange(96)*4+1.5)/383
    points = (edges[:,:1]+(edges[:,1:]-edges[:,:1])*xx[None,:,None]).astype('f')
    s = np.interp(iy*.1,np.arange(len(axis)),axis)
    lights = np.empty((len(iy),96,4),'f')
    for j in range(0,len(iy),2048):
        y = iy[j:j+2048].astype('f')*.1
        # cv2.remap has a 32k limit per axis.
        x0 = int(y[0])
        lights[j:j+len(y)] = cv2.remap(lamp[x0:x0+1024],
            np.tile(((xx*383+.5)/12-.5).astype('f'),(len(y),1)),
            np.repeat((y-x0)[:,None],96,axis=1),cv2.INTER_LINEAR,
            borderMode=cv2.BORDER_REPLICATE)
    def observe(k):
        center = fit.block_center(k)
        ids = np.flatnonzero(np.abs(cs-center)<26)
        # Each training image contributes once even when two blocks share it.
        active = fit.course_mask(cs[ids],k,0.)
        pictures = fit._pixels(work/'inputs'/f'{k:03d}.zst',(len(ids),280,384,3))
        lo,hi = s.searchsorted([center-39,center+39])
        total = np.zeros((hi-lo,96,4),'f')
        for idx in np.flatnonzero(active):
            cam_id = ids[idx]
            pose = cams[cam_id].astype('f')
            first,last = s.searchsorted([cs[cam_id]-11.,cs[cam_id]+11.])
            view = points[first:last]-pose[:3]
            local = (view.reshape(-1,3) @ pose[3:12].reshape(3,3).T).reshape(view.shape)
            z = local[:,:,2]
            f = 195./np.maximum(z,.5)
            u = f*local[:,:,0]+191.5
            v = f*local[:,:,1]+139.5
            sample = cv2.remap(pictures[idx,:,:,1],u,v,cv2.INTER_LINEAR).astype('f')
            border = np.minimum(139.5-abs(v-139.5),191.5-abs(u-191.5))
            distance = np.maximum(1.,np.sqrt(np.einsum('ijk,ijk->ij',view,view)))
            light = lights[first:last]
            sample -= light[:,:,0]+np.einsum('ijk,ijk->ij',light[:,:,1:],view)/distance
            w = (np.clip(border/20.,0.,1.)*np.clip(z-1.,0.,1.)*
                 np.clip((11.-distance)/5.,0.,1.)**2)
            dst = total[first-lo:last-lo]
            dst[:,:,0] += sample*w
            dst[:,:,1] += sample*sample*w
            dst[:,:,2] += w
            dst[:,:,3] += w*w
        return lo,hi,total
    accum = np.zeros((len(s),96,4),'f')
    with ThreadPoolExecutor(4) as pool:
        for i,(lo,hi,tot) in enumerate(pool.map(observe,range(fit.COURSE_BLOCKS))):
            accum[lo:hi] += tot
            if i%20==0:
                print('observation group',i,flush=True)
    np.save(out/'moments.npy',accum)


def _residual(moments):
    """Correct the view-independent component only where multiple views agree."""
    sums,second,w,w2 = cv2.split(moments)
    wt = np.maximum(w,.0001)
    mean = sums/wt
    variance = np.maximum(0.,second/wt-mean**2)
    votes = w*wt/np.maximum(w2,.0001)
    reliability = (np.clip((votes-1.)/3.,0.,1.)*np.minimum(1.,w/2.) /
                   (1+variance/(26.*26.)))
    return mean,reliability


def _masked(y,w,sx,sy):
    norm = cv2.GaussianBlur(w,(0,0),sx,sigmaY=sy)
    smoothed = cv2.GaussianBlur(y*w,(0,0),sx,sigmaY=sy)
    return smoothed/np.maximum(.005,norm),norm


def correct(strip, measurements):
    """One scalar material change per texel. No re-warp or synthesized paint."""
    rgb = strip[:,:,:3].copy()
    h,w = strip.shape[:2]
    if (w!=384 or not h or h%4 or strip.shape!=(h,w,4) or strip.dtype!=np.uint8
            or measurements.shape!=(h//4,w//4,4) or measurements.dtype!=np.float32
            or not np.isfinite(measurements).all() or (measurements[:,:,2:]<0).any()):
        raise ValueError('misaligned surface observations')
    # Preserve the original measured paint, markings and sharp local features.
    red,green,blue,support = cv2.split(strip)
    yellow = (cv2.subtract(red,blue)>28)&(cv2.subtract(green,blue)>19)&(green>90)
    high = cv2.dilate(green,np.ones((7,7),'u1'))
    low = cv2.erode(green,np.ones((7,7),'u1'))
    edge = (high-low>32)
    bright = (green>=213)
    lock = (support==0)|yellow|bright|edge
    # Normalize local material estimates by usable support, keeping the paint
    # out of the asphalt fit. Work on the camera grid, not a rendered image.
    base = cv2.resize(green,(96,h//4),interpolation=cv2.INTER_AREA).astype('f')
    free = cv2.resize((~lock).astype('u1')*255,(96,h//4),interpolation=cv2.INTER_AREA)/np.float32(255.)
    # Map the observation at y=4i to the aggregate pixel centre at y=4i+1.5.
    # The route is open. The very last observation has no successor.
    shifted = np.concatenate([measurements[1:],measurements[-1:]],axis=0)
    obs = cv2.addWeighted(measurements,.625,shifted,.375,0)
    target,confidence = _residual(obs)
    change = target-base
    confidence *= free/(1+(change/41.)**4)
    shift,weight = _masked(np.clip(change,-29.,29.),confidence,1.25,1.25)
    shift *= .85*np.minimum(1.,weight/.40)
    # Periodic survey projection seams mostly vary along the direction of
    # travel. Remove only weak, narrow variations in material brightness,
    # preserving the source texture at the grain and aggregate scale.
    corrected = base+shift
    material,mass = _masked(corrected,free,2.,4.8)
    deviation = material-corrected
    flatten = .78*deviation/(1+(deviation/13.)**4)*np.minimum(1.,mass/.4)
    delta = cv2.resize(shift+flatten,(w,h),interpolation=cv2.INTER_LINEAR)
    # A soft boundary prevents the exposure fit leaking onto paint edges.
    falloff = cv2.GaussianBlur((~lock).astype('f'),(7,7),1.35)
    delta = np.rint(delta*falloff)
    delta[lock] = 0.
    delta = np.clip(delta, -green.astype('f')*.37, (255.-green)*.37)
    adjust = np.rint(delta).astype('i2')
    result = np.clip(rgb.astype('i2')+adjust[:,:,None],0,255).astype('u1')
    return result,lock


def _texture_stats(rgb, good):
    green = rgb[:,:,1].copy()
    smooth = cv2.GaussianBlur(green,(5,5),1.1)
    # Compare band-limited, broadly transverse seams (roughly 0.3–1.8 m).
    small = cv2.resize(green,(96,len(rgb)//4),interpolation=cv2.INTER_AREA).astype('f')
    free = cv2.resize(good.astype('u1')*255,(96,len(small)),interpolation=cv2.INTER_AREA)
    cores = cv2.erode(free,np.ones((15,5),'u1'))>235
    sharp = cv2.GaussianBlur(small,(0,0),1.1,sigmaY=.6)
    broad = cv2.GaussianBlur(small,(0,0),1.1,sigmaY=3.)
    return [int(cores.sum()),float((sharp[cores]-broad[cores]).astype('d').dot(
        sharp[cores]-broad[cores])),int(cv2.absdiff(green,smooth)[good].sum())]


def bake(optical,scene,out):
    """Write SHA-checked, geometry-identical road assets from a single texture."""
    cv2.setNumThreads(1)
    manifest = json.loads((scene/'atlas.json').read_text())
    roads = manifest['roads']
    ribbon = np.load(optical/'ribbon.npy','r')
    measured = np.load(out/'moments.npy','r')
    target = np.lib.format.open_memmap(out/'surface.npy','w+',dtype='u1',shape=ribbon.shape[:2]+(3,))
    if len(ribbon)!=roads[-1]['end']*10 or len(measured)*4!=len(ribbon):
        raise ValueError('wrong measurement length')
    def fit_section(start):
        end = min(start+3072,len(ribbon))
        lo,hi = max(0,start-144),min(len(ribbon),end+144)
        raw = ribbon[start:end,:,:3]
        result,lock = correct(ribbon[lo:hi],measured[lo//4:hi//4])
        result = result[start-lo:end-lo]
        lock = lock[start-lo:end-lo]
        if not np.array_equal(raw[lock],result[lock]):
            raise ValueError('protected paint changed')
        good = (~lock)&(raw[:,:,1]>20)
        target[start:end] = result
        delta = cv2.absdiff(raw[:,:,1],result[:,:,1])
        return [good.sum(),lock.sum(),int(delta.sum()),int((delta>0).sum()),
                *_texture_stats(raw,good),*_texture_stats(result,good)]
    dest = out/'tiles'
    dest.mkdir(exist_ok=True)
    def emit(item):
        mesh,old_png = world._asset(scene/'tiles',item)
        lo,hi = max(0,item['start']*10-4),min(len(ribbon),item['end']*10+5)
        old = cv2.imdecode(np.frombuffer(old_png,'u1'),cv2.IMREAD_COLOR)
        if not np.array_equal(old,ribbon[lo:hi,:,2::-1]):
            raise ValueError('wrong source texture')
        new = target[lo:hi,:,::-1]
        ok,png = cv2.imencode('.png',new,[cv2.IMWRITE_PNG_COMPRESSION,1])
        if not ok:
            raise ValueError('texture encoding failed')
        sha = world._emit(dest,item['name'],mesh,png.tobytes())
        record = dict(item,sha=sha)
        verify_mesh,verify_png = world._asset(dest,record)
        if mesh!=verify_mesh or not np.array_equal(new,cv2.imdecode(
                np.frombuffer(verify_png,'u1'),cv2.IMREAD_COLOR)):
            raise ValueError('incorrect geometry or texture')
        return record
    with ThreadPoolExecutor(4) as pool:
        stats = np.sum(list(pool.map(fit_section,range(0,len(ribbon),3072))),axis=0)
        target.flush()
        print('surface',stats,flush=True)
        pages = list(pool.map(emit,roads))
    report = {'samples':int(ribbon.shape[0]*ribbon.shape[1]),'same_protected':int(stats[1]),
              'changed':int(stats[3]),'absolute_shift':float(stats[2]/ribbon[:,:,1].size),
              'flat_asphalt_samples':int(stats[4]),
              'transverse_rms':[float(np.sqrt(stats[t+1]/stats[t])) for t in (4,7)],
              'grain_mae':[float(stats[t+2]/stats[0]) for t in (4,7)],
              'verified_pages':len(pages)}
    (out/'stats.json').write_text(json.dumps(report,indent=2))
    (out/'roads.json').write_text(json.dumps(pages,separators=(',',':')))
    return report


def score_roads(work,visual,optical,scene,out):
    """Paired projection on the identical set of 3–10 m road samples.

    This is a road-only appearance diagnostic. There is no visibility query
    against foreground objects, so use World.observe for full-frame acceptance.
    """
    cv2.setNumThreads(1)
    with np.load(visual/'atlas.npz') as data:
        road,s = data['road'],data['s']
    with np.load(work/'inputs/poses.npz') as data, np.load(work/'references.npz') as refs:
        np.testing.assert_array_equal(data['ids'],refs['ids'])
        pos,stations = data['held'],data['held_s']
        gt = refs['rgb']
    old = np.load(optical/'ribbon.npy','r')
    new = np.load(out/'surface.npy','r')
    m = json.loads((scene/'atlas.json').read_text())
    packed = gzip.decompress(world._asset(scene/'tiles',m['appearance'])[0])
    lamp = np.frombuffer(packed,'u1').reshape(-1,195,32,4)[:,1:193].reshape(-1,32,4)
    counts,maes = [],[]
    for truth,eye,station in zip(gt,pos,stations):
        begin,end = np.clip(s.searchsorted([station-12,station+12]),0,len(s)-1)
        i = np.arange(begin*10,end*10,3)
        a = i//10
        edges = road[a]+(road[a+1]-road[a])*(i%10)[:,None,None]*.1
        j = np.arange(30,354,3)
        p = edges[:,:1]+(edges[:,1:]-edges[:,:1])*(j/383.)[None,:,None]
        ray = p.reshape(-1,3)-eye[:3]
        xyz = ray@eye[3:12].reshape(3,3).T
        f = 160/np.tan(np.deg2rad(39.))
        u,v = (xyz[:,:2]*f/np.maximum(.1,xyz[:,2:])).T
        d = np.linalg.norm(ray,axis=1)
        valid = (d>3)&(d<10)&(xyz[:,2]>1)&(abs(u)<157)&(abs(v)<93)
        valid &= old[i[:,None],j,3].ravel()>0
        if not valid.any():
            raise ValueError('no road support in this view')
        col,row = np.meshgrid(j,i)
        y,x = row.ravel()[valid],col.ravel()[valid]
        ref = cv2.remap(truth,(u[valid]+159.5).astype('f'),(v[valid]+95.5).astype('f'),
                        cv2.INTER_LINEAR)[:,0]
        coeff = cv2.remap(lamp[begin:end+2],((x+.5)/12-.5).astype('f'),
                          (y/10.-begin).astype('f'),cv2.INTER_LINEAR,
                          borderMode=cv2.BORDER_REPLICATE)[:,0]
        change = ((coeff.astype('f')-128.)*(255./480.)*
                  np.column_stack([np.ones(len(x)),ray[valid]/d[valid,None]])).sum(1)
        maes.append([abs(np.clip(layer[y,x,:3]+change[:,None],0,255)-ref).mean()
                     for layer in (old,new)])
        counts.append(len(y))
    maes = np.array(maes)
    np.savez(out/'road-projection.npz',counts=counts,mae=maes,stations=stations)
    report = dict(samples=sum(counts),views=len(maes),
                  improved=int(np.sum(maes[:,1]<maes[:,0])),
                  mean=maes.mean(0).tolist(),p95=np.percentile(maes,95,axis=0).tolist())
    (out/'projection.json').write_text(json.dumps(report,indent=2))
    return report


def install_surface(job, baked):
    """Attach the corrected ribbon to a private, unpublished scene bake.

    Compare the unmodified survey vertices and page partitions before switching.
    All other layers, including the direction-dependent material, stay fixed.
    The publisher verifies the complete manifest again before export.
    """
    import shutil
    manifest = job/'work/atlas.json'
    original = json.loads(manifest.read_text())
    current = original['roads']
    new = json.loads((baked/'roads.json').read_text())
    if len(current)!=len(new) or len(new)!=223:
        raise ValueError('incomplete ribbon')
    src, dst = baked/'tiles',job/'export/tiles'
    for a,b in zip(current,new):
        if {**a,'sha':b['sha']}!=b:
            raise ValueError('changed survey partition')
        old,_ = world._asset(dst,a)
        mesh,png = world._asset(src,b)
        image = cv2.imdecode(np.frombuffer(png,'u1'),cv2.IMREAD_COLOR)
        size = min(426620,b['end']*10+5)-max(0,b['start']*10-4)
        if mesh!=old or image is None or image.shape!=(size,384,3):
            raise ValueError('changed geometry or texture dimensions')
    original['roads'] = new
    fit._validate_world(original)
    for row in new:
        filename = row['name']+'.js'
        tmp = dst/(filename+'.part')
        shutil.copyfile(src/filename,tmp)
        tmp.replace(dst/filename)
    tmp = manifest.with_suffix('.part')
    tmp.write_text(json.dumps(original,separators=(',',':'),allow_nan=False))
    tmp.replace(manifest)


def _detail_observation(sum_w, value, weights, source, prior, fold):
    """Accumulate a single projected JPEG before any inter-view compositing."""
    gray = source.astype('f')
    old = prior.astype('f')
    # Detach exposure and road illumination from the image-space detail.
    smooth = cv2.GaussianBlur(gray,(13,13),2.0)
    fine = gray-smooth
    # Border remapping can create spurious high gradients. Require a complete
    # observed footprint around each sample and discount likely occlusions.
    valid = cv2.erode((weights>.015).astype('u1'),np.ones((13,13),'u1'))
    confidence = np.maximum(0.,1.-np.square((smooth-old)/72.))
    w = confidence*weights*valid
    w[(gray<14.)|(gray>236.)|(abs(fine)>26.)]=0
    sum_w[fold] += w
    value[fold] += w*fine


def _detail_lock(rgb,support):
    red,green,blue = cv2.split(rgb)
    gray = cv2.cvtColor(rgb,cv2.COLOR_RGB2GRAY).astype('f')
    paint = (cv2.subtract(cv2.min(red,green),blue)>17)&(red>=118)
    paint |= (cv2.subtract(red,blue)>24)&(cv2.subtract(green,blue)>13)&(green>78)
    sharp = cv2.morphologyEx(green,cv2.MORPH_GRADIENT,np.ones((5,5),'u1'))>25
    protect = (support==0)|paint|sharp|(gray<18)|(gray>202)
    protect = cv2.dilate(protect.astype('u1'),np.ones((5,5),'u1'))>0
    return protect


def _add_detail(rgb, support, total, values, *, gain=1.):
    """Apply contrast measured independently in two disjoint sets of images.

    Do not adjust survey paint, cracks, unsupported texels or opposing signs.
    A change is permitted only for spatially supported, repeatable texture.
    """
    if (rgb.ndim!=3 or rgb.shape[2]!=3 or rgb.dtype!=np.uint8 or
            total.shape!=values.shape or total.shape!=(2,*rgb.shape[:2]) or
            support.shape!=rgb.shape[:2] or not np.isfinite(total).all() or
            not np.isfinite(values).all() or (total<0).any() or not 0<=gain<=2):
        raise ValueError('invalid detail inputs')
    protect = _detail_lock(rgb,support)
    gray = cv2.cvtColor(rgb,cv2.COLOR_RGB2GRAY).astype('f')
    a,b = values/np.maximum(.00001,total)
    def energy(x):
        return cv2.boxFilter(x,-1,(13,13))
    # Average squared support over 30 cm to avoid accepting isolated pixels.
    coherence = energy(a*b)/np.sqrt((energy(a*a)+.075)*(energy(b*b)+.075))
    votes = np.clip((np.minimum(*total)-.025)/.15,0.,1.)
    certainty = np.clip((coherence-.08)/.47,0.,1.)*votes
    certainty = np.minimum(certainty,cv2.GaussianBlur(certainty,(5,5),1.))
    base = gray-cv2.GaussianBlur(gray,(13,13),2.)
    common = np.sign(a)*np.minimum(abs(a),abs(b))
    move = np.sign(common)*np.maximum(0.,abs(common)-abs(base))
    confidence = certainty*(a*b>0)*(base*common>=-.3)*(~protect)
    delta = np.rint(np.clip(gain*move*confidence,-3,3)).astype('i2')
    # Reject any update that would create a strong high-pass edge. Include
    # the full filter footprint when retracting an update near a paint edge.
    kernel = np.ones((13,13),'u1')
    for _ in range(4):
        corrected = np.clip(rgb.astype('i2')+delta[:,:,None],0,255).astype('u1')
        y = cv2.cvtColor(corrected,cv2.COLOR_RGB2GRAY).astype('f')
        fresh = (abs(y-cv2.GaussianBlur(y,(13,13),2.))>7.) & (abs(base)<=7.)
        if not fresh.any():
            return corrected,protect,coherence
        delta[cv2.dilate(fresh.astype('u1'),kernel)>0]=0
    raise ValueError('unstable contrast under edge protection')


def _hd_fields(work,visual,optical,j,base,part):
    """Project native rectifications onto the survey, without changing geometry."""
    hd = work/'hd'
    with np.load(hd/'fields'/f'{j:03d}.npz') as meta:
        origin = meta['origin']
    strip = fit.Road(work,visual,optical,fit.block_center(j),origin)
    with np.load(hd/'input'/f'{j:03d}.npz') as src:
        with np.load(hd/'check.npz') as refs:
            if set(refs['hashes']).intersection(src['hashes']):
                raise ValueError('held-out JPEG supplied as detail')
        cams, pictures, ids = src['cameras'],src['pics'],src['idx']
    lo = 10*strip.first
    stop = lo+len(strip.tex)
    rgb = base[lo:stop]
    gray = cv2.cvtColor(rgb,cv2.COLOR_RGB2GRAY)
    w = np.zeros((2,*gray.shape),'f')
    signal = np.zeros_like(w)
    for i,rows,pic,weight in fit._pavement_views(strip,cams,pictures):
        area = slice(rows[0],rows[-1]+1)
        _detail_observation(w[:,area],signal[:,area],weight,
                            cv2.cvtColor(pic,cv2.COLOR_RGB2GRAY),gray[area],ids[i]%2)
    np.savez(part,lo=lo,w=w,signal=signal,ids=ids)


def native_trials(work,visual,optical,base,out,blocks):
    """Short trials using previously verified 1152 x 840 JPEG rectifications."""
    cv2.setNumThreads(1)
    out.mkdir(parents=True,exist_ok=True)
    def extract(j):
        _hd_fields(work,visual,optical,j,base,out/f'{j:03d}.npz')
        print('detail fields',j,flush=True)
    with ThreadPoolExecutor(3) as pool:
        list(pool.map(extract,blocks))


def _raw_field(road,idx,pose,blob,prior,w,signal,fold):
    """Integrate only the mapped footprint of a verified full-frame JPEG.

    Use a half-resolution JPEG luminance decode, then one rectification directly
    into world UV. Interpolate the smooth lens map, not image detail.
    """
    if __package__:
        from .pix_fit_detail import _sensor_pixels
    else:
        from pix_fit_detail import _sensor_pixels
    lo,hi = idx
    if hi<=lo:
        return
    # Lens map on a 4 x 4 texel lattice, using the exact optical calibration.
    iy = np.arange(lo-4,hi+4,4)+1.5
    pos = np.clip(iy,0,(len(road)-1)*10-.01)
    i = (pos//10).astype('i')
    rim = road[i]+(road[i+1]-road[i])*(pos%10)[:,None,None]*.1
    ab = ((rim-pose[:3])@pose[3:12].reshape(3,3).T).astype('f')
    xx = ((np.arange(-4,388,4,dtype='f')+1.5)/383.)[None,:,None]
    x,y,z = cv2.split(ab[:,:1]+(ab[:,1:]-ab[:,:1])*xx)
    rec = 1./np.maximum(1.,z)
    a,b = x*rec,y*rec
    u,v = _sensor_pixels(pose.astype('f'),a,b)
    r = cv2.magnitude(x,y)
    d = cv2.magnitude(r,z)
    margin = np.minimum(1023.5-abs(u-1023.5),767.5-abs(v-767.5))
    confidence = np.clip(margin/180.,0.,1.)*np.clip((8.-d)/5.,0.,1.)**2
    confidence[(z<1.)|(abs(a)>.98)|(abs(b)>.72)]=0.
    if not np.any(confidence>.015):
        return
    scan = cv2.imdecode(np.frombuffer(blob,'u1'),cv2.IMREAD_REDUCED_GRAYSCALE_2)
    if scan is None or scan.shape!=(768,1024):
        raise ValueError('invalid raw image')
    def full(q):
        return cv2.resize(q,(392,hi-lo+8),interpolation=cv2.INTER_LINEAR)[4:-4,4:-4]
    img = cv2.remap(scan,full(.5*u-.25),full(.5*v-.25),cv2.INTER_LINEAR)
    _detail_observation(w[:,lo:hi],signal[:,lo:hi],full(confidence),img,prior[lo:hi],fold)


def detail_sources(work,visual,optical,station_path,inventory,stereo,out,*,workers=4):
    """Produce full-route detail moments using only registered training frames."""
    from contextlib import closing
    from simulation.carmaker.pix_cloud import database
    import csv
    import hashlib
    cv2.setNumThreads(1)
    out.mkdir(parents=True,exist_ok=True)
    with np.load(visual/'atlas.npz') as data:
        road,poses,rows,s = data['road'],data['poses'],data['row'],data['s']
    cs = np.load(station_path)
    with np.load(work/'inputs/poses.npz') as info,np.load(work/'hd/check.npz') as hd:
        excluded = {tuple(r) for r in info['ids']}
        excluded.update(map(tuple,hd['ids']))
        hashes = set(hd['hashes'])
    hashes.update(m['target'] for m in json.loads((stereo/'split.json').read_text())[:192])
    if set(map(tuple,rows[:,[0,5]])).intersection(excluded) or len(cs)!=len(poses):
        raise ValueError('invalid observation ids')
    sources = []
    donors = []
    for group,tag in enumerate(['uphill','downhill']):
        with (inventory/(tag+'.csv')).open() as file:
            identities = {int(r['id']):r['jpeg_sha1'] for r in csv.DictReader(file)}
        for i in np.flatnonzero(rows[:,0]//2==group):
            seq = int(rows[i,2])
            digest = identities[seq]
            if digest in hashes:
                raise ValueError('held-out raw image in reconstruction')
            hashes.add(digest)
            sources.append((tag,int(i),seq,digest))
            donors.append(digest)
    prior = np.load(optical/'ribbon.npy','r')[:,:,1]
    n = len(prior)
    total = np.lib.format.open_memmap(out/'observations.npy','w+',dtype='f',shape=(4,n,384))
    def strip(start):
        stop = min(n,start+19200)
        pos = s[start//10]-9
        top = s[stop//10]+9
        active = [q for q in sources if pos<=cs[q[1]]<=top]
        w,signal = total[:2,start:stop],total[2:,start:stop]
        p = prior[start:stop].copy()
        for tag in ('uphill','downhill'):
            with closing(database(tag)) as db:
                ordered = sorted((q for q in active if q[0]==tag),key=lambda x:x[2])
                for _,i,seq,digest in ordered:
                    topic,blob = db.execute('select topic_id,data from messages where id=?',(seq,)).fetchone()
                    raw = memoryview(blob)[48:]
                    if topic!=14-rows[i,0]%2 or hashlib.sha1(raw).hexdigest()!=digest:
                        raise ValueError('camera data mismatch')
                    station = int(np.searchsorted(s,cs[i]))*10
                    first = max(start,(station-336)//4*4)
                    last = min(stop,(station+336)//4*4)
                    if first>=last:
                        continue
                    # Read absolute road vertices but pass tile-local views to
                    # the accumulator. Pad shared tiles identically.
                    _raw_field(road[start//10:],
                               (first-start,last-start),poses[i],raw,p,w,signal,i%2)
        print('detail',start,stop,len(active),flush=True)
    with ThreadPoolExecutor(workers) as pool:
        list(pool.map(strip,range(0,n,19200)))
    total.flush()
    np.save(out/'donors.npy',np.asarray(donors))


def _source_detail_geometry(scene):
    """Read only the published baseline assets, including the exact UV vertices."""
    m = json.loads((scene/'atlas.json').read_text())
    fit._validate_world(m)
    return m['roads']


def _road_pages(roads):
    for row in roads:
        start = row['start']*10
        stop = row['end']*10
        lo,hi = max(0,start-4),min(roads[-1]['end']*10,stop+5)
        yield row,start,stop,lo,hi


def read_frozen_surface(scene,out):
    """Verify hashes, dimensions and redundant page padding before rebaking."""
    cv2.setNumThreads(1)
    out.mkdir(parents=True,exist_ok=True)
    roads = _source_detail_geometry(scene)
    h = roads[-1]['end']*10
    ribbon = np.lib.format.open_memmap(out/'frozen.npy',mode='w+',dtype='u1',shape=(h,384,3))
    def decode(page):
        row,first,stop,lo,hi = page
        raw,png = world._asset(scene/'tiles',row)
        im = cv2.imdecode(np.frombuffer(png,'u1'),cv2.IMREAD_COLOR)
        if im is None or im.shape!=(hi-lo,384,3) or len(raw)!=row['n']*20:
            raise ValueError('inconsistent road source')
        ribbon[first:stop] = im[first-lo:stop-lo,:,::-1]
        return im[:9].copy(), im[-9:].copy()
    last = None
    with ThreadPoolExecutor(3) as pool:
        for left,right in pool.map(decode,_road_pages(roads)):
            if last is not None and not np.array_equal(left,last):
                raise ValueError('discontinuous frozen road textures')
            last = right
    ribbon.flush()
    (out/'source-roads.json').write_text(json.dumps(roads,separators=(',',':')))


def _assess_surface(old,new,lock,core=slice(None)):
    """Check width and support in texture coordinates, prior to perspective."""
    def signal(rgb):
        y = cv2.cvtColor(rgb,cv2.COLOR_RGB2GRAY).astype('f')
        red,green,blue = cv2.split(rgb)
        line = (cv2.subtract(cv2.min(red,green),blue)>17)&(red>122)
        white = (cv2.min(cv2.min(red,green),blue)>205)
        return y-cv2.GaussianBlur(y,(13,13),2.),line,white
    a,y0,w0 = signal(old)
    b,y1,w1 = signal(new)
    if (not np.array_equal(y0,y1) or not np.array_equal(w0,w1)
            or not np.array_equal(old[lock],new[lock])):
        raise ValueError('paint support, width or protected details changed')
    if np.any((abs(a[core])<=7)&(abs(b[core])>7)):
        raise ValueError('unobserved new edge')
    return [int(y0.sum()),int(w0.sum()),int(lock.sum()),int(np.count_nonzero(old[:,:,1]!=new[:,:,1])),
            int(np.sum(abs(a)>7)),int(np.sum(abs(b)>7))]


def _area_detail(moments):
    """Low-pass JPEG contrast to the several-centimetre world footprint.

    Each fold is integrated separately. A missing observation stays missing,
    including next to a very confident neighbour.
    """
    w = moments[:2]
    averaged = np.empty_like(w)
    for target,weights,values in zip(averaged,w,moments[2:]):
        norm = cv2.GaussianBlur(weights,(5,5),.85)
        target[:] = cv2.GaussianBlur(values,(5,5),.85)*weights/np.maximum(.00001,norm)
    return w,averaged


def bake_details(scene,optical,out,*,gain=1.,workers=4):
    """Re-encode the same 223 page partitions, with the same surveyed vertices."""
    cv2.setNumThreads(1)
    roads = _source_detail_geometry(scene)
    if json.loads((out/'source-roads.json').read_text())!=roads:
        raise ValueError('frozen road source changed')
    base = np.load(out/'frozen.npy','r')
    support = np.load(optical/'ribbon.npy','r')[:,:,3]
    moments = np.load(out/'observations.npy','r')
    donors = np.load(out/'donors.npy')
    if (len(set(donors))!=len(donors) or not len(donors) or
            base.shape!=(roads[-1]['end']*10,384,3) or support.shape!=base.shape[:2]
            or moments.shape!=(4,*support.shape)):
        raise ValueError('inconsistent source support or duplicated image')
    target = np.lib.format.open_memmap(out/'surface.npy','w+',dtype='u1',shape=base.shape)
    def fit_group(section):
        start,stop = section
        lo,hi = max(0,start-96),min(len(base),stop+96)
        w,detail = _area_detail(moments[:,lo:hi])
        updated,_,_ = _add_detail(base[lo:hi],support[lo:hi],w,detail,gain=gain)
        target[start:stop] = updated[start-lo:stop-lo]
    dest = out/'tiles'
    dest.mkdir(exist_ok=True)
    def emit(page):
        row,first,stop,lo,hi = page
        mesh,_ = world._asset(scene/'tiles',row)
        # Check the whole-UV halo, including the transition between workers.
        a,b = max(0,first-8),min(len(base),stop+8)
        old,new = base[a:b],target[a:b]
        lock = _detail_lock(old,support[a:b])
        stats = _assess_surface(old,new,lock,slice(first-a,stop-a))
        ok,encoded = cv2.imencode('.png',target[lo:hi,:,::-1],[cv2.IMWRITE_PNG_COMPRESSION,1])
        if not ok:
            raise ValueError('detail encoding')
        digest = world._emit(dest,row['name'],mesh,encoded.tobytes())
        record = dict(row,sha=digest)
        mesh2,buf = world._asset(dest,record)
        pixels = cv2.imdecode(np.frombuffer(buf,'u1'),cv2.IMREAD_COLOR)
        if mesh2!=mesh or not np.array_equal(pixels,target[lo:hi,:,::-1]):
            raise ValueError('image or mesh mismatch')
        return record,stats
    with ThreadPoolExecutor(workers) as pool:
        sections = [(i,min(len(base),i+1920)) for i in range(0,len(base),1920)]
        list(pool.map(fit_group,sections))
        target.flush()
        print('reconstructed road texture',flush=True)
        pages,stats = zip(*pool.map(emit,_road_pages(roads)))
    report = dict(donors=len(donors),pages=len(pages),source_area=int(np.prod(support.shape)),
                  unchanged_paint=True,unchanged_mesh=True,added_strong_edges=0,
                  # Totals here include the checked halos.
                  audit_counts_with_halo=np.sum(stats,axis=0).tolist(),
                  changed=sum(int(np.count_nonzero(target[i:i+960,:,1]!=base[i:i+960,:,1]))
                              for i in range(0,len(base),960)))
    (out/'detail-stats.json').write_text(json.dumps(report,indent=2))
    (out/'roads.json').write_text(json.dumps(pages,separators=(',',':')))
    return report


def _detail_comparison(base,new,photo,pose,station,road,s,support):
    """Project a withheld image onto nearby texels using the measured surface."""
    begin,end = np.clip(s.searchsorted([station-11,station+11]),0,len(s)-1)
    rows = np.arange(begin*10,end*10)
    i = rows//10
    edges = road[i]+(road[i+1]-road[i])*(rows%10)[:,None,None]*.1
    ab = ((edges-pose[:3])@pose[3:12].reshape(3,3).T).astype('f')
    xyz = ab[:,:1]+(ab[:,1:]-ab[:,:1])*np.linspace(0,1,384,dtype='f')[None,:,None]
    x,y,z = cv2.split(xyz)
    h,w = photo.shape[:2]
    f = float(.5*w/np.tan(np.deg2rad(39.)))
    ratio = f/np.maximum(1.,z)
    x = x*ratio+(w-1)*.5
    y = y*ratio+(h-1)*.5
    mask = (z>2.)&(z<8.)&(x>14)&(x<w-15)&(y>14)&(y<h-15)
    mask &= ~_detail_lock(base[rows],support[rows])
    mask[:8]=False
    mask[-8:]=False
    if not mask.any():
        return None
    reference = cv2.remap(photo,x,y,cv2.INTER_LINEAR)
    def high(rgb):
        lum = cv2.cvtColor(rgb,cv2.COLOR_RGB2GRAY).astype('f')
        return (lum-cv2.GaussianBlur(lum,(13,13),2.))[mask]
    target = high(reference)
    def measure(rgb):
        signal = high(rgb[rows])
        norm = np.sqrt(np.mean(signal*signal)*np.mean(target*target))
        return [np.sqrt(np.mean(signal*signal)),np.mean(signal*target)/max(1e-7,norm),
                np.mean(abs(signal-target)),np.sum((abs(signal)>7.)&(abs(target)<2.))]
    return [int(mask.sum()),*measure(base),*measure(new)]


def validate_details(work,visual,optical,out):
    """Keep the HD and original reference batches separate, including dark views.

    This is a texture diagnostic. Projection alone does not establish visibility
    of the road behind a foreground object or near the edge of the lane.
    """
    cv2.setNumThreads(1)
    with np.load(visual/'atlas.npz') as a:
        road,s,rows = a['road'],a['s'],a['row']
    base = np.load(out/'frozen.npy','r')
    new = np.load(out/'surface.npy','r')
    support = np.load(optical/'ribbon.npy','r')[:,:,3]
    train = set(map(tuple,rows[:,[0,5]]))
    donors = set(np.load(out/'donors.npy'))
    def evaluate(tag,images,poses,stations,ids):
        if train.intersection(map(tuple,ids)):
            raise ValueError('training camera in evaluation data')
        results = [_detail_comparison(base,new,image,pose,station,road,s,support)
                   for image,pose,station in zip(images,poses,stations)]
        kept = np.array([q is not None for q in results])
        if not kept.any():
            raise ValueError('no usable road samples')
        data = np.array([q for q in results if q is not None])
        if np.any(data[:,8]>data[:,4]):
            raise ValueError('additional spurious high-contrast detail')
        np.savez(out/('detail-'+tag+'.npz'),selected=kept,ids=ids,stations=stations,values=data)
        delta = data[:,6]-data[:,2]
        m = data.mean(0)
        return dict(total=len(results),with_asphalt=len(data),
                    rms=m[[1,5]].tolist(),correlation=m[[2,6]].tolist(),
                    absolute_error=m[[3,7]].tolist(),false_edges=m[[4,8]].tolist(),
                    improved=int(np.sum(delta>0)),declined=int(np.sum(delta<0)),
                    worst_station=float(stations[kept][delta.argmin()]),
                    worst_correlation_delta=float(delta.min()))
    with np.load(work/'hd/check.npz') as hd:
        if donors.intersection(hd['hashes']):
            raise ValueError('test image digest in detail source')
        report = dict(native=evaluate('native',hd['photos'],hd['poses'],hd['s'],hd['ids']))
    print(report,flush=True)
    with np.load(work/'inputs/poses.npz') as meta, np.load(work/'references.npz') as real:
        np.testing.assert_array_equal(meta['ids'],real['ids'])
        report['original'] = evaluate('original',real['rgb'],meta['held'],meta['held_s'],meta['ids'])
    (out/'detail-check.json').write_text(json.dumps(report,indent=2))
    return report


def _corner_candidates(rgb):
    """Small warm islands, only for subsequent source-camera checks."""
    r,g,b=cv2.split(rgb)
    warm=(cv2.subtract(r,b)>37)&(cv2.subtract(r,g)>12)
    warm[:,:30]=False
    warm[:,-30:]=False
    n,labels,stats,_=cv2.connectedComponentsWithStats(warm.astype('u1'),8)
    for j in range(1,n):
        left,top,w,h,count=map(int,stats[j])
        if not (16<=count<=3200 and w<=62 and h<=115):
            continue
        crop=np.s_[top:top+h,left:left+w]
        core=labels[crop]==j
        score=cv2.subtract(r[crop],b[crop])
        dy,dx=np.unravel_index(np.argmax(score*core),core.shape)
        yield (int(top+dy),int(left+dx)),(top,left,core)


def _project_strip(points,cameras):
    if __package__:
        from .pix_fit_detail import _sensor_pixels
    else:
        from pix_fit_detail import _sensor_pixels
    delta=points[None]-cameras[:,None,:3]
    p=np.einsum('ctn,cmn->ctm',delta,cameras[:,3:12].reshape(-1,3,3))
    z=np.maximum(1.,p[:,:,2])
    lens=[None]*12+[val[:,None] for val in cameras[:,12:].T]
    u,v=_sensor_pixels(lens,p[:,:,0]/z,p[:,:,1]/z)
    valid=(p[:,:,2]>1.)&(np.max(abs(p[:,:,:2]),axis=2)<1.4*z)
    margin=np.minimum(1023.5-abs(u-1023.5),767.5-abs(v-767.5))
    return u,v,np.linalg.norm(delta,axis=2),np.where(valid,margin,-1.)


def _restore_samples(prior,core,photos,lock,passes):
    """Fit exposure off the suspect footprint. Never extrapolate across a missing ray."""
    if (prior.ndim!=3 or prior.shape[2]!=3 or core.shape!=prior.shape[:2]
            or lock.shape!=core.shape or prior.dtype!=np.uint8):
        raise ValueError('inconsistent road patch')
    if len(photos)<3 or np.any(core&lock):
        return prior
    dist=cv2.distanceTransform((~core).astype('u1'),cv2.DIST_L2,5)
    ring=(dist>=9)&(dist<=14)&~lock
    if ring.sum()<60:
        return prior
    aligned=[]
    groups=[]
    if len(passes)!=len(photos):
        raise ValueError("missing capture directions")
    for image,trip in zip(photos,passes):
        if image.shape!=prior.shape or image.dtype!=prior.dtype:
            raise ValueError('inconsistent projected photograph')
        rgb=image.astype('f')
        shift=np.median(prior[ring]-rgb[ring],axis=0)
        if (abs(shift).max()>75 or np.max(np.abs(shift-np.mean(shift)))>18):
            continue
        aligned.append(rgb+shift)
        groups.append(trip)
    if len(aligned)<3 or set(groups)!={0,1}:
        return prior
    data=np.stack(aligned)
    ref=np.median(data,axis=0)
    deviation=np.max(abs(data-ref),axis=3)
    r,g,b=ref.transpose(2,0,1)
    # A painted stripe, high uncertainty or inconsistent shadows veto a change.
    valid=((deviation<=16).sum(0)>=3)&(r-b<33)&(np.minimum(r,g)-b<=17)&(b<199)
    for trip in (0,1):
        valid&=(deviation[np.asarray(groups)==trip]<=16).any(0)
    valid&=~lock
    if valid[core].mean()<.8:
        return prior
    coverage=cv2.GaussianBlur(valid.astype('f'),(5,5),1.)
    alpha=np.clip((9.-dist)/5.,0.,1.)*coverage*valid
    return np.clip(np.rint(prior+alpha[:,:,None]*(ref-prior)),0,255).astype('u1')


def verify_corner_paint(scene,atlas,station,excluded,sources,out,*,workers=3,blocks=None):
    """Replace camera-fixed colour contamination only with confirmed physical UV samples.

    This calibration applies to the first uphill sensor of the paired TM99
    acquisition. Never use the contaminated image as a replacement source.
    Other portions of the same run and opposite travel must both support a
    correction. The input scene, masks, mesh and source photos stay immutable.
    """
    import hashlib
    from functools import lru_cache
    cv2.setNumThreads(1)
    if list(atlas['names'])!=['uphill-1-rgb.npy','uphill-2-rgb.npy',
                             'downhill-1-rgb.npy','downhill-2-rgb.npy']:
        raise ValueError('unknown sensor layout for corner calibration')
    row=atlas['row']
    poses=atlas['poses']
    group=row[:,0]
    ids=json.loads((sources/'ids.json').read_text())
    if (station.shape!=(len(row),) or poses.shape!=(len(row),17)
            or not np.isfinite(station).all() or not np.isfinite(poses).all()
            or excluded.ndim!=2 or excluded.shape[1]!=2 or not len(excluded)
            or set(map(tuple,row[:,[0,5]]))&set(map(tuple,excluded))
            or len(ids)!=len(row) or len(set(ids.values()))!=len(row)):
        raise ValueError('bad or overlapping camera inputs')
    roads=_source_detail_geometry(scene)
    pages=list(_road_pages(roads))
    ribbon=np.empty((roads[-1]['end']*10,384,3),'u1')
    rim=np.empty((roads[-1]['end']+1,2,3),'f')
    def read(page):
        record,a,b,lo,hi=page
        mesh,data=world._asset(scene/'tiles',record)
        uv=np.frombuffer(mesh,'<f4').reshape(-1,2,5)
        src=cv2.imdecode(np.frombuffer(data,'u1'),1)
        if src.shape!=(hi-lo,384,3) or len(uv)!=record['n']//2:
            raise ValueError('wrong camera surface dimensions')
        ribbon[a:b]=src[a-lo:b-lo,:,::-1]
        return uv[:,:,:3],src[:9],src[-9:]
    previous=None
    with ThreadPoolExecutor(workers) as pool:
        for (_,a,b,_,_),(verts,head,tail) in zip(pages,pool.map(read,pages)):
            if a and (not np.array_equal(head,previous) or not np.array_equal(verts[0],rim[a//10])):
                raise ValueError('discontinuous road')
            rim[a//10:b//10+1]=verts
            previous=tail
    def projectable(yy,xx):
        k=yy//10
        edges=rim[k]+(rim[k+1]-rim[k])*(yy%10)[:,None,None]/10.
        return edges[:,0]+(edges[:,1]-edges[:,0])*(xx/383.)[:,None]
    def inspect(j):
        @lru_cache(maxsize=15)
        def photo(i):
            payload=(sources/f'{i}.jpg').read_bytes()
            if hashlib.sha1(payload).hexdigest()!=ids[str(i)]:
                raise ValueError('stale camera input')
            # Area downsampling avoids aliasing a near, oblique road sample.
            pic=cv2.imdecode(np.frombuffer(payload,'u1'),cv2.IMREAD_REDUCED_COLOR_2)
            if pic is None or pic.shape!=(768,1024,3):
                raise ValueError('unexpected image calibration')
            return pic
        _,a,b,_,_=pages[j]
        lower=max(0,a-120)
        image=ribbon[lower:b+120]
        # Keep persistent paint strokes and white or saturated highlights.
        r,g,blue=cv2.split(image)
        paint=((cv2.subtract(cv2.min(r,g),blue)>17)&(r>122)).astype('u1')
        stroke=cv2.morphologyEx(paint,cv2.MORPH_CLOSE,np.ones((9,3),'u1'))
        n,labels,stats,_=cv2.connectedComponentsWithStats(stroke,8)
        protected=(stats[labels,cv2.CC_STAT_HEIGHT]>115)&(labels!=0)
        lock=cv2.dilate((protected|(cv2.min(cv2.min(r,g),blue)>205)).astype('u1'),
                        np.ones((7,7),'u1')).astype(bool)
        patches=[]
        for (py,px),(top,left,core) in _corner_candidates(image):
            if not a<=lower+py<b:
                continue
            rows,cols=core.shape
            if top<15 or top+rows+15>len(image):
                continue
            point=projectable(np.array([lower+py]),np.array([px]))
            nearby=np.flatnonzero(abs(station-(lower+py)*.025)<32)
            u,v,d,edge=(z[:,0] for z in _project_strip(point,poses[nearby]))
            channel=group[nearby]
            # Localised in the raw 2048x1536 sensor, never by road station.
            corner=((channel==0)&(u>=1800)&(v>=1180)&(edge>=8)&(d<3.4))
            if not corner.any():
                continue
            k=np.argmin(np.where(corner,(u-1934)**2+(v-1410)**2,np.inf))
            contaminant=photo(int(nearby[k]))
            col,rr=int(u[k]/2),int(v[k]/2)
            val=np.median(contaminant[rr-2:rr+3,col-2:col+3],axis=(0,1))
            if val[2]-val[0]<58 or val[2]-val[1]<20:
                continue
            ys=slice(top-15,top+rows+15)
            xs=slice(left-15,left+cols+15)
            old=image[ys,xs]
            yy,xx=np.mgrid[ys,xs]
            xyz=projectable(yy.ravel()+lower,xx.ravel())
            ids_used=[]
            views=[]
            # Two passes sample different lighting. Reject candidate windows
            # near any camera border or the calibrated static occluder.
            for trip in (0,1):
                valid=((channel//2==trip)&(edge>=30)&(d<28)&(nearby!=nearby[k]))
                valid&=~((channel==0)&(u>1660)&(v>900))
                count=0
                for z in np.argsort(np.where(valid,d,np.inf)):
                    if not valid[z] or count==3:
                        break
                    q=int(nearby[z])
                    pu,pv,dist,gap=_project_strip(xyz,poses[q:q+1])
                    if (gap.min()<8 or (group[q]==0 and ((pu>1640)&(pv>870)).any())):
                        continue
                    coord=lambda z: ((z.reshape(yy.shape)-.5)*.5).astype('f')
                    raw=cv2.remap(photo(q),coord(pu),coord(pv),cv2.INTER_LINEAR)
                    ids_used.append(q)
                    views.append(raw[:,:,::-1])
                    count+=1
            evidence=dict(page=int(j),row=int(py+lower),column=int(px),bad=int(nearby[k]),
                          pixel=[round(float(u[k]),1),round(float(v[k]),1)],
                          donors=ids_used,changed=0)
            edit=None
            if {int(group[q])//2 for q in ids_used}=={0,1}:
                new=_restore_samples(old,np.pad(core,15),views,lock[ys,xs],[int(group[q])//2 for q in ids_used])
                evidence['changed']=int(np.any(new!=old,axis=2).sum())
                if evidence['changed']:
                    edit=(yy+lower,xx,new)
            patches.append((evidence,edit))
        photo.cache_clear()
        return patches
    with ThreadPoolExecutor(workers) as pool:
        checked=list(pool.map(inspect,range(len(pages)) if blocks is None else blocks))
    target=ribbon.copy()
    report=[]
    for patches in checked:
        for record,patch in patches:
            report.append(record)
            if patch is not None:
                yy,xx,new=patch
                mask=np.any(new!=ribbon[yy,xx],axis=2)
                target[yy[mask],xx[mask]]=new[mask]
    out.mkdir(parents=True,exist_ok=True)
    dest=out/'tiles'
    dest.mkdir(exist_ok=True)
    def save(page):
        old,a,b,lo,hi=page
        src=scene/'tiles'/(old['name']+'.js')
        mesh,_=world._asset(scene/'tiles',old)
        if np.array_equal(target[lo:hi],ribbon[lo:hi]):
            if not (dest/src.name).exists():
                (dest/src.name).hardlink_to(src)
            world._asset(dest,old)
            return old
        ok,png=cv2.imencode('.png',target[lo:hi,:,::-1],[cv2.IMWRITE_PNG_COMPRESSION,1])
        if not ok:
            raise ValueError('road page encoding failed')
        record=dict(old,sha=world._emit(dest,old['name'],mesh,png.tobytes()))
        raw,buf=world._asset(dest,record)
        if raw!=mesh or not np.array_equal(cv2.imdecode(np.frombuffer(buf,'u1'),1),target[lo:hi,:,::-1]):
            raise ValueError('bad corrected road page')
        return record
    with ThreadPoolExecutor(workers) as pool:
        result=list(pool.map(save,pages))
    (out/'sources.json').write_text(json.dumps(report,indent=1))
    (out/'roads.json').write_text(json.dumps(result,separators=(',',':')))
    return report
