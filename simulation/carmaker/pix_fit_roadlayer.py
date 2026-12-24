"""Fit road detail to the measured triangles in the frozen TM99 atlas.

Keep the geometry, UVs and directional illumination volume fixed. Decode
the full JPEGs of the registered production cameras only, never renders.
The third observation group is held out of the texture fit for diagnostics.
"""
from concurrent.futures import ThreadPoolExecutor
from contextlib import closing
import hashlib
import json
import time

import cv2
import numpy as np

from . import pix_fit_detail as detail, pix_fit_surface as surface, pix_fit_world as world


def _split(rows,digests,identities,excluded,blocked):
    """Require both sensor identities and content to be disjoint."""
    if (len(rows)!=len(digests) or not np.array_equal(identities,rows[:,[0,5]])
            or len({tuple(a) for a in identities})!=len(rows)
            or len(set(digests))!=len(rows) or len(set(map(tuple,excluded)))!=251
            or set(map(tuple,identities)).intersection(map(tuple,excluded))
            or set(digests).intersection(blocked)):
        raise ValueError('unverified camera split or duplicate JPEG')
    # Each channel contributes to both fitting groups. Successive captures
    # are displaced along the road; each exposure votes only once.
    group = np.full(len(rows),-1,'i1')
    for ch in range(4):
        ids = np.flatnonzero(rows[:,0]==ch)
        phase = np.arange(len(ids))
        group[ids] = np.where((phase+ch*3)%9==0,2,phase%2)
    if np.any(group<0):
        raise ValueError('unknown camera')
    return group


def _inputs(work,visual,station_file,stereo,source):
    with np.load(visual/'atlas.npz') as f, np.load(source) as d:
        road,poses,rows,s = f['road'],f['poses'],f['row'],f['s']
        digests,identities,excluded = d['digests'],d['ids'],d['held']
    with np.load(work/'hd/check.npz') as checks, np.load(work/'inputs/poses.npz') as track:
        reserved = np.unique(np.vstack([checks['ids'],track['ids']]),axis=0)
        blocked = set(checks['hashes'])
    blocked.update(i['target'] for i in json.loads((stereo/'split.json').read_text())[:192])
    if len(blocked)!=251 or not np.array_equal(reserved,excluded):
        raise ValueError('incomplete camera exclusion')
    groups = _split(rows,digests,identities,excluded,blocked)
    cs = np.load(station_file)
    if len(cs)!=len(rows) or len(poses)!=len(rows) or not np.isfinite(cs).all():
        raise ValueError('camera pose mismatch')
    return road,s,poses,rows,cs,digests,groups


def _triangle(road,t,u):
    """Interpolate the rendered L0,R0,L1 / L1,R0,R1 triangle strip exactly."""
    k = np.floor(t).astype('i4')
    f = (t-k)[:,None,None]
    lateral = u[None,:,None]
    a,b = road[k,:1],road[k,1:]
    c,d = road[k+1,:1],road[k+1,1:]
    return a+(c-a)*f+(b-a)*lateral+np.maximum(f+lateral-1.,0.)*(d-c-b+a)


def _project(road,pose,station,start,end):
    """True texture centres at 2x density. Upsample lens coordinates only."""
    lo = max(start,station-704)
    hi = min(end,station+704)
    if hi<=lo:
        return
    # UV coordinate (j+.5)/768 corresponds to original grid coordinate j/2-.25.
    t = np.clip(((np.arange(lo-4,hi+4,4)+1.5)*.5-.25)/10.,0.,len(road)-1.000001)
    a = ((np.arange(-4,772,4)+1.5)*.5-.25)/383.
    pts = _triangle(road,t,a)
    x,y,z = cv2.split(((pts-pose[:3])@pose[3:12].reshape(3,3).T).astype('f'))
    inv = 1./np.maximum(1.,z)
    u,v = detail._sensor_pixels(pose.astype('f'),x*inv,y*inv)
    d = cv2.magnitude(cv2.magnitude(x,y),z)
    border = np.minimum(1023.5-abs(u-1023.5),767.5-abs(v-767.5))
    # A grazing ray gives few longitudinal samples per metre. Weight the
    # projected area of each world texel using the lens Jacobian.
    ux,uy = cv2.Sobel(u,-1,1,0,scale=1./32),cv2.Sobel(u,-1,0,1,scale=1./32)
    vx,vy = cv2.Sobel(v,-1,1,0,scale=1./32),cv2.Sobel(v,-1,0,1,scale=1./32)
    density = np.abs(ux*vy-uy*vx)
    weight = np.clip((border-8.)/105.,0.,1.)*np.clip((8.-d)/4.,0.,1.)
    weight *= np.clip((density-.17)/1.8,0.,1.)
    weight[(z<1.)|(np.abs(x*inv)>.98)|(np.abs(y*inv)>.72)] = 0.
    rows,cols = np.nonzero(weight>.015)
    if len(rows)<20:
        return
    start_y,last_y = max(0,rows.min()-3),min(len(t)-1,rows.max()+2)
    start_x,last_x = max(0,cols.min()-3),min(len(a)-1,cols.max()+2)
    dst = (slice(lo-start+4*start_y,lo-start+4*(last_y-1)),slice(4*start_x,4*(last_x-1)))
    def grid(values):
        part = values[start_y:last_y+1,start_x:last_x+1]
        return cv2.resize(part,None,fx=4,fy=4,interpolation=cv2.INTER_LINEAR)[4:-4,4:-4]
    return dst,grid(u),grid(v),grid(weight)


def _band(gray):
    return gray-cv2.GaussianBlur(gray,(25,25),4.)


def _observe(texture,prior,weight):
    """Estimate a bounded per-view registration offset from stable contrasts.

    No local warps. Reject large residuals from cars, shadows and occluders.
    """
    gray = cv2.GaussianBlur(texture.astype('f'),(5,5),.68)
    high = _band(gray)
    valid = cv2.erode((weight>.025).astype('u1'),np.ones((17,17),'u1'))
    w = weight*valid
    w *= np.clip(1.-np.square((gray-high-prior)/55.),0.,1.)
    w[(gray<12.)|(gray>236.)] = 0.
    offset = (0,0)
    if min(w.shape)>=60:
        # At most 4 texels (~5 cm). The texture is moved into the survey,
        # never the other way around. Comparable peaks keep the original pose.
        a = np.clip(_band(prior),-14.,14.)*w
        b = np.clip(high,-14.,14.)*w
        score = cv2.matchTemplate(a,b[4:-4,4:-4],cv2.TM_CCORR_NORMED)
        _,best,_,where = cv2.minMaxLoc(score)
        if best>.23 and best>score[4,4]+.022:
            ix,iy = where
            offset = iy-4,ix-4
            w[:4] = w[-4:] = 0.
            w[:,:4] = w[:,-4:] = 0.
            w = np.roll(w,offset,(0,1))
            high = np.roll(high,offset,(0,1))
    return w,high.clip(-28.,28.),offset


def _sample(inputs,base,pages,out,*,workers=3):
    from .pix_cloud import database
    road,s,poses,rows,cs,digests,groups = inputs
    tic = time.monotonic()
    station = np.searchsorted(s,cs)*20
    def fit(page):
        j,start,stop = page
        first = start*20-96
        end = stop*20+96
        prior = cv2.cvtColor(base[first//2:end//2],cv2.COLOR_RGB2GRAY)
        prior = cv2.resize(prior.astype('f'),None,fx=2,fy=2,interpolation=cv2.INTER_LINEAR)
        shape = (3,2,*prior.shape)
        values = np.zeros(shape,'f')
        take = np.flatnonzero((station>first-704)&(station<end+704))
        used = []
        for direction,tag in enumerate(('uphill','downhill')):
            subset = take[rows[take,0]//2==direction]
            with closing(database(tag)) as bag:
                for i in subset[np.argsort(rows[subset,2])]:
                    field = _project(road,poses[i],station[i],first,end)
                    if field is None:
                        continue
                    loc,u,v,w = field
                    topic,blob = bag.execute('select topic_id,data from messages where id=?',
                                             (int(rows[i,2]),)).fetchone()
                    jpeg = memoryview(blob)[48:]
                    if topic!=14-rows[i,0]%2 or hashlib.sha1(jpeg).hexdigest()!=digests[i]:
                        raise ValueError('raw source identity mismatch')
                    im = cv2.imdecode(np.frombuffer(jpeg,'u1'),cv2.IMREAD_GRAYSCALE)
                    if im is None or im.shape!=(1536,2048):
                        raise ValueError('source JPEG dimensions')
                    pic = cv2.remap(im,u,v,cv2.INTER_LINEAR)
                    wt,band,shift = _observe(pic,prior[loc],w)
                    layer = values[groups[i]]
                    layer[0][loc] += wt
                    layer[1][loc] += band*wt
                    used.append([i,groups[i],*shift])
        np.savez(out/f'{j:03d}.npz',ids=used,start=start,stop=stop,first=first,end=end,values=values)
        print('measure',j,len(used),np.max(values[:,0],axis=(1,2)),round(time.monotonic()-tic,2),flush=True)
    with ThreadPoolExecutor(workers) as pool:
        list(pool.map(fit,pages))


def measure(work,visual,stations,stereo,optical,scene,out,centers,*,workers=3):
    cv2.setNumThreads(1)
    src = work/'next'
    inputs = _inputs(work,visual,stations,stereo,src/'round2/detail/donors.npz')
    roads = surface._source_detail_geometry(scene)
    if json.loads((src/'surface/source-roads.json').read_text())!=roads:
        raise ValueError('unexpected frozen road revision')
    base = np.load(src/'surface/frozen.npy','r')
    if base.shape!=(roads[-1]['end']*10,384,3) or np.load(
            optical/'ribbon.npy','r').shape!=(*base.shape[:2],4):
        raise ValueError('inconsistent road support')
    windows = []
    for x in centers:
        j = int(inputs[1].searchsorted(x))//192
        if not 2<=j<len(roads)-2 or any(abs(u-j)<3 for u,_,_ in windows):
            raise ValueError('overlapping or unsupported road campaigns')
        windows.append((j,roads[j-1]['start'],roads[j+1]['end']))
    out.mkdir(parents=True,exist_ok=True)
    (out/'windows.json').write_text(json.dumps(windows))
    _sample(inputs,base,windows,out,workers=workers)


def _protect(rgb,support):
    r,g,b = cv2.split(rgb)
    yellow = (cv2.subtract(cv2.min(r,g),b)>17)&(r>=118)
    yellow |= (cv2.subtract(r,b)>24)&(cv2.subtract(g,b)>13)&(g>78)
    white = cv2.min(cv2.min(r,g),b)>193
    hard = (support==0)|yellow|white|(g<20)
    return cv2.dilate(hard.astype('u1'),np.ones((5,5),'u1'))>0


def _native_votes(values):
    """Integrate only observed flux and support over each frozen texel.

    Coarsening a mean directly would give an unsupported subpixel a vote.
    Never run the reference colour or the material mask through a resize.
    """
    if (values.ndim!=4 or values.shape[:2]!=(3,2) or
            any(n%2 for n in values.shape[-2:]) or not np.isfinite(values).all()
            or (values[:,0]<0).any()):
        raise ValueError('invalid supersampled observation field')
    rows,cols = values.shape[-2:]
    return np.stack([cv2.resize(plane,(cols//2,rows//2),interpolation=cv2.INTER_AREA)
                     for plane in values.reshape(6,rows,cols)]).reshape(3,2,rows//2,cols//2)


def _signal(gray,native):
    return gray-cv2.GaussianBlur(gray,(13,13),2.) if native else _band(gray)


def _combine(prior,support,observed,gain,method='contrast'):
    if (prior.ndim!=3 or prior.shape[2]!=3 or prior.dtype!=np.uint8 or
            support.shape!=prior.shape[:2] or observed.shape!=(2,2,*support.shape)
            or not np.isfinite(observed).all() or (observed[:,0]<0).any() or not 0.<gain<=1.):
        raise ValueError('invalid road observations')
    lock = _protect(prior,support)
    gray = cv2.cvtColor(prior,cv2.COLOR_RGB2GRAY).astype('f')
    native = method=='native'
    base = _signal(gray,native)
    strength = observed[:,0]
    a,b = observed[:,1]/np.maximum(.0001,strength)
    def avg(x):
        return cv2.boxFilter(x,-1,(11,11) if native else (19,19))
    correlation = avg(a*b)/np.sqrt((avg(a*a)+.09)*(avg(b*b)+.09))
    if method=='contrast':
        reliability = np.clip((np.minimum(*strength)-.03)/.32,0.,1.)
        reliability *= np.clip((correlation-.12)/.45,0.,1.)
        reliability *= np.clip(1.-abs(a-b)/(7.+np.minimum(abs(a),abs(b))),0.,1.)
        # An independent exposure must support the contrast polarity and amplitude.
        value = np.sign(a)*np.minimum(abs(a),abs(b))
        extra = np.maximum(0.,abs(value)-abs(base))
        delta = gain*reliability*np.sign(a)*extra.clip(0.,5.)
        delta[(a*b<=0)|(value*base<-.15)|lock] = 0.
    elif method in ('registered','native'):
        # A camera offset has residual uncertainty even after registration.
        # Match the two independent groups at 3 cm scale before transferring
        # their shared band. Raw per-texel noise must not sharpen asphalt.
        smooth = lambda x: cv2.GaussianBlur(x,(0,0),1.2 if native else 2.4)
        m,n = smooth(a),smooth(b)
        value = np.sign(m)*np.minimum(abs(m),abs(n))
        if native:
            # Native texels cover four camera sub-samples. Require strong
            # repeated observations and preserve the existing polarity.
            reliability = np.clip((np.minimum(*strength)-.35)/1.24,0.,1.)
            reliability *= np.clip((correlation-.61)/.25,0.,1.)
            value = np.sign(m)*np.minimum(1.1*abs(value),.5*abs(m+n))
        else:
            reliability = np.clip((np.minimum(*strength)-.10)/.85,0.,1.)
            reliability *= np.clip((correlation-.38)/.37,0.,1.)
        reliability *= np.clip(1.-abs(m-n)/(5.+np.minimum(abs(m),abs(n))),0.,1.)
        shared = (m*n>0.)&(m*base>(0. if native else -.15))&(reliability>0.)&(~lock)
        delta = gain*reliability*(value-.8*smooth(base)-.2*base)
        delta[~shared] = 0.
        delta = cv2.GaussianBlur(delta,(5,5),.5 if native else .8).clip(-4.,4.)
        delta[~shared] = 0.
    else:
        raise ValueError('unknown road texture method')
    # Taper exactly to the adjacent unmodified pages and preserve material masks.
    scale = 2 if native else 1
    taper = np.clip((np.minimum(np.arange(len(delta)),np.arange(len(delta))[::-1])*scale-120.)/128.,0.,1.)
    delta = np.rint(delta*taper[:,None]).astype('i2')
    near = gray-cv2.GaussianBlur(gray,(13,13),2.)
    # Bound perturbations within the entire edge detector footprint. This
    # avoids moving a rejected edge into the next footprint by subtraction.
    kernel = np.ones((13,13),'u1')
    if method=='contrast':
        room = cv2.erode(np.floor((7.-abs(near)-.02)*.5).clip(0.,3.),kernel).astype('i2')
        delta = np.minimum(np.maximum(delta,-room),room)
    # Revoke only those real observations that cause a changed edge,
    # together with their entire footprint. Both gains and losses count.
    for _ in range(24):
        corrected = (prior.astype('i2')+delta[:,:,None]).clip(0,255).astype('u1')
        y = cv2.cvtColor(corrected,cv2.COLOR_RGB2GRAY).astype('f')
        edges = (np.abs(y-cv2.GaussianBlur(y,(13,13),2.))>7.)!=(abs(near)>7.)
        if not np.any(edges):
            return corrected,lock
        delta[cv2.dilate(edges.astype('u1'),kernel)>0] = 0
    raise ValueError('new unsupported contours')


def _diagnostic(old,new,validation,lock,native=False):
    mask = (validation[0]>.045)&(~lock)
    ref = validation[1][mask]/validation[0][mask]
    def stats(x):
        y = _signal(cv2.cvtColor(x,cv2.COLOR_RGB2GRAY).astype('f'),native)[mask]
        a,b = float((ref*ref).mean()),float((y*y).mean())
        return dict(rms=b**.5,correlation=float((ref*y).mean())/max(.00001,(a*b)**.5),
                    mae=float(abs(ref-y).mean()))
    if not np.any(mask):
        return dict(samples=0)
    return dict(samples=int(mask.sum()),old=stats(old),new=stats(new))


def bake(work,optical,scene,out,*,workers=3,gain=.95,method='contrast'):
    """Emit only new textures. The original road strip and all UVs are identical."""
    cv2.setNumThreads(1)
    frozen = work/'next/surface'
    roads = surface._source_detail_geometry(scene)
    if json.loads((frozen/'source-roads.json').read_text())!=roads:
        raise ValueError('unexpected frozen road revision')
    image = np.load(frozen/'frozen.npy','r')
    support = np.load(optical/'ribbon.npy','r')[:,:,3]
    windows = json.loads((out/'windows.json').read_text())
    measurements = out
    native = method=='native'
    step = 2 if native else 1
    if method in ('registered','native'):
        out = out/method
        out.mkdir(exist_ok=True)
    dest = out/'tiles'
    dest.mkdir(exist_ok=True)
    def build(section):
        center,start,stop = section
        with np.load(measurements/f'{center:03d}.npz') as source:
            first,end = int(source['first']),int(source['end'])
            values = source['values']
            used = source['ids']
        if first!=20*start-96 or end!=20*stop+96:
            raise ValueError('sampling window mismatch')
        part = slice(first//2,end//2)
        if native:
            ref = image[part]
            mask = support[part]
            values = _native_votes(values)
        else:
            ref = cv2.resize(image[part],None,fx=2,fy=2,interpolation=cv2.INTER_LINEAR)
            mask = cv2.resize(support[part],None,fx=2,fy=2,interpolation=cv2.INTER_NEAREST)
        result,protect = _combine(ref,mask,values[:2],gain,method)
        audit = surface._assess_surface(ref,result,protect)
        report = _diagnostic(ref,result,values[2],protect,native)
        report.update(page=center,audit=audit,groups=np.bincount(used[:,1],minlength=3).tolist(),
                      shifted=int(np.any(used[:,2:]!=0,axis=1).sum()))
        records = []
        prev = None
        for k in range(center-1,center+2):
            row = roads[k]
            a,b = row['start']*20-8-first,row['end']*20+10-first
            texture = result[a//step:b//step]
            halo = 18//step
            if prev is not None and not np.array_equal(prev,texture[:halo]):
                raise ValueError('discontinuous road overlap')
            prev = texture[-halo:]
            mesh,buf = world._asset(scene/'tiles',row)
            old = cv2.imdecode(np.frombuffer(buf,'u1'),cv2.IMREAD_COLOR)
            if not np.array_equal(old,image[(a+first)//2:(b+first)//2,:,::-1]):
                raise ValueError('texture origin mismatch')
            ok,png = cv2.imencode('.png',texture[:,:,::-1],[cv2.IMWRITE_PNG_COMPRESSION,1])
            if not ok or np.prod(texture.shape[:2])>=1<<22:
                raise ValueError('invalid texture')
            info = dict(row,sha=world._emit(dest,row['name'],mesh,png.tobytes()))
            checked,payload = world._asset(dest,info)
            restored = cv2.imdecode(np.frombuffer(payload,'u1'),cv2.IMREAD_COLOR)
            if checked!=mesh or not np.array_equal(restored,texture[:,:,::-1]):
                raise ValueError('geometry or image changed')
            records.append((k,info))
        print('page',center,report,flush=True)
        return report,records
    with ThreadPoolExecutor(workers) as pool:
        batches = list(pool.map(build,windows))
    changed = []
    for _,records in batches:
        for index,row in records:
            roads[index] = row
            changed.append(row)
    report = dict(density=2//step,method=method,gain=gain,protected_paint=True,added_strong_edges=0,
                  geometry='unchanged',areas=[item[0] for item in batches])
    (out/'stats.json').write_text(json.dumps(report,indent=2))
    (out/'changes.json').write_text(json.dumps(changed,indent=2))
    (out/'roads.json').write_text(json.dumps(roads,separators=(',',':')))
    return report
