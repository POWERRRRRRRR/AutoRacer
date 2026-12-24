"""Offline coloured LiDAR conditioning for paired TM99 video experiments.

The geometric input is independent of the video model. A measured, coloured
point image and an exposure-matched RGB condition are separate products.
Neither is an inference result. No checkpoint or driving interface is used.
"""
import hashlib
import json
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import cv2 as cv
import numpy as np


def _digest(path):
    h = hashlib.sha256()
    with path.open('rb') as f:
        for b in iter(lambda: f.read(4 << 20), b''):
            h.update(b)
    return h.hexdigest()


def _front(xyz, eye, rotation, shape, lens, radius):
    """Nearest surface in camera z. Lens centers are on the pixel-edge grid."""
    h, w = shape
    fx, fy, cx, cy = lens
    if (not np.isfinite(lens).all() or min(fx, fy) <= 0 or not 0 <= radius <= 16
            or eye.shape != (3,) or rotation.shape != (3, 3)
            or not np.allclose(rotation @ rotation.T, np.eye(3), atol=1e-5)
            or np.linalg.det(rotation) < .99 or not np.isfinite(eye).all()
            or xyz.ndim != 2 or xyz.shape[1] != 3 or not np.isfinite(xyz).all()):
        raise ValueError('invalid camera or survey points')
    x, y, z = ((xyz-eye) @ rotation.T).T
    keep = (z > .2) & (z <= 90.)
    den = np.maximum(z, .2)
    u = np.floor(fx*x/den+cx).astype(np.int32)+radius
    v = np.floor(fy*y/den+cy).astype(np.int32)+radius
    a, b = h+2*radius, w+2*radius
    src = np.flatnonzero(keep & (u >= 0) & (u < b) & (v >= 0) & (v < a))
    if len(src) >= 2**24:
        raise ValueError('too many visible point ranks for float32')
    order = src[np.argsort(z[src], kind='stable')]
    # Ranks are exact float32 integers. Expand a point only after assigning depth,
    # including uncoloured points, which must hide all further returns.
    ranks = np.full((a,b), len(order), 'f')
    np.minimum.at(ranks, (v[order],u[order]), np.arange(len(order), dtype='f'))
    if radius:
        dr = 2*radius+1
        ranks = cv.erode(ranks, cv.getStructuringElement(cv.MORPH_ELLIPSE, (dr,dr)))
    ix = ranks[radius:radius+h,radius:radius+w].astype(np.int32)
    ids = np.r_[order.astype(np.int32), np.int32(-1)][ix]
    depth = np.r_[z.astype('f'), np.float32(0)][ids]
    return ids, depth


def _consensus(ids, count):
    """A point earns at most one vote per frame, independent of its footprint."""
    votes = np.zeros(count, np.int32)
    for frame in ids:
        seen = np.bincount(frame.ravel()+1, minlength=count+1)[1:]
        if len(seen) != count:
            raise ValueError('bad projection index')
        votes += seen > 0
    return votes


def _condition(frame, lidar, trust):
    """Use only local radiance differences, avoiding silhouettes and missing returns."""
    if frame.shape != lidar.shape or frame.dtype != np.uint8 or lidar.dtype != np.uint8:
        raise ValueError('mismatched colour conditions')
    if (frame.shape[:2] != trust.shape or not np.isfinite(trust).all()
            or np.any(trust < 0) or np.any(trust > 1)):
        raise ValueError('invalid confidence map')
    # Suppress the point raster grid. Estimate brightness offsets within the
    # observed neighbourhood, excluding unobserved pixels from both sums.
    def smooth(a, sigma):
        return cv.GaussianBlur(a, (0,0), sigma)
    src = frame.astype('f')
    delta = (lidar.astype('f')-src)*trust[:,:,None]
    def average(sigma):
        return smooth(delta, sigma)/np.maximum(.04,smooth(trust,sigma))[:,:,None]
    diff = average(1.15)
    detail = diff-average(9.)
    # A high colour disagreement can indicate disocclusion or an unmodelled
    # object. Keep those original pixels for the downstream diffusion model.
    error = np.mean(abs(diff), axis=2)
    gain = .78*np.clip((70.-error)/38., 0., 1.)*np.minimum(trust,smooth(trust,1.2))
    update = np.clip(detail+.12*diff, -28., 28.)*gain[:,:,None]
    return np.rint(np.clip(src+update, 0., 255.)).astype(np.uint8)


def _validate_frames(ids, poses, drive):
    if (ids.dtype.kind not in 'iu' or ids.shape != (100,) or np.any(ids < 0)
            or np.any(ids >= len(poses['s'])) or len(np.unique(ids)) != 100
            or not np.all(np.diff(ids.reshape(4,25),axis=1) == 1)
            or not np.allclose(np.diff(poses['time'][ids].reshape(4,25),axis=1), .1, atol=1.e-5)
            or drive.shape != (100,600,960,3) or drive.dtype != np.uint8):
        raise ValueError('expected four independent 25-frame clips at 10 Hz')


def prepare(clips, track, survey, atlas, excluded, output, *, workers=3):
    """Make a condition for each frozen pose without modifying the RGB source."""
    clips, track, survey, atlas, excluded, output = map(
        Path, (clips, track, survey, atlas, excluded, output))
    if output.exists() or output.is_symlink():
        raise ValueError('expected fresh condition directory')
    with np.load(track) as src:
        poses = {key:src[key] for key in ('s','time','eye','rot')}
    ids = np.load(clips/'frames.npy')
    drive = np.load(clips/'drive.npy', mmap_mode='r')
    _validate_frames(ids, poses, drive)
    a = np.load(survey/'anchors.npy', mmap_mode='r')
    rgb = np.load(survey/'appearance.npy', mmap_mode='r')
    info = json.loads((survey/'scene.json').read_text())
    if (a.ndim != 2 or a.shape[1] != 12 or rgb.shape != (len(a),5)
            or len(a) != info['count']-info['extra'] or _digest(atlas) != info['atlas_sha256']):
        raise ValueError('inconsistent coloured survey')
    with np.load(atlas) as data:
        train = data['row'][:,[0,5]]
    held = np.load(excluded)
    if (held.shape != (251,2) or not set(map(tuple,train)).isdisjoint(map(tuple,held))):
        raise ValueError('missing exclusion set or test image in survey')
    station = np.ascontiguousarray(a[:,9])
    if not np.isfinite(station).all() or np.any(np.diff(station)<0):
        raise ValueError('invalid anchor stations')
    output.mkdir(parents=True)
    def allocate(name, dtype, shape):
        return np.lib.format.open_memmap(output/(name+'.npy'), mode='w+', dtype=dtype, shape=shape)
    guide = allocate('lidar', 'u1', drive.shape)
    zbuffer = allocate('depth', '<f4', drive.shape[:3])
    constrained = allocate('drive', 'u1', drive.shape)
    confidence = allocate('confidence', 'u1', drive.shape[:3])
    report = []
    lens = (626.33142,626.33142,474.6172,302.3371)
    def clip(k):
        indexes = np.arange(k*25,k*25+25)
        samples = ids[indexes]
        s0,s1 = poses['s'][samples].min(), poses['s'][samples].max()
        lo,hi = np.searchsorted(station,[s0-90.,s1+90.])
        cloud, colour = a[lo:hi],rgb[lo:hi]
        if (not len(cloud) or not np.isfinite(cloud).all() or not np.isfinite(colour).all()
                or np.any((colour[:,:3]<0)|(colour[:,:3]>1.00001))):
            raise ValueError('invalid point radiance')
        # 0.01 in NDC units, so a 600-pixel short image edge gives 3 pixels.
        visible = []
        for i,j in zip(indexes,samples):
            idx, zbuffer[i] = _front(cloud[:,:3], poses['eye'][j], poses['rot'][j],
                                     (600,960), lens, 3)
            visible.append(idx)
        votes = _consensus(visible,len(cloud))
        valid = (cloud[:,10] >= 2) & (colour[:,4] > 0) & (votes >= 2)
        weights = valid*np.minimum(1.,votes/4.)*np.minimum(1.,colour[:,4]/2.)
        weights = np.r_[weights.astype('f'), np.float32(0)]
        palette = np.rint(np.clip(colour[:,:3],0,1)*255.).astype(np.uint8)
        palette[colour[:,4] <= 0] = 0
        palette = np.vstack([palette,np.zeros((1,3),'u1')])
        rows = []
        for i,idx in zip(indexes,visible):
            guide[i] = palette[idx]
            z = zbuffer[i]
            # Reject distant pixels beside a nearer silhouette, also near holes.
            m = cv.erode(z, np.ones((3,3),'u1'))
            w = weights[idx]*(z <= m+.12+.025*m)
            confidence[i] = np.rint(w*255.).astype('u1')
            constrained[i] = _condition(drive[i],guide[i],w)
            d = cv.absdiff(constrained[i],drive[i])
            if np.any(d[w==0]) or not (w>0).any():
                raise ValueError('unsupported observation or empty guide')
            rows.append(dict(index=int(ids[i]), station=float(poses['s'][ids[i]]),
                             depth_fraction=float((z>0).mean()),trusted_fraction=float((w>0).mean()),
                             change_fraction=float((d.max(axis=2)>0).mean()),mean_change=float(d.mean())))
        return rows
    with ThreadPoolExecutor(workers) as pool:
        for rows in pool.map(clip,range(4)):
            report.extend(rows)
    for buf in (guide,zbuffer,confidence,constrained):
        buf.flush()
    sources = (clips/'drive.npy',clips/'frames.npy',track,survey/'anchors.npy',
               survey/'appearance.npy',atlas,excluded,Path(__file__))
    result = dict(type='tm99_lidar_condition_without_diffusion',lens=lens,ndc_radius=.01,
                  input_sha256={p.name:_digest(p) for p in sources},
                  output_sha256={p.name:_digest(p) for p in sorted(output.glob('*.npy'))},
                  frames=report)
    (output/'manifest.json').write_text(json.dumps(result,indent=2,allow_nan=False)+'\n')
    return result
