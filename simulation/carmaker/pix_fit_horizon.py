"""Finite-distance surface detail and directional horizons from TM99 production cameras.

No target camera, test RGB, screen-space pass or runtime dependency. This module
writes a sparse overlay. Unchanged pages must be supplied by the parent scene.
"""
from concurrent.futures import ThreadPoolExecutor
import gzip
import hashlib
import json
from pathlib import Path

import numpy as np

from . import pix_fit as fit, pix_fit_world as world


def _survey(atlas, held_ids):
    with np.load(atlas) as a:
        row, poses, axis = a['row'], a['poses'], a['axis']
    exclude = np.asarray(held_ids)
    if (exclude.ndim != 2 or exclude.shape[1] != 2 or not len(exclude)
            or exclude.dtype.kind not in 'iu' or row.dtype.kind not in 'iu'
            or len(row) != len(poses) or poses.shape[1] != 17
            or not np.isfinite(poses).all() or not np.isfinite(axis).all()):
        raise ValueError('invalid survey or camera exclusion')
    if set(map(tuple, row[:, [0, 5]])).intersection(map(tuple, exclude)):
        raise ValueError('evaluation observation in production survey')
    return poses, axis


def _rays(mesh, poses):
    batches = []
    for j in range(167):
        a = np.load(mesh/f'f{j:03d}.npy')
        if a.ndim != 2 or a.shape[1] != 12 or a.dtype != np.float32:
            raise ValueError('invalid optical observations')
        finite = (a.view('u1')[:, 39] == 5) & (a[:, 3] > .0025) & (a[:, 3] < .03)
        b = a[finite]
        ids = b[:, 8].astype(int)
        if (np.any(b[:, 8] != ids) or np.any(ids < 0) or np.any(ids >= len(poses))
                or not np.isfinite(b[:, :9]).all() or not np.isfinite(b[:, 10]).all()
                or not np.allclose(b[:, :3], poses[ids, :3], rtol=0, atol=.0003)
                or np.any(abs(np.linalg.norm(b[:, 4:7], axis=1)-1.) > .0001)):
            raise ValueError('incorrect camera or ray')
        batches.append(b)
    return np.concatenate(batches)


def _corroborate(rays, source_ids, axis):
    """Find independent 3-D endpoint, colour and parallax support for every source."""
    from scipy.spatial import cKDTree
    depth = 1./rays[:, 3]
    xyz = rays[:, :3]+rays[:, 4:7]*depth[:, None]
    target = np.flatnonzero(np.isin(rays[:, 8], source_ids))
    if not len(target):
        return target
    # A different road bend behind the surface is not corroboration.
    clearance = cKDTree(axis[::4]).query(xyz[target], workers=3)[0]
    target = target[clearance > np.maximum(13., .44*depth[target])]
    if not len(target):
        return target
    low, high = xyz[target].min(0)-3, xyz[target].max(0)+3
    pool = np.flatnonzero(np.all((xyz >= low) & (xyz <= high), axis=1))
    tree = cKDTree(xyz[pool])
    rgb = rays.view('u1')[:, 36:39].astype('f')
    keep = []
    for start in range(0, len(target), 24000):
        i = target[start:start+24000]
        d, ix = tree.query(xyz[i], k=16, distance_upper_bound=2.4, workers=3)
        a, col = np.nonzero(np.isfinite(d))
        u, v = i[a], pool[ix[a, col]]
        baseline = rays[v, :3]-rays[u, :3]
        parallax = np.linalg.norm(np.cross(baseline, rays[u, 4:7]), axis=1)
        ok = ((abs(rays[v, 10]-rays[u, 10]) > 1.) & (rays[u, 8] != rays[v, 8])
              & (parallax > .007*np.minimum(depth[u], depth[v]))
              & (np.mean(abs(rgb[v]-rgb[u]), axis=1) < 32.))
        keep.append(np.unique(u[ok]))
    return np.concatenate(keep)


def _occlusion(path):
    """Decode the production camera's survey depth (log metres), keeping unknowns open."""
    import cv2
    data = np.frombuffer(gzip.decompress(path.read_bytes()), 'u1')
    width = {2*128*96: 128, 2*256*192: 256}.get(len(data))
    if width is None:
        raise ValueError('invalid depth plane')
    a, b = data.reshape(2, -1, width)
    words = np.cumsum(a.astype('i')+256*b.astype('i'), axis=1) & 65535
    code = words & 2047
    z = np.where(code > 1, .4*np.exp((code.astype('f')-2)/256), 1.e5)
    return cv2.erode(z, np.ones((3, 3), 'u1'))


def _samples(rays, pose, image, depth_map, gain):
    """Subdivide supported angular cells on the tangent plane in ENU metres."""
    import cv2
    h, w = image.shape[:2]
    if image.dtype != np.uint8 or image.shape != (840, 1152, 3):
        raise ValueError('expected native RGB production image')
    rotation = pose[3:12].reshape(3, 3)
    delta = rays[:, 4:7]/rays[:, 3:4]
    pt = delta@rotation.T
    # A calibrated 256-wide bearing represents several native pixels.
    radial = pt[:, :2]/np.maximum(.001, pt[:, 2:])
    r2 = (radial**2).sum(1)
    fac = np.ones_like(r2)
    for _ in range(5):
        z = r2*fac*fac
        fac -= (fac-1.-z*(pose[15]+pose[16]*z))/np.maximum(.15, 1-2*r2*fac*(pose[15]+2*z*pose[16]))
    uv = radial*fac[:, None]*pose[12]+pose[13:15]
    sensor_scale = 512./depth_map.shape[1]
    uv = np.floor((uv+.5)/sensor_scale).astype(int)
    bounds = ((uv[:, 0] >= 0) & (uv[:, 0] < depth_map.shape[1])
              & (uv[:, 1] >= 0) & (uv[:, 1] < depth_map.shape[0]))
    usable = np.flatnonzero(bounds & (pt[:, 2] > 1.) & (abs(radial[:, 0]) < .97) & (abs(radial[:, 1]) < .70))
    floor = depth_map[uv[usable, 1], uv[usable, 0]]
    usable = usable[floor > pt[usable, 2]*1.04]
    if not len(usable):
        return np.empty((0, 24), 'f')
    offset = np.indices((5, 5), dtype='f').reshape(2, -1).T-2.
    step = 2.*585./pose[12]/5
    center = radial[usable]*585.+[(w-1)/2, (h-1)/2]
    uv = (center[:, None, :]+offset*step).astype('f')
    rgb = cv2.remap(image, uv, None, cv2.INTER_LINEAR).astype('f')
    # Reject occlusion/lighting conflicts using the independent low-res observations.
    prior = rays.view('u1')[usable, 36:39].astype('f')
    valid = np.mean(abs(rgb.mean(1)*gain-prior), axis=1) < 34.
    ok = valid[:, None] & (rgb.min(axis=2) > 3) & (rgb.max(axis=2) < 251)
    i, sub = np.nonzero(ok)
    coords = (uv[i, sub]-[(w-1)/2, (h-1)/2])/585.
    ray = np.column_stack([coords, np.ones(len(coords))])@rotation
    normals = rays[usable[i], 4:7]
    distance = 1./rays[usable[i], 3]
    t = distance/(normals*ray).sum(1)
    xyz = pose[:3]+ray*t[:, None]
    # Aggregate cell exposure, preserve measured local differences without a high-pass gain.
    colour = np.clip(rgb[i, sub]*gain, 0, 255)
    size = np.clip(.78*t*step/585., .042, .54)
    out = fit.seeds(xyz, colour, normals.copy(), size, np.zeros(3), .66, .91)
    out[:, 14] = .17*size
    return out


def _camera_rows(file, poses):
    with np.load(file) as data:
        idx, cameras = data['idx'], data['cameras']
    if (idx.ndim != 1 or idx.dtype.kind not in 'iu' or not len(idx)
            or np.any(idx < 0) or np.any(idx >= len(poses)) or len(idx) != len(np.unique(idx))
            or cameras.shape != (len(idx), 40)):
        raise ValueError('invalid native camera list')
    if not np.allclose(cameras[:, :16].reshape(-1, 4, 4).transpose(0, 2, 1)[:, :3, :3],
                       poses[idx, 3:12].reshape(-1, 3, 3), rtol=0, atol=.00001):
        raise ValueError('camera misalignment')
    return idx


def horizon_pages(manifest, survey, mesh, native, blocks, depth, gains, held_ids, output):
    """Append new level-3 spatial pages to a manifest, never mutate the supplied scene."""
    output = Path(output)
    if output.exists() or output.is_symlink():
        raise ValueError('expected a fresh overlay directory')
    m = json.loads(manifest.read_text())
    fit._validate_world(m)
    poses, axis = _survey(survey, held_ids)
    gain = np.load(gains)
    if gain.shape != (len(poses),) or not np.isfinite(gain).all() or np.any(gain <= 0):
        raise ValueError('invalid radiometry')
    blocks = tuple(blocks)
    if (not blocks or len(set(blocks)) != len(blocks)
            or any(type(i) != int or not 0 <= i < fit.COURSE_BLOCKS for i in blocks)):
        raise ValueError('invalid camera blocks')
    files = [native/f'{j:03d}.npz' for j in sorted(blocks)]
    groups = [_camera_rows(file, poses) for file in files]
    ids = np.unique(np.concatenate(groups))
    rays = _rays(mesh, poses)
    selected = _corroborate(rays, ids, axis)
    source = rays[selected]
    del rays
    print('corroborated', len(source), 'source views', len(np.unique(source[:, 8])), flush=True)
    if not len(source) or len(source)*25 > 8000000:
        raise ValueError('empty horizon or too many samples')
    batches, used = [], set()
    for group, file in zip(groups, files):
        with np.load(file) as data:
            photos = data['pics']
            if photos.shape != (len(group), 3, 840, 1152):
                raise ValueError('incorrect number or size of photos')
        for i, frame in zip(group, photos):
            if i in used:
                continue
            used.add(i)
            chunk = source[source[:, 8] == i]
            if len(chunk):
                pixels = np.ascontiguousarray(frame.transpose(1, 2, 0))
                batches.append(_samples(chunk, poses[i], pixels, _occlusion(depth/str(i)), gain[i]))
        del photos
    field = np.concatenate(batches)
    if not len(field) or not np.isfinite(field).all():
        raise ValueError('no usable detail')
    print('samples', len(field), flush=True)
    return _write_overlay(m, output, field, 'hd', 'native_horizon',
                          dict(cells=len(source), blocks=list(blocks)))


def _write_overlay(m, output, field, prefix, key_name, report):
    # Deduplicate repeated world coordinates before projection, favouring the nearest source.
    if prefix == 'hd':
        priority = np.argsort(field[:, 6], kind='stable')
        _, keep = np.unique(world._cells(field[priority, :3], .085), return_index=True)
        field = field[priority[keep]]
    order = world._cells(field, 128.).argsort(kind='stable')
    blocks = world._cells(field[order, :3], 128.)
    groups = np.split(order, np.flatnonzero(np.diff(blocks))+1)
    labels = [f'{prefix}{j:04d}' for j in range(len(groups))]
    if any(a['name'] in labels for a in m['fields']):
        raise ValueError('overlay already included')
    output.mkdir(parents=True)
    tiles = output/'tiles'
    tiles.mkdir()
    def write(pair):
        name, subset = pair
        x = field[subset]
        if prefix == 'hd':
            return world._export_field(tiles, name, x, 3)
        priority = np.argsort(x[:, 6], kind='stable')
        _, keep = np.unique(world._cells(x[priority, :3], .085), return_index=True)
        return world._export_field(tiles, name, x[priority[keep]], 3)
    with ThreadPoolExecutor(4) as pool:
        result = list(pool.map(write, zip(labels, groups)))
    start = next(i for i, record in enumerate(m['fields']) if record['level'] == 4)
    m['fields'][start:start] = result
    m['report'][key_name] = dict(samples=sum(r['n'] for r in result), **report)
    fit._validate_world(m)
    (output/'atlas.json').write_text(json.dumps(m, separators=(',', ':'), allow_nan=False))
    return m['report'][key_name]


def _native_cells(rays, pose, gray, depth_map):
    """Verify calibrated detector footprints and remove occluded samples."""
    if gray.shape != (768, 1024) or gray.dtype != np.uint8:
        raise ValueError('expected half-size detector luminance')
    rot = pose[3:12].reshape(3, 3)
    cam = rays[:, 4:7]@rot.T
    if np.any(cam[:, 2] <= 0):
        raise ValueError('source ray behind camera')
    xy = cam[:, :2]/cam[:, 2:3]
    r2 = (xy*xy).sum(1)
    g = np.ones_like(r2)
    for _ in range(5):
        z = r2*g*g
        g -= (g-1-z*(pose[15]+z*pose[16]))/np.maximum(.15, 1-2*r2*g*(pose[15]+2*z*pose[16]))
    cells = (xy*g[:, None]*pose[12]+pose[13:15]-.5)/2.
    uv = np.rint(cells).astype('i')
    if np.any(abs(uv-cells) > .001) or np.any(uv < 0) or np.any(uv >= [256, 192]):
        raise ValueError('detector rays do not match the calibrated raw image')
    u, v = (uv*depth_map.shape[1]//256).T
    use = np.flatnonzero(depth_map[v, u] > 1.04*cam[:, 2]/rays[:, 3])
    offset = np.indices((4, 4), dtype='i').reshape(2, -1).T
    pixel = uv[use, None]*4+offset
    y = gray[pixel[:, :, 1], pixel[:, :, 0]].astype('f')
    prior = rays.view('u1')[use, 36:39].astype('f')
    base = prior@np.array([.299, .587, .114], 'f')
    return use, pixel, y, prior, base


def _raw_samples(rays, pose, gray, depth_map, gain):
    """Use the actual 1024x768 detector samples covered by each 256x192 finite cell."""
    rot = pose[3:12].reshape(3, 3)
    use, pixel, y, prior, base = _native_cells(rays, pose, gray, depth_map)
    consistent = abs(y.mean(1)*gain-base) < 26.
    row, sub = np.nonzero(consistent[:, None] & (y > 4) & (y < 250))
    p = pixel[row, sub]
    x = (p*.5-.25-pose[13:15])/pose[12]
    radius = np.square(x).sum(axis=1)
    ray = np.column_stack([x, 1+radius*(pose[15]+radius*pose[16])])@rot
    normals = rays[use[row], 4:7]
    t = 1./(rays[use[row], 3]*(normals*ray).sum(1))
    xyz = pose[:3]+ray*t[:, None]
    # The RGB cell has already been exposure balanced. Replace its luminance
    # with independently measured subpixels, preserving the recorded chroma.
    rgb = np.clip(prior[row]+(y[row, sub]*gain-base[row])[:, None], 0, 255)
    sigma = np.clip(t*(.78/(2*pose[12])), .042, .54)
    f = fit.seeds(xyz, rgb, normals.copy(), sigma, np.zeros(3), .66, .91)
    f[:, 14] = .17*sigma
    return f


def _detectors(survey, observations, held_ids):
    with np.load(observations/'donors.npz') as proof, np.load(survey) as atlas:
        rows = atlas['row']
        exclusions = np.asarray(held_ids)
        keys = proof['digests']
        if (not np.array_equal(rows[:, [0, 5]], proof['ids'])
                or keys.shape != (len(rows),) or any(len(v) != 40 for v in keys)
                or len(proof['held']) != 251 or not np.array_equal(proof['held'], exclusions)):
            raise ValueError('unverified source or exclusion IDs')
    images = np.load(observations/'observations.npy', mmap_mode='r')
    if images.shape != (len(rows), 768, 1024) or images.dtype != np.uint8:
        raise ValueError('invalid detector observations')
    return images


def _all_samples(source, poses, images, gain, depth):
    order = np.argsort(source[:, 8], kind='stable')
    grouped = np.split(order, np.flatnonzero(np.diff(source[order, 8]))+1)
    def read(rows):
        i = int(source[rows[0], 8])
        return _raw_samples(source[rows], poses[i], images[i], _occlusion(depth/str(i)), gain[i])
    with ThreadPoolExecutor(4) as pool:
        values = list(pool.map(read, grouped))
    field = np.concatenate(values)
    if not len(field) or not np.isfinite(field).all():
        raise ValueError('no visible finite detail')
    return field


def course_horizon(manifest, survey, mesh, observations, depth, gains, held_ids, output, *, omit=()):
    """Bake multi-view-supported spatial pages from full-route detector data.

    Omit production frames already baked in a companion HD overlay, if used.
    """
    output = Path(output)
    if output.exists() or output.is_symlink():
        raise ValueError('expected a fresh overlay directory')
    m = json.loads(manifest.read_text())
    fit._validate_world(m)
    poses, axis = _survey(survey, held_ids)
    images = _detectors(survey, observations, held_ids)
    excluded = np.asarray(omit)
    if (excluded.ndim != 1 or (excluded.size and excluded.dtype.kind not in 'iu')
            or np.any(excluded < 0) or np.any(excluded >= len(poses))):
        raise ValueError('invalid covered cameras')
    gain = np.load(gains)
    if gain.shape != (len(poses),) or not np.isfinite(gain).all() or np.any(gain <= 0):
        raise ValueError('invalid radiometry')
    rays = _rays(mesh, poses)
    ids = np.setdiff1d(np.unique(rays[:, 8].astype('i')), excluded)
    source = rays[_corroborate(rays, ids, axis)]
    del rays
    if not len(source) or len(source)*16 > 32000000:
        raise ValueError('empty or excessive finite support')
    field = _all_samples(source, poses, images, gain, depth)
    return _write_overlay(m, output, field, 'hf', 'detector_horizon',
                          dict(cells=len(source), sources=len(np.unique(source[:, 8]))))


def _optical_groups(mesh, poses, station):
    """Partition production observations by measured range support, never by test visibility."""
    fixed, angular = [], []
    for k in range(167):
        a = np.load(mesh/f'f{k:03d}.npy')
        if a.ndim!=2 or a.shape[1]!=12 or a.dtype!=np.float32:
            raise ValueError('bad survey ray bundle')
        code = a.view('u1')[:,39]
        i = a[:,8].astype(int)
        if (not np.isfinite(a[:,:9]).all() or not np.isfinite(a[:,10]).all() or
                np.any(i<0) or np.any(i>=len(poses)) or not np.array_equal(i,a[:,8]) or
                not np.allclose(a[:,:3],poses[i,:3],atol=.0003,rtol=0) or
                np.any(abs(station[i]-a[:,10])>.002) or
                np.any(abs(np.linalg.norm(a[:,4:7],axis=1)-1.)>.0001) or
                not np.all(((code==5)&(a[:,3]>0))|((code==6)&(a[:,3]==0)))):
            raise ValueError('sky source does not match calibrated detector rays')
        fixed.append(a[(code==5)&(a[:,3]>.0025)&(a[:,3]<.03)])
        angular.append(a[code==6])
    return np.concatenate(fixed),np.concatenate(angular)


def _sky_pixels(frame, pose, depth):
    """Extract sky evidence in detector coordinates. Silhouettes and clipped road are blockers."""
    import cv2 as cv
    if (frame.dtype!=np.uint8 or frame.shape!=(384,512,3) or
            depth.shape not in ((96,128),(192,256))):
        raise ValueError('invalid calibrated image or depth')
    im = cv.resize(frame,(128,96),interpolation=cv.INTER_AREA)
    blocked = cv.resize((depth<1000).astype('u1'),(128,96),interpolation=cv.INTER_AREA)>0
    x,y = np.meshgrid((np.arange(128,dtype='f')*4+1.5-pose[13])/pose[12],
                      (np.arange(96,dtype='f')*4+1.5-pose[14])/pose[12])
    r = x*x+y*y
    rays = np.stack((x,y,1.+r*(pose[15]+pose[16]*r)),axis=-1)@pose[3:12].reshape(3,3)
    rays /= np.linalg.norm(rays,axis=-1,keepdims=True)
    low,high = im.min(2),im.max(2)
    above = rays[:,:,2]>.012
    keep = ((low>=198)&(high-low<=33)&above&~blocked).astype('u1')
    keep = cv.erode(keep,np.ones((3,3),'u1'))
    _,reg,stats,_ = cv.connectedComponentsWithStats(keep)
    high = np.bincount(reg[rays[:,:,2]>.095],minlength=len(stats))
    select = (keep>0)&(stats[:,4][reg]>=32)&(high[reg]>=6)
    return rays[select],im[select]


def _sky_observations(survey, rows, names, poses, channels, depth):
    """Use exactly the original 4,304 camera frames with laser depth tests."""
    frames = [np.load(survey.parent/name,mmap_mode='r') for name in names]
    if not len(channels) or np.any(channels<0) or np.any(channels>=len(rows)):
        raise ValueError('invalid depth source')
    def sample(i):
        ch,frame = rows[i,:2]
        rays,rgb = _sky_pixels(frames[ch][frame],poses[i],_occlusion(depth/str(i)))
        return np.column_stack((np.full(len(rays),i,'f'),rays,rgb)).astype('f')
    with ThreadPoolExecutor(2) as pool:
        evidence = np.concatenate(list(pool.map(sample,channels)))
    return evidence


def horizon_evidence(survey, station_path, gains, depth, mesh, held, output):
    """Prepare course-scale measured directions and triangulation, in the single ENU frame."""
    from .pix_fit_strata_far import _sha
    import cv2 as cv
    cv.setNumThreads(1)
    if (_sha(held)!='98fcaa77284a7fd0e0c3314377dbe90af5a22810d1d78d4eb3164536086a41c6' or
            _sha(survey)!='b506c0ec90edeca3a4aaa4cd5a2eae3b1b34bdafbc364b567e2a7047af02ba63' or
            _sha(station_path)!='9f9995d14ac42b9ceac7f1c218f71b7aa049910c7f1a2c7cdfc6c105d6a8ed30' or
            _sha(gains)!='fe7792e4803c9c28c2fa7ddc49ae41189be2f9c9492cb80bbe60a27a2b1432c9'):
        raise ValueError('unverified course or camera exclusion')
    poses,axis = _survey(survey,np.load(held))
    with np.load(survey) as f:
        rows,names = f['row'],f['names']
    station = np.load(station_path)
    output.mkdir(exist_ok=False)
    finite,directions = _optical_groups(mesh,poses,station)
    print('finite and angular rays',len(finite),len(directions),flush=True)
    np.save(output/'angular.npy',directions)
    del directions
    keep = _corroborate(finite,np.unique(finite[:,8]),axis)
    anchors = finite[keep]
    np.save(output/'terrain.npy',anchors)
    print('corroborated far surfaces',len(anchors),flush=True)
    del finite,anchors
    channels = np.array(sorted(int(p.name) for p in depth.iterdir() if p.name.isdecimal()))
    if len(channels)!=4304:
        raise ValueError('incomplete depth evidence')
    sky = _sky_observations(survey,rows,names,poses,channels,depth)
    np.save(output/'light.npy',sky)
    print('sky rays',len(sky),flush=True)
    _record_evidence(survey,station_path,gains,held,mesh,depth,output)


def _record_evidence(survey, station_path, gains, held, mesh, depth, output):
    from .pix_fit_strata_far import _sha
    with np.load(survey) as a:
        rows,names = a['row'],a['names']
    channels = np.array(sorted(int(p.name) for p in depth.iterdir() if p.name.isdecimal()))
    sources = [survey,station_path,gains,held]+[survey.parent/name for name in names]
    groups = [mesh/f'f{i:03d}.npy' for i in range(167)]+[depth/str(i) for i in channels]
    data = dict(cameras=len(rows),exclusions=len(np.load(held)),laser_views=len(channels),
                inputs={p.name:_sha(p) for p in sources},
                optical_and_depth=hashlib.sha256(''.join(_sha(p) for p in groups).encode()).hexdigest(),
                output={p.name:_sha(p) for p in sorted(output.glob('*.npy'))})
    (output/'evidence.json').write_text(json.dumps(data,indent=2))


def _periodic_sum(a, sigma):
    import cv2 as cv
    r = int(np.ceil(3*sigma))
    strip = cv.copyMakeBorder(a,0,0,r,r,cv.BORDER_WRAP)
    return cv.GaussianBlur(strip,(2*r+1,)*2,sigma,borderType=cv.BORDER_CONSTANT)[:,r:-r]


def _direction_chart(origin, directions, rgb, station_delta, *, sky):
    """World directions stay at infinity. Unknown range cannot acquire invented parallax.

    Treat saturated sky as a broad illumination measurement. Fine silhouettes from
    direction-only optical flow require agreement from separated camera centres.
    """
    from .pix_fit_strata_far import _dome_mesh
    if len(rgb)<32:
        return None
    w,h,top = (512,108,1.15) if sky else (1152,216,.795)
    density = w/(2*np.pi)
    x = np.floor((np.pi-np.arctan2(directions[:,1],directions[:,0]))*density).astype('i')%w
    y = np.floor((top-np.arcsin(directions[:,2].clip(-1.,1.)))*density).astype('i')
    valid = (y>=0)&(y<h)
    dist = station_delta[valid].astype('f')
    gain = (1.-(dist/60.)**2).clip(0,1)**2
    # In local units this is the second moment across both collection runs.
    colours = rgb[valid].astype('f')
    value = colours.mean(1)
    index = y[valid]*w+x[valid]
    def collect(a):
        return np.bincount(index,weights=a*gain,minlength=h*w).reshape(h,w).astype('f')
    samples = np.stack([collect(a) for a in
                        (1., dist, dist*dist, value, value*value, *colours.T)],axis=-1)
    footprint = _periodic_sum(samples,1.5 if sky else 1.12)
    weight = footprint[:,:,0]
    m = footprint[:,:,1:]/weight.clip(.0001)[:,:,None]
    width = np.sqrt((m[:,:,1]-m[:,:,0]**2).clip(0))
    std = np.sqrt((m[:,:,3]-m[:,:,2]**2).clip(0))
    supported = np.clip((width-1.25)/3.,0.,1.)
    if sky:
        # An overexposed neutral sky cannot establish fine texture. Preserve
        # its measured hue without injecting an artificial blue gradient.
        rgb_map = m[:,:,4:]
        opacity = .88*supported*np.clip((weight-.12)/1.2,0.,1.)*np.clip((24.-std)/12.,0.,1.)
    else:
        base = m[:,:,4:]
        pixel = samples[:,:,5:]/samples[:,:,:1].clip(.0001)
        factor = np.clip(1.-abs(pixel-base).mean(2)/38.,0.,1.)*(samples[:,:,0]>.18)
        rgb_map = base+.78*(pixel-base)*factor[:,:,None]
        opacity = .6*supported*np.clip((weight-.045)/.48,0.,1.)*np.clip((34.-std)/19.,0.,1.)
    # Smooth confidence instead of cutting a halo at the first valid ray.
    opacity = np.minimum(_periodic_sum(opacity,.8),2.*opacity)
    alpha = np.rint(opacity*255.).astype('u1')
    if np.count_nonzero(alpha>=12)<24:
        return None
    # Colour dilation gives mip filters valid RGB even on the transparent side.
    total = _periodic_sum(weight,2.)
    soft = _periodic_sum(rgb_map*weight[:,:,None],2.)/total.clip(1.e-6)[:,:,None]
    rgb_map[alpha==0] = soft[alpha==0]
    rgba = np.dstack((rgb_map.clip(0,255).round().astype('u1'),alpha))
    axes = (np.pi,top,density,(h,w))
    vertices,faces = _dome_mesh(origin,axes,pitch=8)
    return vertices,faces,rgba


def _source_slices(stations, centres, radius):
    """Overlapping source windows only affect production, never runtime selection."""
    order = np.argsort(stations,kind='stable')
    sorted_s = stations[order]
    for centre in centres:
        i,j = np.searchsorted(sorted_s,[centre-radius,centre+radius])
        yield order[i:j]


def _horizon_centres(survey):
    with np.load(survey) as a:
        axis,s = a['axis'],a['s']
    count = int(np.ceil(s[-1]/48.))
    centres = (np.arange(count)+.5)*(s[-1]/count)
    origins = axis[np.searchsorted(s,centres)].astype('f')
    origins[:,2] += 1.7
    return centres,origins


def _horizon_pages(survey, station, evidence, layer, output):
    """Emit directional radiance and unmeasured ridges separately from surveyed range."""
    from .pix_fit_strata import _emit
    from .pix_fit_strata_far import _sha
    import cv2 as cv
    cv.setNumThreads(1)
    if layer not in ('light','angular'):
        raise ValueError('angular layer required')
    path = evidence/(layer+'.npy')
    if _sha(path)!=json.loads((evidence/'evidence.json').read_text())['output'][path.name]:
        raise ValueError('damaged directional evidence')
    centres,origins = _horizon_centres(survey)
    f = np.load(path,mmap_mode='r')
    tiles=output/'tiles'
    tiles.mkdir(parents=True)
    sky = layer=='light'
    rgb = f[:,4:7] if sky else f.view('u1')[:,36:39]
    directions = f[:,1:4] if sky else f[:,4:7]
    offset = station[f[:,0].astype('i')] if sky else f[:,10]
    rows,checks = [],[]
    radius = 64. if sky else 56.
    for i,take in enumerate(_source_slices(offset,centres,60.)):
        packet = _direction_chart(origins[i],directions[take],rgb[take],offset[take]-centres[i],sky=sky)
        check = dict(section=i,centre_m=round(centres[i],3),observations=len(take),active_texels=0)
        if packet is not None:
            rgba = packet[2]
            alpha = rgba[:,:,3]
            item = _emit(tiles,len(rows),origins[i],radius,2,packet)
            rows.append(item)
            check.update(name=item['name'],active_texels=int((alpha>=12).sum()),peak=int(alpha.max()))
        checks.append(check)
    (output/'pages.json').write_text(json.dumps({'relief':rows},indent=2))
    (output/'coverage.json').write_text(json.dumps(checks,indent=2))
    return checks


def _terrain_patches(source, pose, gray, depth, gain):
    """A measured patch carries its own detector footprint and four tangent-plane corners."""
    use,pixel,y,prior,base = _native_cells(source,pose,gray,depth)
    # Both the triangulated cell and this higher-resolution observation must agree.
    valid = (abs(y.mean(1)*gain-base)<23.)&((y>4)&(y<250)).all(1)
    q = source[use[valid]]
    pixel = pixel[valid].astype('f')
    uv = pixel.mean(1)[:,None]+np.array([[-3.,-3.],[-3.,3.],[3.,-3.],[3.,3.]],'f')
    x = (uv*.5-.25-pose[13:15])/pose[12]
    r2 = (x*x).sum(2)
    vec = np.dstack((x,1.+r2*(pose[15]+pose[16]*r2)))@pose[3:12].reshape(3,3)
    axial = (q[:,None,4:7]*vec).sum(-1)
    if np.any(axial<=.2):
        raise ValueError('degenerate detector footprint')
    xyz = pose[:3]+vec/(q[:,3:4]*axial)[:,:,None]
    detail = y[valid]-y[valid].mean(1,keepdims=True)
    rgb = prior[valid,None]+gain*detail[:,:,None]
    return xyz.astype('f'),rgb.clip(0,255).round().astype('u1'),q[:,10]


def _pack_patches(xyz, rgb):
    """One UV atlas per spatial page, with soft guard texels against bleeding in mip maps."""
    n = len(xyz)
    if not 0<n<=150000 or xyz.shape!=(n,4,3) or rgb.shape!=(n,16,3):
        raise ValueError('invalid horizon patch count')
    w = int(np.ceil(n**.5))
    h = (n+w-1)//w
    # Source order is x-major, y-minor in _native_cells.
    data = np.zeros((w*h,6,6,4),'u1')
    pixels = rgb.reshape(n,4,4,3).transpose(0,2,1,3)
    data[:n,:,:,:3] = np.pad(pixels,((0,0),(1,1),(1,1),(0,0)),mode='edge')
    taper = np.array([0,.53,1.,1.,.53,0.])
    data[:n,:,:,3] = (184.*np.outer(taper,taper)).round().astype('u1')
    image = data.reshape(h,w,6,6,4).transpose(0,2,1,3,4).reshape(h*6,w*6,4)
    iy,ix = np.divmod(np.arange(n,dtype='i'),w)
    xy = np.column_stack([ix,iy])[:,None]+np.array([[0,0],[0,1],[1,0],[1,1]])
    uv = xy/[w,h]
    points = np.concatenate([xyz,uv],axis=2).reshape(-1,5)
    indices = np.arange(n,dtype='u4')[:,None]*4+np.array([0,1,2,2,1,3],'u4')
    return np.ascontiguousarray(points,'<f4'),np.ascontiguousarray(indices.reshape(-1,3),'<u4'),image


def _independent_matches(rays, old):
    """Look for parallax across survey intervals when all local neighbours
    of a detector sample came from the same camera. Keep the original
    thresholds and require an independently eligible partner.
    """
    from scipy.spatial import cKDTree
    def key(a):
        return np.ascontiguousarray(a).view('V48').ravel()
    keep = np.isin(key(rays),key(old))
    if keep.sum()!=len(old):
        raise ValueError('finite evidence and survey disagree')
    depth = 1./rays[:,3]
    xyz = rays[:,:3]+depth[:,None]*rays[:,4:7]
    rgb = rays.view('u1')[:,36:39].astype('f')
    for spacing in (2.,7.):
        parity = np.floor(rays[:,10]/spacing).astype('i')%2
        for group in (0,1):
            target = np.flatnonzero((parity==group)&~keep)
            pool = np.flatnonzero(parity!=group)
            if not len(target) or not len(pool):
                continue
            tree = cKDTree(xyz[pool])
            for start in range(0,len(target),18000):
                ids = target[start:start+18000]
                d,j = tree.query(xyz[ids],k=12,distance_upper_bound=2.4,workers=2)
                i,b = np.nonzero(np.isfinite(d))
                x,y = ids[i],pool[j[i,b]]
                rel = rays[x,:3]-rays[y,:3]
                parallax = np.linalg.norm(np.cross(rel,rays[x,4:7]),axis=1)
                good = ((abs(rays[x,10]-rays[y,10])>1.) & (rays[x,8]!=rays[y,8])
                        & (parallax>.007*np.minimum(depth[x],depth[y]))
                        & (np.mean(abs(rgb[x]-rgb[y]),axis=1)<32.))
                keep[x[good]] = True
    return rays[keep]


def _ridge_cells(source, pose, gray, depth, gain):
    """Keep the actual detector lattice. Adjacent corners at equal depth
    unproject to identical ENU positions, even across a texture page edge.
    """
    use,pixel,y,prior,base = _native_cells(source,pose,gray,depth)
    valid = (abs(y.mean(1)*gain-base)<23.) & (((y>4)&(y<250)).sum(1)>=12)
    q = source[use[valid]]
    detector = pixel[valid,0]//4
    corner = detector[:,None]+np.array([[0,0],[0,1],[1,0],[1,1]])
    xy = (corner*2.-.5-pose[13:15])/pose[12]
    r2 = np.square(xy).sum(axis=2)
    vec = np.dstack((xy,1.+r2*(pose[15]+pose[16]*r2)))@pose[3:12].reshape(3,3)
    vec /= np.linalg.norm(vec,axis=2,keepdims=True)
    xyz = pose[:3]+vec/q[:,3,None,None]
    # Preserve the measured contrast within a cell and the colour balance
    # computed across views. No missing detector sample generates a facet.
    detail = y[valid]-y[valid].mean(1,keepdims=True)
    rgb = prior[valid,None]+gain*detail[:,:,None]
    return xyz.astype('f'),rgb.clip(0,255).round().astype('u1'),q[:,10],detector,q[:,8].astype('i'),q[:,3]


def _pack_ridge(xyz,rgb,cell,camera,inverse):
    """Atlas of adjacent calibrated cells. Split sheets at depth steps."""
    n = len(xyz)
    if (not 0<n<=150000 or xyz.shape!=(n,4,3) or rgb.shape!=(n,16,3)
            or cell.shape!=(n,2) or camera.shape!=(n,) or inverse.shape!=(n,)
            or np.any(cell<0) or np.any(cell>=[256,192]) or np.any(inverse<=0)):
        raise ValueError('invalid detector topology')
    # Group 8x8 contiguous detector cells instead of allocating 6x6 islands
    # per sample. UV seams fall between groups, never through a pixel.
    step = 8
    size = step*4+4
    key = camera*49152+cell[:,1]*256+cell[:,0]
    if len(np.unique(key))!=n:
        raise ValueError('repeated detector sample')
    group = camera*49152+(cell[:,1]//step)*256+cell[:,0]//step
    blocks,tile = np.unique(group,return_inverse=True)
    tile = tile.ravel()
    w = int(np.ceil(len(blocks)**.5))
    h = (len(blocks)+w-1)//w
    if max(w,h)*size>8192:
        raise ValueError('excessive ridge texture')
    # Pixel spacing in this plane is fixed by the survey detector.
    # Use a gentle fade only on exposed edges. Shared boundaries retain
    # full support, unlike a repeated per-cell opacity taper.
    index = np.argsort(key)
    ordered = key[index]
    offsets = np.array([[-1,0],[1,0],[0,-1],[0,1]])
    adjacent = cell[:,None]+offsets
    probe = camera[:,None]*49152+adjacent[:,:,1]*256+adjacent[:,:,0]
    jj = index[np.searchsorted(ordered,probe).clip(0,n-1)]
    same = ((key[jj]==probe) & (inverse[jj]==inverse[:,None])
            & (adjacent>=0).all(2) & (adjacent<[256,192]).all(2))
    alpha = np.full((n,4,4),.86,'f')
    for k,side in enumerate((alpha[:,:,0],alpha[:,:,-1],alpha[:,0],alpha[:,-1])):
        side[~same[:,k]] *= .42
    rgba = np.empty((n,4,4,4),'u1')
    rgba[:,:,:,:3] = rgb.reshape(n,4,4,3).transpose(0,2,1,3)
    rgba[:,:,:,3] = np.rint(232*alpha).astype('u1')
    u,v = (cell%step).T
    plane = np.zeros((w*h,step,step,4,4,4),'u1')
    plane[tile,v,u] = rgba
    plane = plane.transpose(0,1,3,2,4,5).reshape(w*h,step*4,step*4,4)
    plane = np.pad(plane,((0,0),(2,2),(2,2),(0,0)),mode='edge')
    image = plane.reshape(h,w,size,size,4).transpose(0,2,1,3,4).reshape(h*size,w*size,4)
    # Canonicalise a corner only where the detector, texture group and
    # measured radius all agree. No cross-gap interpolation is allowed.
    corner = cell[:,None]%step+np.array([[0,0],[0,1],[1,0],[1,1]])
    corner_id = (tile[:,None]*(step+1)+corner[:,:,1])*(step+1)+corner[:,:,0]
    code = corner_id.astype('u8')<<32 | inverse.astype('<f4').view('<u4')[:,None]
    _,pick,verts = np.unique(code.ravel(),return_index=True,return_inverse=True)
    ix = np.column_stack([tile%w,tile//w])
    uv = (ix[:,None]*size+2+4*corner)/(np.array([w,h])*size)
    points = np.column_stack([xyz.reshape(-1,3)[pick],uv.reshape(-1,2)[pick]])
    faces = verts.reshape(-1,4)[:,[0,1,2,2,1,3]].reshape(-1,3)
    return np.ascontiguousarray(points,'<f4'),np.ascontiguousarray(faces,'<u4'),image


def _terrain_pages(survey, observations, gains, held, depth, evidence, output, *, ridge=None):
    from .pix_fit_strata import _emit
    from .pix_fit_strata_far import _sha
    import cv2 as cv
    cv.setNumThreads(1)
    path = evidence/'terrain.npy'
    if _sha(path)!=json.loads((evidence/'evidence.json').read_text())['output'][path.name]:
        raise ValueError('damaged finite-range evidence')
    source = np.load(path,mmap_mode='r')
    exclusions = np.load(held)
    poses,axis = _survey(survey,exclusions)
    if ridge is not None:
        from scipy.spatial import cKDTree
        finite = _rays(ridge,poses)
        distances = 1./finite[:,3]
        xyz = finite[:,:3]+distances[:,None]*finite[:,4:7]
        clearance = cKDTree(axis[::4]).query(xyz,workers=3)[0]
        eligible = finite[clearance>np.maximum(13.,.44*distances)]
        source = _independent_matches(eligible,source)
        del finite,xyz,distances,eligible,clearance
    gains = np.load(gains)
    if (_sha(observations/'donors.npz')!=
            'eb9b183fcbdc058d7d8d7ae1d6e0de9fd0fd46daf3416e0ac60781bbca4864c3'):
        raise ValueError('unverified terrain donors')
    images = _detectors(survey,observations,exclusions)
    centres,origins = _horizon_centres(survey)
    rows,checks = [],[]
    tiles = output/'tiles'
    tiles.mkdir(parents=True)
    order = np.argsort(source[:,8],kind='stable')
    groups = np.split(order,np.flatnonzero(np.diff(source[order,8]))+1)
    def sample(index):
        i = int(source[index[0],8])
        method = _terrain_patches if ridge is None else _ridge_cells
        return method(source[index],poses[i],images[i],_occlusion(depth/str(i)),gains[i])
    with ThreadPoolExecutor(2) as pool:
        patches = list(pool.map(sample,groups))
    points,colors,station,*topology = [np.concatenate(x) for x in zip(*patches)]
    del patches
    if not len(points):
        raise ValueError('missing colour or triangulation support')
    sector = np.floor(station/(2*centres[0])).astype('i').clip(0,len(centres)-1)
    for i,centre in enumerate(centres):
        # Through a headland or switchback a distant section can be nearby.
        # Retain only surfaces forward of both the donor and the page centre.
        sel = np.flatnonzero(sector==i)
        v = points[sel]
        normal = np.cross(v[:,1]-v[:,0],v[:,2]-v[:,0])
        look = origins[i]-v.mean(1)
        front = (normal*look).sum(1)>.45*np.linalg.norm(normal,axis=1)*np.linalg.norm(look,axis=1)
        sel = sel[front]
        record = dict(section=i,centre_m=round(centre,3),patches=len(sel))
        if len(sel):
            if ridge is None:
                packet = _pack_patches(points[sel],colors[sel])
            else:
                packet = _pack_ridge(points[sel],colors[sel],*(a[sel] for a in topology))
                record.update(cameras=len(np.unique(topology[1][sel])),
                              vertices=len(packet[0]),texture=list(packet[2].shape))
            item = _emit(tiles,len(rows),origins[i],67. if ridge is None else 80.,1,packet)
            rows.append(item)
            record['name'] = item['name']
        checks.append(record)
    (output/'coverage.json').write_text(json.dumps(checks,indent=2))
    (output/'pages.json').write_text(json.dumps({'relief':rows},indent=2))
    return checks


def _collect_course_layers(output):
    """Depth order is significant. Direction-only silhouettes never write finite depth."""
    tiles = output/'tiles'
    tiles.mkdir(exist_ok=False)
    pages,summary = [],{}
    for layer,kind in [('light',2),('angular',2),('terrain',1)]:
        folder = output/layer
        rows = json.loads((folder/'pages.json').read_text())['relief']
        coverage = json.loads((folder/'coverage.json').read_text())
        checked = [r for r in coverage if 'name' in r]
        if (len(rows)!=len(checked) or not rows or
            [r['section'] for r in coverage]!=list(range(223))):
            raise ValueError('missing horizon coverage')
        start = len(pages)
        for j,(row,c) in enumerate(zip(rows,checked)):
            if row['name']!=f'u{j:04d}' or c['name']!=row['name'] or row['kind']!=kind:
                raise ValueError('incorrect angular or geometric page')
            data = (folder/'tiles'/(row['name']+'.js')).read_bytes()
            if hashlib.sha256(data).hexdigest()!=row['sha']:
                raise ValueError('damaged page')
            name = f'u{len(pages):04d}'
            old = ('tileAsset("'+row['name']+'"').encode()
            if not data.startswith(old):
                raise ValueError('unexpected texture record')
            data = ('tileAsset("'+name+'"').encode()+data[len(old):]
            (tiles/(name+'.js')).write_bytes(data)
            pages.append(dict(row,name=name,sha=hashlib.sha256(data).hexdigest()))
        summary[layer] = dict(first=start,stop=len(pages),count=len(rows),
                              observations=sum(r.get('patches',r.get('active_texels',0)) for r in coverage),
                              no_support=[r['section'] for r in coverage if 'name' not in r])
    (output/'summary.json').write_text(json.dumps(summary,indent=2))
    # Consumers only see the manifest once the entire page inventory is in place.
    tmp = output/'pages.part'
    tmp.write_text(json.dumps(dict(relief=pages),indent=2))
    tmp.replace(output/'pages.json')
    return summary


def course_layers(survey, station_path, observations, gains, held, depth, mesh, output,
                  *, connected=False):
    """Bake a self-contained horizon atlas from the disjoint production survey.

    The original independent patches remain reproducible. The multilayer
    scene selects connected detector charts with independent depth support.
    """
    if output.exists() or output.is_symlink():
        raise ValueError('expected a fresh overlay directory')
    evidence = output/'sources'
    output.mkdir(parents=True)
    horizon_evidence(survey,station_path,gains,depth,mesh,held,evidence)
    station = np.load(station_path)
    for layer in ('light','angular'):
        _horizon_pages(survey,station,evidence,layer,output/layer)
    _terrain_pages(survey,observations,gains,held,depth,evidence,output/'terrain',
                   ridge=mesh if connected else None)
    return _collect_course_layers(output)
