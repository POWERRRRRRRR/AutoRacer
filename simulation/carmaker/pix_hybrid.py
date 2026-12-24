"""Build a fixed TM99 appearance asset. No sensor or vehicle outputs.

The survey and appearance archives are input data, never Python imports. The
GPU viewer receives only baked textures, metric geometry and Gaussian parameters.
"""
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import base64
import gzip
import hashlib
import json
import time

import numpy as np

# MI-GAN 512 Places2 from the authors' ONNX distribution, revision 406830d.
WEIGHT_SHA = '6f1f3530a1a2324b19752018ce756088b07973cda8d7d890034ace5c8a48c40b'
TILES = 167
STEP = 256
TUNNELS = ((1313.04437, 1400.02601), (4910.04218, 4984.57654))


def validate_path(path):
    if (path.shape != (42663, 16) or not np.isfinite(path).all()
            or np.any(np.diff(path[:, 0]) <= 0)
            or np.max(np.diff(path[:, 0])) > .30):
        raise ValueError('Invalid TM99 road sections')
    return path


def read_path(root):
    return validate_path(np.frombuffer(gzip.decompress((root/'path').read_bytes()),
                                       '<f4').reshape(-1, 16))


def inpaint_model(weights):
    if hashlib.sha256(weights.read_bytes()).hexdigest() != WEIGHT_SHA:
        raise ValueError('MI-GAN ONNX checksum mismatch')
    import onnxruntime as ort
    opts = ort.SessionOptions()
    opts.intra_op_num_threads = 3
    opts.inter_op_num_threads = 1
    opts.add_session_config_entry('session.intra_op.allow_spinning', '0')
    return ort.InferenceSession(str(weights), sess_options=opts, providers=['CPUExecutionProvider'])


def complete(model, face, support):
    """Never let generated pixels supply geometry, road markings or observed colors."""
    import cv2
    valid = face[:, :, 3] > 0
    bgr = face[:, :, :3].copy()
    if not valid.any():
        return face.copy(), 0, 0
    dist, near = cv2.distanceTransformWithLabels((~valid).astype('u1'), cv2.DIST_L2, 5,
                                                 labelType=cv2.DIST_LABEL_PIXEL)
    seed = bgr[valid][near - 1]
    # Limit synthesis to gaps near directly projected photographs, on the original chart.
    mask = (~valid) & support & (dist <= 62)
    out = face.copy()
    if not mask.any():
        return out, 0, 0
    pred = model.run(None, {
        'image': np.ascontiguousarray(seed[:, :, ::-1].transpose(2, 0, 1)[None]),
        'mask': (~mask)[None, None].astype('u1') * 255,
    })[0][0].transpose(1, 2, 0)[:, :, ::-1]
    # Reject hallucinated contrast where there is no nearby evidence of a boundary.
    err = cv2.absdiff(pred, seed).max(2)
    approved = mask & (err <= 68)
    out[approved, :3] = pred[approved]
    out[approved, 3] = 158
    if not np.array_equal(out[~approved], face[~approved]):
        raise ValueError('Unexpected texture modifications')
    return out, int(approved.sum()), int((mask & ~approved).sum())


def write_webp(dest, pixels, quality):
    import cv2
    ok, encoded = cv2.imencode('.webp', pixels, [cv2.IMWRITE_WEBP_QUALITY, quality])
    if not ok:
        raise ValueError(dest)
    dest.write_bytes(encoded.tobytes())


def bake_textures(whole, optical, work, weights):
    """Read the existing cylindrical LiDAR chart and measured ribbon in world UVs."""
    import cv2
    cv2.setNumThreads(1)
    path = read_path(whole)
    model = inpaint_model(weights)
    mm = np.frombuffer(gzip.decompress((whole/'shell').read_bytes()), '<u2').reshape(len(path), 2, 57)
    road = np.load(optical/'ribbon.npy', mmap_mode='r')
    with np.load(optical/'appearance/surface.npz') as src:
        idx, values = src['index'], src['rgb']
    if not np.all(np.diff(idx.astype('i8')) > 0):
        raise ValueError('Expected unique sorted ribbon samples')
    if road.shape != ((len(path)-1)*10, 384, 4):
        raise ValueError('Ribbon dimension mismatch')
    def one(k):
        start = k*STEP
        end = min(start+STEP, len(path)-1)
        h = end-start
        old = cv2.imdecode(np.fromfile(whole/f't{k}', 'u1'), cv2.IMREAD_UNCHANGED)
        if old.shape != (h*8, 960, 4):
            raise ValueError(f'Invalid photo chart {k}')
        stripe = road[start*10:end*10].copy()
        buff = stripe.reshape(-1, 4)
        lo, hi = np.searchsorted(idx, [start*3840, end*3840])
        selected = idx[lo:hi].astype('i8') - start*3840
        if np.any(buff[selected, 3] != 0):
            raise ValueError('Road replacement rejected')
        buff[:, 3] = np.where(buff[:, 3] != 0, 255, 0)
        buff[selected, :3] = values[lo:hi]
        buff[selected, 3] = 88
        stripe = np.ascontiguousarray(stripe[:, :, [2, 1, 0, 3]])
        # The two sides get independent contexts so a feature cannot jump across the road.
        faces = []
        totals = [0, 0]
        for side in range(2):
            x = 288+336*side
            face = old[:, x:x+336]
            geom = (mm[start:end+1, side] > 0).astype('u1')
            fit = cv2.resize(geom, (336, 8*h), interpolation=cv2.INTER_NEAREST)
            fit = cv2.dilate(fit, np.ones((7, 5), 'u1')) != 0
            out, count, rejected = complete(model, face, fit)
            faces.append(cv2.resize(out, (336, 10*h), interpolation=cv2.INTER_NEAREST))
            totals[0] += count
            totals[1] += rejected
        image = np.hstack([stripe, *faces])
        write_webp(work/'blocks'/f't{k}', image, 90)
        return dict(k=k, ai=totals[0], rejected=totals[1], road_estimated=int(hi-lo),
                    road_observed=int((stripe[:, :, 3] == 255).sum()),
                    road_void=int((stripe[:, :, 3] == 0).sum()))
    start = time.monotonic()
    with ThreadPoolExecutor(3) as pool:
        records = []
        for item in pool.map(one, range(TILES)):
            records.append(item)
            if len(records) % 10 == 1:
                print(item, round(time.monotonic()-start, 1), flush=True)
    (work/'textures.json').write_text(json.dumps(records))


def compress(file, array):
    file.write_bytes(gzip.compress(array.tobytes(), compresslevel=3, mtime=0))


def gaussians(xyz, colors, tag, pitch, radius, opacity):
    """Moment-match occupied voxels, retaining the diagonal of their 3D covariance."""
    if not len(xyz) or not np.isfinite(xyz).all():
        raise ValueError('Missing or invalid Gaussian support')
    vox = np.floor(xyz / pitch).astype('i8')
    if np.abs(vox).max() >= 32768:
        raise ValueError('Point outside scene')
    index = (vox[:, 0]*65536+vox[:, 1])*65536+vox[:, 2]
    _, rev, num = np.unique(index, return_inverse=True, return_counts=True)
    def average(x):
        return np.bincount(rev, x)/num
    pos = np.column_stack([average(x) for x in xyz.T])
    rgb = np.column_stack([average(x) for x in colors.T])
    # Mark a mixed group as inferred if any of its inputs were extrapolated.
    src = np.zeros(len(num), 'u1')
    np.maximum.at(src, rev, tag)
    var = np.column_stack([average((x-pos[rev, j])**2) for j, x in enumerate(xyz.T)])
    base = np.maximum(average(radius), pitch*.48)
    sigma = np.sqrt(var+base[:, None]**2)
    alpha = np.full(len(pos), opacity)
    alpha *= np.minimum(1, .82+.08*num)
    return np.column_stack([pos, rgb, src, sigma, alpha]).astype('f4')


def pack_cells(blob, field, cell_width=24):
    cell = np.floor(field[:, :3]/cell_width).astype('i8')
    key = (cell[:, 0]*65536+cell[:, 1])*65536+cell[:, 2]
    order = np.argsort(key, kind='stable')
    first = np.r_[0, np.flatnonzero(np.diff(key[order]))+1]
    centers = (cell[order[first]]+.5)*cell_width
    out = np.zeros((len(field), 14), 'u1')
    delta = (field[:, :3]-(cell+.5)*cell_width)
    out.view('<i2')[:, :3] = np.rint(delta*100)
    out[:, 6:10] = np.rint(field[:, 3:7]).clip(0, 255)
    out[:, 10:13] = np.rint(32*np.log2(field[:, 7:10]/.025)).clip(0, 255)
    out[:, 13] = np.rint(field[:, 10]*255).clip(1, 255)
    compress(blob, out[order])
    return np.column_stack([centers, first, np.diff(np.r_[first, len(field)])]).astype(int).tolist()


def environment(samples):
    """Only angular, never turn unbounded background rays into physical surfaces."""
    from scipy.ndimage import gaussian_filter
    if not len(samples):
        raise ValueError('Missing directional sky samples')
    x, y, z = samples[:, :3].T
    u = np.floor((np.arctan2(y, x)/(2*np.pi)+.5)*128).astype(int) % 128
    v = np.clip(np.floor(z*32).astype(int), 0, 31)
    key = v*128+u
    def filtered(values):
        a = np.bincount(key, values, minlength=4096).astype(float).reshape(32, 128)
        return gaussian_filter(a, (2, 3), mode=('nearest', 'wrap'))
    n = filtered(None)
    color = np.stack([filtered(c) for c in samples[:, 3:].T], axis=-1)
    prior = np.median(samples[:, 3:], axis=0)
    return np.rint((color+prior)/(n[:, :, None]+1)).clip(0, 255).astype('u1')


def bake_gaussians(whole, optical, synthesis, work):
    from scipy.spatial import cKDTree
    mesh = optical/'mesh'
    path = read_path(whole)
    tree = cKDTree(path[::8, 1:4])
    layers = []
    upper = np.load(synthesis/'canopy.npy', mmap_mode='r')
    rgba = upper.view('u1')[:, 16:20]
    mm = np.frombuffer(gzip.decompress((whole/'shell').read_bytes()), '<u2').reshape(len(path), 2, 57)
    liner = tunnel_lining(path, mm, upper, work/'blocks')
    print('tunnel', liner, flush=True)
    # The same upper returns support the tunnel mesh. Rendering them again as
    # translucent foliage would double the roof and contaminate the dark lining.
    keep = np.ones(len(upper), bool)
    for lo, hi in TUNNELS:
        section = path[(path[:, 0] >= lo) & (path[:, 0] <= hi), 1:4]
        j = np.flatnonzero(np.sum((upper[:, :3]-section[len(section)//2])**2, axis=1) < 60**2)
        dist, nn = cKDTree(section).query(upper[j, :3])
        inside = (dist < 7.8) & (nn > 0) & (nn < len(section)-1)
        keep[j[inside]] = False
    upper, rgba = upper[keep], rgba[keep]
    layers.append(gaussians(upper[:, :3], rgba[:, 2::-1], rgba[:, 3], .48, upper[:, 3].clip(.05, .29)*.99, .91))
    print('upper', len(layers[-1]), flush=True)
    near, distant, sky = [], [], []
    low = 0
    for k in range(TILES*2):
        a = np.load(mesh/f'{k:03d}.npy')
        rgb = a.view('u1')[:, 36:40]
        s = a[:, 10]
        # Include weak exposures with an explicit flag, never transient returns or the road.
        ok = (rgb[:, 3] >= 1) & (rgb[:, 3] <= 3) & (a[:, 11] > -6.)
        for l, r in TUNNELS:
            ok &= (s < l) | (s > r)
        a, rgb = a[ok], rgb[ok]
        j = np.minimum(len(path)-1, np.searchsorted(path[:, 0], a[:, 10]))
        width = path[j, 13:16] - path[j, 10:13]
        span = np.linalg.norm(width, axis=1)
        offset = np.sum((a[:, :3]-path[j, 10:13])*width, axis=1)/span
        keep = ((offset < -.12) | (offset > span+.12) | (a[:, 11] > 5))
        # Off-road samples include slopes falling *below* the roadway.
        low += int(np.sum(keep & (a[:, 11] <= .03)))
        near.append(np.column_stack((a[keep, :4], rgb[keep])))
    a = np.vstack(near)
    layers.append(gaussians(a[:, :3], a[:, 4:7], a[:, 7].astype('u1'), .32,
                            a[:, 3].clip(.06, .17)*1.05, .84))
    print('near', len(layers[-1]), flush=True)
    del near, a
    for k in range(TILES):
        a = np.load(mesh/f'f{k:03d}.npy')
        rgb = a.view('u1')[:, 36:40]
        mask = (rgb[:, 3] == 6) & (a[:, 6] > -.03) & (rgb[:, :3].mean(axis=1) > 142)
        sky.append(np.column_stack((a[mask, 4:7], rgb[mask, :3]))[::5])
        mask = (rgb[:, 3] == 5) & (a[:, 3] >= 1/450) & (a[:, 3] <= 1/60) & (a[:, 6] > -.23)
        pts = a[mask, :3]+a[mask, 4:7]/a[mask, 3:4]
        distant.append(np.column_stack((pts, rgb[mask, :3])))
    a = np.vstack(distant)
    # Estimated distant relief can never occlude a neighbouring road or grow out of it.
    distance, _ = tree.query(a[:, :3], distance_upper_bound=22, workers=5)
    a = a[np.isinf(distance)]
    layers.append(gaussians(a[:, :3], a[:, 3:6], np.full(len(a), 5, 'u1'), 2.,
                            np.full(len(a), 1.25), .66))
    print('distant', len(layers[-1]), flush=True)
    directions = sky_probes(mesh, work/'blocks')
    sky = np.vstack(sky)
    compress(work/'blocks'/'sky', environment(sky))
    cells = pack_cells(work/'blocks'/'field', np.vstack(layers))
    (work/'gaussians.json').write_text(json.dumps(dict(
        cells=cells, tunnels=liner, shoulder_returns=low, counts=[len(x) for x in layers], sky_samples=len(sky), low_parallax=directions)))


def camera_path(plant, path):
    """Optional archived simulator poses drive the viewer only. No image lookup."""
    from scipy.spatial import cKDTree
    from scipy.spatial.transform import Rotation
    a = np.loadtxt(plant, usecols=range(1, 9))
    if (a.shape != (43103, 8) or not np.isfinite(a).all()
            or not np.array_equal(a[:, 0], np.arange(len(a)))
            or not np.allclose(a[:, 1], a[:, 0]*.02, rtol=0, atol=1e-7)):
        raise ValueError('Unexpected CarMaker pose stream')
    gap, i = cKDTree(path[:, 1:4]).query(a[:, 2:5])
    if gap.max() > 3 or np.abs(np.diff(path[i, 0])).max() > 4:
        raise ValueError('Pose stream outside surveyed route')
    rot = Rotation.from_euler('xyz', a[:, 5:8]).as_matrix()
    angle = np.deg2rad(6.)
    eye = a[:, 2:5] + rot[:, :, 2]*1.5
    forward = rot[:, :, 0]*np.cos(angle)-rot[:, :, 2]*np.sin(angle)
    return np.column_stack((path[i, 0], eye, -rot[:, :, 1], forward)).astype('<f4')


def digest(file):
    return hashlib.sha256(file.read_bytes()).hexdigest()


def assemble(whole, work, output, plant=None):
    import shutil
    path = read_path(whole)
    source = Path(__file__)
    html, js = source.with_suffix('.html'), source.with_suffix('.js')
    blocks = work/'blocks'
    for key in ['path', 'shell']+[f'l{k}' for k in range(TILES)]:
        shutil.copyfile(whole/key, blocks/key)
    field = json.loads((work/'gaussians.json').read_text())
    records = json.loads((work/'textures.json').read_text())
    if [r['k'] for r in records] != list(range(TILES)):
        raise ValueError('Missing road tiles')
    counts = {k: sum(r[k] for r in records) for k in records[0] if k != 'k'}
    keys = ['path', 'shell', 'sky', 'field', 'lining', 'horizon']+[f'{i}{k}' for i in 'lt' for k in range(TILES)]
    poses = 0
    if plant is not None:
        traj = camera_path(plant, path)
        poses = len(traj)
        compress(blocks/'body', traj)
        keys.append('body')
    meta = dict(length=len(path), count=TILES, distance=float(path[-1, 0]),
                places=[0, 262, 868, 968, 1080, 1100, 1318, 1700, 2220, 2808, 3400,
                        4126, 4906, 4940, 5550, 6760, 7820, 8230, 8974, 9400, 10522, 10648, 10658],
                poses=poses, **field, textures=counts)
    head, tail = html.read_text().replace('HYBRID_META', json.dumps(meta, separators=(',', ':'))).replace(
        'HYBRID_JS', js.read_text()).split('DATA_BLOCKS')
    tmp = output.with_suffix('.html.partial')
    with tmp.open('wb') as fp:
        fp.write(head.encode())
        for key in keys:
            data = (blocks/key).read_bytes()
            fp.write(f'<script type="application/octet-stream" id="b{key}">'.encode())
            fp.write(base64.b64encode(data)+b'</script>\n')
        fp.write(tail.encode())
    tmp.replace(output)
    manifest = dict(scene=meta, bytes=output.stat().st_size, html=digest(output),
                    blocks={k: digest(blocks/k) for k in keys}, migan=WEIGHT_SHA,
                    poses=digest(plant) if plant else None,
                    code={f.name: digest(f) for f in (source, js, html)})
    (work/'manifest.json').write_text(json.dumps(manifest, indent=1))
    print(output, manifest['bytes'], manifest['html'], flush=True)


def build(whole, optical, synthesis, work, weights, output, plant=None):
    (work/'blocks').mkdir(parents=True, exist_ok=True)
    bake_textures(whole, optical, work, weights)
    bake_gaussians(whole, optical, synthesis, work)
    assemble(whole, work, output, plant)


def tunnel_lining(path, ranges, upper, blocks):
    """Secondary skin behind the measured mesh. Infer gaps only from nearby LiDAR returns."""
    from scipy.spatial import cKDTree
    all_vertices, records = [], []
    for lo, hi in TUNNELS:
        ids = np.flatnonzero((path[:, 0] >= lo) & (path[:, 0] <= hi))
        rows, mm = path[ids], ranges[ids]
        center = (rows[:, 10:13]+rows[:, 13:16])*.5
        center[:, 2] += 1.48
        right = rows[:, 13:16]-rows[:, 10:13]
        right[:, 2] = 0
        right /= np.linalg.norm(right, axis=1, keepdims=True)
        endpoints = rows[:, 10:16].reshape(-1, 2, 3)-center[:, None]
        base = np.arctan2(endpoints[:, :, 2], np.linalg.norm(endpoints[:, :, :2], axis=2))
        angle = base[:, :, None]+(np.pi/2-base[:, :, None])*np.linspace(0, 1, 57)
        angle[:, 0] = np.pi-angle[:, 0]
        # Unwrap both sides into a single surface around the road, in metres.
        grid = np.stack((np.broadcast_to(rows[:, 0, None, None], angle.shape), angle*4.4), -1)
        measured = (mm > 2200) & (mm < 5800)
        a = upper[np.sum((upper[:, :3]-center[len(center)//2])**2, axis=1) < 60**2]
        d, j = cKDTree(center).query(a[:, :3])
        delta = a[:, :3]-center[j]
        lateral = np.sum(delta*right[j], axis=1)
        theta = np.arctan2(delta[:, 2], lateral)
        mask = (theta > 0) & (d > 2.75) & (d < 5.7) & (j > 0) & (j < len(rows)-1)
        source = np.column_stack((rows[j[mask], 0], theta[mask]*4.4))
        data = np.vstack([grid[measured], source])
        radii = np.r_[mm[measured]*.001, d[mask]]
        dist, idx = cKDTree(data).query(grid.reshape(-1, 2), k=9, workers=3)
        inferred = np.median(radii[idx], axis=1).reshape(mm.shape)
        support = (dist[:, 0].reshape(mm.shape) <= 1.25) & (dist[:, 4].reshape(mm.shape) <= 1.6)
        # Do not alter the surveyed shell. Offset the inferred lining behind it.
        radius = np.where(measured, mm*.001, inferred)+.13
        points = center[:, None, None]+right[:, None, None]*((np.cos(angle)*radius)[..., None])
        points[..., 2] += np.sin(angle)*radius
        # Estimate only the low frequency color of the backing, excluding portal glare.
        upper_colors = a.view('u1')[:, 18:15:-1][mask]
        usable = (upper_colors.max(1) < 120)
        if not usable.any():
            raise ValueError('No upper tunnel color samples')
        _, ci = cKDTree(source[usable]).query(grid.reshape(-1, 2), k=11, workers=3)
        rgb = np.median(upper_colors[usable][ci], axis=1)
        # Match the upper exposure to the directly observed side texture in this
        # tunnel. Never use the bright portals to calibrate the dark interior.
        import cv2
        overlap = []
        for k in range(ids[0]//STEP, ids[-1]//STEP+1):
            tex = cv2.imdecode(np.fromfile(blocks/f't{k}', 'u1'), cv2.IMREAD_UNCHANGED)
            start = max(0, (ids[0]+24-k*STEP)*10)
            end = min(len(tex), (ids[-1]-24-k*STEP)*10)
            if start >= end:
                continue
            stripe = tex[start:end, 384:].reshape(-1, 2, 336, 4)[:, :, 115:275]
            overlap.append(stripe[stripe[:, :, :, 3] == 255][:, 2::-1])
        observed = np.vstack(overlap)
        if len(observed):
            rgb *= np.clip(np.median(observed, 0)/np.maximum(1., np.median(rgb, 0)), .08, 1.)

        packed = np.zeros((points.size//3, 4), '<f4')
        packed[:, :3] = points.reshape(-1, 3)
        packed.view('u1')[:, 12:15] = rgb
        packed.view('u1')[:, 15] = support.reshape(-1)*255
        all_vertices.append(packed)
        records.append(dict(rows=len(rows), first=int(ids[0]), lidar_extra=int(mask.sum()),
                            unknown=int((~support).sum()), shell_empty=int((~measured).sum()),
                            nearest_p95_m=float(np.percentile(dist[:, 0], 95))))
    compress(blocks/'lining', np.vstack(all_vertices))
    return records


def sky_probes(mesh, blocks):
    """Low-parallax radiance by direction and spatial anchor, with no invented range."""
    import cv2
    width, height = 512, 96
    records, total = [], 0
    for k in range(TILES):
        a = np.load(mesh/f'f{k:03d}.npy')
        rgb = a.view('u1')[:, 36:40]
        mask = (rgb[:, 3] == 6) & (a[:, 6] >= -.23) & (a[:, 6] <= .61)
        total += int(mask.sum())
        x, y, z = a[mask, 4:7].T
        u = np.floor((np.arctan2(y, x)/(2*np.pi)+.5)*width).astype(int) % width
        v = np.clip(np.floor((z+.23)*height/.84).astype(int), 0, height-1)
        raw = np.zeros((height, width, 4), 'f4')
        np.add.at(raw, (v, u), np.column_stack([rgb[mask, :3], np.ones(len(u))]))
        # Wrapped angular filter. Unsupported directions fade to the common sky.
        padded = np.pad(raw, ((0, 0), (12, 12), (0, 0)), mode='wrap')
        fine = cv2.GaussianBlur(padded, (5, 5), 1)
        broad = cv2.GaussianBlur(padded, (23, 23), 4)
        mix = (fine+.33*broad)[:, 12:-12]
        n = mix[:, :, 3:4]
        sky = np.concatenate([mix[:, :, :3]/np.maximum(.0001, n), 255*n/(.12+n)], axis=2)
        records.append(np.rint(sky).clip(0, 255).astype('u1'))
    compress(blocks/'horizon', np.stack(records))
    return total
