"""Offline planar refinement of the near TM99 Mip field, in survey metres.

Use the plane-induced patch warp and multi-view consistency idea from PGSR
(https://github.com/zju3dv/PGSR). Here planes start from laser returns,
and we solve a bounded discrete depth problem, not the PGSR training loop.
"""
import hashlib
import json

import numpy as np

if __package__:
    from . import pix_fit as fit
    from . import pix_fit_world as world
else:
    import pix_fit as fit
    import pix_fit_world as world


def supports(survey, s, road):
    """Extract only measured upright patches near a road edge. Exclude ground."""
    from scipy.spatial import cKDTree
    i = np.clip(np.searchsorted(s, survey[:, 9]), 0, len(s)-1)
    w = road[i, 1]-road[i, 0]
    q = survey[:, :3]-road[i, 0]
    width = np.linalg.norm(w, axis=1)
    if min(width) <= 0:
        raise ValueError('collapsed cross section')
    u = (q*w).sum(1)/width**2
    edge = (np.abs(u-.5)-.5)*width
    height = q[:, 2]-u*w[:, 2]
    mask = ((height>.075)&(height<2.3)&(abs(edge)<2.1)&
            (abs(survey[:, 5])<.55)&(survey[:, 7]>.28))
    x = survey[mask]
    if len(x)<12:
        return np.empty((0, 6), 'f')
    d, j = cKDTree(x[:, :3]).query(x[:, :3], k=min(len(x), 48))
    p = x[j, :3].astype(float)
    close = d<.53
    weights = close.astype(float)
    # The joint cloud has multiple depth modes, e.g. wall front, cap and
    # vegetation behind it. Refit a local sheet with a redescending weight.
    for scale in (.13, .08, .055):
        weights /= np.maximum(weights.sum(1, keepdims=True), 1.e-6)
        center = (p*weights[:, :, None]).sum(1)
        cov = p-center[:, None]
        e, v = np.linalg.eigh(cov.transpose(0, 2, 1)@(cov*weights[:, :, None]))
        n = v[:, :, 0]
        err = (cov*n[:, None]).sum(2)
        weights = close/(1+(err/scale)**2)**2
    aligned = abs((x[j, 3:6]*n[:, None]).sum(2))
    gap = err[:, 0]
    votes = (close&(abs(err)<.054)&(aligned>.86)).sum(1)
    ok = ((votes>=10)&(e[:, 0]<.054**2)&(e[:, 1]>.085**2)&
          (abs(n[:, 2])<.48)&(abs(gap)<.065))
    return np.column_stack([p[:, 0]-gap[:, None]*n, n])[ok].astype('f')


def photos(root, atlas, selected, excluded):
    """Read only the prechecked, original HD JPEGs from the fitting split."""
    import cv2
    from concurrent.futures import ThreadPoolExecutor
    allowed = json.loads((root/'ids.json').read_text())
    ids = np.asarray(selected, dtype=int)
    if (len(np.unique(ids)) != len(ids) or len(ids)<2 or np.any(ids<0)
            or np.any(ids>=len(atlas['row'])) or len(set(map(tuple, excluded)))!=251
            or set(map(tuple, atlas['row'][ids][:, [0, 5]])) & set(map(tuple, excluded))):
        raise ValueError('invalid or overlapping camera selection')
    poses = atlas['poses'][ids]
    maps = {}
    for intr in np.unique(poses[:, 12:], axis=0):
        x, y, valid = fit.rectification(np.r_[np.zeros(12), intr], 1152, 840, 585.)
        if not valid.all():
            raise ValueError('outside calibrated image')
        maps[tuple(intr)] = (x*4+1.5, y*4+1.5)

    def decode(k):
        buf = (root/f'{ids[k]}.jpg').read_bytes()
        if hashlib.sha1(buf).hexdigest()!=allowed[str(ids[k])]:
            raise ValueError('unverified original')
        im = cv2.imdecode(np.frombuffer(buf, 'u1'), 1)
        if im is None or im.shape!=(1536, 2048, 3):
            raise ValueError('unexpected source format')
        return cv2.remap(im, *maps[tuple(poses[k, 12:])], cv2.INTER_LINEAR)[:, :, ::-1]
    with ThreadPoolExecutor(6) as pool:
        return np.stack(list(pool.map(decode, range(len(ids))))), poses


def _normalise(x):
    return x/x.norm(dim=-1, keepdim=True).clamp_min(1.e-7)


def _project(points, eye, rot):
    local = (points-eye)@rot.transpose(-2, -1)
    z = local[..., 2]
    return local[..., :2]*(585./z.clamp_min(.01))[..., None]+points.new_tensor([575.5, 419.5]), z


def _inside(uv, z, border=1):
    return ((uv[..., 0]>=border)&(uv[..., 0]<1151-border)&(uv[..., 1]>=border)
            &(uv[..., 1]<839-border)&(z>.5)&(z<25.))


def _lookup(images, ids, uv):
    """Bilinear access to a sparse collection of different source images."""
    import torch
    x, y = uv.unbind(-1)
    x, y = x.clamp(0., 1150.99), y.clamp(0., 838.99)
    a, b = x.long(), y.long()
    i = (ids[:, None]*840+b)*1152+a
    f = images.flatten(0, 2)
    dx, dy = (x-a)[..., None], (y-b)[..., None]
    return torch.lerp(torch.lerp(f[i].float(), f[i+1].float(), dx),
                      torch.lerp(f[i+1152].float(), f[i+1153].float(), dx), dy)


def _views(points, normals, cloud, eye, rot):
    """Rank distinct unobstructed views using a conservative sparse Z buffer."""
    import torch
    score = []
    for j in range(0, len(eye), 6):
        e, r = eye[j:j+6, None], rot[j:j+6]
        uv, z = _project(cloud, e, r)
        k = (uv/4).floor().long()
        index = (k[..., 1]*288+k[..., 0]).clamp(0, 288*210-1)
        depth = z.new_full((len(e), 210*288), 1000.)
        depth.scatter_reduce_(1, index, z.masked_fill(~_inside(uv, z), 1000.), 'amin')
        depth = -torch.nn.functional.max_pool2d(-depth.view(-1, 1, 210, 288), 3, 1, 1)
        uv, z = _project(points, e, r)
        k = (uv/4).floor().long()
        index = (k[..., 1]*288+k[..., 0]).clamp(0, 288*210-1)
        front = depth.flatten(1).gather(1, index)
        q = _normalise(e-points)
        cosine = (q*normals).sum(-1).abs()
        ok = _inside(uv, z, 32)&(cosine>.36)&(z<front+.13+.015*z)
        score.append((cosine/(e-points).norm(dim=-1)).masked_fill(~ok, 0))
    rank = torch.cat(score).T
    i = rank.argmax(1)
    baseline = eye[None]-eye[i, None]
    # Avoid duplicate exposures and rays looking at opposite sides of the wall.
    parallax = (_normalise(eye[None]-points[:, None])*
                _normalise(eye[i]-points)[:, None]).sum(-1)
    side = ((eye[None]-points[:, None])*normals[:, None]).sum(-1)
    valid = ((baseline.norm(dim=2)>.45)&(parallax<.999)&(parallax>.60)&
             (side*side.gather(1, i[:, None])>0))
    weight, j = rank.masked_fill(~valid, 0).topk(min(4, len(eye)), 1)
    return i, j, weight


def _match(images, points, normals, eye, rot, a, b):
    """Plane-induced 11x11 warp. Maximise LNCC with a metric laser prior."""
    import torch
    grid = torch.arange(-5, 6, device=eye.device)
    steps = torch.cartesian_prod(grid, grid).float()
    uv, z = _project(points[:, None], eye[a, None], rot[a])
    ref = uv+steps
    rays = torch.cat(((ref-ref.new_tensor([575.5, 419.5]))/585.,
                      torch.ones_like(ref[..., :1])), 2)@rot[a]
    denom = (rays*normals[:, None]).sum(-1)
    dist = ((points-eye[a])*normals).sum(1, keepdim=True)
    gray = _lookup(images, a, ref).mean(2)
    gray -= gray.mean(1, keepdim=True)
    base = gray.norm(dim=1)
    results = []
    offsets = points.new_tensor([0., -.015, .015, -.030, .030])
    for step in offsets:
        depth = (dist+step)/denom
        other, zz = _project(eye[a, None]+rays*depth[..., None], eye[b, None], rot[b])
        val = _lookup(images, b, other).mean(2)
        val -= val.mean(1, keepdim=True)
        scale = val.norm(dim=1)
        ok = (_inside(other, zz).all(1)&(base>26.)&(scale>26.)&
              (denom.abs().amin(1)>.22)&(depth.amin(1)>.5))
        ncc = (val*gray).sum(1)/(base*scale).clamp_min(.001)
        results.append((ncc-.065*(step/.030)**2).masked_fill(~ok, -1.))
    quality, choice = torch.stack(results).max(0)
    return quality, offsets[choice]


def match(support, survey, pictures, poses, device):
    """Solve for one pair per patch, without using reference renderings."""
    import torch
    if not len(support):
        return np.empty((0, 10), 'f')
    origin = support[0, :3].astype(float)
    def tensor(t):
        return torch.as_tensor(t, dtype=torch.float32, device=device)
    eye = tensor(poses[:, :3]-origin)
    rot = tensor(poses[:, 3:12].reshape(-1, 3, 3))
    p, n = tensor(support[:, :3]-origin), tensor(support[:, 3:])
    im = torch.as_tensor(pictures, device=device)
    first, refs, weights = _views(p, n, tensor(survey[:, :3]-origin), eye, rot)
    index, k = torch.where(weights>0)
    if not len(index):
        return np.empty((0, 10), 'f')
    scores = torch.full_like(weights, -1.)
    steps = torch.zeros_like(weights)
    for j in range(0, len(index), 3072):
        rows, cols = index[j:j+3072], k[j:j+3072]
        scores[rows, cols], steps[rows, cols] = _match(
            im, p[rows], n[rows], eye, rot, first[rows], refs[rows, cols])
    best, win = scores.max(1)
    use = torch.where(best>.56)[0]
    b = refs[use, win[use]]
    shift = steps[use, win[use]]
    moved = p[use]+shift[:, None]*n[use]
    result = torch.column_stack([moved, n[use], first[use], b, best[use], shift])
    out = result.cpu().numpy()
    out[:, :3] += origin
    return out


def tangents(n):
    """Build an orthonormal basis, including the horizontal limiting case."""
    if not np.isfinite(n).all() or np.any(abs(np.linalg.norm(n, axis=1)-1.)>.001):
        raise ValueError('invalid surface normal')
    right = np.column_stack([n[:, 1], -n[:, 0], np.zeros(len(n))])
    pole = np.linalg.norm(right, axis=1)<1.e-6
    right[pole] = np.cross(n[pole], [0., 1., 0.])
    right /= np.linalg.norm(right, axis=1, keepdims=True)
    return right, np.cross(n, right)


def surface(found, pictures, poses, device, pitch=.016):
    """Measure thin, world-fixed splats from two agreeing camera footprints."""
    import torch
    from scipy.spatial import cKDTree
    if not len(found) or not np.isfinite(found).all() or not .01<=pitch<=.04:
        raise ValueError('invalid plane samples')
    if (np.any((found[:, 6:8]<0)|(found[:, 6:8]>=len(poses))) or
            np.any(found[:, 6]==found[:, 7]) or np.any(found[:, 8]<=.56)
            or np.any(abs(found[:, 9])>.03001)):
        raise ValueError('invalid plane pair')
    origin = found[0, :3].copy()
    n = found[:, 3:6]
    right, up = tangents(n)
    p = found[:, :3]-origin
    def tensor(x):
        return torch.as_tensor(x, device=device, dtype=torch.float32)
    eye = tensor(poses[:, :3]-origin)
    rot = tensor(poses[:, 3:12].reshape(-1, 3, 3))
    im = torch.as_tensor(pictures, device=device)
    tree = cKDTree(p)
    k = int(.144/pitch)
    du, dv = np.mgrid[-k:k+1, -k:k+1].astype('f')*pitch
    sel = np.hypot(du, dv)<=.144
    du, dv = du[sel], dv[sel]
    rows = []
    for start in range(0, len(p), 768):
        j = np.arange(start, min(start+768, len(p)))
        pts = p[j, None]+du[:, None]*right[j, None]+dv[:, None]*up[j, None]
        colors = []
        valid = None
        for col in (6, 7):
            ids = tensor(found[j, col]).long()
            uv, z = _project(tensor(pts), eye[ids, None], rot[ids])
            ok = _inside(uv, z)
            valid = ok if valid is None else valid&ok
            colors.append(_lookup(im, ids, uv))
        a, b = colors
        # Exposure differences between the two passes are low frequency.
        # Transfer only common local contrast, not disoccluded silhouettes.
        mean = (a-b).mean(1, keepdim=True)
        confidence = (1.-(a-b-mean).abs().mean(2)/35.).clamp(0., 1.)
        confidence *= (1.-mean.abs().mean(2)/85.).clamp(0., 1.)
        rgb = .65*a+.35*b
        rgb = rgb.cpu().numpy()
        delta = rgb-rgb.mean(1, keepdims=True)
        conf = confidence.cpu().numpy()*valid.cpu().numpy()
        # Own the Voronoi cell only. Avoid duplicating opacity where
        # neighbouring LiDAR hits support the same surface.
        d, nearest = tree.query(pts, workers=3)
        ok = (nearest==j[:, None])&(conf>.17)
        flat = np.broadcast_to(j[:, None], d.shape)[ok]
        weight = (conf[ok]*np.clip((.144-d[ok])/.065, 0., 1.)*
                  np.clip((found[flat, 8]-.53)*4., 0., 1.))
        rows.append(np.column_stack([pts[ok]+origin, n[flat], rgb[ok], delta[ok],
                                     weight, np.full(len(flat), pitch)]).astype('f'))
    return np.concatenate(rows)


def _validate_page(raw, samples, amount):
    if (raw.dtype!=np.uint8 or raw.ndim!=2 or raw.shape[1]!=32 or
            samples.ndim!=2 or samples.shape[1]!=14 or not np.isfinite(samples).all()
            or not 0.<amount<=1. or np.any((samples[:, 12]<0)|(samples[:, 12]>1))
            or np.any((samples[:, 13]<.01)|(samples[:, 13]>.04))
            or np.any(abs(np.linalg.norm(samples[:, 3:6], axis=1)-1.)>.001)):
        raise ValueError('invalid measured layer')


def refine_page(raw, samples, *, amount=1.):
    """Keep all unsupported regions intact. Add small measured lobes to a near page."""
    from scipy.spatial import cKDTree
    _validate_page(raw, samples, amount)
    if not len(samples):
        return raw, 0
    p = samples[:, :3]
    xyz = raw[:, :12].copy().view('<f4')
    mask = np.all((xyz>p.min(0)-.23)&(xyz<p.max(0)+.23), 1)&(raw[:, 15]>36)
    src = np.flatnonzero(mask)
    if len(src)<4:
        return raw, 0
    d, i = cKDTree(xyz[src]).query(p, k=4, workers=3)
    i = src[i]
    w = raw[i, 15]*np.exp(-.5*(d/.046)**2)
    ref = (raw[i, 20:23]*w[:, :, None]).sum(1)/w.sum(1, keepdims=True).clip(1.e-8)
    color, detail = samples[:, 6:9], samples[:, 9:12]
    residual = color-detail-ref
    close = np.clip((.115-d[:, 0])/.065, 0., 1.)
    agree = np.clip((66.-abs(residual).mean(1))/36., 0., 1.)
    weight = close*agree*samples[:, 12]*amount
    keep = weight>.09
    if not keep.any():
        return raw, 0
    rgb = (.30*ref+.70*(color-detail)+detail).clip(0., 255.)
    pitch = samples[keep, 13]
    lobes = fit.seeds(p[keep], rgb[keep], samples[keep, 3:6],
                      pitch*.75, 0., .18, np.sqrt(weight[keep])*.93)
    lobes[:, 14] = .0025
    packed = fit.pack_mip(lobes)
    out = raw.copy()
    # Attenuate the coarse component in proportion to nearby verified
    # support. A low-opacity or unobserved patch must not punch a hole.
    dist, owner = cKDTree(p[keep]).query(xyz[src], distance_upper_bound=.093, workers=3)
    ok = dist<.093
    blend = weight[keep][owner[ok]]*np.clip((.093-dist[ok])/.06, 0., 1.)
    out[src[ok], 15] = np.rint(raw[src[ok], 15]*(1.-.75*blend))
    return np.vstack([out, packed]), int(np.sum(out[:, 15]!=raw[:, 15]))


def publish(scene, dest, batches, *, amount=1., split=True):
    """Bake one additive layer in all overlapping near fields. No change to bounds or LOD."""
    import gzip
    from concurrent.futures import ThreadPoolExecutor
    manifest = (scene/'work/atlas.json').read_bytes()
    if hashlib.sha256(manifest).hexdigest()!='fea56bd847373d322f393667fc92421d676e99b67f63b262f127715f4ce172e0':
        raise ValueError('wrong survey revision')
    m = json.loads(manifest)
    fit._validate_world(m)
    root = dest/'tiles'
    root.mkdir(parents=True, exist_ok=True)
    if any(root.iterdir()):
        raise ValueError('use a fresh layer directory')

    def edit(k):
        row = m['fields'][k]
        a = np.array(m['anchors'][k])
        layers = []
        for data in batches:
            # Same layer in every page that can project these samples.
            lo, hi = a.min(0)-45., a.max(0)+45.
            if (data[:, :3].min(0)>hi).any() or (data[:, :3].max(0)<lo).any():
                continue
            mask = ((data[:, :3]>lo)&(data[:, :3]<hi)).all(1)
            if mask.any():
                layers.append(data[mask])
        if not layers:
            return None
        payload = world._asset(scene/'export/tiles', row)[0]
        page = np.frombuffer(gzip.decompress(payload), 'u1').reshape(row['n'], 32)
        fn = split_page if split else refine_page
        result, attenuated = fn(page, np.vstack(layers), amount=amount)
        if len(result)==len(page):
            return None
        key = row['name']
        sha = world._emit(root, key, gzip.compress(result.tobytes(), compresslevel=2, mtime=0))
        return dict(row, sha=sha, n=len(result)), dict(page=key, added=len(result)-len(page),
                                                      affected=attenuated)
    with ThreadPoolExecutor(3) as pool:
        changes = [r for r in pool.map(edit, range(len(m['anchors']))) if r is not None]
    if not changes:
        raise ValueError('no supported planes')
    for name, records in zip(('changes', 'stats'), zip(*changes)):
        (dest/(name+'.json')).write_text(json.dumps(records, indent=2))
    return sum(item['added'] for _, item in changes)


def paired_supports(passes, station, s, road):
    """Fit both LiDAR passes separately; reject inconsistent or single-pass planes."""
    from scipy.spatial import cKDTree
    if len(passes)!=2:
        raise ValueError('need two surveys')

    def edge(x):
        x = x[abs(x[:, 3]-station)<37]
        j = np.clip(np.searchsorted(s, x[:, 3]), 0, len(s)-1)
        span = road[j, 1]-road[j, 0]
        q = x[:, :3]-road[j, 0]
        width = np.linalg.norm(span, axis=1)
        u = (q*span).sum(1)/width**2
        lateral = (np.abs(u-.5)-.5)*width
        h = q[:, 2]-span[:, 2]*u
        xyz = x[(h>.075)&(h<2.3)&(abs(lateral)<2.1), :3]
        if not len(xyz):
            return xyz
        # A scan line is much denser along the beam sweep than across rings.
        # Count spatial samples, not repeated hits along one scan line.
        cells = np.floor((xyz-xyz.min(0))/.055).astype('i8')
        strides = np.cumprod(np.r_[1, cells.max(0)[:2]+1])
        return xyz[np.unique(cells@strides, return_index=True)[1]]

    def fit_local(x, seed):
        d, j = cKDTree(x).query(seed, k=48, workers=4)
        p = x[j].astype(float)
        mask = d<.31
        center = (mask[:, :, None]*p).sum(1)/mask.sum(1, keepdims=True).clip(1)
        delta = (p-center[:, None])*mask[:, :, None]
        cov = (delta.transpose(0, 2, 1)@delta)/mask.sum(1)[:, None, None].clip(1)
        e, v = np.linalg.eigh(cov)
        n = v[:, :, 0]
        shift = ((seed-center)*n).sum(1)
        ok = ((mask.sum(1)>=14)&(e[:, 0]<.044**2)&(e[:, 1]>.050**2)&
              (e[:, 0]<.32*e[:, 1])&(abs(n[:, 2])<.45)&(d[:, 0]<.075)&(abs(shift)<.07))
        return seed-shift[:, None]*n, n, ok

    a, b = map(edge, passes)
    if min(len(a), len(b))<48:
        return np.empty((0, 6), 'f')
    cells = np.floor((a-a.min(0))/.112).astype('i8')
    strides = np.cumprod(np.r_[1, cells.max(0)[:2]+1])
    idx = np.unique(cells@strides, return_index=True)[1]
    p, n, left = fit_local(a, a[idx])
    q, m, right = fit_local(b, a[idx])
    cosine = (n*m).sum(1)
    ok = left&right&(abs(cosine)>.94)&(np.linalg.norm(p-q, axis=1)<.055)
    normal = n[ok]+m[ok]*np.sign(cosine[ok, None])
    normal /= np.linalg.norm(normal, axis=1, keepdims=True)
    return np.column_stack([.5*(p[ok]+q[ok]), normal]).astype('f')


def split_page(raw, samples, *, amount=1.):
    """Subdivide supported lobes. Preserve DC, directional coefficients and first moment."""
    from scipy.spatial import cKDTree
    from scipy.spatial.transform import Rotation
    _validate_page(raw, samples, amount)
    if not len(samples):
        return raw, 0
    xyz = raw[:, :12].copy().view('<f4')
    sizes = np.exp2(raw[:, 12:15].astype('f')/16.-10.)
    p = samples[:, :3]
    src = np.flatnonzero(np.all((xyz>p.min(0)-.07)&(xyz<p.max(0)+.07), 1)&
                         (raw[:, 15]>48)&(sizes[:, :2].min(1)>.019)&
                         (sizes[:, :2].max(1)<.098))
    if not len(src):
        return raw, 0
    tree = cKDTree(p)
    d, j = tree.query(xyz[src], workers=3)
    rot = Rotation.from_quat(raw[src, 16:20].astype(float)[:, [1, 2, 3, 0]]-128.).as_matrix()
    # Preserve the tangent coordinate frame, only correct a small normal error.
    n = samples[j, 3:6].copy()
    dot = (rot[:, :, 2]*n).sum(1)
    n[dot<0] *= -1
    gap = ((p[j]-xyz[src])*n).sum(1)
    ok = (d<.073)&(abs(dot)>.90)&(abs(gap)<.048)&(samples[j, 12]>.23)
    src, n, gap, rot = src[ok], n[ok], gap[ok], rot[ok]
    if not len(src):
        return raw, 0
    # A half-area lobe has both tangent sigmas scaled by sqrt(1/2).
    # Offsets provide the remaining half of the original spatial variance.
    w = amount*samples[j[ok], 12]
    normal = rot[:, :, 2]+.45*w[:, None]*(n-rot[:, :, 2])
    normal /= np.linalg.norm(normal, axis=1, keepdims=True)
    v = np.cross(normal, rot[:, :, 0])
    v /= np.linalg.norm(v, axis=1, keepdims=True)
    u = np.cross(v, normal)
    a = np.array([-1., -1., 1., 1.])/np.sqrt(2.)
    b = np.array([-1., 1., -1., 1.])/np.sqrt(2.)
    base = xyz[src]+np.clip(w*gap, -.012, .012)[:, None]*normal
    pts = (base[:, None]+(a[None, :]*sizes[src, :1])[:, :, None]*u[:, None]+
           (b[None, :]*sizes[src, 1:2])[:, :, None]*v[:, None])
    d, pairs = tree.query(pts, workers=3)
    confidence = samples[pairs, 12]*np.clip((.045-d)/.028, 0., 1.)
    # Stay on one sheet; require measured neighbours on all four lobes.
    direction = (samples[pairs, 3:6]*normal[:, None]).sum(2)
    keep = ((confidence.min(1)>.12)&(abs(direction).min(1)>.9)&
            (np.ptp(samples[pairs, 6:9].mean(2), axis=1)<74.))
    if not keep.any():
        return raw, 0
    src = src[keep]
    delta = samples[pairs[keep], 9:12].mean(2)
    delta -= delta.mean(1, keepdims=True)
    delta *= amount*np.minimum(1., confidence[keep].mean(1)*1.7)[:, None]
    bound = np.minimum(raw[src, 20:23], 255-raw[src, 20:23]).min(1)
    delta *= np.minimum(1., np.minimum(bound, 22)/abs(delta).max(1).clip(.001))[:, None]
    rgb = raw[src, None, 20:23]+np.rint(delta)[:, :, None]
    child = np.repeat(raw[src, None], 4, axis=1)
    child[:, :, :12] = pts[keep].astype('<f4').view('u1')
    child[:, :, 12:14] -= 8
    child[:, :, 14] = np.minimum(child[:, :, 14], child[:, :, 12:14].min(2)-12)
    child[:, :, 15] = np.rint(raw[src, 15:16]*.50)
    quat = Rotation.from_matrix(np.stack((u[keep], v[keep], normal[keep]), 2)).as_quat()
    child[:, :, 16:20] = np.rint(quat[:, None, [3, 0, 1, 2]]*127+128)
    child[:, :, 20:23] = rgb
    out = raw.copy()
    out[src] = child[:, 0]
    return np.vstack([out, child[:, 1:].reshape(-1, 32)]), len(src)
