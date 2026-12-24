"""Research-only TM99 tile fitting. Test photographs stay outside the GPU job."""
from pathlib import Path
import ctypes as C
import json
import time

import numpy as np


def camera(eye, rot, width=320, height=192, focal=None, principal=None):
    """CV extrinsics, projected to the CUDA rasterizers' column-major convention."""
    if focal is None:
        focal = width / (2 * np.tan(np.deg2rad(39.)))
    if principal is None:
        principal = [(width-1)/2, (height-1)/2]
    view = np.eye(4)
    view[:3, :3] = rot
    view[:3, 3] = -rot @ eye
    proj = np.zeros((4, 4))
    proj[0, 0], proj[1, 1] = 2*focal/width, 2*focal/height
    proj[:2, 2] = 2*(np.array(principal)+.5)/[width, height]-1
    proj[2, 2], proj[2, 3], proj[3, 2] = 1.0001, -.02, 1.
    return np.r_[view.T.ravel(), (proj@view).T.ravel(), eye,
                 .80, .84, .87, width/(2*focal), height/(2*focal)].astype('f')


def rectify(im, pose, width=320, height=192, focal=None):
    import cv2
    x, y, valid = rectification(pose, width, height, focal)
    return cv2.remap(im, x, y, cv2.INTER_LINEAR), valid


def rectification(pose, width, height, focal):
    y, x = np.indices((height, width), dtype='f')
    f = float(focal or width/(2*np.tan(np.deg2rad(39))))
    u, v = (x-(width-1)/2)/f, (y-(height-1)/2)/f
    r2 = u*u+v*v
    g = np.ones_like(u)
    for _ in range(5):
        z = r2*g*g
        g -= (g-1-z*(pose[15]+pose[16]*z))/np.maximum(.15, 1-2*r2*g*(pose[15]+2*z*pose[16]))
    x, y = u*g*pose[12]+pose[13], v*g*pose[12]+pose[14]
    valid = (x>=1)&(x<510)&(y>=1)&(y<382)
    return x, y, valid


def seeds(xyz, rgb, normal, radius, origin, thickness, opacity):
    out = np.zeros((len(xyz), 24), 'f')
    out[:, :3] = xyz-origin
    out[:, 3:6] = rgb.astype('f')/255.
    out[:, 6:9] = radius[:, None]*np.array([1., 1., thickness])
    n = normal/np.maximum(np.linalg.norm(normal, axis=1, keepdims=True), 1e-6)
    n[n[:, 2]<0] *= -1
    out[:, 9:12] = np.column_stack([1+n[:, 2], -n[:, 1], n[:, 0]])
    out[:, 9:12] /= np.linalg.norm(out[:, 9:12], axis=1, keepdims=True)
    out[:, 13] = opacity
    return out


def geometry(optical, atlas, station, origin, poses):
    from scipy.spatial import cKDTree
    length = atlas['s']
    idx = np.flatnonzero(abs(length-station)<51)
    road = atlas['road']
    ribbon = np.load(optical/'ribbon.npy', 'r')
    i = np.arange(idx.min()*10, idx.max()*10, 3)
    a = i//10
    edge = road[a]+(road[a+1]-road[a])*(i%10)[:, None, None]*.1
    n = int(np.median(np.linalg.norm(edge[:, 1]-edge[:, 0], axis=1))/.069)
    j = np.rint(np.linspace(0, 383, n)).astype('i')
    xyz = edge[:, :1]+(edge[:, 1:]-edge[:, :1])*(j[None, :, None]/383)
    normal = np.cross(np.gradient(xyz, axis=0), np.gradient(xyz, axis=1))
    color = ribbon[i[:, None], j]
    valid = color[:, :, 3]>0
    floor = seeds(xyz[valid], color[valid, :3], normal[valid],
                  np.full(valid.sum(), .056), origin, .1, .83)
    mesh = np.concatenate([np.load(optical/'mesh'/f'{k:03d}.npy')
                           for k in range(idx_station(station-60), idx_station(station+60)+1)])
    rgba = mesh.view('u1')[:, 36:40]
    mask = (rgba[:, 3]>0)&(rgba[:, 3]!=4)&(abs(mesh[:, 10]-station)<56)
    q = mesh[mask]
    walls = seeds(q[:, :3], rgba[mask, :3], q[:, 4:7], q[:, 3].clip(.04, .3)*.92,
                  origin, .35, .66)
    u = optical/'appearance/detail/synthesis'
    group = np.load(u/'groups.npz')
    points = np.load(u/'canopy.npy', 'r')
    ix = group['ix']
    near = np.flatnonzero(np.linalg.norm(group['centers']-origin, axis=1)<65)
    blocks = [floor, walls]
    if len(near):
        q = np.concatenate([points[ix[k]:ix[k+1]] for k in near])
        leaves = seeds(q[:, :3], q.view('u1')[:, 16:19][:, ::-1], origin-q[:, :3],
                       q[:, 3].clip(.055, .48)*.9, origin, .78, .53)
        blocks.append(leaves)
    x = np.concatenate(blocks)
    # Frequency bound from the nearest acquisition, in local metric units.
    dist = cKDTree(poses[:, :3]-origin).query(x[:, :3])[0]
    x[:, 14] = np.clip(dist, 1., 42.)*np.sqrt(.2)/np.median(poses[:, 12])
    return x, np.array(list(map(len, blocks)))


def idx_station(s):
    return int(np.clip(s//32, 0, 333))


def prepare(work, visual, optical, stations, plant, cases, regression):
    """Prepare one immutable, paired set of inputs per tile, including its world transform."""
    import cv2
    import hashlib
    from scipy.spatial.transform import Rotation
    from scipy.spatial import cKDTree
    stereo = optical.parent/'stereo'
    atlas = np.load(visual/'atlas.npz')
    poses, row = atlas['poses'], atlas['row']
    cameras = [np.load(visual/name, 'r') for name in atlas['names']]
    raw = [np.load(stereo/f'params{k}.npy', 'r') for k in range(4)]
    existing = set(map(tuple, row[:, [0, 5]]))
    station = np.load(stations)
    split = json.loads((stereo/'split.json').read_text())
    traj = np.loadtxt(plant, usecols=range(1, 9))[::5]
    att = Rotation.from_euler('xyz', traj[:, 5:8]).as_matrix()
    down = np.deg2rad(6)
    mount = np.array([[0., -np.sin(down), np.cos(down)], [-1., 0., 0.],
                      [0., -np.cos(down), -np.sin(down)]])
    eyes = traj[:, 2:5]+att@np.array([0., 0., 1.5])
    rot = (att@mount).transpose(0, 2, 1)
    route = cKDTree(atlas['axis'])
    for center, frame in cases:
        origin = atlas['axis'][atlas['s'].searchsorted(center)]
        take = np.flatnonzero(abs(station-center)<26)
        tc = []
        pictures = []
        for k in take:
            p = poses[k]
            image, ok = rectify(cameras[row[k, 0]][row[k, 1]], p)
            if not ok.all():
                raise ValueError(('training crop', k, ok.mean()))
            pictures.append(image.transpose(2, 0, 1))
            tc.append(camera(p[:3]-origin, p[3:12].reshape(3, 3)))
        held, names, gt, masks = [], [], [], []
        for item in split:
            ch = item['channel']
            entries = [(item['i'], item['target'])] if item['j']<192 else [
                (i, item['source'][str(i)]) for i in item['raw'] if i is not None]
            for i, key in entries:
                if (ch, i) in existing or (ch, i) in names:
                    continue
                p = raw[ch][i]
                s = atlas['s'][route.query(p[:3])[1]]
                if abs(s-center)>16:
                    continue
                src = stereo/'rgb'/(key+'.jpg')
                if hashlib.sha1(src.read_bytes()).hexdigest()!=key:
                    raise ValueError('reference photo mismatch')
                im = cv2.imread(str(src), cv2.IMREAD_REDUCED_COLOR_4)
                target, ok = rectify(im[:, :, ::-1], p)
                if item['j']<192:
                    old = cv2.imread(str(regression/'img'/f"{item['j']}-gt.png"))
                    np.testing.assert_array_equal(target, old[:, :, ::-1])
                held.append(camera(p[:3]-origin, p[3:12].reshape(3, 3)))
                names.append((ch, i))
                gt.append(target)
                masks.append(ok)
        if not held:
            raise ValueError(('no reference views', center))
        x, counts = geometry(optical, atlas, center, origin, poses[take])
        body = []
        for k, lateral in ([(frame, z) for z in np.linspace(-1.2, 1.2, 13)] +
                           [(i, 0.) for i in range(frame-9, frame+10)]):
            body.append(camera(eyes[k]-origin+lateral*rot[k, 0], rot[k], 480, 300,
                               313.16571, [236.8086, 150.66855]))
        print(center, len(tc), len(held), counts, 'body', atlas['s'][route.query(eyes[frame])[1]], flush=True)
        np.savez(work/f'test-{center}.npz', rgb=gt, mask=masks, ids=names, frame=frame,
                 origin=origin, body=body, held=held, train_ids=row[take][:, [0, 5]])
        np.savez(work/'inputs'/f'{center}.npz', train=tc, images=pictures, x=x, counts=counts,
                 origin=origin, body=body, held=held)

class Tile:
    def __init__(self, work, model, x, width=320, height=192):
        if model not in METHODS:
            raise ValueError(model)
        if (x.ndim!=2 or x.shape[1]!=24 or len(x)==0 or not np.isfinite(x).all()
                or np.any(x[:, 6:9]<=0) or width<=0 or height<=0):
            raise ValueError('invalid tile')
        self.shape = (3, height, width)
        self.count = len(x)
        self.lib = lib = C.CDLL(str(work/'lib'/f'{model}.so'))
        p, i, f = C.c_void_p, C.c_int, C.c_float
        lib.init_tile.argtypes = [i, i, i, p]
        lib.init_tile.restype = p
        lib.step_tile.argtypes = [p, p, p, p, i, f, f, f]
        lib.save_tile.argtypes = [p, p]
        lib.close_tile.argtypes = [p]
        lib.close_tile.restype = None
        x = np.ascontiguousarray(x, 'f')
        self.handle = lib.init_tile(len(x), width, height, x.ctypes.data)
        if not self.handle:
            raise RuntimeError('CUDA allocation')

    def step(self, cam, image=None, itr=0, rate=0., edge=0., directional=0., *, floating=False):
        if not self.handle or cam.shape!=(40,) or not np.isfinite(cam).all():
            raise ValueError('invalid camera')
        cam = np.ascontiguousarray(cam, 'f')
        if image is not None:
            if image.shape!=self.shape or image.dtype!=np.uint8:
                raise ValueError('training image')
            image = np.ascontiguousarray(image)
        out = None if image is not None else np.empty(self.shape, 'f')
        r = self.lib.step_tile(self.handle, cam.ctypes.data,
                               None if image is None else image.ctypes.data,
                               None if out is None else out.ctypes.data, itr, rate, edge, directional)
        if r<0:
            raise RuntimeError('rasterization failed')
        if out is not None:
            if not np.isfinite(out).all():
                raise ValueError('non-finite pixel')
            if floating:
                return out.transpose(1, 2, 0)
            return np.rint(out.transpose(1, 2, 0).clip(0., 1.)*255).astype('u1')

    def save(self):
        out = np.empty((self.count, 24), 'f')
        if not self.handle or self.lib.save_tile(self.handle, out.ctypes.data) or not np.isfinite(out).all():
            raise RuntimeError('tile export failed')
        return out

    def __enter__(self):
        return self

    def __exit__(self, *_):
        if self.handle:
            self.lib.close_tile(self.handle)
            self.handle = None


def train(work, center, model, iterations=1500, name='base', edge=.1, directional=.8, lr=.86,
          wide=False, refine=False):
    if model not in METHODS:
        raise ValueError(model)
    start = time.monotonic()
    folder = work/'results'/f'{center}-{model}-{name}'
    folder.mkdir(parents=True, exist_ok=False)
    data = np.load(work/'inputs'/f'{center}.npz')
    x = data['x']
    counts = data['counts']
    train_data = np.load(work/'inputs'/f'wide-{center}.npz') if wide else data
    cams, pictures, held = train_data['train'], train_data['images'], data['held']
    if wide:
        np.testing.assert_array_equal(train_data['origin'], data['origin'])
        x = np.concatenate([x, train_data['far']])
        x[:data['counts'][0], 8] *= .45
    if refine:
        if not wide:
            raise ValueError('refinement requires wide views')
        previous = np.load(work/'results'/f'{center}-{model}-wide/field.npz')
        np.testing.assert_array_equal(previous['origin'], data['origin'])
        x, counts = densify(previous['x'], previous['counts'], cams)
    x, stats = _optimize(work, center, model, x, cams, pictures, name, iterations, lr,
                         edge, directional, None if wide else held, folder)
    np.savez(folder/'field.npz', x=x, origin=data['origin'], counts=counts)
    if wide:
        with Tile(work, model, x) as net:
            np.save(folder/f'side-{iterations}.npy', np.stack([net.step(c) for c in held]))
    with Tile(work, model, x, 480, 300) as net:
        body = np.stack([net.step(c) for c in data['body']])
        np.save(folder/'body.npy', body)
    summary = dict(model=model, name=name, center=center, iterations=iterations, wide=wide, refine=refine,
                   edge=edge, directional=directional, lr=lr, n=len(x),
                   frames=len(cams), stats=stats, elapsed=time.monotonic()-start)
    (folder/'fit.json').write_text(json.dumps(summary, indent=2))


def _optimize(work, center, model, x, cams, pictures, name, iterations, lr, edge, directional,
              held=None, folder=None):
    start = time.monotonic()
    rng = np.random.default_rng(451)
    order = np.concatenate([rng.permutation(len(cams)) for _ in range(1+iterations//len(cams))])
    stats = []
    with Tile(work, model, x, *pictures.shape[:1:-1]) as net:
        for i in range(iterations+1):
            if i in (0, iterations//4, iterations//2, iterations):
                train_view = np.stack([net.step(c) for c in cams[::12]])
                error = float(np.abs(train_view.astype('f')-pictures[::12].transpose(0, 2, 3, 1)).mean())
                stats.append([i, round(error, 3), round(time.monotonic()-start, 3)])
                print(center, model, name, stats[-1], flush=True)
                if held is not None:
                    np.save(folder/f'side-{i}.npy', np.stack([net.step(c) for c in held]))
            if i<iterations:
                k = order[i]
                net.step(cams[k], pictures[k], i+1, lr*(.11+.89*(1-i/iterations)**1.35),
                         edge, directional*min(1., max(0., (i-120)/240)))
        x = net.save()
    return x, stats


def supplement(work, visual, optical, stations, centers):
    """Wide training crop and static far layer. Never read target photographs."""
    atlas = np.load(visual/'atlas.npz')
    poses, row = atlas['poses'], atlas['row']
    cameras = [np.load(visual/name, 'r') for name in atlas['names']]
    station = np.load(stations)
    for center in centers:
        origin = atlas['axis'][atlas['s'].searchsorted(center)]
        take = np.flatnonzero(abs(station-center)<26)
        tc, pictures = [], []
        for k in take:
            p = poses[k]
            image, ok = rectify(cameras[row[k, 0]][row[k, 1]], p, 384, 280, 195)
            if not ok.all():
                raise ValueError('invalid wide crop')
            pictures.append(image.transpose(2, 0, 1))
            tc.append(camera(p[:3]-origin, p[3:12].reshape(3, 3), 384, 280, 195))
        far, shell = _distant(optical, center, origin, pictures)
        np.savez(work/'inputs'/f'wide-{center}.npz', train=tc, images=pictures,
                 far=np.concatenate([far, shell]), origin=origin)
        print(center, len(far), len(shell), flush=True)


def _distant(optical, center, origin, pictures):
    # Reproject distant samples with estimated range. Unknown depth goes on a shell.
    pts = np.concatenate([np.load(optical/'mesh'/f'f{k:03d}.npy')
                          for k in range(max(0, center//64-1), min(167, center//64+2))])
    pts = pts[(abs(pts[:, 10]-center)<42)&(pts[:, 3]<.03)]
    rgba = pts.view('u1')[:, 36:40]
    sky = rgba[:, 3]==6
    depth = 1/np.maximum(.0025, pts[:, 3])
    depth[sky] = 650
    xyz = pts[:, :3]+depth[:, None]*pts[:, 4:7]
    far = seeds(xyz, rgba[:, :3], pts[:, 4:7], depth*.014, origin, .28, .53)
    far[:, 14] = depth*.002
    # Cover unsampled directions with a low-frequency layer behind observations.
    # Each lobe lives at a fixed world position and is fitted only once.
    from scipy.spatial import cKDTree
    yaw, alt = np.meshgrid(np.arange(-np.pi, np.pi, .018), np.arange(-.39, .86, .018))
    dr = np.stack([np.cos(yaw)*np.cos(alt), np.sin(yaw)*np.cos(alt), np.sin(alt)], -1).reshape(-1, 3)
    colors = np.full_like(dr, 216.)
    if len(far):
        vec = xyz-origin
        _, nn = cKDTree(vec/np.linalg.norm(vec, axis=1, keepdims=True)).query(dr, k=min(6, len(far)))
        colors = np.median(rgba[nn.reshape(len(dr), -1), :3], axis=1)
    if np.mean(pictures)<30.:
        colors[:] = np.median(pictures)
        far = far[:0]
    shell = seeds(origin+dr*950, colors, dr, np.full(len(dr), 18.), origin, .16, .91)
    shell[:, 14] = 1.8
    return far, shell


class Road:
    """Measured 3D road and the existing camera atlas, with depth-tested visibility."""
    def __init__(self, work, visual, optical, center, origin):
        self.lib = None
        self.work = work
        atlas = np.load(visual/'atlas.npz')
        lo, hi = np.flatnonzero(abs(atlas['s']-center)<50)[[0, -1]]
        self.xyz = atlas['road'][lo:hi+1]-origin
        self.tex = np.load(optical/'ribbon.npy', 'r')[10*lo:10*hi]
        self.first = int(lo)
        self.scale = 1
        self.occlude_far = False

    def attach(self, pixels, scale):
        if (scale not in (1, 2) or pixels.dtype!=np.uint8 or
                pixels.shape!=((len(self.xyz)-1)*10*scale, 383*scale+1, 4)):
            raise ValueError('incompatible road UV')
        self.tex, self.scale = pixels, scale

    def project(self, cam, width, height):
        import cv2
        if self.lib is None:
            self.lib = C.CDLL(str(self.work/'lib/mip.so'))
            self.lib.road_uv.argtypes = [C.c_int]*3+[C.c_void_p]*2
            self.lib.road_uv.restype = None
        clip = cam[16:32].reshape(4, 4).T
        uvz = self.xyz@clip[[0, 1, 3], :3].T+clip[[0, 1, 3], 3]
        uvz[:, :, :2] = (uvz[:, :, :2]/np.maximum(.01, uvz[:, :, 2:])+1)*[width/2, height/2]-.5
        uvz = np.ascontiguousarray(uvz, 'f')
        sample = np.zeros((height, width, 3), 'f')
        self.lib.road_uv(width, height, len(uvz), uvz.ctypes.data, sample.ctypes.data)
        texture = cv2.remap(self.tex, sample[:, :, :2].copy()*self.scale, None, cv2.INTER_LINEAR,
                            borderMode=cv2.BORDER_REPLICATE)
        valid = (sample[:, :, 2]>0)&(texture[:, :, 3]>0)
        return texture[:, :, :3], valid, sample

    def resolve(self, frame, cam, visibility):
        import cv2
        h, w = frame.shape[:2]
        tex, valid, sample = self.project(cam, w, h)
        foreground = visibility[:, :, 0].astype('f')
        if self.occlude_far:
            # A measured road intersection in front of a visible sky layer
            # should close the road, even if the ground Gaussians are translucent.
            foreground += visibility[:, :, 1]*(sample[:, :, 2]<100)
        mask = valid*np.clip((foreground-32)/110, 0, 1)
        # Narrow the transition at the kerbs. Keep lane-marking contrast from the atlas.
        weight = np.minimum(mask, cv2.GaussianBlur(mask, (5, 5), .82))[:, :, None]
        return np.rint(frame*(1-weight)+tex*weight).astype('u1'), weight[:, :, 0]


def compose(work, visual, optical, center, model, variant='wide'):
    folder = work/'results'/f'{center}-{model}-{variant}'
    source = np.load(folder/'field.npz')
    x, count = source['x'], source['counts'][0]
    spec = np.load(work/'inputs'/f'{center}.npz')
    np.testing.assert_array_equal(spec['origin'], source['origin'])
    road = Road(work, visual, optical, center, source['origin'])
    x[:, 3:6] = 0
    x[:, 15:] = 0
    x[:count, 3] = 1
    frames = np.load(folder/'body.npy')
    resolved = []
    weights = []
    with Tile(work, model, x, 480, 300) as label:
        for cam, frame in zip(spec['body'], frames):
            view = cam.copy()
            view[35:38] = 0
            output, alpha = road.resolve(frame, view, label.step(view))
            resolved.append(output)
            weights.append(np.rint(alpha*255).astype('u1'))
    np.save(folder/'resolved.npy', np.stack(resolved))
    np.savez_compressed(folder/'mix.npz', road=np.stack(weights))
    print(center, model, round(float(np.mean(weights))/255, 3), flush=True)


def densify(x, counts, cams):
    """Split near-field splats along their two tangent axes, preserving the LiDAR frame."""
    lo, hi = counts[0], counts[0]+counts[1]
    q = x[lo:hi]
    dist = np.full(len(q), np.inf, 'f')
    for eye in cams[::8, 32:35]:
        dist = np.minimum(dist, np.linalg.norm(q[:, :3]-eye, axis=1))
    selected = (dist<18)&(q[:, 13]>.19)&(np.maximum(q[:, 6], q[:, 7])>.034)
    idx = np.flatnonzero(selected)+lo
    z = x[idx]
    a, b, c, d = z[:, 9:13].T
    u = np.column_stack([1-2*(c*c+d*d), 2*(b*c+a*d), 2*(b*d-a*c)])
    v = np.column_stack([2*(b*c-a*d), 1-2*(b*b+d*d), 2*(c*d+a*b)])
    du = u*z[:, 6:7]*.64
    dv = v*z[:, 7:8]*.64
    z[:, 6:9] *= [.59, .59, .47]
    z[:, 13] *= .87
    out = [x[:lo], q[~selected]]
    for h, k in [(-1,-1),(-1,1),(1,-1),(1,1)]:
        part = z.copy()
        part[:, :3] += h*du+k*dv
        out.append(part)
    out.append(x[hi:])
    counts = counts.copy()
    counts[1] += 3*len(idx)
    return np.concatenate(out), counts


def _road_intervals(stations, center, rows):
    # Each textured interval ends at the next vertex. The final vertex
    # closes the last interval and has no texture rows of its own.
    if rows!=(len(stations)-1)*10:
        raise ValueError('road vertex/texture count mismatch')
    starts = stations[:-1]
    return np.flatnonzero((starts>center+50)&(starts<center+330))


def context(visual, optical, center, origin, cam):
    """Low resolution measured geometry outside the near block, culled in world space."""
    axis = np.load(visual/'atlas.npz')
    forward = cam[:16].reshape(4, 4).T[2, :3]
    blocks = []
    st = axis['s']
    # Visible road further ahead, for the tunnel and the longer straights.
    ribbon = np.load(optical/'ribbon.npy', 'r')
    seg = _road_intervals(st, center, len(ribbon))
    edges = axis['road'][seg]
    dist = (edges.mean(1)-origin)@forward
    ids = np.flatnonzero(dist>19)
    pts = edges[ids]
    j = np.arange(0, 384, 9)
    xyz = pts[:, :1]+(pts[:, 1:]-pts[:, :1])*(j[None, :, None]/383)
    color = ribbon[seg[ids, None]*10, j]
    good = color[:, :, 3]>0
    floor = seeds(xyz[good], color[good, :3], np.broadcast_to([0., 0., 1.], xyz[good].shape),
                  np.full(good.sum(), .24), origin, .12, .89)
    for k in range(idx_station(center-270), idx_station(center+350)+1):
        p = np.load(optical/'mesh'/f'{k:03d}.npy')
        mask = (np.abs(p[:, 10]-center)>55)&((p[:, :3]-origin)@forward>14)
        q = np.ascontiguousarray(p[mask])
        if not len(q):
            continue
        rgba = q.view('u1')[:, 36:40]
        use = (rgba[:, 3]>0)&(rgba[:, 3]!=4)
        q, rgba = q[use], rgba[use]
        # Coarsen away from the camera to limit overdraw in the distance.
        dist = np.linalg.norm(q[:, :3]-origin, axis=1)
        for a, b, step in [(14, 70, .16), (70, 145, .32), (145, 360, .54)]:
            i = np.flatnonzero((dist>=a)&(dist<b))
            if not len(i):
                continue
            cell = np.floor((q[i, :3]-origin)/step).astype('i8')
            _, sub = np.unique(cell@np.array([1, 8192, 8192**2]), return_index=True)
            i = i[sub]
            blocks.append(seeds(q[i, :3], rgba[i, :3], q[i, 4:7],
                                np.maximum(step*.87, q[i, 3]), origin, .42, .68))
    return floor, np.concatenate(blocks) if blocks else floor[:0]


class Scene:
    """A reusable field. No picture sequence or source camera poses at render time."""
    def __init__(self, work, visual, optical, center, model, source, context_file,
                 width=480, height=300):
        self.origin = source['origin']
        self.road = Road(work, visual, optical, center, self.origin)
        n = source['counts'][0]
        x = source['x']
        self.field = np.concatenate([x[:n], context_file['floor'], x[n:], context_file['walls']])
        self.road_count = n+len(context_file['floor'])
        m = self.field.copy()
        m[:, 3:6] = 0
        m[:, 15:] = 0
        m[:self.road_count, 3] = 1
        m[self.road_count:, 4] = (np.linalg.norm(m[self.road_count:, :3], axis=1)>370)
        self.color = Tile(work, model, self.field, width, height)
        try:
            self.label = Tile(work, model, m, width, height)
        except Exception:
            self.color.__exit__()
            raise

    def render(self, cam):
        view = cam.copy()
        view[35:38] = 0
        weights = self.label.step(view)
        rgb, alpha = self.road.resolve(self.color.step(cam), cam, weights)
        return rgb, np.rint(alpha*255).astype('u1'), weights[:, :, 1]

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.color.__exit__()
        self.label.__exit__()


def render(work, visual, optical, center, model, variant='detail'):
    folder = work/'results'/f'{center}-{model}-{variant}'
    source = np.load(folder/'field.npz')
    spec = np.load(work/'inputs'/f'{center}.npz')
    np.testing.assert_array_equal(spec['origin'], source['origin'])
    ctx = work/f'context-{center}.npz'
    if not ctx.is_file():
        floor, walls = context(visual, optical, center, source['origin'], spec['body'][6])
        np.savez(ctx, floor=floor, walls=walls, origin=source['origin'])
    ext = np.load(ctx)
    np.testing.assert_array_equal(ext['origin'], source['origin'])
    with Scene(work, visual, optical, center, model, source, ext) as scene:
        start = time.monotonic()
        output, road, far = [np.stack(x) for x in zip(*(scene.render(cam) for cam in spec['body']))]
        elapsed = time.monotonic()-start
        np.testing.assert_array_equal(output[6], output[22])
        if np.array_equal(output[0], output[12]):
            raise ValueError('camera translation has no effect')
        print(center, model, len(scene.field), round(len(output)/elapsed, 2), flush=True)
        np.save(folder/'resolved.npy', output)
        np.savez_compressed(folder/'mix.npz', road=road, distant=far, elapsed=elapsed)


METHODS = ('mip',)
CENTERS = (1080, 1700, 3400, 4125, 4940, 5550, 8975, 9400)


def scores(image, target):
    import cv2
    def gray(a):
        return cv2.cvtColor(a, cv2.COLOR_RGB2GRAY).astype('f')

    def blur(a):
        return cv2.GaussianBlur(a, (11, 11), 1.5)

    def grad(a):
        return np.stack([cv2.Sobel(a, cv2.CV_32F, 1, 0), cv2.Sobel(a, cv2.CV_32F, 0, 1)])/8

    if image.shape!=target.shape or image.dtype!=np.uint8 or target.dtype!=np.uint8:
        raise ValueError('incompatible image pair')
    x, y = gray(image), gray(target)
    a, b = blur(x), blur(y)
    c1, c2 = 2.55**2, 7.65**2
    ssim = ((2*a*b+c1)*(2*(blur(x*y)-a*b)+c2)/
            ((a*a+b*b+c1)*(blur(x*x)+blur(y*y)-a*a-b*b+c2)))
    return [float(np.abs(image.astype('f')-target).mean()),
            float(ssim[5:-5, 5:-5].mean()), float(np.abs(grad(x)-grad(y)).mean())]


def compare(work, regression, output, centers=CENTERS):
    """Offline gallery of CUDA renders. All controls address the same camera matrix."""
    import base64
    import cv2
    cases = []
    records = []
    def picture(rgb):
        ok, data = cv2.imencode('.webp', rgb[:, :, ::-1], [cv2.IMWRITE_WEBP_QUALITY, 96])
        if not ok:
            raise RuntimeError('WebP encode')
        return base64.b64encode(data).decode('ascii')

    for center in centers:
        test = np.load(work/f'test-{center}.npz')
        gt, ids = test['rgb'], test['ids']
        if (set(map(tuple, ids)) & set(map(tuple, test['train_ids'])) or not test['mask'].all()
                or len(np.unique(ids, axis=0))!=len(ids)):
            raise ValueError('invalid split or invalid pixels')
        frame = int(test['frame'])
        case = dict(center=center, frame=frame, ids=ids.tolist(), gt=[picture(x) for x in gt],
                    old=[picture(cv2.imread(str(regression/'img'/f'f{frame}-{k}.png'))[:, :, ::-1])
                         for k in ['old', '0']], variants=[])
        for m in METHODS:
            stages = []
            for name, itr in [('base', 0), ('base', 2300), ('wide', 4000), ('detail', 1500)]:
                p = work/'results'/f'{center}-{m}-{name}'
                imgs = np.load(p/f'side-{itr}.npy')
                if imgs.shape!=gt.shape:
                    raise ValueError('missing test frame')
                metrics = [scores(a, b) for a, b in zip(imgs, gt)]
                stage = dict(side=[picture(a) for a in imgs], metrics=metrics)
                records.append(dict(center=center, method=m, stage=name if itr else 'seed',
                                    ids=ids.tolist(), values=metrics))
                if itr:
                    body = np.load(p/('body.npy' if name=='base' else 'resolved.npy'))
                    np.testing.assert_array_equal(body[6], body[22])
                    if np.array_equal(body[0], body[12]):
                        raise ValueError('invariant under lateral translation')
                    stage['body'] = [picture(x) for x in body]
                stages.append(stage)
            case['variants'].append(stages)
        cases.append(case)
    report = dict(metrics=['RGB_MAE_255', 'SSIM_luma', 'gradient_MAE'], pairs=records)
    means = {}
    for m in METHODS:
        means[m] = {}
        for name in ['seed', 'base', 'wide', 'detail']:
            pairs = [a['values'] for a in records if a['method']==m and a['stage']==name]
            means[m][name] = np.mean(np.concatenate(pairs), axis=0).tolist()
    report['mean'] = means
    (work/'comparison.json').write_text(json.dumps(report, indent=2))
    template = Path(__file__).with_suffix('.html').read_text()
    output.write_text(template.replace('/*CASES*/', json.dumps(cases, separators=(',', ':'))))
    return means


def _pack_gaussians(data, ext, model):
    x = np.concatenate([data['x'][data['counts'][0]:], ext['floor'], ext['walls']])
    if model not in METHODS:
        raise ValueError(model)
    return pack_mip(x)


def pack_mip(x):
    x = x.copy()
    original = x[:, 6:9].copy()
    x[:, 6:9] = np.hypot(original, x[:, 14:15])
    x[:, 13] *= np.prod(original/x[:, 6:9], axis=1)
    x = x[x[:, 13]>.045]
    n = len(x)
    raw = np.zeros((n, 32), 'u1')
    raw[:, :12] = x[:, :3].copy().view('u1')
    raw[:, 12:15] = np.rint((np.log2(x[:, 6:9])+10)*16).clip(0, 255)
    raw[:, 15] = np.rint(255*x[:, 13])
    raw[:, 16:20] = np.rint(x[:, 9:13]*127+128)
    raw[:, 20:23] = np.rint(255*x[:, 3:6])
    raw[:, 23:] = np.rint(x[:, 15:]*700+128)
    return raw


def drive_views(work, visual, optical, plant, centers=CENTERS):
    """Re-render 3 s excerpts from actual 50 Hz recorded poses, sampled at 25 Hz."""
    from scipy.spatial.transform import Rotation
    traj = np.loadtxt(plant, usecols=range(1, 9))
    down = np.deg2rad(6)
    mount = np.array([[0., -np.sin(down), np.cos(down)], [-1., 0., 0.],
                      [0., -np.cos(down), -np.sin(down)]])
    for c in centers:
        ref = np.load(work/f'test-{c}.npz')
        indices = int(ref['frame'])*5+np.arange(-74, 75, 2)
        part = traj[indices]
        np.testing.assert_allclose(np.diff(part[:, 1]), .04, atol=1e-5)
        att = Rotation.from_euler('xyz', part[:, 5:8]).as_matrix()
        eyes = part[:, 2:5]+att@np.array([0., 0., 1.5])
        cams = [camera(eye-ref['origin'], rot, 480, 300, 313.16571, [236.8086, 150.66855])
                for eye, rot in zip(eyes, (att@mount).transpose(0, 2, 1))]
        np.testing.assert_array_equal(cams[37], ref['body'][6])
        for model in METHODS:
            folder = work/'results'/f'{c}-{model}-detail'
            with Scene(work, visual, optical, c, model, np.load(folder/'field.npz'),
                       np.load(work/f'context-{c}.npz')) as scene:
                frames = np.stack([scene.render(view)[0] for view in cams])
                np.testing.assert_array_equal(frames[37], np.load(folder/'resolved.npy')[6])
                np.save(folder/'drive.npy', frames)
                print(c, model, part[0, 1], part[-1, 1], flush=True)


def movie(work, output, font_path, centers=CENTERS):
    """Export the Mip study clips without changing the native camera images."""
    clips = [np.load(work/'results'/f'{c}-mip-detail/drive.npy', 'r') for c in centers]
    if any(a.shape!=(75, 300, 480, 3) for a in clips):
        raise ValueError('incomplete camera sequence')
    _encode_mip(clips, output, 25)


# The full course uses the same training crop, native renderers and fitting
# schedule as the eight-block trial. Only the two fitted stages feed the map.
COURSE_BLOCKS = 222
COURSE_STRIDE = 48
COURSE_BLEND = 2.0


def course_inputs(work, visual, optical, stations, plant, regression):
    """Separate photo validation data from inputs sent to the fitting host."""
    from concurrent.futures import ThreadPoolExecutor
    from scipy.spatial import cKDTree
    from scipy.spatial.transform import Rotation
    import cv2
    import hashlib
    import subprocess
    cv2.setNumThreads(1)
    atlas = np.load(visual/'atlas.npz')
    row, poses = atlas['row'], atlas['poses']
    axis, st = atlas['axis'], atlas['s']
    route = cKDTree(axis)
    traj = np.loadtxt(plant, usecols=range(1, 9))[::5]
    att = Rotation.from_euler('xyz', traj[:, 5:8]).as_matrix()
    down = np.deg2rad(6)
    mount = np.array([[0., -np.sin(down), np.cos(down)], [-1., 0., 0.],
                      [0., -np.cos(down), -np.sin(down)]])
    eye = traj[:, 2:5]+att@np.array([0., 0., 1.5])
    rot = (att@mount).transpose(0, 2, 1)
    road_s = st[route.query(traj[:, 2:5])[1]]
    if np.any(np.diff(road_s)<0) or np.any(np.diff(road_s)>2.0):
        raise ValueError('unexpected discontinuity in body poses')
    stereo = optical.parent/'stereo'
    params = [np.load(stereo/f'params{k}.npy', 'r') for k in range(4)]
    split = json.loads((stereo/'split.json').read_text())[:192]
    held = np.array([params[h['channel']][h['i']] for h in split])
    ids = np.array([(h['channel'], h['i']) for h in split])
    existing = set(map(tuple, row[:, [0, 5]]))
    if len(ids)!=192 or set(map(tuple, ids)) & existing or len(set(map(tuple, ids)))!=192:
        raise ValueError('invalid holdout')
    truth = []
    for h, p in zip(split, held):
        src = stereo/'rgb'/(h['target']+'.jpg')
        if hashlib.sha1(src.read_bytes()).hexdigest()!=h['target']:
            raise ValueError('photo hash')
        gt, valid = rectify(cv2.imread(str(src), cv2.IMREAD_REDUCED_COLOR_4), p)
        if not valid.all():
            raise ValueError('invalid photo crop')
        np.testing.assert_array_equal(gt, cv2.imread(str(regression/'img'/f"{h['j']}-gt.png")))
        truth.append(gt[:, :, ::-1])
    np.savez(work/'references.npz', ids=ids, rgb=truth)
    inputs = work/'inputs'
    np.savez(inputs/'poses.npz', time=traj[:, 1], eye=eye, rot=rot, s=road_s, held=held[:, :12],
             held_s=st[route.query(held[:, :3])[1]], ids=ids)
    cameras = [np.load(visual/name, 'r') for name in atlas['names']]
    cs = np.load(stations)
    maps = {tuple(a):rectification(np.r_[np.zeros(12), a], 384, 280, 195)
            for a in np.unique(poses[:, 12:], axis=0)}
    if not all(valid.all() for _, _, valid in maps.values()):
        raise ValueError('invalid training crop')

    def write(j):
        center = block_center(j)
        k = np.flatnonzero(np.abs(cs-center)<26)
        if not len(k):
            raise ValueError(('absent coverage', j))
        data = np.empty((len(k), 280, 384, 3), 'u1')
        for dest, i in zip(data, k):
            x, y, _ = maps[tuple(poses[i, 12:])]
            cv2.remap(cameras[row[i, 0]][row[i, 1]], x, y, cv2.INTER_LINEAR, dst=dest)
        rgb_sha = hashlib.sha256(data).digest()
        data[:, :, :, [0, 2]] -= data[:, :, :, 1:2]
        data[:, :, 1:] -= data[:, :, :-1]
        packed = subprocess.run(['zstd', '-3', '-q', '-c'], input=data.tobytes(),
                                stdout=subprocess.PIPE, check=True).stdout
        path = inputs/f'{j:03d}.zst'
        temp = path.with_suffix('.part')
        temp.write_bytes(rgb_sha+packed)
        temp.replace(path)
        return j, len(k), len(packed)
    with ThreadPoolExecutor(5) as pool:
        for entry in pool.map(write, range(COURSE_BLOCKS)):
            print(*entry, flush=True)


def block_center(j):
    if j<0 or j>=COURSE_BLOCKS:
        raise ValueError('block index')
    return COURSE_STRIDE*j+COURSE_STRIDE//2


def _pixels(filename, shape):
    import hashlib
    import subprocess
    blob = filename.read_bytes()
    raw = subprocess.run(['zstd', '-dqc'], input=blob[32:], stdout=subprocess.PIPE,
                         check=True).stdout
    rgb = np.frombuffer(raw, 'u1').reshape(shape).cumsum(axis=2, dtype='u1')
    rgb[:, :, :, [0, 2]] += rgb[:, :, :, 1:2]
    if hashlib.sha256(rgb).digest()!=blob[:32]:
        raise ValueError(f'corrupt RGB block {filename}')
    return rgb


def course_mask(s, j, blend=COURSE_BLEND):
    """One primary owner per sample. Halo cameras are rendered twice for seam checks."""
    if not 0<=blend<COURSE_STRIDE/2:
        raise ValueError('bad overlap')
    center = block_center(j)
    lo, hi = center-24, center+24
    return ((s>=lo-blend) | (j==0)) & ((s<hi+blend) | (j==COURSE_BLOCKS-1))


def course_data(work, j):
    visual, optical = work/'inputs/visual', work/'inputs/optical'
    center = block_center(j)
    atlas = np.load(visual/'atlas.npz')
    origin = atlas['axis'][atlas['s'].searchsorted(center)]
    cs = np.load(visual/'cam-s.npy')
    idx = np.flatnonzero(np.abs(cs-center)<26)
    cameras = atlas['poses'][idx]
    train = np.stack([camera(p[:3]-origin, p[3:12].reshape(3, 3), 384, 280, 195) for p in cameras])
    pixels = _pixels(work/'inputs'/f'{j:03d}.zst', (len(idx), 280, 384, 3))
    pictures = np.ascontiguousarray(pixels.transpose(0, 3, 1, 2))
    meta = np.load(work/'inputs/poses.npz')
    if set(map(tuple, atlas['row'][idx][:, [0, 5]])) & set(map(tuple, meta['ids'])):
        raise ValueError('held-out view in training')
    test = np.flatnonzero(course_mask(meta['held_s'], j, 0.))
    held = np.array([camera(p[:3]-origin, p[3:12].reshape(3, 3)) for p in meta['held'][test]])
    frames = np.flatnonzero(course_mask(meta['s'], j))
    body = np.stack([camera(eye-origin, rot, 480, 300, 313.16571, [236.8086, 150.66855])
                     for eye, rot in zip(meta['eye'][frames], meta['rot'][frames])])
    x, counts = geometry(optical, atlas, center, origin, cameras)
    x[:counts[0], 8] *= .45
    far, shell = _distant(optical, center, origin, pictures)
    x = np.concatenate([x, far, shell])
    floor, walls = context(visual, optical, center, origin, body[len(body)//2])
    return dict(x=x, counts=counts, origin=origin, train=train, pictures=pictures, idx=idx,
                body=body, frames=frames, held=held, test=test, floor=floor, walls=walls)


def _course_fit(work, j, data, model, output):
    center = block_center(j)
    x, stats1 = _optimize(work, center, model, data['x'], data['train'], data['pictures'],
                          'wide', 4000, .9, .26, 1.35)
    x, counts = densify(x, data['counts'], data['train'])
    x, stats2 = _optimize(work, center, model, x, data['train'], data['pictures'],
                          'detail', 1500, .36, .45, .8)
    np.savez(output/'field.npz', x=x, counts=counts, origin=data['origin'], idx=data['idx'],
             wide=stats1, detail=stats2)
    return dict(x=x, counts=counts, origin=data['origin'])


def _course_render(work, j, data, model, source, output):
    import hashlib
    import subprocess
    with Tile(work, model, source['x']) as net:
        side = np.empty((len(data['held']), 192, 320, 3), 'u1')
        for k, cam in enumerate(data['held']):
            side[k] = net.step(cam)
    with Scene(work, work/'inputs/visual', work/'inputs/optical', block_center(j),
               model, source, data) as scene:
        n = len(data['body'])
        images = np.empty((n, 300, 480, 3), 'u1')
        stats = []
        scene.render(data['body'][0])
        for i, cam in enumerate(data['body']):
            start = time.monotonic()
            frame, weight, sky = scene.render(cam)
            ms = (time.monotonic()-start)*1e3
            images[i] = frame
            stats.append([ms, weight.mean()/255, sky.mean()/255])
        np.testing.assert_array_equal(images[0], scene.render(data['body'][0])[0])
        points = len(scene.field)
    digest = hashlib.sha256(images).digest()
    images[:, :, :, [0, 2]] -= images[:, :, :, 1:2]
    images[:, :, 1:] -= images[:, :, :-1]
    packed = subprocess.run(['zstd', '-3', '-q', '-c'], input=images.tobytes(),
                            stdout=subprocess.PIPE, check=True).stdout
    (output/'rgb.zst').write_bytes(digest+packed)
    np.savez(output/'metrics.npz', side=side, stats=stats, points=points,
             test=data['test'], frames=data['frames'], center=block_center(j),
             model=model, origin=data['origin'], body=data['body'])


def fit_course(work, blocks=range(COURSE_BLOCKS)):
    """Run on the isolated CUDA host. Commit each model separately for safe resume."""
    import cv2
    import shutil
    cv2.setNumThreads(1)
    for j in blocks:
        target = work/'results'/f'{j:03d}-mip'
        if target.is_dir():
            continue
        if shutil.disk_usage(work).free<10*1024**3:
            raise OSError('data disk low on space')
        started = time.monotonic()
        data = course_data(work, j)
        print('block', j, len(data['idx']), len(data['frames']), len(data['x']), flush=True)
        np.savez(work/'results'/f'{j:03d}-context.npz', floor=data['floor'], walls=data['walls'],
                 origin=data['origin'])
        model = 'mip'
        out = work/'tmp'/target.name
        out.mkdir(exist_ok=True)
        source = _course_fit(work, j, data, model, out)
        _course_render(work, j, data, model, source, out)
        out.rename(target)
        print('complete', j, round(time.monotonic()-started, 2), flush=True)


def course_pack(work, follow=False):
    """Pack only completed fields for the optional browser preview."""
    import gzip
    import hashlib
    dest = work/'packed'
    dest.mkdir(exist_ok=True)
    waiting = set(range(COURSE_BLOCKS))
    while waiting:
        for j in sorted(waiting):
            block = work/'results'/f'{j:03d}-context.npz'
            complete = True
            for model in METHODS:
                source = work/'results'/f'{j:03d}-{model}'/'field.npz'
                name = dest/f'{j:03d}-{model}.gz'
                if name.is_file():
                    continue
                if not (block.exists() and source.is_file()):
                    complete = False
                    continue
                data, ext = np.load(source), np.load(block)
                np.testing.assert_array_equal(data['origin'], ext['origin'])
                packed = _pack_gaussians(data, ext, model)
                temp = work/'tmp'/name.name
                raw = gzip.compress(packed.tobytes(), compresslevel=2, mtime=0)
                temp.write_bytes(raw)
                print(j, model, len(packed), hashlib.sha256(raw).hexdigest(), flush=True)
                temp.replace(name)
            if complete:
                waiting.discard(j)
        if not follow:
            break
        if waiting:
            time.sleep(15.)


def view_set(work, index, meta):
    """Check the native Mip stream against its block and camera poses."""
    owner = np.flatnonzero(course_mask(meta['s'], index, 0.))
    frames = np.flatnonzero(course_mask(meta['s'], index))
    held = np.flatnonzero(course_mask(meta['held_s'], index, 0.))
    def read(model):
        folder = work/'results'/f'{index:03d}-{model}'
        with np.load(folder/'metrics.npz') as info:
            np.testing.assert_array_equal(info['frames'], frames)
            np.testing.assert_array_equal(info['test'], held)
            if str(info['model'])!=model or info['center']!=block_center(index):
                raise ValueError('wrong method or block')
            views = np.stack([camera(e-info['origin'], r, 480, 300, 313.16571, [236.8086, 150.66855])
                              for e, r in zip(meta['eye'][frames], meta['rot'][frames])])
            np.testing.assert_allclose(info['body'], views, atol=2e-5, rtol=0)
            side, stats = info['side'], info['stats']
            if (side.shape!=(len(held), 192, 320, 3) or side.dtype!=np.uint8
                    or stats.shape!=(len(frames), 3) or not np.isfinite(stats).all()
                    or np.any(stats[:, 0]<=0) or np.any((stats[:, 1:]<0)|(stats[:, 1:]>1))):
                raise ValueError('inconsistent block metrics')
        return _pixels(folder/'rgb.zst', (len(frames), 300, 480, 3)), side, stats
    result = [read('mip')]
    return dict(owner=owner, frames=frames, held=held, outputs=result)


def seam(s, cut, a, b):
    """Evaluate both fields at the *same* poses. Only blend between the fields."""
    if len(s)!=len(a) or a.shape!=b.shape or not len(s):
        raise ValueError('missing paired frames at block boundary')
    if np.any(abs(s-cut)>COURSE_BLEND) or not (s[0]<cut<=s[-1]):
        raise ValueError('unbracketed seam')
    u = ((s-cut+COURSE_BLEND)/(2*COURSE_BLEND)).astype('f')
    u = (u*u*(3-2*u))[:, None, None, None]
    error = np.abs(a.astype('i2')-b).mean(axis=(1, 2, 3))
    return np.rint(a*(1-u)+b*u).astype('u1'), error


def consolidate(work, regression, blocks=COURSE_BLOCKS):
    """Build the comparison in route order. Stream intermediate images onto the data disk."""
    import cv2
    cv2.setNumThreads(1)
    with np.load(work/'inputs/poses.npz') as f:
        meta = dict(f)
    with np.load(work/'references.npz') as f:
        gt, ids = f['rgb'], f['ids']
    np.testing.assert_array_equal(meta['ids'], ids)
    count = len(meta['s'])
    if (count!=8621 or len(gt)!=192 or len(set(map(tuple, ids)))!=len(ids)
            or np.any(np.diff(meta['s'])<0) or not 1<=blocks<=COURSE_BLOCKS):
        raise ValueError('incomplete reference')
    np.testing.assert_allclose(np.diff(meta['time']), .1, atol=1e-5)
    if blocks<COURSE_BLOCKS:
        count = int(np.searchsorted(meta['s'], blocks*COURSE_STRIDE))
    valid = np.arange(len(gt)) if blocks==COURSE_BLOCKS else np.flatnonzero(
        meta['held_s']<blocks*COURSE_STRIDE)
    directory = work/('native' if blocks==COURSE_BLOCKS else f'pilot-{blocks}')
    directory.mkdir(exist_ok=True)
    films = [np.lib.format.open_memmap(directory/f'{k}.npy', mode='w+', dtype='u1',
                                        shape=(count, 300, 480, 3)) for k in METHODS]
    tests = np.zeros((len(gt), len(METHODS), 192, 320, 3), 'u1')
    taken = np.zeros(count, 'i')
    used = np.zeros(len(gt), 'i')
    timings = np.empty((count, len(METHODS), 3), 'f')
    pairs = []
    prev = None
    for j in range(blocks):
        chunk = view_set(work, j, meta)
        owner, frames, held = chunk['owner'], chunk['frames'], chunk['held']
        own = np.searchsorted(frames, owner)
        np.testing.assert_array_equal(frames[own], owner)
        taken[owner] += 1
        used[held] += 1
        for m, (rgb, side, stats) in enumerate(chunk['outputs']):
            films[m][owner] = rgb[own]
            timings[owner, m] = stats[own]
            tests[held, m] = side
        if prev is not None:
            common, left, right = np.intersect1d(prev['frames'], frames, return_indices=True)
            cut = j*COURSE_STRIDE
            expected = np.flatnonzero((meta['s']>=cut-COURSE_BLEND)&(meta['s']<cut+COURSE_BLEND))
            np.testing.assert_array_equal(common, expected)
            errors = []
            for m, film in enumerate(films):
                a = prev['outputs'][m][0][left]
                b = chunk['outputs'][m][0][right]
                film[common], error = seam(meta['s'][common], cut, a, b)
                errors.append(error)
            pairs.extend(np.column_stack([common, np.full(len(common), cut), *errors]))
        prev = chunk
        if j%10==0:
            print('consolidated', j, int(owner[-1]), flush=True)
    if not (np.all(taken==1) and np.all(used[valid]==1) and used.sum()==len(valid)):
        raise ValueError('non-unique sample ownership')
    for film in films:
        film.flush()
    baseline = []
    for i in valid:
        def old(k):
            image = cv2.imread(str(regression/'img'/f'{i}-{k}.png'))
            if image is None or image.shape!=gt[i].shape:
                raise ValueError(f'old reference {i} / {k}')
            return image[:, :, ::-1]
        np.testing.assert_array_equal(gt[i], old('gt'))
        baseline.append(scores(old('old'), gt[i])[0])
    metrics = np.array([[scores(q, gt[i]) for q in tests[i]] for i in valid])
    np.savez(directory/'samples.npz', ids=ids[valid], idx=valid, truth=gt[valid],
             images=tests[valid], s=meta['held_s'][valid], scores=metrics)
    seams = np.asarray(pairs).reshape(-1, 2+len(METHODS))
    np.savez(directory/'timing.npz', timing=timings, s=meta['s'][:count],
             time=meta['time'][:count], seams=seams)
    summary = dict(blocks=blocks, frames=count, references=len(valid), overlap=len(seams),
                   methods={})
    v = metrics[:, 0]
    pos = np.argsort(-v[:, 0])[:8]
    result = dict(mean=v.mean(0).tolist(), p95=np.percentile(v, 95, axis=0).tolist(),
                  improved_vs_old=int((v[:, 0]<baseline).sum()), worst_reference=valid[pos].tolist(),
                  ms_p50_p95_p99_max=np.percentile(timings[:, 0, 0], [50, 95, 99, 100]).tolist(),
                  ms_mean=float(np.mean(timings[:, 0, 0])),
                  distant_weight=float(np.mean(timings[:, 0, 2])))
    if len(seams):
        result.update(seam_p50_p95_max=np.percentile(seams[:, 2], [50, 95, 100]).tolist(),
                      worst_cut=float(seams[np.argmax(seams[:, 2]), 1]))
    summary['methods']['mip'] = result
    (directory/'summary.json').write_text(json.dumps(summary, indent=2, allow_nan=False))
    return summary


def _encode_mip(clips, output, fps, size=(480,300)):
    import subprocess
    gst = ['gst-launch-1.0', '-q', 'fdsrc', 'fd=0', '!', 'rawvideoparse', 'format=rgb',
           f'width={size[0]}', f'height={size[1]}', f'framerate={fps}/1', '!', 'videoconvert', '!',
           'video/x-raw,format=I420', '!', 'x264enc', 'speed-preset=veryfast', 'pass=qual',
           'quantizer=15', f'key-int-max={fps}', 'threads=5', '!', 'h264parse', '!',
           'mp4mux', 'faststart=true', '!', 'filesink', f'location={output}']
    with subprocess.Popen(gst, stdin=subprocess.PIPE) as proc:
        for clip in clips:
            for frame in clip:
                proc.stdin.write(frame.tobytes())
        proc.stdin.close()
        if proc.wait():
            raise RuntimeError('video encoding failed')


def _world_frames(directory, wait=0):
    import cv2
    for i in range(0,8621,100):
        path = directory/f'{i:05d}.npz'
        deadline = time.monotonic()+wait
        while not path.is_file() and time.monotonic()<deadline:
            time.sleep(2)
        with np.load(path) as packet:
            sizes = packet['lengths']
            buf = packet['rgb']
        if len(sizes)!=min(100,8621-i) or min(sizes)<=0 or sizes.sum()!=len(buf):
            raise ValueError('incomplete camera packet')
        offset = 0
        for n in sizes:
            im = cv2.imdecode(buf[offset:offset+n],cv2.IMREAD_COLOR)
            if im is None or im.shape!=(600,960,3):
                raise ValueError('damaged world render')
            yield cv2.cvtColor(im,cv2.COLOR_BGR2RGB)
            offset += n
        if i%500==0:
            print('drive',i+len(sizes),flush=True)


def course_video(directory, output, wait=0):
    """Use only renders from the continuous world. No frame interpolation."""
    import cv2
    cv2.setNumThreads(1)
    _encode_mip([_world_frames(directory,wait)],output,10,(960,600))


def verify_course_video(directory, video):
    import cv2
    cv2.setNumThreads(1)
    cap = cv2.VideoCapture(str(video))
    mae = []
    try:
        if not cap.isOpened() or abs(cap.get(cv2.CAP_PROP_FPS)-10.)>.0001:
            raise ValueError('drive FPS')
        for i in range(0,8621,100):
            with np.load(directory/f'{i:05d}.npz') as packet:
                samples = packet['sample']
            for ref in samples:
                ok,frame = cap.read()
                if not ok or frame.shape!=(600,960,3):
                    raise ValueError('drive dimensions or length')
                small = cv2.resize(frame,(240,150),interpolation=cv2.INTER_AREA)
                mae.append(np.mean(cv2.absdiff(small,cv2.cvtColor(ref,cv2.COLOR_RGB2BGR))))
        if cap.read()[0] or len(mae)!=8621 or max(mae)>12:
            raise ValueError(('video damaged or shifted',len(mae)))
    finally:
        cap.release()
    np.save(directory/'decode.npy',mae)
    return len(mae),float(np.mean(mae)),float(np.max(mae))


def _course_trip(series, scene, *, poses=False):
    """Bind the live movie to its own run, frame clock and map, independent of the history."""
    from hashlib import sha256

    def checked(path, expected):
        h = sha256()
        with path.open('rb') as f:
            for chunk in iter(lambda:f.read(1<<20), b''):
                h.update(chunk)
        if h.hexdigest()!=expected:
            raise ValueError('changed camera evidence '+path.name)

    info = json.loads((series/'summary.json').read_text())
    name = info['run']
    if not name.startswith('combined-') or Path(name).name!=name or not info['finished']:
        raise ValueError('expected completed CarMaker run')
    run = series.parent/name
    cam = info['sensors']['mip_camera']
    if (cam['driving_input'] or not cam['lockstep'] or
        (cam['hz'],cam['width'],cam['height'])!=(10,960,600)):
        raise ValueError('unexpected camera profile')
    checked(scene/'atlas.json',cam['atlas_sha256'])
    checked(scene/'TM99-CarMaker-full.mp4',cam['preview_sha256'])
    checked(series/'camera.jsonl',cam['log_sha256'])
    checked(run/'plant.txt',info['plant_sha256'])
    samples = np.loadtxt(run/'metrics.csv',delimiter=',',skiprows=1,usecols=(0,1,2),ndmin=2)
    times, stations, speed = samples.T
    if (len(samples)!=info['sensors']['total_ticks'] or not np.isfinite(samples).all()
        or np.max(np.abs(times-.02*np.arange(len(samples))))>1.e-5
        or abs(stations[-1]-info['final_s_m'])>.001 or stations[-1]<10500):
        raise ValueError('wrong full run or simulation clock')
    # The longitudinal velocity is from the vehicle, not the speed target.
    vehicle = np.loadtxt(run/'plant.txt',usecols=(1,2,9),ndmin=2)
    if vehicle.shape!=samples.shape or not np.allclose(vehicle,
            np.column_stack((np.arange(len(times)),times,speed)),rtol=0,atol=2.e-6):
        raise ValueError('vehicle speed and sampled telemetry disagree')
    with (series/'camera.jsonl').open() as log:
        rows = list(map(json.loads,log))
    ticks = [(r['tick'],r['stamp_ns']) for r in rows]
    if len(ticks)!=cam['frames'] or ticks!=[(i,20000000*i) for i in range(0,len(times),5)]:
        raise ValueError('missing live camera frame')
    if poses:
        eye, rot = np.array([r['eye'] for r in rows]), np.array([r['rot'] for r in rows])
        if (eye.shape!=(len(rows),3) or rot.shape!=(len(rows),3,3)
            or not np.isfinite(eye).all() or not np.isfinite(rot).all()
            or not np.allclose(rot @ rot.transpose(0,2,1),np.eye(3),atol=1.e-6)
            or np.min(np.linalg.det(rot))<.99999):
            raise ValueError('invalid CarMaker view')
        return [[min(COURSE_BLOCKS-1,max(0,int(m//COURSE_STRIDE))),float(m),
                 *e.tolist(),*r.ravel().tolist()] for m,e,r in zip(stations[::5],eye,rot)]
    return dict(s=stations[::5].round(3).tolist(),kmh=(speed[::5]*3.6).round(2).tolist(),
                capture=cam['capture_ms_p50_p95_p99_max'][1],wall=cam['wall_intervals_ms_p50_p95_p99_max'][1])


def course_page(directory, output, *, previous=None, closed_loop=None):
    import cv2
    import base64
    from concurrent.futures import ThreadPoolExecutor
    with np.load(directory/'samples.npz') as f:
        info = dict(f)
    timing = np.load(directory/'timing.npz')
    if info['images'].shape[1]!=1 or timing['seams'].shape[1]!=3:
        raise ValueError('expected only Mip-Splatting results')
    costs = [timing['timing'][:,0,0]]
    if previous is not None:
        with np.load(previous/'samples.npz') as old, np.load(previous/'timing.npz') as history:
            if (any(not np.array_equal(old[k],info[k]) for k in ('truth','ids','idx','s'))
                or any(not np.array_equal(history[k],timing[k]) for k in ('s','time'))
                or old['images'].shape!=info['images'].shape):
                raise ValueError('unpaired reference photos or camera clocks')
            for k in ('scores','images'):
                info[k] = np.concatenate((old[k],info[k]),axis=1)
            costs.insert(0,history['timing'][:,0,0])
    def encode(image):
        ok, pixels = cv2.imencode('.webp', image[:, :, ::-1], [cv2.IMWRITE_WEBP_QUALITY, 96])
        if not ok:
            raise RuntimeError('comparison asset compression')
        return base64.b64encode(pixels).decode('ascii')
    def photo(i):
        channel, number = info['ids'][i]
        return dict(index=int(info['idx'][i]), channel=int(channel), id=int(number),
                    s=float(info['s'][i]), sc=info['scores'][i].tolist(),
                    img=[encode(x) for x in [info['truth'][i], *info['images'][i]]])
    with ThreadPoolExecutor(4) as pool:
        photos = list(pool.map(photo, range(len(info['idx']))))
    seams = sorted(timing['seams'].tolist(), key=lambda a:-max(a[2:]))
    stations = timing['s'].round(3).tolist()
    payload = dict(photos=photos, stations=stations, length=10658.065 if len(stations)==8621 else stations[-1],
                   timing=np.percentile(costs,95,axis=1).tolist(),seams=seams,paired=previous is not None)
    if closed_loop is not None:
        payload['trip'] = _course_trip(closed_loop,output.parent)
    template = Path(__file__).with_name('pix_fit_course.html').read_text()
    output.write_text(template.replace('/*DATA*/', json.dumps(payload, separators=(',', ':'), allow_nan=False)))


def _validate_world(manifest):
    if 'relief' in manifest:
        # Optional, offline research meshes. No camera frame, playback time or
        # external URL is permitted to select a texture at render time.
        import re
        rows = manifest['relief']
        # Directional, terrain, two banks at two depths and leaf clusters.
        # These pages are independent of the length of the camera recording.
        if not isinstance(rows,list) or not 0<len(rows)<=COURSE_BLOCKS*9:
            raise ValueError('empty or excessive surface atlas')
        for i,item in enumerate(rows):
            if (not isinstance(item,dict)
                    or set(item)!={'name','sha','origin','radius','kind','vertices','indices'}
                    or item['name']!=f'u{i:04d}' or not isinstance(item['sha'],str)
                    or not re.fullmatch('[0-9a-f]{64}',item['sha'])
                    or type(item['kind'])!=int or item['kind'] not in (0,1,2,3,4,5)
                    or not isinstance(item['origin'],list) or len(item['origin'])!=3
                    or any(type(x) not in (int,float) or not abs(x)<1.e5 for x in item['origin'])
                    or type(item['radius']) not in (int,float) or not 1<=item['radius']<=80
                    or type(item['vertices'])!=int or not 3<=item['vertices']<=600000
                    or type(item['indices'])!=int or not 3<=item['indices']<=3600000
                    or item['indices']%3):
                raise ValueError('inconsistent world surface')
        kinds={r['kind'] for r in rows}
        if kinds.intersection((4,5)) and not {3,5}.issubset(kinds):
            raise ValueError('missing front or rear depth sheet')
    if 'viewGuard' in manifest:
        guard = manifest['viewGuard']
        if (not isinstance(guard,list) or len(guard)!=3 or
            any(type(x) not in (float,int) or not 0<=x<=hi
                for x,hi in zip(guard,[45.,8.,1.])) or 0<guard[0]<1.):
            raise ValueError('invalid Mip viewing cone')
    if 'supportFilter' in manifest:
        values = manifest['supportFilter']
        if (not isinstance(values,list) or len(values)!=4
            or any(type(x) not in (float,int) or not 0<=x<=hi
                   for x,hi in zip(values,[2.,8.,6.,1.]))):
            raise ValueError('invalid Mip angular filter')
    fields = manifest['fields']
    tiers = [a['level'] for a in fields]
    if (tiers[:COURSE_BLOCKS]!=[0]*COURSE_BLOCKS or set(tiers[COURSE_BLOCKS:-2*COURSE_BLOCKS])!={1,2,3}
            or tiers[-2*COURSE_BLOCKS:]!=[4]*COURSE_BLOCKS+[5]*COURSE_BLOCKS
            or sum(a['n'] for a in fields)>=1<<28
            or any(a['n']<=0 for a in fields)
            or len(manifest.get('anchors',[]))!=COURSE_BLOCKS
            or any(not row for row in manifest['anchors'])
            or [a['name'] for a in fields[:COURSE_BLOCKS]]!=[f'n{i:03d}' for i in range(COURSE_BLOCKS)]):
        raise ValueError('missing or misordered acquisition support')
    for j,a in enumerate(fields[-2*COURSE_BLOCKS:]):
        src = fields[j%COURSE_BLOCKS]
        if (a['lo']!=src['lo'] or a['hi']!=src['hi'] or
                a['name']!=('g' if j<COURSE_BLOCKS else 'b')+src['name'][1:]):
            raise ValueError('misaligned observation support')
    roads = manifest['roads']
    if (len(roads)!=223 or roads[-1]['end']!=42662
            or any(a['start']!=192*j or a['end']!=min(42662,192*(j+1))
                   or a['n']!=2*(a['end']-a['start']+1) for j,a in enumerate(roads))):
        raise ValueError('gaps in measured road')
    if (manifest['appearance']['size']!=[32,195,len(roads)] or
            manifest['probes']['size']!=[448,96,len(manifest['probes']['points'])] or
            len(manifest['probes']['points'])<9):
        raise ValueError('missing environment layers')
    bands = manifest['ranges']
    if (len(bands)!=6 or any(bands[i][2:]!=bands[i+1][:2] for i in (0,1))
            or any(not 0<=a<=b<c<d for a,b,c,d in bands)):
        raise ValueError('gaps in distance levels')


def course_browser(work, visual, optical, out, blocks=COURSE_BLOCKS, *, scene_job=None, closed_loop=None):
    """Publish one world. A route index only supplies a camera pose and a label."""
    import hashlib
    if blocks!=COURSE_BLOCKS:
        raise ValueError('partial route cannot replace a continuous world')
    if scene_job is None:
        scene_job = work/'world'
    manifest = json.loads((scene_job/'work/atlas.json').read_text())
    _validate_world(manifest)
    assets = manifest['fields']+manifest['roads']+[manifest['probes'],manifest['appearance']]+manifest.get('relief',[])
    names = {a['name']+'.js' for a in assets}
    if (len(names)!=len(assets) or {p.name for p in (out/'tiles').iterdir()}!=names or
            sorted({a['level'] for a in manifest['fields']})!=[0,1,2,3,4,5]):
        raise ValueError('missing, duplicate or stale scene pages')
    for item in assets:
        path = out/'tiles'/(item['name']+'.js')
        if hashlib.sha256(path.read_bytes()).hexdigest()!=item['sha']:
            raise ValueError(f'inconsistent spatial asset {path.name}')
    with np.load(work/'inputs/poses.npz') as poses:
        s,eye,rot = poses['s'], poses['eye'], poses['rot']
    if len(s)!=8621 or np.any(np.diff(s)<0):
        raise ValueError('incomplete camera path')
    sites, route = [], []
    for j in range(COURSE_BLOCKS):
        frames = np.flatnonzero(course_mask(s,j,0.))
        if frames[0]!=len(route):
            raise ValueError('non-contiguous camera path')
        center = block_center(j)
        sites.append(dict(center=center,middle=int(frames[np.argmin(abs(s[frames]-center))])))
        route.extend([[j,float(s[i]),*eye[i].tolist(),*rot[i].reshape(-1).tolist()] for i in frames])
    template = Path(__file__).with_name('pix_fit_view.html').read_text()
    def encode(x):
        return json.dumps(x,separators=(',',':'),allow_nan=False)
    text = template.replace('/*META*/',encode(sites)).replace('/*WORLD*/',encode(manifest))
    text = text.replace('/*ROUTE*/',encode(route))
    # Offline WebGL embeds the manifest for file://. EGL takes the identical
    # payload directly without loading a navigation route or a browser.
    tmp = out/'atlas.part'
    tmp.write_text(encode(manifest))
    tmp.replace(out/'atlas.json')
    trip = _course_trip(closed_loop,out,poses=True) if closed_loop is not None else None
    text = text.replace('/*CAR_ROUTE*/',encode(trip))
    tmp = out/'explore.part'
    tmp.write_text(text)
    tmp.replace(out/'explore.html')


def native_photos(work, visual, inventory, stereo, blocks):
    """Re-read the full compressed images. The 192 test photographs never supply training colours."""
    from simulation.carmaker.pix_cloud import database
    from concurrent.futures import ThreadPoolExecutor
    from contextlib import closing
    import csv
    import cv2
    import hashlib
    cv2.setNumThreads(1)
    a = np.load(visual/'atlas.npz')
    rows, poses = a['row'], a['poses']
    exclusion = {item['target'] for item in json.loads((stereo/'split.json').read_text())[:192]}
    hashes = {}
    for tag in ['uphill', 'downhill']:
        with (inventory/f'{tag}.csv').open() as table:
            hashes[tag] = {int(r['id']):r['jpeg_sha1'] for r in csv.DictReader(table)}
    def decode(i, b, digest):
        if digest in exclusion or hashlib.sha1(b).hexdigest()!=digest:
            raise ValueError('invalid source JPEG')
        rgb = cv2.imdecode(np.frombuffer(b, 'u1'), cv2.IMREAD_COLOR)
        if rgb.shape!=(1536, 2048, 3):
            raise ValueError('unexpected raw size')
        xy = maps[tuple(poses[i, 12:])]
        return cv2.remap(rgb, *xy, cv2.INTER_LINEAR)[:, :, ::-1]
    maps = {}
    for intr in np.unique(poses[:, 12:], axis=0):
        x, y, valid = rectification(np.r_[np.zeros(12), intr], 1152, 840, 585.)
        if not valid.all():
            raise ValueError('native crop')
        maps[tuple(intr)] = (x*4+1.5, y*4+1.5)
    with ThreadPoolExecutor(5) as pool:
        for j in blocks:
            p = work/'hd/fields'/f'{j:03d}.npz'
            if not p.exists():
                raise FileNotFoundError(p)
            path = work/'hd/input'/f'{j:03d}.npz'
            if path.exists():
                continue
            data = np.load(p)
            idx = data['idx']
            jobs, keys = {}, {}
            for group, tag in enumerate(['uphill', 'downhill']):
                with closing(database(tag)) as db:
                    for i in sorted(idx[rows[idx, 0]//2==group], key=lambda i:rows[i, 2]):
                        seq = int(rows[i, 2])
                        topic, blob = db.execute('select topic_id,data from messages where id=?',
                                                 (seq,)).fetchone()
                        if topic!=14-rows[i, 0]%2 or blob[48:50]!=bytes([255, 216]):
                            raise ValueError('camera topic mismatch')
                        keys[i] = hashes[tag][seq]
                        jobs[i] = pool.submit(decode, i, blob[48:], keys[i])
            pics = np.stack([jobs[i].result().transpose(2, 0, 1) for i in idx])
            cameras = np.stack([camera(p[:3]-data['origin'], p[3:12].reshape(3, 3), 1152, 840, 585)
                                for p in poses[idx]])
            tmp = path.with_suffix('.tmp.npz')
            np.savez(tmp, idx=idx, cameras=cameras, pics=pics, hashes=[keys[i] for i in idx])
            tmp.replace(path)
            print('raw', j, len(idx), flush=True)


def _subdivide_visible(x, counts, cams, pictures, limit=125000):
    """Split only supported tangent planes. Ignore unseen and conflicting high-frequency rays."""
    import cv2
    end = int(counts.sum())
    candidate = np.flatnonzero((x[:end, 13]>.23)&(x[:end, 14]<.055))
    coords = x[candidate, :3]
    hsv = x[candidate, 3:6]
    scale = x[candidate, 6:8].mean(1)
    votes = np.zeros(len(coords), 'i')
    energy = np.zeros(len(coords), 'f')
    for k in range(0, len(cams), 2):
        view = cams[k, :16].reshape(4, 4).T
        p = coords@view[:3, :3].T+view[:3, 3]
        depth = p[:, 2]
        ix = np.flatnonzero((depth>1.)&(depth<25.)&(abs(p[:, 0])<depth*.96)&
                            (abs(p[:, 1])<depth*.69)&(scale*585>depth*1.4))
        uv = np.rint(p[ix, :2]*(585./depth[ix, None])+[575.5, 419.5]).astype('i')
        im = np.ascontiguousarray(pictures[k].transpose(1, 2, 0))
        gray = cv2.cvtColor(im, cv2.COLOR_RGB2GRAY).astype('f')
        edge = np.abs(gray-cv2.GaussianBlur(gray, (9, 9), 1.75))
        power = cv2.GaussianBlur(edge, (11, 11), 2.1)
        u, v = uv.T
        err = np.abs(im[v, u].astype('f')/255.-hsv[ix]).mean(1)
        ok = (err<.19)&(power[v, u]>1.7)
        vote = ix[ok]
        votes[vote] += 1
        energy[vote] += power[v[ok], u[ok]].clip(0, 32)
    good = np.flatnonzero(votes>=2)
    score = energy[good]/np.sqrt(votes[good])
    pick = candidate[good[np.argsort(-score, kind='stable')[:limit]]]
    mask = np.zeros(len(x), bool)
    mask[pick] = True
    out = []
    updated = []
    first = 0
    for n in counts:
        select = mask[first:first+n]
        part = x[first:first+n]
        first += n
        out.append(part[~select])
        z = part[select].copy()
        a, b, c, d = z[:, 9:13].T
        du = np.column_stack([1-2*(c*c+d*d), 2*(b*c+a*d), 2*(b*d-a*c)])*z[:, 6:7]*.62
        dv = np.column_stack([2*(b*c-a*d), 1-2*(b*b+d*d), 2*(c*d+a*b)])*z[:, 7:8]*.62
        z[:, 6:9] *= [.6, .6, .55]
        z[:, 13] *= .83
        for h, k in [(-1,-1),(-1,1),(1,-1),(1,1)]:
            child = z.copy()
            child[:, :3] += h*du+k*dv
            out.append(child)
        updated.append(int(n+3*select.sum()))
    out.append(x[end:])
    result = np.concatenate(out)
    result[:, 14] *= 241./585.
    return result, np.array(updated), len(good)


def refine_native(lib_root, work, index, iterations=1300, name='native'):
    """Refine a saved Mip field against full JPEG crops. No test pixels or screen-space sharpening."""
    import cv2
    cv2.setNumThreads(1)
    out = work/'hd/models'/f'{index:03d}-{name}.npz'
    if out.exists():
        raise FileExistsError(out)
    asset = np.load(work/'hd/fields'/f'{index:03d}.npz')
    source = np.load(work/'hd/input'/f'{index:03d}.npz')
    np.testing.assert_array_equal(asset['idx'], source['idx'])
    cams, pics = source['cameras'], source['pics']
    x, counts, supported = _subdivide_visible(asset['x'], asset['counts'], cams, pics)
    print('visible', index, supported, counts, len(x), flush=True)
    field, stats = _optimize(lib_root, block_center(index), 'mip', x, cams, pics,
                             name, iterations, .29, .37, .65)
    tmp = out.with_suffix('.tmp.npz')
    np.savez(tmp, x=field, origin=asset['origin'], counts=counts, stats=stats,
             idx=asset['idx'], supported=supported)
    tmp.replace(out)



def native_test(lib_root, work, visual, stereo):
    """Match all 62 earlier regression views to their exclusive course blocks at native resolution."""
    from scipy.spatial import cKDTree
    import hashlib
    import cv2
    cv2.setNumThreads(1)
    keys = {}
    for item in json.loads((stereo/'split.json').read_text()):
        ch = item['channel']
        if item['j']<192:
            keys[ch, item['i']] = item['target']
        else:
            for i in item['raw']:
                if i is not None:
                    keys[ch, i] = item['source'][str(i)]
    atlas = np.load(visual/'atlas.npz')
    params = [np.load(stereo/f'params{k}.npy', 'r') for k in range(4)]
    route = cKDTree(atlas['axis'])
    poses, photos, stations, hashes, ids = [], [], [], [], []
    seen = set(map(tuple, atlas['row'][:, [0, 5]]))
    for center in CENTERS:
        for ch, i in np.load(lib_root/f'test-{center}.npz')['ids']:
            p = params[ch][i]
            key = keys[ch, i]
            path = stereo/'rgb'/(key+'.jpg')
            if ((ch, i) in seen or key in hashes or
                    hashlib.sha1(path.read_bytes()).hexdigest()!=key):
                raise ValueError('test image mismatch')
            rgb = cv2.imread(str(path))
            x, y, valid = rectification(p, 960, 576, None)
            if rgb.shape!=(1536, 2048, 3) or not valid.all():
                raise ValueError('reference FOV')
            photos.append(cv2.remap(rgb, x*4+1.5, y*4+1.5, cv2.INTER_LINEAR)[:, :, ::-1])
            poses.append(p)
            ids.append((ch, i))
            stations.append(atlas['s'][route.query(p[:3])[1]])
            hashes.append(key)
    if len(hashes)!=62:
        raise ValueError('missing test references')
    np.savez(work/'hd/check.npz', photos=photos, poses=poses, s=stations, hashes=hashes, ids=ids)


def native_score(image, reference):
    """Compare per-pixel correspondence and detail. Extra noise alone cannot raise correlation."""
    import cv2
    def detail(a):
        g = cv2.cvtColor(a, cv2.COLOR_RGB2GRAY).astype('f')
        return g-cv2.GaussianBlur(g, (15, 15), 2.5)
    a, b = detail(image), detail(reference)
    norm = np.sqrt(np.mean(a*a)*np.mean(b*b))
    return [*scores(image, reference), float(np.mean(a*b)/max(1e-8, norm)),
            float(np.sqrt(np.mean(a*a)/max(1e-8, np.mean(b*b))))]


def native_side(lib_root, work, j, variant='native'):
    import cv2
    cv2.setNumThreads(1)
    hd = work/'hd'
    source = np.load(hd/'input'/f'{j:03d}.npz')
    base = np.load(hd/'fields'/f'{j:03d}.npz')
    new = np.load(hd/'models'/f'{j:03d}-{variant}.npz')
    np.testing.assert_array_equal(base['idx'], new['idx'])
    np.testing.assert_array_equal(base['origin'], new['origin'])
    test = np.load(hd/'check.npz')
    if set(source['hashes']) & set(test['hashes']):
        raise ValueError('test image used for refinement')
    take = np.flatnonzero(course_mask(test['s'], j, 0.))
    if not len(take):
        return
    origin = base['origin']
    poses, gt = test['poses'][take], test['photos'][take]
    out, stats = [], []
    for asset, ratio in [(base, 1), (base, 3), (new, 3)]:
        w, h = 320*ratio, 192*ratio
        results = []
        with Tile(lib_root, 'mip', asset['x'], w, h) as tile:
            for p in poses:
                pic = tile.step(camera(p[:3]-origin, p[3:12].reshape(3, 3), w, h))
                if ratio==1:
                    pic = cv2.resize(pic, (960, 576), interpolation=cv2.INTER_LANCZOS4)
                results.append(pic)
        out.append(results)
        stats.append([native_score(a, b) for a, b in zip(results, gt)])
    np.savez(hd/'render'/f'{j:03d}-{variant}-side.npz', indices=take, views=out, scores=stats)
    print('side', j, take, np.array(stats).mean(1).round(4), flush=True)


def body_camera(meta, k, origin, scale):
    return camera(meta['eye'][k]-origin, meta['rot'][k], 480*scale, 300*scale, 313.16571*scale,
                  (np.array([236.8086, 150.66855])+.5)*scale-.5)


def native_context(work, visual, optical, j, origin):
    path = work/'hd/models'/f'{j:03d}-context.npz'
    if not path.exists():
        meta = dict(np.load(work/'inputs/poses.npz'))
        frames = np.flatnonzero(course_mask(meta['s'], j))
        cam = body_camera(meta, frames[len(frames)//2], origin, 1)
        floor, walls = context(visual, optical, block_center(j), origin, cam)
        tmp = path.with_suffix('.tmp.npz')
        np.savez(tmp, origin=origin, floor=floor, walls=walls)
        tmp.replace(path)
    ctx = dict(np.load(path))
    np.testing.assert_array_equal(ctx['origin'], origin)
    return ctx


def native_drive(lib_root, work, visual, optical, j, scale=2, variant='native'):
    """Render the old trained scene and native refinement with the identical camera, scene and road."""
    import cv2
    cv2.setNumThreads(1)
    hd = work/'hd'
    meta = dict(np.load(work/'inputs/poses.npz'))
    base = np.load(hd/'fields'/f'{j:03d}.npz')
    new = np.load(hd/'models'/f'{j:03d}-{variant}.npz')
    origin = base['origin']
    np.testing.assert_array_equal(origin, new['origin'])
    ctx = native_context(work, visual, optical, j, origin)
    folder = work/'results'/f'{j:03d}-mip'
    frames = np.load(folder/'metrics.npz')['frames']
    np.testing.assert_array_equal(frames, np.flatnonzero(course_mask(meta['s'], j)))
    low = _pixels(folder/'rgb.zst', (len(frames), 300, 480, 3))
    dim = (480*scale, 300*scale)
    views = [[cv2.resize(im, dim, interpolation=cv2.INTER_LANCZOS4) for im in low]]
    labels = []
    for source in [base, new]:
        with Scene(lib_root, visual, optical, block_center(j), 'mip', source, ctx, *dim) as scene:
            img, mask, far = zip(*(scene.render(body_camera(meta, k, origin, scale)) for k in frames))
            views.append(img)
            labels.append((mask, far))
    np.savez(hd/'render'/f'{j:03d}-{variant}-front.npz', frames=frames, views=views, labels=labels)
    print('drive', j, len(frames), flush=True)



def _pavement_views(road, cameras, pictures, scale=1):
    """Reproject actual photo footprints to the measured strip. No drawing lane lines."""
    import cv2
    width = 383*scale+1
    across = np.linspace(0, 1, width, dtype='f')
    for i, camera_params in enumerate(cameras):
        view = camera_params[:16].reshape(4, 4).T
        ab = road.xyz@view[:3, :3].T+view[:3, 3]
        mask = (ab[:, :, 2].max(1)>1.)&(ab[:, :, 2].min(1)<12.)
        mask &= (ab[:, :, 0].min(1)<12.)&(ab[:, :, 0].max(1)>-12.)
        if not mask.any():
            continue
        lo, hi = np.flatnonzero(mask)[[0, -1]]
        rows = np.arange(lo*10*scale, hi*10*scale)
        m, t = np.divmod(rows, 10*scale)
        edges = (ab[m]+(ab[m+1]-ab[m])*(t/(10*scale))[:, None, None]).astype('f')
        def component(k):
            a, b = edges[:, :, k].T
            return a[:, None]+(b-a)[:, None]*across
        depth = component(2)
        z = 585/np.maximum(1., depth)
        u = component(0)*z+575.5
        v = component(1)*z+419.5
        inside = (u>=2)&(u<1149)&(v>=2)&(v<837)&(depth>=1.2)&(depth<11.)
        active = np.flatnonzero(np.any(inside, axis=1))
        if len(active)<4:
            continue
        s = slice(active[0], active[-1]+1)
        rows, u, v, depth = rows[s], u[s], v[s], depth[s]
        strength = np.minimum(np.minimum(u, 1151-u), np.minimum(v, 839-v))
        weight = inside[s]*np.clip(strength/65., 0., 1.)*np.clip((11-depth)/8, 0., 1.)**2
        pic = cv2.remap(pictures[i].transpose(1, 2, 0).copy(), u, v, cv2.INTER_LINEAR)
        yield i, rows, pic, weight



def _paint_centroid(pic, valid, scale):
    # Locate an existing high-chroma stroke in each section. White lines are not yellow.
    red, green, blue = pic.astype('i2').transpose(2, 0, 1)
    score = (np.minimum(red, green)-blue-17).clip(0, 32).astype('f')
    score *= (red>122)&valid
    edge = int(.14*pic.shape[1])
    score[:, :edge] = score[:, -edge:] = 0
    x = np.arange(pic.shape[1], dtype='f')
    mass = score.sum(1)
    mid = (score@x)/np.maximum(1, mass)
    variance = np.maximum(0, (score@(x*x))/np.maximum(1, mass)-mid*mid)
    return mid, (mass>31*scale)&(variance<(5*scale)**2)&(mass<520*scale)


def _registered_strip(pic, weights, target, scale):
    """Subpixel lateral registration of supported paint, tapering to zero away from the stripe."""
    import cv2
    mid, good = _paint_centroid(pic, weights>.006, scale)
    offset = mid-target
    ok = good & np.isfinite(target)&(abs(offset)<12*scale)
    if not ok.any():
        return pic, weights
    x = np.arange(pic.shape[1], dtype='f')
    dx = np.nan_to_num(offset)*ok
    shift = np.clip((48*scale-abs(x-np.nan_to_num(target)[:, None]))/(30*scale), 0., 1.)
    # A partial stroke at a photo border cannot vote against a fully observed one.
    weights *= 1-shift*((~ok)&np.isfinite(target))[:, None]
    u = x+shift*dx[:, None]
    v = np.broadcast_to(np.arange(len(pic), dtype='f')[:, None], u.shape)
    return cv2.remap(pic, u, v, cv2.INTER_LINEAR), cv2.remap(weights, u, v, cv2.INTER_LINEAR)


def native_road(lib_root, work, visual, optical, j, scale=2):
    """Bake overlapping measured colours once, on the original road vertices. Keep support counts."""
    import cv2
    from scipy.ndimage import gaussian_filter1d
    cv2.setNumThreads(1)
    hd = work/'hd'
    name = hd/'models'/f'{j:03d}-road.npz'
    src = np.load(hd/'input'/f'{j:03d}.npz')
    cams, pictures = src['cameras'], src['pics']
    origin = np.load(hd/'fields'/f'{j:03d}.npz')['origin']
    road = Road(lib_root, visual, optical, block_center(j), origin)
    h, w = len(road.tex)*scale, 383*scale+1
    tx, ty = np.meshgrid(np.arange(w, dtype='f')/scale, np.arange(h, dtype='f')/scale)
    ref = cv2.remap(road.tex, tx, ty, cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)
    mid, good = _paint_centroid(ref[:, :, :3], ref[:, :, 3]>0, scale)
    def smooth(signal):
        return gaussian_filter1d(signal.astype('f'), 23*scale, mode='nearest')
    target = smooth(mid*good)/np.maximum(.001, smooth(good))
    target[(smooth(good)<.24)|(~good)] = np.nan
    accum = np.zeros((h, w, 3), 'f')
    weights = np.zeros((h, w), 'f')
    best = np.zeros_like(weights)
    counts = np.zeros_like(best, 'u1')
    donor = np.full((h, w), -1, 'i2')
    texture = np.zeros_like(accum)
    detail = np.zeros_like(accum)
    for k, rows, pic, weight in _pavement_views(road, cams, pictures, scale):
        s = slice(rows[0], rows[-1]+1)
        pic, weight = _registered_strip(pic, weight, target[s], scale)
        prior = ref[s, :, :3]
        obs = pic.astype('f')
        gray = obs.mean(2)
        delta = prior.mean(2)-gray
        clear = (weight>.06)&(gray>45)&(gray<190)&(abs(delta)<39)
        if np.count_nonzero(clear)>200:
            obs += np.clip(np.median(delta[clear]), -24, 24)
        # Robust agreement, downweight illumination changes and temporary occluders.
        err = np.abs(obs-prior).mean(2)
        stripe = (np.minimum(obs[:, :, 0], obs[:, :, 1])-obs[:, :, 2]>19)&(gray>108)
        weight *= np.where(stripe, 1., 1/(1+(err/27)**4))
        weight[err>95] = 0.
        accum[s] += obs*weight[:, :, None]
        weights[s] += weight
        counts[s] += (weight>.018)
        chosen = weight>best[s]
        best[s][chosen] = weight[chosen]
        donor[s][chosen] = k
        texture[s][chosen] = obs[chosen]
        # Blur within each original footprint. Filtering the winner mosaic would
        # accentuate exposure steps exactly where the best donor changes.
        hf = obs-cv2.GaussianBlur(obs, (0, 0), 1.6*scale)
        detail[s][chosen] = hf[chosen]
    mean = accum/np.maximum(.0001, weights[:, :, None])
    close = np.clip((24-np.abs(texture-mean).mean(2))/16., 0., 1.)
    minor = (.98*detail).clip(-10, 10)*close[:, :, None]
    refined = mean+minor
    ok = np.clip((weights-.08)/.35, 0., 1.)*np.clip(counts.astype('f')-1, 0., 1.)
    ok *= np.clip((72-np.abs(mean-ref[:, :, :3]).mean(2))/28, 0., 1.)
    # Smooth the confidence, never extend beyond measured support.
    alpha = np.minimum(ok, cv2.GaussianBlur(ok, (0, 0), 2*scale))[:, :, None]
    ref[:, :, :3] = np.rint(ref[:, :, :3]*(1-alpha)+refined*alpha).clip(0, 255).astype('u1')
    tmp = name.with_suffix('.tmp.npz')
    np.savez(tmp, texture=ref, counts=counts, donor=donor, weight=np.rint(alpha[:, :, 0]*255).astype('u1'),
             scale=scale, origin=origin, idx=src['idx'])
    tmp.replace(name)
    print('strip', j, float((alpha>.5).mean()), flush=True)



def _detail_views(visual, center, origin):
    """Offset virtual views for the appearance prior, independent of the evaluation vehicle poses."""
    a = np.load(visual/'atlas.npz')
    length, axis = a['s'], a['axis']
    for k, s in enumerate(np.arange(center-24, center+24, 1.5)):
        lo, m, hi = length.searchsorted([s-2., s, s+3.]).clip(0, len(length)-1)
        forward = axis[hi]-axis[lo]
        forward /= np.linalg.norm(forward)
        right = np.cross(forward, [0., 0., 1.])
        right /= np.linalg.norm(right)
        eye = axis[m]-origin+.82*(-1)**k*right+[0., 0., 1.63]
        forward = forward+.10*np.cos(2.3*k)*right+[0., 0., -.045]
        forward /= np.linalg.norm(forward)
        right = np.cross(forward, [0., 0., 1.])
        right /= np.linalg.norm(right)
        yield camera(eye, np.stack([right, np.cross(forward, right), forward]), 1152, 840, 646.)


def _prior_residual(image, inferred):
    """Use bounded luminance bands only. Suppress clipped, unsupported flat or dissimilar regions."""
    import cv2
    gray = cv2.cvtColor(image, cv2.COLOR_RGB2GRAY).astype('f')
    neural = cv2.cvtColor(inferred, cv2.COLOR_RGB2GRAY)
    delta = neural-gray
    base = cv2.GaussianBlur(gray, (0, 0), 3.)
    band = delta-cv2.GaussianBlur(delta, (0, 0), 3.)
    signal = gray-base
    support = np.clip(cv2.GaussianBlur(np.abs(signal), (0, 0), 2.)/2, 0., 1.)
    support *= np.clip((247-base)/28, 0., 1.)*np.clip((base-9)/18, 0., 1.)
    support *= np.clip((32-np.abs(cv2.GaussianBlur(delta, (0, 0), 2.)))/21, 0., 1.)
    residual = np.clip(1.35*band+.72*signal, -21., 21.)*support
    return np.rint(image+residual[:, :, None]).clip(0, 255).astype('u1')


def detail_field(lib_root, work, visual, j, iterations=300, selective=False):
    """Distil one prior into a fixed world-colour field. Do not change geometry, road or far shell."""
    import cv2
    from simulation.carmaker.pix_fit_detail import Detail, coverage, prior_weight
    cv2.setNumThreads(1)
    hd = work/'hd'
    name = 'selective' if selective else 'prior'
    path = hd/'models'/f'{j:03d}-{name}.npz'
    if path.exists():
        raise FileExistsError(path)
    source = dict(np.load(hd/'models'/f'{j:03d}-native.npz'))
    x = source['x']
    center = block_center(j)
    ca = np.stack(list(_detail_views(visual, center, source['origin'])))
    rgb = []
    observed = np.load(hd/'input'/f'{j:03d}.npz')
    np.testing.assert_array_equal(source['idx'], observed['idx'])
    if selective:
        save = hd/'models'/f'{j:03d}-coverage.npz'
        if not save.is_file():
            view_support = coverage(lib_root,x,observed['cameras'])
            np.savez(save,**view_support)
        else:
            view_support = dict(np.load(save))
        print('coverage',j,np.mean(view_support['confidence']),flush=True)
    input_ids = np.linspace(0, len(source['idx'])-1, 32).round().astype('i')
    with Tile(lib_root, 'mip', x, 1152, 840) as model:
        for cam in ca:
            rgb.append(model.step(cam))
    rgb.extend(observed['pics'][input_ids].transpose(0, 2, 3, 1))
    ca = np.concatenate([ca, observed['cameras'][input_ids]])
    images = []
    with Detail(hd/'deps/prior-420.plan') as prior:
        for i,photo in enumerate(rgb):
            small = cv2.resize(photo, (576, 420), interpolation=cv2.INTER_AREA)
            out = _prior_residual(photo, prior(small.transpose(2, 0, 1)))
            if selective:
                position = i-32
                owner = input_ids[position] if position>=0 else -1
                weight = prior_weight(lib_root,x,ca[i],view_support,owner)
                out = np.rint(photo+(out.astype('f')-photo)*weight[:,:,None]).astype('u1')
            images.append(out.transpose(2, 0, 1))
    updated, stats = _optimize(lib_root, center, 'mip', x, ca, np.stack(images), name,
                               iterations, .37, .64, 0.)
    a, b = int(source['counts'][0]), int(source['counts'].sum())
    delta = updated[a:b, 3:6]-x[a:b, 3:6]
    x[a:b, 3:6] = np.clip(x[a:b, 3:6]+np.clip(delta.mean(1, keepdims=True)*1.45, -.105, .105), 0, 1)
    tmp = path.with_suffix('.tmp.npz')
    np.savez(tmp, **source, extra=stats, prior_cameras=ca)
    tmp.replace(path)



def _blend_opacity(a, weight):
    """Fractional extinction. Equal coincident fields keep their original transmittance."""
    return -np.expm1(np.log1p(-np.minimum(.99999, a))*weight)


def _pair_assets(lib_root, work, visual, optical, j, variant):
    """Single fixed pair of neighbours. No temporal history or switching of scene at the cut."""
    from scipy.spatial import cKDTree
    hd = work/'hd/models'
    seam_m = block_center(j)+24
    track = np.load(visual/'atlas.npz')
    axis, length = track['axis'], track['s']
    origin = axis[length.searchsorted(seam_m)]
    use = abs(length-seam_m)<88.
    samples, s = axis[use], length[use]
    # Reuse a common coarse grid of track projections for all samples in each 50 cm voxel.
    tree = cKDTree(samples)
    layers = [[], [], []]
    far = []
    road = Road(lib_root, visual, optical, seam_m, origin)
    scale = 2
    h = len(road.tex)*scale
    tex = np.zeros((h, 383*scale+1, 4), 'u1')
    best = np.full(tex.shape[:2], -1., 'f')
    for i in [j, j+1]:
        center = block_center(i)
        kind = 'native' if variant in ('horizon','bounded','supported') else variant
        data = np.load(hd/f'{i:03d}-{kind}.npz')
        x = data['x']
        x[:, :3] += data['origin']-origin
        end = int(data['counts'].sum())
        loc = np.floor(x[:end, :3]*2).astype('i8')
        _, ix, back = np.unique(loc@np.array([1, 65536, 65536**2]), return_index=True, return_inverse=True)
        projected = s[tree.query((loc[ix]+.5)/2+origin, workers=3)[1]][back]
        t = np.clip((projected-seam_m)/12.+.5, 0., 1.)
        t = t*t*(3.-2*t)
        if i==j:
            t = 1.-t
        x[:end, 13] = _blend_opacity(x[:end, 13], t)
        start = 0
        for parts, n in zip(layers, data['counts']):
            patch = x[start:start+n]
            parts.append(patch[patch[:, 13]>.004])
            start += n
        z = x[end:].copy()
        far.append(z)
        # Select from two aligned texture bakes at fixed UV coordinates, by actual support.
        patch = np.load(hd/f'{i:03d}-road.npz')
        np.testing.assert_array_equal(patch['origin'], data['origin'])
        np.testing.assert_array_equal(patch['idx'], data['idx'])
        if int(patch['scale'])!=scale:
            raise ValueError('road resolution')
        first = int(np.flatnonzero(abs(length-center)<50)[0])
        offset = (first-road.first)*10*scale
        p = patch['texture']
        a, b = max(0, offset), min(h, len(p)+offset)
        sl = slice(a-offset, b-offset)
        evidence = patch['weight'][sl].astype('f')
        evidence += np.minimum(patch['counts'][sl], 5)*.1
        evidence -= np.abs(length[road.first+np.arange(a, b)//(10*scale)]-center)[:, None]*.05
        pick = (evidence>best[a:b])|(best[a:b]<-0.5)
        tex[a:b][pick] = p[sl][pick]
        best[a:b][pick] = evidence[pick].clip(0, 300)
    if np.any(best<-.5):
        raise ValueError('incomplete shared UV')
    far = _combine_distance(far, variant=='supported')
    if variant in ('horizon','bounded'):
        background, info = horizon_field(work, optical, [j, j+1], origin, np.concatenate(far))
        if variant=='bounded':
            reach = []
            for i in (j, j+1):
                ca = np.load(work/'hd/input'/f'{i:03d}.npz')['cameras']
                off = origin-np.load(hd/f'{i:03d}-native.npz')['origin']
                ca[:, 12:15] += ca[:, :16].reshape(-1, 4, 4)[:, :3, :3].transpose(0, 2, 1)@off
                reach.extend(ca)
            sky = np.asarray(info['median'])/255. if info['used'] else None
            background = bounded_distance(np.concatenate(far), axis[abs(length-seam_m)<32],
                                          origin, reach, sky)
        (hd/f'{j:03d}-horizon.json').write_text(json.dumps(info))
        far = [background]
    field = np.concatenate([group for parts in layers for group in parts]+far)
    counts = np.array([sum(map(len, parts)) for parts in layers])
    return dict(origin=origin, counts=counts, x=field), tex


def _combine_distance(layers, require_anchors):
    """Never put a tunnel-only background in front of an observed landscape at the portal."""
    # Refinement rescales the Mip floor, but never optimizes it. The synthetic
    # backing layer has floor 1.8, unknown-depth observations 1.3, finite ones <=.8.
    if require_anchors:
        measured = [z for z in layers if np.any(z[:, 14] < 1.55*241./585.)]
        if measured:
            layers = measured
    for z in layers:
        if len(layers)>1:
            z[:, 13] = _blend_opacity(z[:, 13], 1./len(layers))
    return layers


def _turn_error(prev, now, a, b, mask):
    """Residual after pure rotation compensation. Nearby parallax is not a pure flicker signal."""
    import cv2
    h, w = prev.shape[:2]
    k = np.array([[313.16571, 0, 237.3086], [0, 313.16571, 151.16855], [0, 0, 1.]])
    k[:2] *= w/480
    k[:2, 2] -= .5
    hom = k@b@a.T@np.linalg.inv(k)
    warped = cv2.warpPerspective(prev, hom, (w, h), borderValue=(0, 0, 0))
    inside = cv2.warpPerspective(np.ones((h, w), 'u1'), hom, (w, h))>0
    inside[h//3:] = False
    error = np.abs(warped.astype('f')-now).mean(2)
    far = mask&inside
    return [float(error[inside].mean()), float(error[far].sum()), int(far.sum())]


def compare_pair(lib_root, work, visual, optical, j, variant='native'):
    """Same frames around each cut from two alternative 3D constructions. Fixed independent ROI."""
    import cv2
    cv2.setNumThreads(1)
    meta = dict(np.load(work/'inputs/poses.npz'))
    directory = work/'hd/render'
    center = block_center(j)+24
    frames = np.flatnonzero(abs(meta['s']-center)<=12.)
    seq = np.zeros((len(frames), 600, 960, 3), 'f')
    weight = np.zeros(len(seq))
    far = np.zeros(seq.shape[:3], bool)
    for i in [j, j+1]:
        part = np.load(directory/f'{i:03d}-native-front.npz')
        ids, take, src = np.intersect1d(frames, part['frames'], return_indices=True)
        t = np.clip((meta['s'][ids]-center+COURSE_BLEND)/(2*COURSE_BLEND), 0, 1)
        t = t*t*(3-2*t)
        if i==j:
            t = 1.-t
        weight[take] += t
        seq[take] += part['views'][2, src]*t[:, None, None, None]
        far[take] |= (part['labels'][1, 1, src]>96)
    np.testing.assert_allclose(weight, 1.)
    source, texture = _pair_assets(lib_root, work, visual, optical, j, variant)
    origin = source['origin']
    camera_list = [body_camera(meta, k, origin, 2) for k in frames]
    floor, walls = context(visual, optical, center, origin, camera_list[len(frames)//2])
    ctx = dict(floor=floor, walls=walls)
    out = []
    with Scene(lib_root, visual, optical, center, 'mip', source, ctx, 960, 600) as scene:
        scene.road.attach(texture, 2)
        scene.road.occlude_far = variant=='supported'
        for cam in camera_list:
            out.append(scene.render(cam)[0])
        # Revisit the first pose after crossing the seam. Pixel state must be history independent.
        np.testing.assert_array_equal(scene.render(camera_list[0])[0], out[0])
    images = np.stack([np.rint(seq).astype('u1'), out])
    results = []
    for film in images:
        results.append([_turn_error(film[k-1], film[k], meta['rot'][frames[k-1]],
                                    meta['rot'][frames[k]], far[k]) for k in range(1, len(frames))])
    path = directory/f'{j:03d}-{variant}-pair.npz'
    np.savez(path, frames=frames, views=images, residual=results, far=far)
    print('pair', j, variant, len(frames), np.asarray(results).mean(1), flush=True)



def _pair_low(work, meta, j, frames):
    # Same 4 m overlap as the original movie, including at the two boundary samples.
    path = work/'hd/render'
    out = np.zeros((2, len(frames), 600, 960, 3), 'f')
    center = block_center(j)+24
    for i in [j, j+1]:
        part = np.load(path/f'{i:03d}-native-front.npz')
        ids, take, src = np.intersect1d(frames, part['frames'], return_indices=True)
        t = np.clip((meta['s'][ids]-center+COURSE_BLEND)/(2*COURSE_BLEND), 0, 1)
        t = t*t*(3-2*t)
        if i==j:
            t = 1.-t
        out[:, take] += part['views'][:2, src]*t[None, :, None, None, None]
    return np.rint(out).astype('u1')


def native_page(work, directory, pairs, blocks, complete=False):
    import cv2
    cv2.setNumThreads(1)
    directory.mkdir(exist_ok=True)
    images = directory/'images'
    images.mkdir(exist_ok=True)
    root = work/'hd/render'
    test = dict(np.load(work/'hd/check.npz'))
    meta = dict(np.load(work/'inputs/poses.npz'))
    def write_frame(name, arrays):
        files = []
        for i, rgb in enumerate(arrays):
            p = images/f'{name}-{i}.png'
            if not p.exists():
                tmp = p.with_suffix('.tmp.png')
                if not cv2.imwrite(str(tmp), rgb[:, :, ::-1], [cv2.IMWRITE_PNG_COMPRESSION, 2]):
                    raise IOError(p)
                tmp.replace(p)
            files.append('images/'+p.name)
        return files

    records, front, refs, motion = [], [], {}, {}
    for j in pairs:
        part = np.load(root/f'{j:03d}-native-pair.npz')
        frames = part['frames']
        measure = part['residual']
        row = dict(n=len(frames), upper=measure[:, :, 0].mean(1).tolist(),
                   distant=measure[:, :, 1].sum(1).tolist(), count=int(measure[0, :, 2].sum()))
        motion[str(j)] = row
        # Five equally spaced positions. Include the midpoint and both ends.
        sample = np.linspace(0, len(frames)-1, 5).round().astype('i')
        cases = [_pair_low(work, meta, j, frames[sample]), part['views'][:, sample]]
        titles = ['旧版放大', '直接高清', '高清拟合', '合并场景']
        for var, label in [('prior', '模型增强'), ('horizon', '方向天空'), ('bounded', '约束远景'),
                           ('supported', '路面与背景修正')]:
            pred = root/f'{j:03d}-{var}-pair.npz'
            if not pred.is_file():
                if complete and var!='prior':
                    raise ValueError(f'incomplete horizon comparison {j}')
                continue
            res = np.load(pred)
            np.testing.assert_array_equal(frames, res['frames'])
            np.testing.assert_array_equal(measure[0], res['residual'][0])
            condition = res['residual'][1]
            row[var] = dict(upper=float(condition[:, 0].mean()), distant=float(condition[:, 1].sum()))
            titles.append(label)
            cases.append(res['views'][1:, sample])
        cases = np.concatenate(cases)
        group = []
        for k, frame in enumerate(frames[sample]):
            group.append(dict(s=float(meta['s'][frame]), files=write_frame(f'f-{j}-{frame}', cases[:, k])))
        front.append(dict(name=f'{(block_center(j)+24)/1000:.3f} km　接缝', frames=group, index=2,
                          titles=titles))
    for j in blocks:
        part = np.load(root/f'{j:03d}-native-side.npz')
        take = part['indices']
        stats = part['scores']
        cases = [test['photos'][None, take], part['views']]
        for var in ('prior','selective'):
            candidate = root/f'{j:03d}-{var}-side.npz'
            if not candidate.is_file():
                break
            prev = np.load(candidate)
            np.testing.assert_array_equal(prev['indices'], take)
            np.testing.assert_array_equal(prev['scores'][:2], stats[:2])
            cases.append(prev['views'][-1:])
            stats = np.concatenate([stats, prev['scores'][-1:]])
        cases = np.concatenate(cases)
        for k, idx in enumerate(take):
            station = float(test['s'][idx])
            site = int(min(CENTERS, key=lambda c:abs(station-c)))
            result = dict(s=station, index=int(idx), id=test['ids'][idx].tolist(), metrics=stats[:, k].tolist())
            records.append(result)
            refs.setdefault(site, []).append(dict(**result, files=write_frame(f's-{idx}', cases[:, k])))
    indices = sorted(r['index'] for r in records)
    if len(set(indices))!=len(records) or (complete and indices!=list(range(62))):
        raise ValueError('invalid regression coverage')
    sections = [dict(name=f'{c/1000:.3f} km　斜向原机位', frames=refs[c]) for c in refs]
    scores = np.array([r['metrics'][:3] for r in records])
    neural = [r['metrics'][2:4] for r in records if len(r['metrics'])>=4]
    selective = [r['metrics'][2:] for r in records if len(r['metrics'])==5]
    vals = scores.mean(0)
    upper = np.average([v['upper'] for v in motion.values()], axis=0,
                       weights=[v['n']-1 for v in motion.values()])
    count = sum(v['count'] for v in motion.values())
    far = np.sum([v['distant'] for v in motion.values()], axis=0)/max(1, count)
    utility = scores*np.array([-1., 1., -1., 1., 1.])
    utility[:, :, 4] = -abs(scores[:, :, 4]-1)
    summary = dict(n=len(indices), mean=vals.tolist(),
                   columns=['mae','ssim','gradient_error','highpass_correlation','highpass_rms_ratio'],
                   improved=(utility[:, 2]>utility[:, 0]).sum(0).tolist(),
                   neural_n=len(neural), neural=np.mean(neural, axis=0).tolist() if neural else [],
                   upper=upper.tolist(), distant=far.tolist() if count else None, distant_pixels=count)
    report = (f'在 {len(records)} 张实拍上，旧版放大、原模型直接高清、高清重新拟合的平均细节相关性分别为 '
              + '、'.join(f'{s:.3f}' for s in vals[:, 3])+ '，颜色平均绝对误差分别为 '
              + '、'.join(f'{s:.2f}' for s in vals[:, 0])+'。')
    if neural:
        report += (f' 另有 {len(neural)} 张对照了预训练模型，细节相关性从 '
                   f'{summary["neural"][0][3]:.3f} 变成 {summary["neural"][1][3]:.3f}。')
    if selective:
        summary['selective_n'] = len(selective)
        summary['selective'] = np.mean(selective, axis=0).tolist()
        report += (f' 在 {len(selective)} 张匹配的实拍中，选择性增强的细节相关性为 '
                   f'{summary["selective"][2][3]:.3f}。')
    report += (f' {len(front)} 处交界前后各 12 m 的上方三分之一区域，扣除相机旋转后的帧间变化'
               f'从 {upper[0]:.2f} 变为 {upper[1]:.2f}。这个量仍含近景视差和遮挡变化。')
    for var, title in [('horizon','方向天空'), ('bounded','约束远景'), ('supported','路面与背景修正')]:
        if not all(var in row for row in motion.values()):
            continue
        diff = np.average([row[var]['upper'] for row in motion.values()],
                          weights=[row['n']-1 for row in motion.values()])
        summary[var] = dict(upper=float(diff), distant=sum(row[var]['distant'] for row in motion.values())
                            /max(1, count))
        report += f' {title}的上方帧间变化为 {diff:.2f}。'
    video = 'TM99-HD.mp4' if (directory/'TM99-HD.mp4').is_file() else None
    supported = (directory/'TM99-HD-v2.mp4').is_file()
    if supported:
        video = 'TM99-HD-v2.mp4'
    if complete and not video:
        raise FileNotFoundError('missing HD movie')
    notes = ['每处 5 个前视机位，左侧为全线 Mip-Splatting 的单路分辨率放大，右侧可切换方案。',
             f'共 {len(records)} 张未参与拟合的照片，均为已知路段的回归检查。',
             '采用车身轨迹，每秒 25 次从三维场景渲染。片段之间有剪切。']
    folder = work/'hd'/('corrected' if supported else 'movie')
    chapters = json.loads((folder/'chapters.json').read_text()) if video else []
    data = dict(groups=[front, sections], report=report, video=video, notes=notes,
                chapters=chapters, evaluation=summary)
    repeat = work/'hd/repeat.json'
    if repeat.is_file():
        comparison = json.loads(repeat.read_text())
        data['groups'].extend([[], comparison['sections']])
        data['repeat'] = comparison['summary']
        notes.append('同一三维几何和留出机位。左侧为时间最近的一张完整 JPEG 投影，右侧可切到另一张实拍核对。'
                     '画面为按覆盖与单张纹理选择的 480 × 288 局部放大两倍。标红区域未评分。')
    template = Path(__file__).with_name('pix_fit_hd.html').read_text()
    tmp = directory/'index.tmp.html'
    tmp.write_text(template.replace('/*META*/', json.dumps(data, ensure_ascii=False, allow_nan=False)))
    tmp.replace(directory/'index.html')
    (work/'hd/report.json').write_text(json.dumps(dict(summary=summary, records=records, motion=motion),
                                                 indent=2, allow_nan=False))
    return summary



def _hd_poses(work, visual, plant, center, extent, count=100):
    """Use actual 50 Hz body records, never interpolated movie frames."""
    from scipy.spatial.transform import Rotation
    from scipy.spatial import cKDTree
    atlas = np.load(visual/'atlas.npz')
    traj = np.loadtxt(plant, usecols=range(1, 9))
    st = atlas['s'][cKDTree(atlas['axis']).query(traj[:, 2:5])[1]]
    np.testing.assert_array_equal(st[::5], np.load(work/'inputs/poses.npz')['s'])
    mid = int(np.argmin(np.abs(st-center)))
    first = max(mid-count, int(np.searchsorted(st, center-extent)))
    stop = min(mid+count, int(np.searchsorted(st, center+extent)))
    indices = np.arange(first, stop, 2)
    part = traj[indices]
    att = Rotation.from_euler('xyz', part[:, 5:8]).as_matrix()
    down = np.deg2rad(6)
    mount = np.array([[0., -np.sin(down), np.cos(down)], [-1., 0., 0.],
                      [0., -np.cos(down), -np.sin(down)]])
    result = dict(rot=(att@mount).transpose(0, 2, 1), eye=part[:, 2:5]+att@np.array([0., 0., 1.5]),
                  indices=indices, s=st[indices], time=part[:, 1])
    np.testing.assert_allclose(np.diff(result['time']), .04, atol=1e-6)
    if not (len(part)>30 and min(result['s'])<center<max(result['s'])):
        raise ValueError('short camera segment')
    return result


def native_clip(lib_root, work, visual, optical, plant, j, shared, supported=False):
    """One world-space field for the entire clip, including the ranges on both sides of a seam."""
    import cv2
    cv2.setNumThreads(1)
    hd = work/'hd'
    folder = hd/('corrected' if supported else 'movie')
    folder.mkdir(exist_ok=True)
    tag = f'{j:03d}'
    center = block_center(j)
    if shared:
        center += 24
        source, texture = _pair_assets(lib_root, work, visual, optical, j,
                                      'supported' if supported else 'native')
    else:
        source = dict(np.load(hd/'models'/f'{j:03d}-native.npz'))
        patch = np.load(hd/'models'/f'{j:03d}-road.npz')
        np.testing.assert_array_equal(patch['origin'], source['origin'])
        np.testing.assert_array_equal(patch['idx'], source['idx'])
        texture = patch['texture']
    origin = source['origin']
    meta = _hd_poses(work, visual, plant, center, 32. if shared else 21.)
    n = len(meta['s'])
    middle = body_camera(meta, n//2, origin, 3)
    floor, walls = context(visual, optical, center, origin, middle)
    tmp = folder/f'{tag}.tmp.npy'
    dst = np.lib.format.open_memmap(tmp, 'w+', dtype='u1', shape=(n, 900, 1440, 3))
    started = time.monotonic()
    with Scene(lib_root, visual, optical, center, 'mip', source,
               dict(floor=floor, walls=walls), 1440, 900) as scene:
        scene.road.attach(texture, 2)
        scene.road.occlude_far = supported
        for k in range(n):
            dst[k] = scene.render(body_camera(meta, k, origin, 3))[0]
        np.testing.assert_array_equal(scene.render(middle)[0], dst[n//2])
    del dst
    np.savez(folder/f'{tag}.npz', **meta, center=center, shared=shared)
    tmp.replace(folder/f'{tag}.npy')
    print('clip', j, n, meta['s'][[0,-1]], time.monotonic()-started, flush=True)


def native_movie(work, directory, blocks, supported=False):
    import subprocess
    import cv2
    cv2.setNumThreads(1)
    source = work/'hd'/('corrected' if supported else 'movie')
    target = directory/('TM99-HD-v2.mp4' if supported else 'TM99-HD.mp4')
    temp = target.with_suffix('.tmp.mp4')
    args = ['gst-launch-1.0', '-q', 'fdsrc', 'fd=0', '!', 'rawvideoparse', 'format=rgb',
            'width=1440', 'height=900', 'framerate=25/1', '!', 'videoconvert', '!',
            'video/x-raw,format=I420', '!', 'x264enc', 'speed-preset=veryfast', 'pass=qual',
            'quantizer=14', 'key-int-max=25', 'threads=5', '!', 'h264parse', '!',
            'mp4mux', 'faststart=true', '!', 'filesink', f'location={temp}']
    chapters, frames = [], []
    with subprocess.Popen(args, stdin=subprocess.PIPE) as proc:
        for j in blocks:
            film = np.load(source/f'{j:03d}.npy', 'r')
            meta = np.load(source/f'{j:03d}.npz')
            if film.shape!=(len(meta['s']), 900, 1440, 3):
                raise ValueError('missing frames')
            chapters.append(dict(start=len(frames)/25, frames=len(film), shared=bool(meta['shared']),
                                 center=int(meta['center']), station=meta['s'].tolist()))
            for frame in film:
                frames.append(frame)
                proc.stdin.write(frame.tobytes())
        proc.stdin.close()
        if proc.wait():
            raise RuntimeError('native movie')
    errors = []
    cap = cv2.VideoCapture(str(temp))
    try:
        if not cap.isOpened() or abs(cap.get(cv2.CAP_PROP_FPS)-25.)>.001:
            raise ValueError('native video fps')
        for frame in frames:
            ok, pic = cap.read()
            if not ok or pic.shape!=frame.shape:
                raise ValueError('short HD clip')
            errors.append(float(np.abs(pic[:, :, ::-1].astype('i2')-frame).mean()))
        if cap.read()[0] or max(errors)>12.:
            raise ValueError('incorrect HD clip')
    finally:
        cap.release()
    np.save(source/'decode.npy', errors)
    (source/'chapters.json').write_text(json.dumps(chapters))
    temp.replace(target)
    return len(errors), np.mean(errors), max(errors)



def horizon_field(work, optical, indices, origin, old):
    """Direction-only colours for supported daylight. No nearest terrain fill across unseen sky."""
    from scipy.spatial import cKDTree
    # Select bright neutral upper rays, in world coordinates. Reject dark interiors.
    rays, colours, photo_ids, votes = [], [], [], []
    xx, yy = np.meshgrid(np.arange(16, 1152, 32), np.arange(12, 292, 20))
    unit = np.stack([(xx-575.5)/585., (yy-419.5)/585., np.ones_like(xx)], axis=-1)
    for j in indices:
        src = np.load(work/'hd/input'/f'{j:03d}.npz')
        images = src['pics']
        ids = src['idx']
        for cam, k, img in zip(src['cameras'], ids, images):
            if k in photo_ids:
                continue
            photo_ids.append(k)
            direction = unit@cam[:16].reshape(4, 4)[:3, :3].T
            direction /= np.linalg.norm(direction, axis=2, keepdims=True)
            rgb = img[:, yy, xx].transpose(1, 2, 0)
            bright = (np.min(rgb, axis=2)>212)&(direction[:, :, 2]>.06)&(np.ptp(rgb, axis=2)<28)
            votes.append(bright.mean())
            rays.append(direction[bright])
            colours.append(rgb[bright])
        del images
    confidence = np.mean(votes)
    center = np.mean([block_center(i) for i in indices])
    if confidence<.027 or np.mean(np.array(votes)>.09)<.09:
        return old, dict(used=False, sky_fraction=float(confidence))
    # A low frequency directional sky, constant in world space. Unseen directions
    # use the median of these observed sky colours (inferred, not a survey).
    colour = np.concatenate(colours)
    rays = np.concatenate(rays)
    shared = np.median(colour, axis=0)
    upper = np.arange(-.45, .95, .028)
    az, el = np.meshgrid(np.arange(-np.pi, np.pi, .028), upper)
    dr = np.stack([np.cos(az)*np.cos(el), np.sin(az)*np.cos(el), np.sin(el)], -1).reshape(-1, 3)
    dist, near = cKDTree(rays).query(dr, k=12)
    gain = np.clip(1.-dist[:, -1:]/.16, 0, 1)
    shade = np.median(colour[near], axis=1)*gain+shared*(1.-gain)
    shell = seeds(origin+dr*4800, shade, dr, np.full(len(dr), 150.), origin, .15, .98)
    # Use a raw range anchor only where a second source saw the same area.
    pts = np.concatenate([np.load(optical/'mesh'/f'f{k:03d}.npy')
                          for k in range(max(0, int(center//64)-2), min(167, int(center//64)+3))])
    rgba = pts.view('u1')[:, 36:40]
    keep = ((rgba[:, 3]==5)&(pts[:, 3]>0)&(pts[:, 3]<.03)&
            np.isin(pts[:, 8].astype(int), photo_ids))
    pt, colour = pts[keep], rgba[keep, :3]
    depth = 1/np.maximum(.0025, pt[:, 3])
    xyz = pt[:, :3]+pt[:, 4:7]*depth[:, None]
    valid = np.zeros(len(xyz), bool)
    if len(xyz)>1:
        dist, match = cKDTree(xyz).query(xyz, k=min(len(xyz), 14))
        consistent = (abs(pt[match, 10]-pt[:, 10:11])>1.)
        consistent &= np.abs(colour[match].astype('f')-colour[:, None, :]).mean(2)<30.
        valid = np.any(consistent&(dist<depth[:, None]*.046), axis=1)
    far = seeds(xyz[valid], colour[valid], pt[valid, 4:7], depth[valid]*.009,
                origin, .35, .61)
    far[:, 14] = .0015*depth[valid]
    info = dict(used=True, sky_fraction=float(confidence), median=shared.tolist(),
                measured_far=len(far), all_far=len(xyz), directional_samples=len(rays))
    return np.concatenate([far, shell]), info



def bounded_distance(field, stations, origin, reach, sky):
    """Suppress nearby floaters from long-range anchors, retaining the supported silhouettes."""
    from scipy.spatial import cKDTree
    out = field.copy()
    # Mip footprints encode the angular floor and initial range of far anchors.
    expected = out[:, 14]*585./241./.002
    inner = expected<520
    distance = cKDTree(stations-origin).query(out[inner, :3], workers=3)[0]
    ratio = distance/np.maximum(expected[inner], .001)
    # Nearer than half of the nominal range would double the angular footprint.
    out[inner, 13] *= np.clip((ratio-.48)/.32, 0., 1.)
    if sky is not None:
        ids = np.flatnonzero(~inner)
        d = out[ids, :3]
        norm = np.linalg.norm(d, axis=1)
        dirs = d/np.maximum(.001, norm[:, None])
        upper = np.clip((dirs[:, 2]-.02)/.21, 0., 1.)
        # The 950 m shell had no measured range. Check whether any native camera
        # even contained this direction. Preserve the observed rays.
        seen = np.zeros(len(ids), 'f')
        for cam in reach[::3]:
            view = cam[:16].reshape(4, 4).T
            p = d@view[:3, :3].T+view[:3, 3]
            vote = np.maximum(abs(p[:, 0])/.984, abs(p[:, 1])/.717)
            seen += np.clip(8*(1.-vote/np.maximum(.001, p[:, 2])), 0., 1.)
        unobserved = 1-np.clip(seen/2., 0., 1.)
        gain = upper*unobserved*np.clip((expected[ids]-720)/150., 0., 1.)
        colour = out[ids, 3:6]
        out[ids, 3:6] = colour*(1.-gain[:, None])+sky*gain[:, None]
        out[ids, 15:] *= 1.-gain[:, None]
    return out[out[:, 13]>.004]

