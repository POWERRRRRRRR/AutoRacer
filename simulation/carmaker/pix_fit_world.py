"""Joint bake of the retained Mip fields. All spatial keys are in survey metres."""
import base64
import gzip
import hashlib
import json
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np

if __package__:
    from . import pix_fit as fit
else:
    import pix_fit as fit

CELL = 32
# Inner and outer radii for the three nested sets of Gaussian footprints.
RANGES = ((0, 0, 27, 44), (27, 44, 79, 124), (79, 124, 265, 350))
FAR_RANGE = (0, 0, 380, 540)


def _cells(x, pitch):
    """Collision-free signed cell index throughout this local ENU coordinate range."""
    a = np.floor(x[:, :3]/pitch).astype('i8')
    if len(a) and (a.min() < -32768 or a.max() >= 32768):
        raise ValueError('out of survey grid')
    return (a[:, 0]+32768)*2**32+(a[:, 1]+32768)*65536+a[:, 2]+32768


def _deposit(cache, root, j):
    """Partition by three-dimensional position, retaining observations from either side."""
    from scipy.spatial import cKDTree
    src = root/'results'/f'{j:03d}-mip'
    with np.load(src/'field.npz') as data, np.load(src/'metrics.npz') as meta:
        anchor = data['origin']
        np.testing.assert_array_equal(meta['origin'], anchor)
        if str(meta['model'])!='mip' or float(meta['center'])!=fit.block_center(j):
            raise ValueError('mislabeled input')
        n = data['counts']
        # Omit each local floor, extrapolated walls and spherical backdrop.
        # All floor segments and sky directions will be reconstructed once.
        x = data['x'][n[0]:n.sum()]
        x = x[x[:, 13]>.035]
        if not np.isfinite(x).all() or (x[:, 6:9]<=0).any():
            raise ValueError('corrupt Mip field')
        x[:, :3] += anchor
    # Compute the distance to the closest training camera in each block.
    with np.load(root/'inputs/visual/atlas.npz') as atlas, np.load(src/'field.npz') as data:
        eyes = atlas['poses'][data['idx'], :3]
    key = _cells(x, CELL)
    order = key.argsort(kind='stable')
    key = key[order]
    x = x[order]
    tree = cKDTree(eyes)
    sections = np.r_[0, np.flatnonzero(np.diff(key))+1, len(x)]
    offsets = {}
    for start, end in zip(sections[:-1], sections[1:]):
        if start==end:
            continue
        tile = int(key[start])
        folder = cache/str(tile)
        folder.mkdir(exist_ok=True)
        part = x[start:end]
        # Observations are tied on a common, survey-fixed grid. Keep only the
        # representative statistics here; the full anisotropic splats stay intact.
        cell, inv = np.unique(_cells(part, .25), return_inverse=True)
        inverse = inv.reshape(-1)
        weight = part[:, 13]
        norm = np.bincount(inverse, weight)
        centroid = np.stack([np.bincount(inverse, weight*a)/norm for a in part[:, :6].T], 1)
        dist = tree.query(centroid[:, :3])[0]
        # Same units for all sources, so differences also constrain nonadjacent bends.
        trust = 1/(1+(dist/15)**4)
        np.savez(folder/f'{j:03d}.npz', x=part, inverse=inverse.astype('i4'), cells=cell,
                 center=centroid.astype('f'), trust=trust.astype('f'), mass=norm.astype('f'))
        offsets[tile] = end-start
    return offsets


def _constraints(path):
    """One RGB constraint per overlapping pair per cell, without raw frame colours."""
    import itertools
    sources = []
    for src in sorted(path.glob('*.npz')):
        with np.load(src) as f:
            sources.append((int(src.stem), f['cells'], f['center'], f['trust']))
    edges = []
    for (i, a, u, w), (j, b, v, t) in itertools.combinations(sources, 2):
        if min(len(a),len(b))<20 or a[-1]<b[0] or b[-1]<a[0]:
            continue
        _, l, r = np.intersect1d(a,b,assume_unique=True,return_indices=True)
        good = ((np.minimum(w[l],t[r])>.018)&
                (np.sum((u[l,:3]-v[r,:3])**2, axis=1)<.013))
        d = (v[r[good],3:]-u[l[good],3:])
        d = d[np.max(abs(d),1)<.22] if len(d) else d
        if len(d)>=20:
            edges.append([i,j,len(d),*np.median(d,0).tolist()])
    return edges


def solve_balance(edges, count):
    """Robust exposure adjustment on the overlap graph, with a zero-shift prior."""
    a = np.asarray(edges, dtype=float)
    if not len(a):
        return np.zeros((count,3))
    mat = np.zeros((len(a), count))
    k = np.arange(len(a))
    mat[k,a[:,0].astype(int)] = 1
    mat[k,a[:,1].astype(int)] = -1
    x = np.zeros((count,3))
    for _ in range(5):
        error = np.linalg.norm(mat@x-a[:,3:],axis=1)
        w = np.minimum(1, .032/np.maximum(error,1e-8))*np.minimum(1.,a[:,2]/400.)
        x = np.linalg.solve(mat.T@(w[:,None]*mat)+.6*np.eye(count),mat.T@(w[:,None]*a[:,3:]))
    return np.clip(x,-.045,.045)


def deposit(job):
    cache = job/'work/spatial'
    cache.mkdir(exist_ok=True)
    assets = job.parent
    records = {}
    with ThreadPoolExecutor(4) as pool:
        for j, item in enumerate(pool.map(lambda j: _deposit(cache, assets, j), range(fit.COURSE_BLOCKS))):
            for name,n in item.items():
                records[name] = records.get(name,0)+int(n)
            if j%10==0:
                print('partition',j,len(records),sum(records.values()),flush=True)
        tiles = sorted(records)
        (job/'work/cells.json').write_text(json.dumps(records))
        edges = [edge for group in pool.map(_constraints,[cache/str(key) for key in tiles]) for edge in group]
    if {int(x) for row in edges for x in row[:2]}!=set(range(fit.COURSE_BLOCKS)):
        print('isolated',sorted(set(range(fit.COURSE_BLOCKS))-{int(x) for row in edges for x in row[:2]}))
    gains = solve_balance(edges,fit.COURSE_BLOCKS)
    print('constraints',len(edges),'anchors',sum(r[2] for r in edges),'delta',abs(gains).mean(0))
    (job/'work/balance.json').write_text(json.dumps(dict(edges=edges,offset=gains.tolist())))


def consensus(x, source_index, centers, mass, trust, owner):
    """One donor per 25 cm cell, aligned to the local cross-view consensus.

    Select all details of a single reconstruction instead of repeating the
    same opaque surfaces. Trim displacements and colour shifts at occlusions.
    """
    count = len(owner)
    vote = trust*np.minimum(1., .45+mass*.4)
    best = np.zeros(owner.max()+1, vote.dtype)
    np.maximum.at(best,owner,vote)
    pick = np.full(len(best), count, 'i4')
    match = (vote==best[owner])
    np.minimum.at(pick,owner[match],np.flatnonzero(match))
    reference = centers[pick[owner]]
    diff = centers-reference
    supported = ((np.sum(diff[:,:3]**2,1)<.0144)&(np.max(abs(diff[:,3:]),1)<.19))
    weight = vote*supported
    total = np.bincount(owner,weight)
    move = np.stack([np.bincount(owner,weight*c)/total for c in diff.T],1)
    move[:,:3] = np.clip(move[:,:3],-.018,.018)
    move[:,3:] = np.clip(move[:,3:],-.04,.04)
    retain = source_index==pick[owner[source_index]]
    result = x[retain]
    result[:,:6] += move[owner[source_index[retain]]]
    result[:,3:6] = result[:,3:6].clip(0,1)
    return result, int(np.sum(np.bincount(owner, supported)>1))


def _merge(folder, gains):
    batches, indices, positions, support, trust, cells = [], [], [], [], [], []
    n = 0
    for p in sorted(folder.glob('*.npz')):
        with np.load(p) as f:
            a, ctr = f['x'], f['center']
            offset = gains[int(p.stem)]
            a[:,3:6] += offset
            ctr[:,3:] += offset
            batches.append(a)
            indices.append(f['inverse']+n)
            n += len(ctr)
            positions.append(ctr)
            support.append(f['mass'])
            trust.append(f['trust'])
            cells.append(f['cells'])
    _, inverse = np.unique(np.concatenate(cells),return_inverse=True)
    return consensus(*[np.concatenate(items) for items in
                        (batches, indices, positions, support, trust)],inverse.reshape(-1))


def _coarsen(x, pitch):
    """Preserve aggregate area and radiance, with a representative orientation."""
    _, index, inverse = np.unique(_cells(x,pitch),return_index=True,return_inverse=True)
    inverse = inverse.reshape(-1)
    weight = x[:,13]*x[:,6]*x[:,7]
    area = np.bincount(inverse,weight)
    total = np.maximum(area,1e-10)
    out = x[index].copy()
    for col in [0,1,2,3,4,5,*range(15,24)]:
        out[:,col] = np.bincount(inverse,weight*x[:,col])/total
    radius = np.maximum(.48*pitch,np.sqrt(area/.68))
    out[:,6:8] = np.minimum(radius[:,None],.94*pitch)
    out[:,8] = np.minimum(out[:,8]+.15*pitch,out[:,6])
    out[:,13] = np.clip(area/out[:,6]**2,.035,.88)
    return out


def _emit(directory, key, *values):
    path = directory/(key+'.js')
    tmp = path.with_suffix('.part')
    with tmp.open('wb') as dest:
        dest.write(('tileAsset("'+key+'"').encode())
        for data in values:
            dest.write(b',"'+base64.b64encode(data)+b'"')
        dest.write(b')')
    tmp.replace(path)
    return hashlib.sha256(path.read_bytes()).hexdigest()


def _bounds(v):
    return dict(lo=v.min(0).tolist(),hi=v.max(0).tolist())


def _export_field(directory, key, x, level):
    # Mip covariance filtering and alpha compensation are shared with the
    # native 32-byte export. Keep world metres in the float32 XYZ channels.
    raw = fit.pack_mip(x)
    if not len(raw):
        return None
    encoded = gzip.compress(raw.tobytes(), compresslevel=2, mtime=0)
    digest = _emit(directory,key,encoded)
    return dict(name=key,n=len(raw),level=level,sha=digest,**_bounds(x[:,:3]))


def bake_fields(job):
    data = job/'work'
    directory = job/'export/tiles'
    directory.mkdir(parents=True,exist_ok=True)
    keys = sorted(json.loads((data/'cells.json').read_text()))
    gains = np.asarray(json.loads((data/'balance.json').read_text())['offset'])
    def bake(k):
        x, shared = _merge(data/'spatial'/k,gains)
        levels = []
        for level,pitch in enumerate((.25,1.),start=1):
            group = _coarsen(x,pitch)
            record = _export_field(directory,f'w{k}-{level}',group,level)
            if record:
                levels.append(record)
        return levels,shared
    rows, matches = [],0
    with ThreadPoolExecutor(4) as pool:
        for i,(group,shared) in enumerate(pool.map(bake,keys)):
            rows.extend(group)
            matches += shared
            if i%50==0:
                print('baked', i,len(keys),matches,flush=True)
    counts = [sum(row['n'] for row in rows if row['level']==level) for level in range(3)]
    print('shared voxels',matches,'counts',counts)
    (data/'fields.json').write_text(json.dumps(dict(fields=rows,counts=counts,matches=matches)))


def _sky(rays):
    """Global low-frequency sky on a wrapped world azimuth/elevation grid."""
    import cv2
    width,height = 256,64
    c = rays.view('u1')[:,36:40]
    bright = ((c[:,3]==6)&(rays[:,6]>.05)&(np.min(c[:,:3],1)>200)&
              (np.ptp(c[:,:3],1)<36))
    if bright.sum()<50:
        raise ValueError('insufficient supported sky directions')
    rgb = c[bright,:3].astype('f')
    az = np.arctan2(rays[bright,5],rays[bright,4])
    x = np.floor((az/(2*np.pi)+.5)*width).astype(int)%width
    y = np.clip((rays[bright,6]*height).astype(int),0,height-1)
    acc = np.zeros((height,width,4),'f')
    np.add.at(acc,(y,x),np.column_stack([rgb,np.ones(len(x))]))
    acc = cv2.GaussianBlur(np.pad(acc,((0,0),(12,12),(0,0)),mode='wrap'),(23,13),4,2)[:,12:-12]
    mean = np.median(rgb,axis=0)
    sky = (acc[:,:,:3]+2*mean)/(acc[:,:,3:4]+2)
    return np.rint(sky).astype('u1'),int(bright.sum())


def _terrain(rays,axis):
    """Use finite range estimates corroborated from a different station.

    Unknown-depth rays never generate mountains; the sky has no translation.
    """
    from scipy.spatial import cKDTree
    labels = rays.view('u1')[:,39]
    p = rays[(labels==5)&(rays[:,3]>.0025)&(rays[:,3]<.03)]
    depth = 1/p[:,3]
    xyz = p[:,:3]+p[:,4:7]*depth[:,None]
    rgb = p.view('u1')[:,36:39]
    # Distinct ray origins and agreement in colour keep the anchors tied to
    # observed world positions. Discard estimates implausibly near another bend.
    keys = _cells(xyz, 2.)
    _, index, back = np.unique(keys, return_index=True, return_inverse=True)
    back = back.reshape(-1)
    n = len(index)
    lo = np.full(n,np.inf,'f')
    hi = -lo
    np.minimum.at(lo,back,p[:,10])
    np.maximum.at(hi,back,p[:,10])
    count = np.bincount(back)
    avg = np.stack([np.bincount(back,s)/count for s in rgb.T],1)
    agree = (np.mean(abs(rgb-avg[back]),1)<24)&((hi-lo)[back]>1.)
    distance = cKDTree(axis[::4]).query(xyz[index],workers=2)[0]
    use = agree&(distance[back]>np.maximum(13.,depth*.44))
    # Merge supported range samples into a common 1 m level, independent of camera pose.
    near = _cells(xyz[use],1.)
    _, ii, back = np.unique(near,return_index=True,return_inverse=True)
    back = back.reshape(-1)
    weight = np.bincount(back)
    q = np.stack([np.bincount(back,v)/weight for v in np.column_stack(
        [xyz[use],rgb[use],depth[use]]).T],1)
    radius = np.clip(q[:,6]*.010,.39,1.4)
    far = fit.seeds(q[:,:3],q[:,3:6],p[use][ii,4:7],radius,np.zeros(3),.62,.64)
    far[:,14] = q[:,6]*.002
    return far,dict(candidates=len(p),supported=int(use.sum()),landmarks=len(far))


def environment(job):
    import cv2
    cv2.setNumThreads(1)
    root = job.parent/'inputs'
    out = job/'export/tiles'
    out.mkdir(parents=True,exist_ok=True)
    with np.load(root/'visual/atlas.npz') as atlas:
        road, axis = atlas['road'], atlas['axis']
        length = float(atlas['s'][-1])
    optical = root/'optical'
    rays = np.concatenate([np.load(optical/'mesh'/f'f{i:03d}.npy') for i in range(167)])
    sky, supported = _sky(rays)
    far, report = _terrain(rays,axis)
    print('sky',supported,'range',report,flush=True)
    horizon = []
    if len(far):
        key = _cells(far,128.)
        order = key.argsort(kind='stable')
        for i,ids in enumerate(np.split(order, np.flatnonzero(np.diff(key[order]))+1)):
            row = _export_field(out,f'h{i}',far[ids],3)
            if row:
                horizon.append(row)
    ribbon = np.load(optical/'ribbon.npy','r')
    if ribbon.shape!=((len(road)-1)*10,384,4):
        raise ValueError('inconsistent survey')
    tiles = []
    # Every physical interval is emitted once. Shared edges sample exactly
    # the same row of the source atlas, including at texture page boundaries.
    for j,i in enumerate(range(0,len(road)-1,192)):
        k = min(i+192,len(road)-1)
        edges = road[i:k+1].reshape(-1,3)
        lo,hi = max(0,i*10-4),min(len(ribbon),10*k+5)
        uv = np.repeat((np.arange(i,k+1)*10-lo+.5)/(hi-lo),2)
        mesh = np.column_stack([edges,np.tile([.5/384,383.5/384],k-i+1),uv]).astype('<f4')
        ok, buf = cv2.imencode('.png',ribbon[lo:hi,:,2::-1],[cv2.IMWRITE_PNG_COMPRESSION,1])
        if not ok:
            raise RuntimeError('texture failed')
        name = f'r{j:03d}'
        digest = _emit(out,name,mesh.tobytes(),buf.tobytes())
        tiles.append(dict(name=name,n=len(mesh),start=i,end=k,sha=digest,**_bounds(edges)))
    print('road',len(tiles),tiles[-1]['end'])
    (job/'work/environment.json').write_text(json.dumps(dict(
        roads=tiles,sky=base64.b64encode(sky.tobytes()).decode(),skyVotes=supported,
        distant=horizon,report=report,length=length)))


def manifest(job):
    a = json.loads((job/'work/environment.json').read_text())
    b = json.loads((job/'work/fields.json').read_text())
    fields = b['fields'] + a.pop('distant')
    b.update(a)
    b.update(fields=fields,ranges=(*RANGES,FAR_RANGE),version=1)
    (job/'work/atlas.json').write_text(json.dumps(b,separators=(',',':'),allow_nan=False))
    horizon(job)
    appearance(job)
    detail(job)
    retained_appearance(job)
    return json.loads((job/'work/atlas.json').read_text())


def _asset(directory, item):
    """Consume exactly the offline preview's byte stream in the EGL renderer."""
    path = directory/(item['name']+'.js')
    data = path.read_bytes()
    if hashlib.sha256(data).hexdigest()!=item['sha']:
        raise ValueError(f'corrupt world asset {path.name}')
    prefix = ('tileAsset("'+item['name']+'","').encode()
    if not data.startswith(prefix) or not data.endswith(b'")'):
        raise ValueError('unexpected asset envelope')
    return [base64.b64decode(buf,validate=True) for buf in data[len(prefix):-2].split(b'","')]


def _box(items):
    return (np.asarray([x['lo'] for x in items]),np.asarray([x['hi'] for x in items]))


def _needed(bounds, eye, outer, inner=0.):
    a,b = bounds
    low = np.maximum(0,np.maximum(a-eye,eye-b))
    high = np.maximum(abs(a-eye),abs(b-eye))
    return np.flatnonzero(((low**2).sum(1)<=np.square(outer))&
                          ((high**2).sum(1)>=np.square(inner)))


def _decode_material(root, r, chart):
    """Decode on the CPU. All GL objects are created by the rendering thread."""
    import cv2
    mesh,png = _asset(root,r)
    buf = gzip.decompress(mesh)
    offset = 20*r['vertices']
    im = cv2.imdecode(np.frombuffer(png,'u1'),cv2.IMREAD_UNCHANGED)
    if (len(buf)!=offset+r['indices']*4
            or np.frombuffer(buf,'<u4',offset=offset).max()>=r['vertices']
            or not np.isfinite(np.frombuffer(buf,'<f4',count=offset//4)).all()
            or im is None or im.ndim!=3 or im.shape[2]!=4 or im.dtype!=np.uint8):
        raise ValueError('invalid surface mesh or colour page')
    if chart:
        # Interpolate premultiplied colours at UV cuts, including all mip levels.
        im[:,:,:3] = (im[:,:,:3].astype('u2')*im[:,:,3:4]+127)//255
    return buf, cv2.cvtColor(im,cv2.COLOR_BGRA2RGBA)


class _MaterialLookahead:
    """Stage a bounded set of nearby pages on the CPU, without expanding visible support."""

    capacity = 32
    margin_m = 16.

    def __init__(self, rows, root, workers):
        self.rows = rows
        self.root = root
        self.workers = workers
        self.origins = np.asarray([r['origin'] for r in rows])
        self.radii = np.asarray([r['radius'] for r in rows])
        self.pending = {}

    def take(self, row):
        future = self.pending.pop(row['name'], None)
        if future is None:
            # First frame, teleport or eviction: draw this exact page synchronously.
            return _decode_material(self.root, row, True)
        return future.result()

    def prepare(self, eye, resident):
        d = np.linalg.norm(self.origins-eye, axis=1)-self.radii
        ids = np.flatnonzero((d>=0.) & (d<self.margin_m))
        nearest = ids[np.argsort(d[ids], kind='stable')]
        wanted = {}
        for i in nearest:
            row = self.rows[i]
            if row['name'] not in resident:
                wanted[row['name']] = row
                if len(wanted)==self.capacity:
                    break
        for key in list(self.pending):
            if key not in wanted:
                task = self.pending[key]
                if task.done():
                    task.result()
                elif not task.cancel():
                    # An in-flight decode still owns a slot until it completes.
                    continue
                del self.pending[key]
        for key,row in wanted.items():
            if len(self.pending)>=self.capacity:
                break
            if key not in self.pending:
                self.pending[key] = self.workers.submit(_decode_material,self.root,row,True)

    def close(self):
        for task in self.pending.values():
            task.cancel()
        self.pending.clear()


class World:
    """Render a world pose with the same survey, assets and GLSL as explore.html.

    Offline research host needs ModernGL with EGL and a compiled pix_fit_sort.cpp.
    Neither the trajectory nor an image sequence is a renderer input.
    """
    def __init__(self, job, width=960,height=600, *, scene=None, visibility_pass=False):
        """Use a published scene directory or the bake workspace, with no video input.

        The native sort library belongs to the research host (job/work/sort.so).
        The transferable scene contains no driver, executable or recorded path
        in its render manifest.
        """
        import ctypes as C
        import re
        import moderngl as gl
        self.job = job
        self.root = (scene if scene is not None else job/'export')/'tiles'
        manifest = (job/'work' if scene is None else scene)/'atlas.json'
        self.meta = m = json.loads(manifest.read_text())
        self.chart = any(r['kind']==3 for r in m.get('relief',()))
        self.layered = any(r['kind']==5 for r in m.get('relief',()))
        fit._validate_world(m)
        self.ranges = np.array(m['ranges'], 'f')
        positions = m['anchors']
        self.centers_near = np.full((len(positions),max(map(len,positions)),3),np.inf)
        for i,pts in enumerate(positions):
            self.centers_near[i,:len(pts)] = pts
        self.samples = np.vstack(positions)
        self.bounds = _box(m['fields'])
        self.road_bounds = _box(m['roads'])
        self.levels = np.array([r['level'] for r in m['fields']])
        self.width,self.height = width,height
        self.visibility_pass = visibility_pass
        self.ctx = ctx = gl.create_standalone_context(backend='egl',require=330)
        self.frame = ctx.simple_framebuffer((width,height),components=4)
        self.irradiance = None
        self.frame.use()
        self.order = C.CDLL(str((job/'work/sort.so').resolve())).order_visible_soa
        self.order.argtypes = [C.c_void_p,C.c_int,C.c_void_p,C.c_int,C.c_void_p,C.c_void_p,C.c_void_p]
        self.order.restype = C.c_int
        text = Path(__file__).with_name('pix_fit_view.html').read_text()
        def shader(name):
            s = text.split('const '+name+'=`',1)[1].split('`',1)[0]
            version = '#version 330' + ('\n#define FIT_VISIBILITY' if visibility_pass else '')
            return re.sub(r'precision highp \w+;', '',s.replace('#version 300 es',version))
        self.splat,self.road,self.sky = [
            ctx.program(vertex_shader=shader(k+'VS'),fragment_shader=shader(k+'FS'))
            for k in ('splat','road','sky')]
        self.relief_shader = (shader('reliefVS'),shader('reliefFS'))
        self.material = None
        self.materials = None
        self.relief_cache = {}
        self.relief_root = self.root
        self.skytex = ctx.texture((256,64),3,base64.b64decode(m['sky']))
        self.skytex.repeat_y = False
        probes = m['probes']
        self.centers = np.asarray(probes['points'])
        buf = gzip.decompress(_asset(self.root,probes)[0])
        self.probes = ctx.texture3d(tuple(probes['size']),4,buf)
        self.probes.repeat_y = self.probes.repeat_z = False
        self.sky['residual'].value = 3
        self.sky_vao = ctx.vertex_array(self.sky,[])
        self.sky['skyTex'].value=2
        self.road['asphalt'].value=1
        self.road['light'].value=4
        light = m['appearance']
        buf = gzip.decompress(_asset(self.root,light)[0])
        self.light = ctx.texture3d(tuple(light['size']),4,buf)
        self.light.repeat_x = self.light.repeat_y = self.light.repeat_z = False
        self.splat['splats'].value=0
        self.splat['radiance'].value=(.84,1.,.18,1.)
        self.splat['supportFilter'].value=tuple(m.get('supportFilter',[0.,0.,.18,0.]))
        self.splat['viewGuard'].value=tuple(m.get('viewGuard',[0.,0.,0.]))
        self.splat['variance'].value=.1
        self.splat['pixelScale'].value=(width/480,height/300)
        self.splat['ranges'].write(self.ranges.tobytes())
        self.anchor = None
        self.cache = {}
        self.road_cache = {}
        self.allocations = []
        self.threads = ThreadPoolExecutor(3)

    def _load(self,i):
        rec = self.meta['fields'][i]
        chunk = gzip.decompress(_asset(self.root,rec)[0])
        if len(chunk)!=rec['n']*32:
            raise ValueError('damaged world positions')
        return i,chunk

    def _upload(self,raw,stride):
        self.xyz = np.ascontiguousarray(raw.view('<f4')[:,:3].T)
        self.splattex = self.ctx.texture((stride*2,len(raw)//stride),4,raw,dtype='u4')
        self.splattex.filter = (self.ctx.NEAREST,self.ctx.NEAREST)
        self.orderbuf = self.ctx.buffer(reserve=min(len(raw),32000000)*4,dynamic=True)
        self.splat_vao = self.ctx.vertex_array(self.splat,[(self.orderbuf,'1u /i','idx')])
        self.allocations = [self.splat_vao,self.splattex,self.orderbuf]

    def resize(self,width,height):
        """Keep measurements and pose fixed across native-output-size comparisons."""
        if any(type(v)!=int or v<1 for v in (width,height)):
            raise ValueError('invalid image dimensions')
        if (width,height)==(self.width,self.height):
            return
        frame=self.ctx.simple_framebuffer((width,height),components=4)
        frame.use()
        self._release_light()
        self.frame.release()
        self.frame=frame
        self.width,self.height=width,height
        self.splat['pixelScale'].value=(width/480,height/300)

    def _release_light(self):
        if self.irradiance is not None:
            for buf in self.irradiance:
                buf.release()
            self.irradiance = None

    def _light_buffer(self):
        """Current-pose world radiance before drawing the near material charts."""
        if self.irradiance is None:
            size = (self.width,self.height)
            tex = self.ctx.texture(size,4)
            depth = self.ctx.depth_renderbuffer(size)
            target = self.ctx.framebuffer([tex],depth)
            self.irradiance = target,tex,depth
        target,tex,_ = self.irradiance
        self.ctx.copy_framebuffer(target,self.frame)
        self.frame.use()
        tex.use(6)

    def preload(self, cache_dir=None):
        """Optional GPU-resident cache of the exact same spatial pages for batch work."""
        stride = 8192
        records = self.meta['fields']
        offsets = np.cumsum([0]+[r['n'] for r in records])
        self.all_spans = np.column_stack([offsets[:-1],offsets[1:],self.levels]).astype('i4')
        rows = (offsets[-1]+stride-1)//stride
        if max(stride*2,rows)>self.ctx.info['GL_MAX_TEXTURE_SIZE']:
            raise ValueError('insufficient texture capacity')
        # A verified unpacked copy accelerates repeated offline renders.
        # No deployment depends on a previous experiment's workspace.
        digest = hashlib.sha256(json.dumps(records,sort_keys=True,separators=(',',':')).encode()).hexdigest()
        cache = (Path(cache_dir) if cache_dir is not None else self.job/'work')/('fields-'+digest+'.raw')
        check = cache.with_suffix('.sha256')
        shape = (int(rows)*stride,32)
        if cache.exists() and check.exists():
            raw = np.memmap(cache,'u1','r',shape=shape)
            if hashlib.sha256(raw).hexdigest()!=check.read_text().strip():
                raise ValueError('corrupt unpacked cache')
        else:
            raw = np.zeros(shape,'u1')
            for j in range(0,len(records),64):
                for i,buf in self.threads.map(self._load,range(j,min(len(records),j+64))):
                    raw[offsets[i]:offsets[i+1]]=np.frombuffer(buf,'u1').reshape(-1,32)
        self._upload(raw,stride)
        self._roads(range(len(self.meta['roads'])))
        self.all_roads = dict(self.road_cache)
        self.indices = np.empty(min(len(raw),32000000),'u4')
        # Compile pipelines and prime GPU buffers before the camera clock.
        # This pose is chosen from survey support, with no recorded trajectory.
        self.anchor = None
        self.render(self.centers_near[0,0],np.array([[0,-1,0],[0,0,-1],[1,0,0]]))
        self.anchor = None

    def _activate(self, eye):
        # The 12 m margin changes the resident set, never visible support.
        band = self.ranges[self.levels]
        radius = np.where((self.levels==0)|(self.levels>=4),20.,band[:,3])
        ids = _needed(self.bounds,eye,radius+12,np.maximum(0,band[:,0]-12))
        self.near = ids[self.levels[ids]==0]
        road_ids = _needed(self.road_bounds,eye,352.)
        if len(ids)==0:
            raise ValueError('camera outside survey')
        if hasattr(self, 'all_spans'):
            self.spans = np.ascontiguousarray(self.all_spans[ids])
            if np.sum(self.spans[:,1]-self.spans[:,0])>len(self.indices):
                raise ValueError('active point budget')
        else:
            wanted = set(ids)
            self.cache = {k:v for k,v in self.cache.items() if k in wanted}
            self.cache.update(self.threads.map(self._load,[i for i in ids if i not in self.cache]))
            for obj in self.allocations:
                obj.release()
            size = sum(len(self.cache[k])//32 for k in ids)
            h = (size+1023)//1024
            if h>self.ctx.info['GL_MAX_TEXTURE_SIZE']:
                raise ValueError('excessive resident set')
            raw = np.empty((h*1024,32),'u1')
            spans = []
            n = 0
            for k in ids:
                r = np.frombuffer(self.cache[k], 'u1').reshape(-1,32)
                raw[n:n+len(r)] = r
                spans.append((n,n+len(r),self.levels[k]))
                n += len(r)
            self.spans = np.ascontiguousarray(spans,'i4')
            self.indices = np.empty(n,'u4')
            self._upload(raw,1024)
        if hasattr(self,'all_roads'):
            self.road_cache = {i:self.all_roads[i] for i in road_ids}
        else:
            self._roads(road_ids)
        self.anchor = eye.copy()

    def _roads(self,road_ids):
        import cv2
        for k in set(self.road_cache)-set(road_ids):
            for obj in self.road_cache.pop(k):
                obj.release()
        for k in road_ids:
            if k in self.road_cache:
                continue
            raw,buf = _asset(self.root,self.meta['roads'][k])
            im = cv2.imdecode(np.frombuffer(buf,'u1'),cv2.IMREAD_COLOR)
            tex = self.ctx.texture((im.shape[1],im.shape[0]),3,im[:,:,::-1].copy())
            tex.repeat_x = tex.repeat_y = False
            tex.build_mipmaps()
            vbo = self.ctx.buffer(raw)
            vao = self.ctx.vertex_array(self.road,[(vbo,'3f 2f','pos','uv')])
            self.road_cache[k] = vao,tex,vbo

    def prepare_materials(self):
        if not self.chart or not self.layered or self.materials is not None:
            raise ValueError("expected a fresh layered chart world")
        self.materials = _MaterialLookahead(self.meta['relief'],self.relief_root,self.threads)

    def _surfaces(self,eye):
        """Texture pages have fixed metric vertices and baked UVs in both viewers."""
        pages = [r for r in self.meta.get('relief',())
                 if np.linalg.norm(eye-r['origin'])<r['radius']]
        keep = {row['name'] for row in pages}
        for name in set(self.relief_cache)-keep:
            for obj in self.relief_cache.pop(name):
                obj.release()
        if pages and self.material is None:
            vs,fs = self.relief_shader
            self.material = self.ctx.program(vertex_shader=vs,fragment_shader=fs)
            self.material['material'].value = 5
            self.material['illumination'].value = 6
            self.material['chart'].value = self.chart
            self.material['layered'].value = self.layered
        for r in pages:
            if r['name'] in self.relief_cache:
                continue
            if self.materials is None:
                buf,rgba = _decode_material(self.relief_root,r,self.chart)
            else:
                buf,rgba = self.materials.take(r)
            offset = 20*r['vertices']
            tex = self.ctx.texture((rgba.shape[1],rgba.shape[0]),4,rgba)
            tex.repeat_x = tex.repeat_y = False
            tex.build_mipmaps()
            vbo,ibo = self.ctx.buffer(buf[:offset]),self.ctx.buffer(buf[offset:])
            vao = self.ctx.vertex_array(self.material,[(vbo,'3f 2f','point','uv')],ibo)
            self.relief_cache[r['name']] = vao,tex,vbo,ibo
        if self.materials is not None:
            self.materials.prepare(eye, keep)
        return pages

    def render(self,eye,rot,lens=(313.16571,313.16571,237.3086,151.16855), *, trial=0):
        """Eye in world metres, optical axes (right, down, forward) as rows."""
        eye = np.asarray(eye,'f')
        rot = np.asarray(rot,'f')
        if (eye.shape!=(3,) or rot.shape!=(3,3) or not np.isfinite(eye).all()
                or not np.isfinite(rot).all() or not np.allclose(rot@rot.T,np.eye(3),atol=1e-4)
                or np.linalg.det(rot)<.99 or len(lens)!=4 or not np.isfinite(lens).all() or min(lens[:2])<=0):
            raise ValueError('invalid world camera')
        if self.anchor is None or np.linalg.norm(self.anchor-eye)>11.:
            self._activate(eye)
        pose = np.r_[eye,rot.ravel()].astype('f')
        weights = visibility(self.centers_near[self.near],eye)
        support = np.flatnonzero(weights>0.)
        if len(support)>16 or sum(weights)<.99:
            raise ValueError('insufficient or ambiguous acquisition support')
        # Each of the three observation groups has the same world support.
        ids = np.concatenate([np.flatnonzero(self.spans[:,2]==level)[support]
                              for level in (0,4,5)])
        limits, coeff = np.zeros((48,2),'u4'), np.zeros(48,'f')
        limits[:len(ids)] = self.spans[ids,:2]
        coeff[:len(ids)] = np.tile(weights[support],3)
        self.splat['axis'].value = tuple(acquisition_axis(self.samples,eye))
        self.splat['numSources'].value = len(ids)
        self.splat['limits'].write(limits.tobytes())
        self.splat['coefficients'].write(coeff.tobytes())
        shared = (self.spans[:,2]>0)&(self.spans[:,2]<4)
        spans = np.concatenate([self.spans[ids[:len(support)]],self.spans[shared],
                                self.spans[ids[len(support):]]])
        n = self.order(self.xyz.ctypes.data,self.xyz.shape[1],spans.ctypes.data,len(spans),
                       self.ranges.ctypes.data,pose.ctypes.data,self.indices.ctypes.data)
        ctx = self.ctx
        if trial and not (self.visibility_pass and hasattr(self,'all_spans') and
                          type(trial)==int and 0<trial<2**32):
            raise ValueError('visibility needs a preloaded world and a positive sample index')
        self.frame.depth_mask = True
        ctx.disable(ctx.DEPTH_TEST|ctx.BLEND)
        self.frame.clear()
        for prog in (self.sky,self.splat,self.road):
            if self.visibility_pass:
                prog['trial'].value = trial
            prog['lens'].value = tuple(lens)
            prog['R'].write(rot.T.copy().tobytes())
        self.skytex.use(2)
        ids,weights = probe_blend(self.centers,eye)
        self.probes.use(3)
        self.sky['probeId'].write(ids.astype('f').tobytes())
        self.sky['probeWeight'].write(weights.astype('f').tobytes())
        self.sky_vao.render(vertices=3)
        pages = []
        if self.meta.get('relief'):
            if trial:
                raise ValueError('Gaussian-only identifiers cannot encode textured geometry')
            pages = self._surfaces(eye)
            if pages:
                prog = self.material
                prog['lens'].value = tuple(lens)
                prog['eye'].value = tuple(eye)
                prog['R'].write(rot.T.copy().tobytes())
                def draw_surface(row):
                    prog['anchor'].value = tuple(row['origin'])
                    prog['kind'].value = row['kind']
                    prog['radius'].value = row['radius']
                    vao,tex,_,_ = self.relief_cache[row['name']]
                    tex.use(5)
                    vao.render(mode=ctx.TRIANGLES)
                if self.chart:
                    # Unranged rays have no parallax. In a multi-depth scene,
                    # measured ridges instead compete with the front surfaces
                    # in the same depth and transmittance pass as vegetation.
                    ctx.enable(ctx.BLEND)
                    ctx.blend_func = ctx.SRC_ALPHA,ctx.ONE_MINUS_SRC_ALPHA
                    prog['cover'].value = False
                    for layer in ((2,) if self.layered else (2,1)):
                        for row in pages:
                            if row['kind']==layer:
                                draw_surface(row)
                    ctx.disable(ctx.BLEND)
                    pages = [row for row in pages if
                             (row['kind']!=2 if self.layered else row['kind']==3)]
        ctx.enable(ctx.DEPTH_TEST)
        self.road['eye'].value = self.road['camera'].value = tuple(eye)
        self.light.use(4)
        for i in sorted(self.road_cache):
            self.road['page'].value = float(i)
            vao,tex,_ = self.road_cache[i]
            tex.use(1)
            vao.render(mode=ctx.TRIANGLE_STRIP)
        self.frame.depth_mask = False
        if not trial:
            ctx.enable(ctx.BLEND)
        ctx.blend_func = ctx.SRC_ALPHA,ctx.ONE_MINUS_SRC_ALPHA
        self.splat['eye'].value = tuple(eye)
        self.splat['chart'].value = self.chart
        self.splattex.use(0)
        if n:
            self.orderbuf.write(self.indices[:n])
            self.splat_vao.render(mode=ctx.TRIANGLE_STRIP,vertices=4,instances=n)
        if pages:
            # The chart depth pass writes material opacity to destination alpha.
            # Foreground splats attenuate it continuously. A binary depth mask
            # would cut hard circles into walls at each Gaussian footprint.
            if self.chart:
                self._light_buffer()
            ctx.disable(ctx.BLEND)
            self.frame.depth_mask = True
            self.frame.color_mask = (False,False,False,self.chart)
            self.frame.use()
            if self.chart:
                prog['cover'].value = True
                for row in pages:
                    draw_surface(row)
                self.frame.depth_mask = False
                self.frame.use()
                ctx.enable(ctx.BLEND)
                ctx.blend_func = ctx.ZERO,ctx.ONE_MINUS_SRC_ALPHA
            self.splat['obstruction'].value = True
            if n:
                self.splat_vao.render(mode=ctx.TRIANGLE_STRIP,vertices=4,instances=n)
            self.splat['obstruction'].value = False
            if not self.chart:
                prog['cover'].value = True
                for row in pages:
                    if row['kind']!=2:
                        draw_surface(row)
            self.frame.color_mask = (True,True,True,not self.chart)
            self.frame.depth_mask = False
            self.frame.use()
            ctx.enable(ctx.BLEND)
            if self.chart:
                ctx.blend_func = ctx.DST_ALPHA,ctx.ONE_MINUS_DST_ALPHA
            prog['cover'].value = False
            for row in pages:
                draw_surface(row)
            self.frame.color_mask = (True,)*4
            self.frame.depth_mask = True
            self.frame.use()
        raw = self.frame.read(components=4 if trial else 3,alignment=1)
        if ctx.error!='GL_NO_ERROR':
            raise RuntimeError('offscreen draw failed')
        if trial:
            return np.frombuffer(raw,'<u4').reshape(self.height,self.width)[::-1].copy()
        return np.frombuffer(raw,'u1').reshape(self.height,self.width,3)[::-1].copy()

    def close(self):
        if self.materials is not None:
            self.materials.close()
        self.threads.shutdown()
        self._release_light()
        self.ctx.release()


def _pose_data(job):
    with np.load(job.parent/'inputs/poses.npz') as data:
        meta = dict(data)
    if len(meta['s'])!=8621 or np.any(np.diff(meta['s'])<0):
        raise ValueError('invalid camera trajectory')
    np.testing.assert_allclose(np.diff(meta['time']),.1,atol=1.e-5)
    return meta


def observe(job, folder):
    """Camera-only, sorted by position for streaming. The scoring photos remain off-host."""
    meta = _pose_data(job)
    folder.mkdir(exist_ok=True)
    a = World(job,320,192)
    a.preload()
    try:
        poses = meta['held']
        f = 160./np.tan(np.deg2rad(39))
        lens = (f*1.5,f*300/192,240.,150.)
        rgb = np.empty((len(poses),192,320,3),'u1')
        for j,i in enumerate(np.argsort(meta['held_s'])):
            rgb[i] = a.render(poses[i,:3],poses[i,3:12].reshape(3,3),lens)
            if j%20==0:
                print('photo',j,flush=True)
        np.savez(folder/'observations.npz',rgb=rgb,ids=meta['ids'],s=meta['held_s'])
    finally:
        a.close()


def render_route(job, folder, start=0, end=None, *, renderer=None, poses=None):
    """No cut blend. All images are drawn from the world pose alone."""
    import cv2
    import time
    cv2.setNumThreads(1)
    meta = _pose_data(job) if poses is None else poses
    if (len(meta['s'])!=8621 or np.any(np.diff(meta['s'])<0)
            or not np.allclose(np.diff(meta['time']),.1,atol=1.e-5,rtol=0)):
        raise ValueError('invalid route timestamps')
    folder.mkdir(exist_ok=True)
    a = World(job) if renderer is None else renderer
    if renderer is None:
        a.preload()
    if (a.width,a.height)!=(960,600):
        raise ValueError('route requires the native camera size')
    print('resident',flush=True)
    end = len(meta['s']) if end is None else end
    if start%100!=0 or not 0<=start<end<=len(meta['s']):
        raise ValueError('invalid render range')
    cuts = np.searchsorted(meta['s'],np.arange(1,fit.COURSE_BLOCKS)*fit.COURSE_STRIDE)
    # Render each former boundary after loading opposite 8 m neighbourhoods.
    # This changes resident geometry. The two visible images must be identical.
    try:
        for j in range(start,end,100):
            dest = folder/f'{j:05d}.npz'
            if dest.exists():
                raise FileExistsError(dest)
            tic = time.monotonic()
            samples, sizes, times, small, checks = [],[],[],[],[]
            for k in range(j,min(end,j+100)):
                eye,axes = meta['eye'][k],meta['rot'][k]
                now = time.monotonic()
                frame = a.render(eye,axes)
                times.append((time.monotonic()-now)*1e3)
                if k in cuts:
                    for sign in (-1,1):
                        a._activate(eye+sign*8.*axes[2])
                        duplicate = a.render(eye,axes)
                        err = np.abs(duplicate.astype('i2')-frame)
                        checks.append([k,sign,err.mean(),err.max()])
                small.append(cv2.resize(frame,(240,150),interpolation=cv2.INTER_AREA))
                ok, buf = cv2.imencode('.jpg',frame[:,:,::-1],[cv2.IMWRITE_JPEG_QUALITY,97])
                if not ok:
                    raise RuntimeError('frame transport')
                samples.append(buf)
                sizes.append(len(buf))
            tmp = dest.with_suffix('.part')
            with tmp.open('wb') as file:
                indices=np.arange(j,j+len(samples))
                np.savez(file,rgb=np.concatenate(samples),lengths=sizes,ms=times,
                         checks=np.asarray(checks).reshape(-1,4),sample=small,
                         frame=indices,eye=meta['eye'][indices],rot=meta['rot'][indices],s=meta['s'][indices])
            tmp.replace(dest)
            print('route',j,len(samples),'elapsed',round(time.monotonic()-tic,2),
                  'errors',max([row[2] for row in checks] or [0]),flush=True)
    finally:
        if renderer is None:
            a.close()


def horizon(job):
    """Residual low-parallax radiance where range coverage is missing.

    A continuous probe field in world space. No depth or occlusion is
    attributed to these directions. It is drawn behind the 3D geometry.
    """
    import cv2
    from scipy.spatial import cKDTree
    cv2.setNumThreads(1)
    root = job.parent/'inputs'
    m = json.loads((job/'work/atlas.json').read_text())
    with np.load(root/'visual/atlas.npz') as data:
        loc = data['axis'][::96]
    p = np.concatenate([np.load(root/'optical/mesh'/f'f{i:03d}.npy') for i in range(167)])
    p = p[(p[:,3]<.028)&(p[:,6]>-.56)&(p[:,6]<.84)]
    tree = cKDTree(p[:,:3])
    rgba = p.view('u1')[:,36:40]
    h,w = 96,448
    def sample(eye):
        ids = np.asarray(tree.query_ball_point(eye,44.),'i4')
        values = np.zeros((h,w,4),'f')
        if len(ids)<8:
            return values.astype('u1')
        t = p[ids]
        r = t[:,:3]-eye
        z = np.sum(r*r,1)
        weights = np.maximum(0.,1-z/44**2)**2/(1+z/18**2)
        d = t[:,4:7]+r*t[:,3:4]
        d /= np.maximum(.01,np.linalg.norm(d,axis=1,keepdims=True))
        x = np.floor((np.arctan2(d[:,1],d[:,0])/(2*np.pi)+.5)*w).astype('i4')%w
        y = np.floor((d[:,2]+.56)*h/1.4).clip(0,h-1).astype('i4')
        c = rgba[ids,:3]
        # Use the global sky for bright neutral samples. Preserve the measured
        # colour of the horizon and sub-horizon terrain where support exists.
        val = np.column_stack([c,np.ones(len(c),'f')])*weights[:,None]
        for i in range(4):
            values[:,:,i] = np.bincount(y*w+x,val[:,i],minlength=h*w).reshape(h,w)
        padded = np.pad(values,((0,0),(32,32),(0,0)),mode='wrap')
        fine = cv2.GaussianBlur(padded,(7,7),1.2)
        broad = cv2.GaussianBlur(padded,(33,33),6.)
        extra = cv2.GaussianBlur(padded,(61,61),13.)
        sums = (fine+.15*broad+.035*extra)[:,32:-32]
        density = sums[:,:,3:4]
        rgb = sums[:,:,:3]/np.maximum(.000001,density)
        certainty = density/(density+.0035)
        bright = np.clip((rgb.min(2,keepdims=True)-180.)/52.,0.,1.)
        ceiling = np.clip((.82-(np.arange(h)+.5)*1.4/h+.56)/.3,0,1)
        alpha = certainty*(1.-bright)*ceiling[:,None,None]
        return np.rint(np.concatenate([rgb*alpha,alpha*255],2)).clip(0,255).astype('u1')
    with ThreadPoolExecutor(4) as pool:
        grid = np.stack(list(pool.map(sample,loc)))
    buf = gzip.compress(grid.tobytes(),compresslevel=2,mtime=0)
    sha = _emit(job/'export/tiles','horizon',buf)
    m['probes'] = dict(name='horizon',size=[w,h,len(loc)],points=loc.tolist(),sha=sha)
    (job/'work/atlas.json').write_text(json.dumps(m,separators=(',',':')))
    print(len(loc),len(p),len(buf),grid[:,:,:,3].mean(),flush=True)


def probe_blend(centers, eye):
    """The last neighbour has zero weight on entry and on exit."""
    d = np.sum((centers-eye)**2,1)
    ids = np.argsort(d,kind='stable')[:9]
    bound = min(90**2,max(1.,d[ids[8]]))
    take = ids[:8]
    w = np.maximum(0.,1.-d[take]/bound)**2/(1.+d[take]/24**2)
    return take,w/max(.1,w.sum())


def appearance(job):
    """Transfer learned floor radiance onto the one measured mesh.

    The atlas carries the fine markings. Estimate a smooth residual and three
    directional coefficients on a continuous 25 cm grid before paging it.
    """
    import cv2
    cv2.setNumThreads(1)
    root = job.parent/'inputs'
    m = json.loads((job/'work/atlas.json').read_text())
    with np.load(root/'visual/atlas.npz') as atlas:
        road,s = atlas['road'],atlas['s']
    ribbon = np.load(root/'optical/ribbon.npy','r')
    bins = 32
    sums = np.zeros((len(road)*bins,5),'d')
    for j in range(fit.COURSE_BLOCKS):
        with np.load(job.parent/'results'/f'{j:03d}-mip/field.npz') as d:
            x = d['x'][:d['counts'][0]]
        center = fit.block_center(j)
        idx = np.flatnonzero(abs(s-center)<51)
        i = np.arange(idx.min()*10,idx.max()*10,3)
        a = i//10
        edges = road[a]+(road[a+1]-road[a])*(i%10)[:,None,None]*.1
        n = int(np.median(np.linalg.norm(edges[:,1]-edges[:,0],axis=1))/.069)
        col = np.rint(np.linspace(0,383,n)).astype('i')
        colors = ribbon[i[:,None],col]
        iy,ix = np.nonzero(colors[:,:,3]>0)
        if len(iy)!=len(x):
            raise ValueError('ground sample correspondence')
        y = i[iy]
        ix_grid = ((y+5)//10)*bins+col[ix]//12
        delta = x[:,3:6]-colors[iy,ix,:3]/255.
        coef = np.column_stack([delta.mean(1),x[:,15:].reshape(-1,3,3).mean(1)])
        # A continuous compact window gives preference to the best observed fit.
        w = x[:,13]*np.maximum(0.,1.-((s[y//10]-center)/38.)**2)**2
        np.add.at(sums,ix_grid,np.column_stack([coef*w[:,None],w]))
        if j%30==0:
            print('ground',j,flush=True)
    data = sums.reshape(len(road),bins,5)
    sums = np.stack([cv2.GaussianBlur(p,(5,5),.88) for p in data.transpose(2,0,1)],2)
    field = sums[:,:,:4]/np.maximum(sums[:,:,4:],.01)
    field = np.rint(field*480+128).clip(0,255).astype('u1')
    pages = np.stack([field[np.clip(np.arange(-1,194)+r['start'],0,len(road)-1)] for r in m['roads']])
    packed = gzip.compress(pages.tobytes(),compresslevel=4,mtime=0)
    sha = _emit(job/'export/tiles','pavement',packed)
    m['appearance'] = dict(name='pavement',size=[bins,195,len(pages)],sha=sha)
    (job/'work/atlas.json').write_text(json.dumps(m,separators=(',',':')))
    print(len(packed),np.percentile(field,[1,50,99],axis=(0,1)))


def detail(job):
    """Keep the joint distant field. Retain separate visibility support for
    overlapping near-field observations, using calibrated acquisition positions.
    Each primitive is transformed to world space once. No camera path is used
    at render time to select an owner.
    """
    path = job/'work/atlas.json'
    m = json.loads(path.read_text())
    gain = np.asarray(json.loads((job/'work/balance.json').read_text())['offset'])
    with np.load(job.parent/'inputs/visual/atlas.npz') as atlas:
        pose = atlas['poses'][:,:3]
    def bake(j):
        with np.load(job.parent/'results'/f'{j:03d}-mip/field.npz') as src:
            anchors = pose[src['idx']]
            n = src['counts']
            x = src['x'][n[0]:n.sum()]
            x[:,:3] += src['origin']
        x[:,3:6] = (x[:,3:6]+gain[j]*.4).clip(0,1)
        raw = fit.pack_mip(x)
        buf = gzip.compress(raw.tobytes(),compresslevel=1,mtime=0)
        name = f'n{j:03d}'
        sha = _emit(job/'export/tiles',name,buf)
        if j%20==0:
            print('near',j,len(raw),flush=True)
        return dict(name=name,n=len(raw),level=0,sha=sha,**_bounds(anchors)),anchors[::2].tolist()
    with ThreadPoolExecutor(4) as pool:
        rows,positions = zip(*pool.map(bake,range(fit.COURSE_BLOCKS)))
    m['fields'] = list(rows)+[r for r in m['fields'] if r['level']!=0]
    m['anchors'] = positions
    m['counts'][0] = sum(r['n'] for r in rows)
    print('sizes',m['counts'],sum(r['n'] for r in m['fields']))
    path.write_text(json.dumps(m,separators=(',',':')))


def visibility(centers, eye):
    """Weights over acquisition support in 3D, independent of navigation history."""
    if not len(centers):
        raise ValueError('no supported near observations')
    d = np.min(np.sum((centers-eye)**2,2),axis=1)
    w = np.maximum(0.,1-d/20**2)**2/(1+d/6**2)**2
    return w/max(.0001,w.sum())


def boundary_checks(checks, stations):
    cuts = np.searchsorted(stations,np.arange(1,fit.COURSE_BLOCKS)*fit.COURSE_STRIDE)
    expected = np.column_stack([np.repeat(cuts,2),np.tile([-1,1],len(cuts))])
    if (checks.shape!=(len(expected),4) or len(np.unique(cuts))!=len(cuts)
            or cuts[-1]>=len(stations) or not np.array_equal(checks[:,:2],expected)
            or np.any(checks[:,2:]!=0)):
        raise ValueError('missing or inconsistent cache crossing')
    return np.column_stack([cuts, stations[cuts],checks[:,2].reshape(-1,2).max(1)])


def evaluate(job, observations, drive):
    """Score the same compressed geometry used in the interactive viewer.

    Compare like motions after removing pure rotation at equal output size.
    This residual still includes real translation, exposure and occlusions.
    """
    import cv2
    cv2.setNumThreads(1)
    ref = _pose_data(job)
    out = job/'metrics'
    out.mkdir(exist_ok=True)
    with np.load(job.parent/'native/samples.npz') as baseline:
        photos = {k:baseline[k] for k in ('truth','idx','s','ids')}
    with np.load(observations/'observations.npz') as obs:
        np.testing.assert_array_equal(photos['ids'],obs['ids'])
        np.testing.assert_allclose(photos['s'],obs['s'],atol=.001)
        photos['images'] = obs['rgb'][:,None]
    if photos['images'].shape!=(192,1,192,320,3):
        raise ValueError('missing reference photos')
    quality = np.array([fit.scores(a,b) for a,b in zip(photos['images'][:,0],photos['truth'])])
    np.savez(out/'samples.npz',scores=quality[:,None],**photos)
    print('photos',quality.mean(0),flush=True)
    old = np.load(job.parent/'native/mip.npy','r')
    s,axes = ref['s'],ref['rot']
    errors = np.zeros((len(s),2))
    checks,ms = [],[]
    mask = np.zeros((150,240),bool)
    for start in range(0,len(s),100):
        with np.load(drive/f'{start:05d}.npz') as data:
            rgb = data['sample']
            if rgb.shape!=(min(100,len(s)-start),150,240,3) or len(data['ms'])!=len(rgb):
                raise ValueError('incomplete drive')
            checks.append(data['checks'])
            ms.extend(data['ms'])
        for k,after in enumerate(rgb,start):
            images = [cv2.resize(old[k],(240,150),interpolation=cv2.INTER_AREA),after]
            if k:
                for col in range(2):
                    errors[k,col] = fit._turn_error(last[col],images[col],axes[k-1],axes[k],mask)[0]
            last = images
    checks = np.concatenate(checks)
    seams = boundary_checks(checks,s)
    ms = np.array(ms)
    if not np.isfinite(ms).all() or min(ms)<=0:
        raise ValueError('invalid render time')
    np.savez(out/'timing.npz',s=s,time=ref['time'],timing=ms[:,None,None],seams=seams,
             checks=checks,upper=errors)
    describe = lambda x:np.percentile(x,[50,95,99,100],axis=0).tolist()
    report = dict(frames=len(ms),checks=len(checks),worst=float(checks[:,3].max()),
                  photo_mean=quality.mean(0).tolist(),ms=describe(ms),
                  upper_all=describe(errors[1:]),upper_cuts=describe(errors[seams[:,0].astype(int)]))
    (out/'results.json').write_text(json.dumps(report,indent=2))
    fit.course_page(out,job/'export/index.html')
    print(report,flush=True)
    return report


def offset_checks(job, out):
    """Repeat off-route cameras with different yaw and opposite page histories."""
    meta = _pose_data(job)
    cuts = np.searchsorted(meta['s'],np.arange(1,fit.COURSE_BLOCKS)*fit.COURSE_STRIDE)
    a = World(job)
    try:
        a.preload()
        rows = []
        for j,i in enumerate(cuts):
            base,rot = meta['eye'][i],meta['rot'][i]
            eye = base+(-1)**j*.8*rot[0]-.16*rot[1]
            angle = np.deg2rad(9*(-1)**(j//2))
            c,s = np.cos(angle),np.sin(angle)
            view = np.array([[c,0,-s],[0,1,0],[s,0,c]])@rot
            ref = a.render(base,rot)
            a._activate(eye-9.*view[2])
            off = a.render(eye,view)
            a._activate(eye+9.*view[2])
            repeat = a.render(eye,view)
            rows.append([i,abs(ref.astype('i2')-off).mean(),abs(repeat.astype('i2')-off).max()])
            if j%40==0:
                print('off-route',j,rows[-1],flush=True)
        rows = np.array(rows)
        np.savez(out,checks=rows)
        print('off-route',len(rows),rows[:,1].min(),rows[:,2].max(),flush=True)
        if rows[:,1].min()<=0 or rows[:,2].max()!=0:
            raise ValueError('nonresponsive or cache-dependent offset pose')
    finally:
        a.close()


def retained_appearance(job):
    """Keep measured road geometry and the learned view-dependent radiance.

    Ground samples are constrained to the surveyed ribbon during fitting.
    Unknown-range sky lobes are appearance only. They never enter the measured
    road, the depth buffer, the vehicle dynamics or the LiDAR map.
    """
    work = job/'work'
    manifest = work/'atlas.json'
    spec = json.loads(manifest.read_text())
    base = [row for row in spec['fields'] if row['level']<4]
    def layer(j):
        d = job.parent/'results'/f'{j:03d}-mip'
        with np.load(d/'field.npz') as f:
            x,n,origin = f['x'],f['counts'],f['origin']
        rows = []
        for prefix,level,group in [('g',4,x[:n[0]]),('b',5,x[n.sum():])]:
            group[:,:3] += origin
            row = _export_field(job/'export/tiles',f'{prefix}{j:03d}',group,level)
            if row is None:
                raise ValueError('unsupported appearance page')
            row.update(lo=base[j]['lo'],hi=base[j]['hi'])
            rows.append(row)
        if j%20==0:
            print('appearance',j,flush=True)
        return rows
    with ThreadPoolExecutor(4) as pool:
        ground, distant = zip(*pool.map(layer,range(fit.COURSE_BLOCKS)))
    spec['fields'] = base+list(ground)+list(distant)
    spec['ranges'] = spec['ranges'][:4]+[[0,0,27,44],[0,0,1070,1180]]
    spec['appearanceCounts'] = [sum(r['n'] for r in group) for group in (ground,distant)]
    print('appearance counts',spec['appearanceCounts'],flush=True)
    tmp = manifest.with_suffix('.part')
    tmp.write_text(json.dumps(spec,separators=(',',':')))
    tmp.replace(manifest)


def native_pages(scene, output, models, blocks, survey, balance, held_ids, *, layers=(0,4,5)):
    """Repack high-resolution Mip fits in the continuous world's acquisition frame.

    Only the requested pages are written. The caller stages a separate copy
    of the base tiles. Partial bakes cannot pass course_browser's hash check.
    """
    blocks, layers = tuple(blocks), tuple(layers)
    if (scene.resolve()==output.resolve() or (output/'atlas.json').exists()
        or (output/'tiles').resolve()==(scene/'tiles').resolve()
        or not blocks or len(set(blocks))!=len(blocks)
        or any(type(j)!=int or not 0<=j<fit.COURSE_BLOCKS for j in blocks)
        or not layers or any(type(k)!=int or k not in (0,4,5) for k in layers)):
        raise ValueError('invalid native bake or attempt to overwrite a scene')
    m = json.loads((scene/'atlas.json').read_text())
    fit._validate_world(m)
    by_name = {row['name']:row for row in m['fields']}
    offsets = np.asarray(json.loads(balance.read_text())['offset'])
    with np.load(survey) as g:
        camera = g['poses'][:,:3]
        identities = g['row'][:,[0,5]]
    held = np.asarray(held_ids)
    if (held.ndim!=2 or held.shape[1]!=2 or len(held)==0 or held.dtype.kind not in 'iu'
        or identities.dtype.kind not in 'iu' or camera.shape!=(len(identities),3)
        or offsets.shape!=(fit.COURSE_BLOCKS,3) or not np.isfinite(offsets).all()):
        raise ValueError('invalid survey, holdout or exposure metadata')
    if set(map(tuple,held)).intersection(map(tuple,identities)):
        raise ValueError('evaluation camera included in training')
    def write(j):
        with np.load(models/f'{j:03d}-native.npz') as f:
            ids, x, n, origin = f['idx'], f['x'], f['counts'], f['origin']
        if (ids.ndim!=1 or ids.dtype.kind not in 'iu' or len(np.unique(ids))!=len(ids)
            or np.any(ids<0) or np.any(ids>=len(camera))
            or not np.array_equal(camera[ids[::2]],m['anchors'][j])
            or n.shape!=(3,) or n.dtype.kind not in 'iu' or min(n)<=0
            or x.ndim!=2 or x.shape[1]!=24 or n.sum()>=len(x)
            or origin.shape!=(3,) or not np.isfinite(origin).all() or not np.isfinite(x).all()
            or np.min(x[:,6:9])<=0):
            raise ValueError(f'incompatible native field {j}')
        x[:,:3] += origin
        near = x[n[0]:n.sum()]
        near[:,3:6] = (near[:,3:6]+offsets[j]*.4).clip(0,1)
        for prefix,level,group in [('n',0,near),('g',4,x[:n[0]]),('b',5,x[n.sum():])]:
            if level not in layers:
                continue
            name = f'{prefix}{j:03d}'
            rec = _export_field(output/'tiles',name,group,level)
            if rec is None:
                raise ValueError('empty native page')
            # Bounds refer to observing cameras, not the rendered points.
            by_name[name].update(n=rec['n'],sha=rec['sha'])
        print('native',j,len(x),flush=True)
    with ThreadPoolExecutor(3) as pool:
        list(pool.map(write,blocks))
    m['counts'][0] = sum(r['n'] for r in m['fields'] if r['level']==0)
    m['appearanceCounts'] = [sum(r['n'] for r in m['fields'] if r['level']==k) for k in (4,5)]
    fit._validate_world(m)
    tmp = output/'atlas.part'
    tmp.write_text(json.dumps(m,separators=(',',':'),allow_nan=False))
    tmp.replace(output/'atlas.json')


def acquisition_axis(samples, eye):
    """Sign-free horizontal tangent of the acquisition corridor.

    A second angular moment avoids choosing a travel direction. The magnitude
    is confidence, zero for a symmetric junction or unsupported location.
    Camera pose and survey samples suffice without a route lookup.
    """
    delta = samples-eye
    ids = (abs(delta[:,0])<22)&(abs(delta[:,1])<22)&(abs(delta[:,2])<22)
    x,y,z = delta[ids].T
    r = x*x+y*y+z*z
    w = np.maximum(0.,1.-r/484.)**3/(1.+r/36.)
    cx,cy = np.dot(w,x)/max(1.e-12,w.sum()),np.dot(w,y)/max(1.e-12,w.sum())
    x,y = x-cx,y-cy
    return np.array([np.dot(w,x*x-y*y),np.dot(w,2*x*y)])/(1.e-8+np.dot(w,x*x+y*y))


def detail_manifest(source, details, foliage, extra, support_filter):
    """Assemble validated Mip research pages without changing the motion or map inputs."""
    m=json.loads((source/'atlas.json').read_text())
    fit._validate_world(m)
    fields=m['fields']
    seen={r['name'] for r in fields}
    if len(seen)!=len(fields):
        raise ValueError('duplicate source page')
    if details is not None:
        for i in range(fit.COURSE_BLOCKS):
            before=fields[i]
            rec=json.loads((details/'records'/(before['name']+'.json')).read_text())
            after=rec['field']
            if (rec['source']!=before['sha'] or rec['splits']<0 or rec['splits']>before['n']//6 or
                dict(before,n=before['n']+rec['splits'],sha=after['sha'])!=after):
                raise ValueError('wrong source or changed detail support')
            fields[i]=after
        m['counts'][0]=sum(x['n'] for x in fields if x['level']==0)
    if foliage is not None:
        updates=json.loads((foliage/'fields.json').read_text())
        by_name={r['name']:r for r in updates}
        wanted={r['name'] for r in fields if r['level'] in (1,2)}
        if set(by_name)!=wanted or len(by_name)!=len(updates):
            raise ValueError('incomplete multi-view colour set')
        for i,old in enumerate(fields):
            if old['name'] in by_name:
                new=by_name[old['name']]
                if dict(old,sha=new['sha'])!=new:
                    raise ValueError('changed shared geometry support')
                fields[i]=new
    base={x['name']:x for x in json.loads((source/'atlas.json').read_text())['fields']}
    for group in extra:
        layer=json.loads((group/'atlas.json').read_text())
        fit._validate_world(layer)
        if {x['name']:x for x in layer['fields'] if x['name'] in base}!=base:
            raise ValueError('incompatible distant layer')
        additions=[x for x in layer['fields'] if x['name'] not in base]
        if not additions or any(x['level']!=3 or x['name'] in seen for x in additions):
            raise ValueError('invalid range layer')
        seen.update(x['name'] for x in additions)
        i=next(i for i,r in enumerate(fields) if r['level']==4)
        fields[i:i]=additions
        if len(seen)!=len(fields):
            raise ValueError('duplicate range key')
    m['supportFilter']=list(support_filter)
    fit._validate_world(m)
    return m


def paired_route_blocks(route, frozen, trial):
    """Compare equal native thumbnails before video compression, preserving batch boundaries."""
    n=len(route['s'])
    zero=np.zeros((150,240),bool)
    previous=None
    for start in range(0,n,100):
        filename=f'{start:05d}.npz'
        count=min(100,n-start)
        with np.load(frozen/filename) as old, np.load(trial/filename) as new:
            images=old['sample'],new['sample']
            elapsed=new['ms']
            frames=np.arange(start,start+count)
            if (not np.array_equal(new['frame'],frames)
                    or any(x.dtype!=np.uint8 or x.shape!=(count,150,240,3) for x in images)
                    or elapsed.shape!=(count,) or not np.isfinite(elapsed).all() or min(elapsed)<=0):
                raise ValueError('incomplete motion pair')
            for k in ('eye','rot','s'):
                if not np.array_equal(new[k],route[k][frames]):
                    raise ValueError('different camera route')
            checks=new['checks']
        residual=np.zeros((count,2))
        for j,i in enumerate(frames):
            current=[x[j] for x in images]
            if i:
                for k in range(2):
                    residual[j,k]=fit._turn_error(previous[k],current[k],
                                                  route['rot'][i-1],route['rot'][i],zero)[0]
            previous=current
        if not np.isfinite(residual).all():
            raise ValueError('invalid movement residual')
        yield start,residual,elapsed,checks


def paired_route(poses, frozen, trial, offsets, out):
    """A complete 10 Hz course, 221 double cache rebuilds and 221 free-camera probes."""
    from .pix_fit_detail import _gallery_route
    route=_gallery_route(poses)
    blocks=list(paired_route_blocks(route,frozen,trial))
    stations=route['s']
    residual,ms,checks=[np.concatenate([b[i] for b in blocks]) for i in (1,2,3)]
    seams=boundary_checks(checks,stations)
    cuts=seams[:,0].astype(int)
    with np.load(offsets) as data:
        probes=data['checks']
    if (probes.shape!=(len(cuts),3) or not np.isfinite(probes).all()
            or not np.array_equal(cuts,probes[:,0]) or min(probes[:,1])<=0 or np.any(probes[:,2]!=0)):
        raise ValueError('missing or cache-dependent off-route camera')
    def describe(x):
        return np.percentile(x,[50,95,99,100],axis=0).tolist()
    pieces=[]
    for j in range(fit.COURSE_BLOCKS):
        take=np.flatnonzero(fit.course_mask(stations,j,0.))
        take=take[take>0]
        if not len(take):
            raise ValueError('empty section')
        a,b=np.percentile(residual[take],95,axis=0)
        pieces.append([j,round(float(stations[take[0]]),3),len(take),float(a),float(b),float(b-a)])
    out.mkdir(exist_ok=True,parents=True)
    np.savez(out/'motion.npz',s=stations,upper=residual,ms=ms,checks=checks,offsets=probes)
    report=dict(frames=len(residual),pairs=len(residual)-1,cuts=len(cuts),switches=len(checks),
                off_route=len(probes),max_change=float(probes[:,2].max()),
                render_ms=describe(ms),upper_all=describe(residual[1:]),upper_cuts=describe(residual[cuts]),
                improved=sum(row[-1]<0 for row in pieces),worse=sum(row[-1]>0 for row in pieces),
                worst=max(pieces,key=lambda r:r[-1]),sections=pieces)
    (out/'motion.json').write_text(json.dumps(report,indent=2,allow_nan=False))
    return report
