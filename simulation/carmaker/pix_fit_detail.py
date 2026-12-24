"""Offline texture priors and paired detail evaluation. No dependency at scene load."""
import ctypes as C
import hashlib
import zipfile

import numpy as np


WEIGHTS = '8dc7edb9ac80ccdc30c3a5dca6616509367f05fbc184ad95b731f05bece96292'


def parameters(path):
    """Read only known fp32 buffers from the authors' general-x4v3 archive. No pickle."""
    # https://github.com/xinntao/Real-ESRGAN/releases/tag/v0.2.5.0
    if hashlib.sha256(path.read_bytes()).hexdigest()!=WEIGHTS:
        raise ValueError('unexpected Real-ESRGAN checkpoint')
    with zipfile.ZipFile(path) as z:
        def read(i):
            return np.frombuffer(z.read('archive/data/'+str(i)), '<f4').copy()
        for i in range(34):
            n = 48 if i==33 else 64
            k = 3 if i==0 else 64
            yield (read(i*3).reshape(n, k, 3, 3), read(i*3+1).reshape(n),
                   read(i*3+2).reshape(1, 64, 1, 1) if i<33 else None)


def build_engine(weights, path, height=420, width=576):
    """Pool the 4x residual into 2x before transfer, with the same pixel layout as PixelShuffle."""
    import tensorrt as trt
    log = trt.Logger(trt.Logger.WARNING)
    builder = trt.Builder(log)
    config = builder.create_builder_config()
    config.set_flag(trt.BuilderFlag.FP16)
    config.set_memory_pool_limit(trt.MemoryPoolType.WORKSPACE, 512*1024**2)
    config.builder_optimization_level = 1
    net = builder.create_network(0)
    t = net.add_input('image', trt.float32, (1, 3, height, width))
    params = list(parameters(weights))
    for kernel, bias, slopes in params:
        if slopes is None:
            kernel = kernel.reshape(3, 2, 2, 2, 2, 64, 3, 3).mean((2, 4)).reshape(12, 64, 3, 3)
            bias = bias.reshape(3, 2, 2, 2, 2).mean((2, 4)).reshape(12)
        conv = net.add_convolution_nd(t, len(bias), (3, 3), kernel, bias)
        conv.padding_nd = (1, 1)
        t = conv.get_output(0)
        if slopes is not None:
            s = net.add_constant(slopes.shape, slopes).get_output(0)
            t = net.add_parametric_relu(t, s).get_output(0)
    t.name = 'residual'
    net.mark_output(t)
    blob = builder.build_serialized_network(net, config)
    if blob is None:
        raise RuntimeError('TensorRT engine build')
    tmp = path.with_suffix('.tmp')
    tmp.write_bytes(bytes(blob))
    tmp.replace(path)


class Detail:
    def __init__(self, path):
        import tensorrt as trt
        self.log = trt.Logger(trt.Logger.WARNING)
        self.runtime = trt.Runtime(self.log)
        self.engine = self.runtime.deserialize_cuda_engine(path.read_bytes())
        self.ctx = self.engine.create_execution_context()
        self.shape = tuple(self.engine.get_tensor_shape('image'))[1:]
        self.output = np.empty(tuple(self.engine.get_tensor_shape('residual')), 'f')
        self.lib = C.CDLL('libcudart.so.12')
        self.ptr = {}
        self.stream = C.c_void_p()
        try:
            self.check(self.lib.cudaStreamCreate(C.byref(self.stream)))
            for name, size in [('image', int(np.prod(self.shape))*4), ('residual', self.output.nbytes)]:
                ptr = C.c_void_p()
                self.check(self.lib.cudaMalloc(C.byref(ptr), C.c_size_t(size)))
                self.ptr[name] = ptr
                if not self.ctx.set_tensor_address(name, ptr.value):
                    raise RuntimeError('TensorRT binding')
        except Exception:
            self.__exit__()
            raise

    @staticmethod
    def check(status):
        if status:
            raise RuntimeError('CUDA error %s'%status)

    def __call__(self, rgb):
        if rgb.shape!=self.shape or rgb.dtype!=np.uint8:
            raise ValueError('expected RGB CHW')
        arr = np.ascontiguousarray(rgb, 'f')/255.
        self.check(self.lib.cudaMemcpyAsync(self.ptr['image'], C.c_void_p(arr.ctypes.data),
                                            C.c_size_t(arr.nbytes), 1, self.stream))
        if not self.ctx.execute_async_v3(self.stream.value):
            raise RuntimeError('TensorRT execution')
        out = self.output
        self.check(self.lib.cudaMemcpyAsync(C.c_void_p(out.ctypes.data), self.ptr['residual'],
                                            C.c_size_t(out.nbytes), 2, self.stream))
        self.check(self.lib.cudaStreamSynchronize(self.stream))
        _, h, w = self.shape
        a = out.reshape(3, 2, 2, h, w)+arr[:, None, None, :, :]
        if not np.isfinite(a).all():
            raise ArithmeticError('neural texture')
        return a.transpose(3, 1, 4, 2, 0).reshape(h*2, w*2, 3)*255.

    def __enter__(self):
        return self

    def __exit__(self, *_):
        for p in self.ptr.values():
            self.lib.cudaFree(p)
        self.ptr.clear()
        if self.stream.value:
            self.lib.cudaStreamDestroy(self.stream)
            self.stream = C.c_void_p()


def _sensor_pixels(p, u, v):
    """Lens model in the 2048 x 1536 JPEG pixel grid (full scale, one resampling)."""
    r2 = u*u+v*v
    g = np.ones_like(u)
    for _ in range(5):
        z = r2*g*g
        g -= (g-1-z*(p[15]+p[16]*z))/np.maximum(.15, 1-2*r2*g*(p[15]+2*z*p[16]))
    return u*g*(4*p[12])+4*p[13]+1.5, v*g*(4*p[12])+4*p[14]+1.5


def _range(lib_root, source, p, w, h):
    """Common depth proxy from the frozen field, shared even by the single-colour control."""
    from simulation.carmaker.pix_fit import Tile, camera
    x = source['x'].copy()
    cam = camera(p[:3]-source['origin'], p[3:12].reshape(3, 3), w, h)
    cam[35:38] = 0.
    view = cam[:16].reshape(4, 4).T
    inv = 1/np.maximum(1., x[:, :3]@view[2, :3]+view[2, 3])
    x[:, 3] = inv
    x[:, 4] = inv*inv
    x[:, 5] = 1
    x[:, 15:] = 0
    with Tile(lib_root, 'mip', x, w, h) as tile:
        a, b, weight = tile.step(cam, floating=True).transpose(2, 0, 1)
    mean = a/np.maximum(.01, weight)
    scatter = b/np.maximum(.01, weight)-mean*mean
    depth = 1/np.maximum(mean, .001)
    return depth, (weight>.8)&(depth>1.4)&(depth<45.)&(scatter<.035*mean*mean)


def _photometric(p, rays, dist, pose, image):
    import cv2
    r = pose[3:12].reshape(3, 3).astype('f')
    basis = r@p[3:12].reshape(3, 3).astype('f').T
    b = r@(p[:3]-pose[:3]).astype('f')
    x, y = rays
    def component(k):
        return (x*basis[k, 0]+y*basis[k, 1]+basis[k, 2])*dist+b[k]
    z = component(2)
    inv = 1/np.maximum(1., z)
    u, v = _sensor_pixels(pose, component(0)*inv, component(1)*inv)
    valid = (z>1.)&(u>10.)&(v>10.)&(u<2037)&(v<1525)
    # Equal area on the hypothesized surface projects to more pixels at higher density.
    ux = cv2.Sobel(u, cv2.CV_32F, 1, 0, scale=.125)
    uy = cv2.Sobel(u, cv2.CV_32F, 0, 1, scale=.125)
    vx = cv2.Sobel(v, cv2.CV_32F, 1, 0, scale=.125)
    vy = cv2.Sobel(v, cv2.CV_32F, 0, 1, scale=.125)
    density = np.sqrt((ux*vy-uy*vx).clip(0., 9.))
    color = cv2.remap(image, u, v, cv2.INTER_LINEAR)
    return color, density, valid & (density>.45)&(density<2.8)


def _common_metrics(photos, real, mask):
    import cv2
    def bands(p):
        grey = cv2.cvtColor(p, cv2.COLOR_RGB2GRAY).astype('f')
        high = grey-cv2.GaussianBlur(grey, (15, 15), 2.5)
        return high[mask]
    target = bands(real)
    result = []
    for photo in photos:
        detail = bands(photo)
        correlation = np.mean(detail*target)/max(.0001, np.sqrt(np.mean(detail**2)*np.mean(target**2)))
        error = np.abs(photo[mask].astype('f')-real[mask]).mean()
        result.append([float(error), float(correlation), float(np.abs(target-detail).mean())])
    return result


def _fuse(views, valid):
    """Use only training colours. Test pixels are unavailable for alignment, selection and blending."""
    import cv2
    base, first, ok = views[0]
    lum = cv2.cvtColor(base, cv2.COLOR_RGB2GRAY).astype('f')
    accum = base.astype('f')
    total = np.ones_like(lum)
    extra = np.zeros_like(lum)
    votes = np.zeros_like(lum)
    closer = np.zeros_like(lum, bool)
    chosen = np.zeros_like(lum, 'u1')
    best = first.copy()
    candidate = base.copy()
    for i, (photo, scale, inside) in enumerate(views[1:], start=1):
        grey = cv2.cvtColor(photo, cv2.COLOR_RGB2GRAY).astype('f')
        d = grey-lum
        consistent = cv2.GaussianBlur(np.abs(d), (13, 13), 2.2)
        support = inside & (consistent<25)
        score = scale/(1+(consistent/28)**2)
        mask = support & (score>best)
        best[mask], chosen[mask] = score[mask], i
        candidate[mask] = photo[mask]
        votes += support
        closer |= support & (scale>first*1.2)
        # Adopt a robust mean with a cap on exposure mismatch and displacement.
        confidence = (support*np.minimum(scale/np.maximum(first, .1), 1.6)**2/
                      (1+(consistent/13)**2+(np.abs(d)/20)**2))
        accum += photo*confidence[:, :, None]
        total += confidence
        extra += inside
    mean = np.rint(accum/total[:, :, None]).astype('u1')
    mask = cv2.erode((valid & ok & (extra>=2)).astype('u1'), np.ones((11, 11), 'u1'))>0
    return np.stack([base, candidate, mean]), mask, closer, chosen, votes


def view_trial(lib_root, work, visual, inventory, stereo, blocks):
    """Natural repeat-view benchmark at the source angular resolution. No synthetic degradation."""
    from contextlib import closing
    import csv
    import cv2
    import json
    from simulation.carmaker.pix_cloud import database
    from simulation.carmaker.pix_fit import course_mask
    cv2.setNumThreads(1)
    folder = work/'hd/repeat'
    folder.mkdir(exist_ok=True)
    atlas = np.load(visual/'atlas.npz')
    poses, row = atlas['poses'], atlas['row']
    refs = np.load(work/'hd/check.npz')
    excluded = set(refs['hashes'])
    hashes = {}
    for tag in ['uphill', 'downhill']:
        with (inventory/f'{tag}.csv').open() as table:
            hashes[tag] = {int(r['id']):r['jpeg_sha1'] for r in csv.DictReader(table)}
    w, h = 1536, 920
    y, x = np.indices((h, w), dtype='f')
    focal = w/(2*np.tan(np.deg2rad(39.)))
    x, y = (x-(w-1)*.5)/focal, (y-(h-1)*.5)/focal
    for j in blocks:
        model = dict(np.load(work/'hd/models'/f'{j:03d}-native.npz'))
        cache = {}
        for r in np.flatnonzero(course_mask(refs['s'], j, 0.)):
            path = folder/f'{r:02d}.npz'
            if path.exists():
                continue
            ch, ix = refs['ids'][r]
            pose = refs['poses'][r]
            ids = model['idx']
            ids = ids[row[ids, 0]==ch]
            ids = ids[np.argsort(abs(row[ids, 5]-ix), kind='stable')[:6]]
            if len(ids)!=6 or np.any(row[ids, 5]==ix):
                raise ValueError('invalid repeat views')
            tag = ['uphill','downhill'][ch//2]
            with closing(database(tag)) as db:
                for i in ids:
                    if i in cache:
                        continue
                    seq = int(row[i, 2])
                    topic, blob = db.execute('select topic_id,data from messages where id=?',
                                             (seq,)).fetchone()
                    key = hashlib.sha1(blob[48:]).hexdigest()
                    if key in excluded or hashes[tag][seq]!=key or topic!=14-ch%2:
                        raise ValueError('unexpected repeat donor')
                    photo = cv2.imdecode(np.frombuffer(blob[48:], 'u1'), cv2.IMREAD_COLOR)
                    if photo.shape!=(1536, 2048, 3):
                        raise ValueError('invalid raw donor')
                    cache[i] = photo[:, :, ::-1].copy()
            depth, valid = _range(lib_root, model, pose, w, h)
            views = [_photometric(pose, (x, y), depth, poses[i], cache[i]) for i in ids]
            pred, mask, closer, chosen, support = _fuse(views, valid)
            del views
            # The reference is decoded after the two reconstructions are complete.
            key = refs['hashes'][r]
            filename = stereo/'rgb'/(key+'.jpg')
            if hashlib.sha1(filename.read_bytes()).hexdigest()!=key:
                raise ValueError('invalid test capture')
            image = cv2.imread(str(filename))
            truth = cv2.remap(image, *_sensor_pixels(pose, x, y), cv2.INTER_LINEAR)[:, :, ::-1].copy()
            metrics = _common_metrics(pred, truth, mask) if mask.sum()>1024 else None
            more = mask&closer
            near = _common_metrics(pred, truth, more) if more.sum()>1024 else None
            info = dict(index=int(r), j=int(j), id=[int(ch), int(ix)], n=int(mask.sum()),
                        available=int(more.sum()), adjusted=int(((chosen>0)&mask).sum()),
                        scores=metrics, closer=near)
            np.savez(path, ids=ids, mask=mask, closer=closer, truth=truth, predictions=pred,
                     chosen=chosen, support=support.astype('u1'), info=json.dumps(info))
            print('repeat', r, j, info['n'], info['available'],
                  np.round(metrics, 3).tolist() if metrics else 'insufficient support', flush=True)



def _bracket(left, right, fraction):
    """Offline residual registration between reprojected exposures. No test image or rendered video."""
    import cv2
    a, _, visible = left
    b, _, other = right
    if not 0<fraction<1:
        raise ValueError('expected a bracket')
    h, w = visible.shape
    l, r = [cv2.resize(cv2.cvtColor(p, cv2.COLOR_RGB2GRAY), (w//2, h//2),
                       interpolation=cv2.INTER_AREA) for p in (a, b)]
    def flow(u, v):
        z = cv2.calcOpticalFlowFarneback(u, v, None, .5, 3, 15, 4, 5, 1.1, 0)
        return 2*cv2.resize(z, (w, h), interpolation=cv2.INTER_LINEAR)
    forward, back = flow(l, r), flow(r, l)
    y, x = np.indices((h, w), dtype='f')
    delta = (forward-back)*.5
    du, dv = delta.transpose(2, 0, 1)
    def sample(image, k):
        return cv2.remap(image, x+k*du, y+k*dv, cv2.INTER_LINEAR)
    # Check the two displacements at the estimated correspondences, not at the held-out pixels.
    error = np.linalg.norm(sample(forward, -fraction)+sample(back, 1.-fraction), axis=2)
    first, second = sample(a, -fraction), sample(b, 1.-fraction)
    gap = np.abs(first.astype('f')-second).mean(2)
    confidence = cv2.erode((visible&other).astype('u1'), np.ones((13, 13), 'u1')).astype('f')
    confidence *= np.clip((3.-error)/2., 0., 1.)*np.clip((24.-np.hypot(du,dv))/10., 0., 1.)
    confidence *= np.clip((50.-cv2.GaussianBlur(gap,(11,11),2.))/32., 0., 1.)
    alpha = confidence[:, :, None]
    registered = a+(first.astype('f')-a)*alpha
    combined = registered+(second.astype('f')-first)*(fraction*alpha)
    return np.rint(registered).astype('u1'), np.rint(combined).astype('u1'), confidence


def bracket_trial(lib_root, work, visual, blocks):
    """Same geometric support as view_trial, with ablations of alignment and colour fusion."""
    from contextlib import closing
    import hashlib as hashmod
    import cv2
    import json
    import time
    from simulation.carmaker.pix_cloud import database
    from simulation.carmaker.pix_fit import course_mask
    cv2.setNumThreads(1)
    hd = work/'hd'
    dest = hd/'registered'
    dest.mkdir(exist_ok=True)
    atlas = np.load(visual/'atlas.npz')
    poses, row = atlas['poses'], atlas['row']
    refs = np.load(hd/'check.npz')
    h, w = 920, 1536
    y, x = np.indices((h, w), dtype='f')
    focal = w/(2*np.tan(np.deg2rad(39.)))
    x, y = (x-(w-1)*.5)/focal, (y-(h-1)*.5)/focal
    for j in blocks:
        model = dict(np.load(hd/'models'/f'{j:03d}-native.npz'))
        inp = np.load(hd/'input'/f'{j:03d}.npz')
        allowed = dict(zip(inp['idx'], inp['hashes']))
        if set(refs['hashes'])&set(allowed.values()):
            raise ValueError('overlap')
        for r in np.flatnonzero(course_mask(refs['s'], j, 0.)):
            src = hd/'repeat'/f'{r:02d}.npz'
            path = dest/f'{r:02d}.npz'
            if path.exists():
                continue
            for n in range(120):
                if src.is_file():
                    try:
                        record = np.load(src)
                        ids = record['ids']
                        break
                    except (ValueError,zipfile.BadZipFile):
                        pass
                time.sleep(3)
            else:
                raise FileNotFoundError(src)
            ch, ix = refs['ids'][r]
            offsets = row[ids, 5]-ix
            other = np.flatnonzero(offsets*offsets[0]<0)
            corrected = record['predictions'][0]
            both = corrected
            first, second = int(ids[0]), -1
            confidence = np.zeros((h,w), 'f')
            if len(other):
                second = int(ids[other[0]])
                delta = row[[first, second], 5]-ix
                t = -delta[0]/(delta[1]-delta[0])
                pair = []
                pose = refs['poses'][r]
                depth, _ = _range(lib_root, model, pose, w, h)
                with closing(database(['uphill','downhill'][ch//2])) as db:
                    for i in (first,second):
                        blob = db.execute('select data from messages where id=?',(int(row[i,2]),)).fetchone()[0]
                        if hashmod.sha1(blob[48:]).hexdigest()!=allowed[i]:
                            raise ValueError('unverified bracket')
                        pix = cv2.imdecode(np.frombuffer(blob[48:],'u1'), cv2.IMREAD_COLOR)
                        pair.append(_photometric(pose,(x,y),depth,poses[i],pix[:, :, ::-1].copy()))
                np.testing.assert_array_equal(pair[0][0], corrected)
                corrected, both, confidence = _bracket(*pair,t)
            # Read verification pixels only after both alternatives are fixed.
            ground, mask = record['truth'], record['mask']
            results = np.stack([corrected,both])
            metrics = _common_metrics(results, ground, mask) if mask.sum()>1024 else None
            info = dict(index=int(r), sources=[first,second], scores=metrics,
                        corrected=int(((confidence>.5)&mask).sum()))
            tmp = path.with_suffix('.tmp.npz')
            np.savez(tmp, predictions=results, confidence=np.rint(confidence*255).astype('u1'),
                     info=json.dumps(info))
            tmp.replace(path)
            print('paired', r, info, flush=True)



def repeat_page(work, directory):
    """Keep an inspectable, identical crop for each condition. Select it before decoding test colours."""
    import cv2
    import json
    cv2.setNumThreads(1)
    hd = work/'hd'
    target = directory/'images'
    gt = np.load(hd/'check.npz')
    bysite = {}
    results, examples = [], []
    from simulation.carmaker.pix_fit import CENTERS
    for r, s in enumerate(gt['s']):
        single = np.load(hd/'repeat'/f'{r:02d}.npz')
        reg = np.load(hd/'registered'/f'{r:02d}.npz')
        a, b = [json.loads(str(item['info'])) for item in (single,reg)]
        if a['index']!=r or b['index']!=r or a['id']!=gt['ids'][r].tolist():
            raise ValueError('unpaired real images')
        mask = single['mask']
        candidates = np.concatenate([single['predictions'],reg['predictions']])
        subset = [a['n'], b['corrected']]
        if mask.sum()!=subset[0]:
            raise ValueError('incorrect support count')
        # A well-covered rectangle, then texture strength in the single observation as a tie-breaker.
        gray = cv2.cvtColor(candidates[0], cv2.COLOR_RGB2GRAY).astype('f')
        energy = np.minimum(np.abs(gray-cv2.GaussianBlur(gray, (13, 13), 2.)), 15.)
        power = cv2.boxFilter(mask.astype('f')*(1+.06*energy), -1, (480,288))
        y,x = np.unravel_index(np.argmax(power[144:-144,240:-240]), power[144:-144,240:-240].shape)
        crop = np.s_[y:y+288, x:x+480]
        truth = single['truth']
        valid = a['scores'] is not None
        stats = a['scores']+b['scores'] if valid else []
        if valid:
            results.append(stats)
        tint = candidates[0].copy()
        tint[~mask] = np.rint(.35*tint[~mask]+[75,22,13]).astype('u1')
        files = []
        for k, pic in enumerate([*candidates,truth,tint]):
            out = target/f'r-{r}-{k}.png'
            img = cv2.resize(pic[crop], (960,576), interpolation=cv2.INTER_NEAREST)
            if not cv2.imwrite(str(out),img[:, :, ::-1],[cv2.IMWRITE_PNG_COMPRESSION, 2]):
                raise IOError(out)
            files.append('images/'+out.name)
        row = dict(s=float(s), index=int(r), id=a['id'], coverage=int(mask.sum()), used=subset[1],
                   pair=b['sources'], rect=[int(x),int(y),480,288], scores=stats,
                   fraction=float(mask.mean()), crop_fraction=float(mask[crop].mean()),files=files)
        site = int(min(CENTERS, key=lambda c: abs(s-c)))
        bysite.setdefault(site,[]).append(row)
        examples.append(row)
    values = np.array(results)
    if len(examples)!=62 or len(values)<1:
        raise ValueError('incomplete repeat-view analysis')
    better = np.stack([(values[:,:,0]<values[:,0:1,0]).sum(0),
                       (values[:,:,1]>values[:,0:1,1]).sum(0),
                       (values[:,:,2]<values[:,0:1,2]).sum(0)],axis=1)
    delta = values[:,4,1]-values[:,0,1]
    summary = dict(n=len(values), mean=values.mean(0).tolist(), better=better.tolist(),
                   delta_quantiles=np.percentile(delta, [0,25,50,75,100]).tolist(),
                   fraction=float(np.mean([v['fraction'] for v in examples])),
                   slots=sum(v['coverage'] for v in examples), corrected=sum(v['used'] for v in examples),
                   bracketed=sum(v['pair'][1]>=0 for v in examples))
    info = dict(summary=summary,
                sections=[dict(name=f'{s/1000:.3f} km　原片局部', frames=items) for s,items in bysite.items()])
    tmp = hd/'repeat.tmp.json'
    tmp.write_text(json.dumps(info, ensure_ascii=False, indent=2, allow_nan=False))
    tmp.replace(hd/'repeat.json')
    return summary



def scale_confidence(low, high, hits, threshold=1.1):
    """SplatSuRe eq. 5 and 7, with the documented threshold and temperature."""
    ratio = high/np.maximum(low, .0001)
    logit = ((ratio-threshold)/.05).clip(-50, 50)
    return np.where(hits<3, 0., 1./(1.+np.exp(-logit))).astype('f')


def coverage(lib_root, x, cameras):
    """Approximate contributing splats using visibility from the frozen field's inverse depth."""
    from scipy.spatial.transform import Rotation
    from simulation.carmaker.pix_fit import Tile
    n = len(x)
    lo = np.full(n, np.inf, 'f')
    high = np.zeros(n, 'f')
    index = np.full(n, -1, 'i')
    hits = np.zeros(n, 'i')
    # Covariance axes without pixel dilation or the Mip frequency floor.
    basis = Rotation.from_quat(x[:, [10, 11, 12, 9]]).as_matrix().astype('f')
    basis *= x[:, None, 6:9]
    xyz = x[:, :3].copy()
    for k, c in enumerate(cameras):
        view = c[:16].reshape(4, 4).T
        delta = xyz@view[:3,:3].T+view[:3,3]
        a,b,z = delta.T
        pick = np.flatnonzero((z>1.)&(abs(a)<z*.98)&(abs(b)<z*.714)&(x[:,13]>.02))
        # Render the reciprocal distance to eliminate surfaces hidden behind nearer layers.
        cam = c.copy()
        cam[35:38] = 0
        mask = x.copy()
        mask[:, 15:] = 0
        mask[:, 3] = 1/np.maximum(z,1.)
        mask[:, 4:6] = 1
        with Tile(lib_root, 'mip', mask, 576, 420) as tile:
            d = tile.step(cam, floating=True)
        u, v = (delta[pick,:2]/z[pick,None]).T
        iy, ix = (v*292.5+210).astype('i'), (u*292.5+288).astype('i')
        label = d[iy,ix]
        keep = (label[:,1]>.18)&(label[:,0]*z[pick] < label[:,1]*1.12)
        ids = pick[keep]
        axes = basis[ids]
        jx = view[0,:3]-u[keep,None]*view[2,:3]
        jy = view[1,:3]-v[keep,None]*view[2,:3]
        dx = np.einsum('ij,ijk->ik',jx,axes)
        dy = np.einsum('ij,ijk->ik',jy,axes)
        f2 = (585/z[ids])**2
        xx = f2*np.einsum('ij,ij->i',dx,dx)
        yy = f2*np.einsum('ij,ij->i',dy,dy)
        xy = f2*np.einsum('ij,ij->i',dx,dy)
        radius = 3*np.sqrt((xx+yy)*.5+np.sqrt(np.maximum(.1,((xx-yy)*.5)**2+xy*xy)))
        lo[ids] = np.minimum(lo[ids],radius)
        index[ids[radius>high[ids]]] = k
        high[ids] = np.maximum(high[ids],radius)
        hits[ids] += 1
    return dict(confidence=scale_confidence(lo,high,hits), index=index, high=high, low=lo, hits=hits)


def prior_weight(lib_root, x, cam, visibility, photo):
    """Render per-view selection. The virtual supplementary cameras have no observed maximum."""
    from simulation.carmaker.pix_fit import Tile
    mask = x.copy()
    mask[:,15:] = 0.
    mask[:,3] = visibility['confidence']
    mask[:,4] = visibility['index']==photo if photo>=0 else 0.
    mask[:,5] = 1.
    c = cam.copy()
    c[35:38] = 0
    with Tile(lib_root, 'mip', mask, 1152,840) as tile:
        out = tile.step(c, floating=True)
    return (1.-out[:,:,0]+out[:,:,1]).clip(0.,1.)


def _edges(cv, real, image):
    """Allow one native pixel of registration error, but penalize invented contours."""
    a, b = (cv.Canny(cv.GaussianBlur(x, (3, 3), .8), 40, 90, L2gradient=True)
            for x in (real, image))
    missed = np.count_nonzero(a > cv.dilate(b, None))
    extra = np.count_nonzero(b > cv.dilate(a, None))
    recall = (np.count_nonzero(a) - missed) / max(1, np.count_nonzero(a))
    precision = (np.count_nonzero(b) - extra) / max(1, np.count_nonzero(b))
    # Signed derivatives at the original pixel. Contrast gain alone cannot score
    # 1, nor can a reversed edge, a displaced line, or an empty pair.
    dot = energy = 0.
    for dx, dy in ((1, 0), (0, 1)):
        u, v = (cv.Sobel(x, cv.CV_32F, dx, dy) for x in (real, image))
        dot += float((u*v).sum(dtype=np.float64))
        energy += float((u*u+v*v).sum(dtype=np.float64))
    return dict(edge_recall=recall, edge_precision=precision, false_edge_density=extra/a.size,
                edge_f1=2*recall*precision/max(1e-12, recall+precision),
                gradient_fidelity=2*dot/max(1., energy))


def _correspondences(cv, detector, matcher, real, image):
    """Estimate similarity blindly, then check against the known same-camera identity."""
    def ratios(left, right):
        return {(u.queryIdx, u.trainIdx): u.distance
                for u, v in matcher.knnMatch(left, right, k=2) if u.distance < .8*v.distance}

    kp, a = detector.detectAndCompute(real, None)
    kq, b = detector.detectAndCompute(image, None)
    points = []
    if min(len(kp), len(kq)) >= 2:
        forward, reverse = ratios(a, b), ratios(b, a)
        seen_p, seen_q = set(), set()
        for i, j in sorted(forward, key=forward.get):
            p, q = kp[i].pt, kq[j].pt
            # SIFT can assign several orientations to one physical keypoint.
            if (j, i) in reverse and p not in seen_p and q not in seen_q:
                points.append((p, q))
                seen_p.add(p)
                seen_q.add(q)
    h, w = real.shape
    size = np.array([w, h], np.float32)
    p, q = np.asarray(points, np.float32).reshape(-1, 2, 2).transpose(1, 0, 2).copy()
    scale = 320./w
    correct = np.linalg.norm(p-q, axis=1)*scale <= 2.
    cells = len(np.unique(np.floor(p[correct]/size*[4, 3]), axis=0))
    error, support = None, 0
    if len(p) >= 3:
        transform, mask = cv.estimateAffinePartial2D(p, q, method=cv.RANSAC,
                                                      ransacReprojThreshold=2./scale)
        if transform is not None and np.isfinite(transform).all():
            corners = (size-1)*np.array([[0, 0], [1, 0], [1, 1], [0, 1]])
            residual = corners @ transform[:, :2].T + transform[:, 2] - corners
            error = float(np.linalg.norm(residual, axis=1).max()*scale)
            support = int(np.count_nonzero(mask.ravel() & correct))
    return dict(matches=len(p), correct=int(correct.sum()), cells=cells, support=support,
                max_corner_px320=error,
                registered=bool(support >= 8 and cells >= 4 and error <= 3.))


def perception(reference, render, *, workers=1):
    """Paired uint8 RGB batches (N,H,W,3) at identical intrinsics and poses.

    Report every pair including weak or absent features. Corner displacement and
    SIFT tolerances use pixels at width 320. This evaluates 2D registration only.
    """
    import cv2 as cv
    if (reference.shape != render.shape or reference.ndim != 4 or reference.shape[-1] != 3
            or len(reference) == 0 or min(reference.shape[1:3]) < 16
            or reference.dtype != np.uint8 or render.dtype != np.uint8):
        raise ValueError('expected aligned nonempty uint8 RGB batches')
    def measure(pair):
        detector = cv.SIFT_create(nfeatures=800, contrastThreshold=.02)
        matcher = cv.BFMatcher(cv.NORM_L2)
        a, b = (cv.cvtColor(x, cv.COLOR_RGB2GRAY) for x in pair)
        return {**_edges(cv, a, b), **_correspondences(cv, detector, matcher, a, b)}

    if workers == 1:
        rows = list(map(measure, zip(reference, render)))
    else:
        from concurrent.futures import ThreadPoolExecutor
        with ThreadPoolExecutor(max_workers=workers) as pool:
            rows = list(pool.map(measure, zip(reference, render)))
    mean = {k: float(np.mean([row[k] for row in rows]))
            for k in rows[0] if k != 'max_corner_px320'}
    return dict(shape=list(reference.shape), opencv=cv.__version__,
                reference_sha256=hashlib.sha256(np.ascontiguousarray(reference)).hexdigest(),
                render_sha256=hashlib.sha256(np.ascontiguousarray(render)).hexdigest(),
                mean=mean, rows=rows)


def perception_checks(baseline, candidate):
    """Relative research gates on the same ordered photos. No claim of driving validity."""
    if any(baseline[k] != candidate[k] for k in ('reference_sha256', 'shape', 'opencv')):
        raise ValueError('different reference set or OpenCV version')
    a, b = baseline['mean'], candidate['mean']
    return dict(contours=b['edge_f1'] >= a['edge_f1']+.002 and b['edge_recall'] >= a['edge_recall'],
                false_edges=b['false_edge_density'] <= a['false_edge_density']+.0002,
                gradient=b['gradient_fidelity'] >= a['gradient_fidelity']-.002,
                features=b['correct'] >= a['correct']*1.01 and b['correct'] > a['correct'],
                coverage=b['cells'] >= a['cells']-.1,
                registration=b['registered'] >= a['registered'] and b['registered'] > 0)



def _gallery_pairs(groups, seed):
    """Assign each pair once, balanced across each set and stable on revisit."""
    import random
    rng = random.Random(seed)
    for group in groups:
        order = [i % 2 for i in range(len(group))]
        rng.shuffle(order)
        for row, swap in zip(group, order):
            row['candidate'] = 1-swap
            if swap:
                row['pair'].reverse()


def _gallery_route(file):
    with np.load(file) as poses:
        route = {k: poses[k] for k in ('time', 's', 'eye', 'rot')}
    for k, shape in {'time': (), 's': (), 'eye': (3,), 'rot': (3, 3)}.items():
        if route[k].shape != (8621, *shape) or not np.isfinite(route[k]).all():
            raise ValueError('invalid motion poses')
    if np.any(np.diff(route['s']) < 0) or not np.allclose(route['time'], np.arange(8621)/10,
                                                        atol=1e-6, rtol=0):
        raise ValueError('invalid motion clock or distance')
    return route


def _gallery_packet(path, route, start, *, measured):
    """Read the stored JPEG frames, retaining all pixels and the original frame order."""
    stop = min(start+100, len(route['s']))
    with np.load(path) as block:
        if measured:
            if not np.array_equal(block['frame'], np.arange(start, stop)):
                raise ValueError(f'wrong motion frames {path}')
            for k in ('eye', 'rot', 's'):
                ref = route[k][start:stop]
                if block[k].shape != ref.shape or not np.allclose(block[k], ref, rtol=0, atol=1e-6):
                    raise ValueError(f'wrong motion pose {k} at {path}')
        sizes, rgb = block['lengths'], block['rgb']
    if (sizes.shape != (stop-start,) or not np.issubdtype(sizes.dtype, np.integer)
            or np.min(sizes) <= 0 or rgb.dtype != np.uint8 or rgb.shape != (int(sizes.sum()),)):
        raise ValueError(f'incomplete motion packet {path}')
    return np.split(rgb, np.cumsum(sizes)[:-1])


def _gallery_encode(route, sources, movie, wait, nvenc):
    """One video clock for both halves. No resizing, overlays or interpolated frames."""
    from concurrent.futures import ThreadPoolExecutor
    import subprocess
    import time
    import cv2 as cv

    def decode(pair):
        a, b = (cv.imdecode(x, cv.IMREAD_COLOR) for x in pair)
        if any(x is None or x.shape != (600, 960, 3) for x in (a, b)):
            raise ValueError('damaged motion frame')
        return cv.cvtColor(np.hstack((a, b)), cv.COLOR_BGR2YUV_I420)

    encoder = ('nvvidconv ! video/x-raw(memory:NVMM),format=I420 ! nvv4l2h264enc '
               'control-rate=0 bitrate=6500000 peak-bitrate=16000000 qp-range=10,21:10,20:10,21 '
               'iframeinterval=10 idrinterval=10 profile=4' if nvenc else
               'x264enc speed-preset=veryfast pass=qual quantizer=15 key-int-max=10 threads=5')
    args = ('gst-launch-1.0 -q fdsrc fd=0 ! rawvideoparse format=i420 width=1920 height=600 '
            'framerate=10/1 ! queue ! '+encoder+' ! h264parse ! mp4mux faststart=true ! filesink')
    hashes = [hashlib.sha256(), hashlib.sha256()]
    with (ThreadPoolExecutor(4) as pool,
          subprocess.Popen(args.split()+['location='+str(movie)], stdin=subprocess.PIPE) as proc):
        for i in range(0, len(route['s']), 100):
            left, right = [folder/f'{i:05d}.npz' for folder in sources]
            end = time.monotonic()+wait
            while not right.is_file() and time.monotonic() < end:
                time.sleep(.5)
            a = _gallery_packet(left, route, i, measured=False)
            b = _gallery_packet(right, route, i, measured=True)
            for pair, yuv in zip(zip(a, b), pool.map(decode, zip(a, b))):
                for h, image in zip(hashes, pair):
                    h.update(image)
                proc.stdin.write(memoryview(yuv))
            print('paired', i+len(a), flush=True)
        proc.stdin.close()
        if proc.wait():
            raise RuntimeError('paired motion encoding failed')
    return [h.hexdigest() for h in hashes]


def _gallery_decode(sources, movie, count):
    """Check every decoded half against its own transport thumbnail, including the last group."""
    import cv2 as cv
    cap = cv.VideoCapture(str(movie), cv.CAP_FFMPEG)
    errors = []
    try:
        if not cap.isOpened() or abs(cap.get(cv.CAP_PROP_FPS)-10.) > .0001:
            raise ValueError('invalid paired video clock')
        for i in range(0, count, 100):
            refs = []
            for root in sources:
                with np.load(root/f'{i:05d}.npz') as block:
                    sample = block['sample']
                if sample.shape != (min(100, count-i), 150, 240, 3) or sample.dtype != np.uint8:
                    raise ValueError('invalid motion thumbnails')
                refs.append(sample)
            for pair in zip(*refs):
                ok, im = cap.read()
                if not ok or im.shape != (600, 1920, 3):
                    raise ValueError('truncated motion pair')
                small = cv.resize(im, (480, 150), interpolation=cv.INTER_AREA)
                errors.append([sum(cv.mean(cv.absdiff(a, cv.cvtColor(b, cv.COLOR_RGB2BGR))))/3
                               for a, b in zip(np.hsplit(small, 2), pair)])
        if cap.read()[0] or len(errors) != count or np.max(errors) > 12.:
            raise ValueError('shifted or damaged motion pair')
    finally:
        cap.release()
    return dict(mean=np.mean(errors, axis=0).tolist(), peak=np.max(errors, axis=0).tolist())


def _movie_digest(file):
    sha = hashlib.sha256()
    with file.open('rb') as source:
        for data in iter(lambda: source.read(4 << 20), b''):
            sha.update(data)
    return sha.hexdigest()


def paired_movie(work, candidate, drive, out, *, wait=0, nvenc=False):
    """Stream the frozen v1.0 drive and matching new pose packets to a checked review copy."""
    import json
    import cv2 as cv
    sources = [work/'refine/drive2', drive]
    poses = work/'inputs/poses.npz'
    route = _gallery_route(poses)
    out.mkdir(parents=True, exist_ok=True)
    movie, partial, manifest = (out/x for x in ('TM99-Pair.mp4', 'TM99-Pair.part', 'TM99-Pair.json'))
    if any(p.exists() for p in (movie, partial, manifest)):
        raise FileExistsError('keep previous motion run')
    previous = cv.getNumThreads()
    try:
        cv.setNumThreads(1)
        hashes = _gallery_encode(route, sources, partial, wait, nvenc)
        count = len(route['s'])
        quality = _gallery_decode(sources, partial, count)
    finally:
        cv.setNumThreads(previous)
    result = dict(candidate=candidate, frames=count, fps=10, size=[1920, 600], jpeg_sha256=hashes,
                  poses_sha256=_movie_digest(poses), sha256=_movie_digest(partial),
                  thumbnail_mae=quality, encoder='nvenc' if nvenc else 'x264')
    partial.replace(movie)
    manifest.write_text(json.dumps(result, indent=2, allow_nan=False))
    return result


def _gallery_video(work, candidate, folder, out):
    import json
    import shutil
    name = 'TM99-Pair.mp4'
    movie = folder/name
    report = json.loads((folder/'TM99-Pair.json').read_text())
    if (report['candidate'] != candidate or report['frames'] != 8621
            or report['fps'] != 10 or report['size'] != [1920, 600]
            or report['poses_sha256'] != _movie_digest(work/'inputs/poses.npz')
            or report['sha256'] != _movie_digest(movie)):
        raise ValueError('mismatched motion assets')
    if out.resolve() != folder.resolve():
        for filename in (name, 'TM99-Pair.json'):
            path = out/filename
            if path.exists():
                if _movie_digest(path) != _movie_digest(folder/filename):
                    raise FileExistsError(path)
            else:
                shutil.copyfile(folder/filename, path)
    return name



def blind_gallery(work, candidate, out, *, seed=8421, motion=None):
    """Package the original RGB arrays and optional lossless front views for offline review."""
    import json
    import cv2 as cv

    if not candidate or not candidate.replace('_', '').replace('-', '').isalnum() or candidate == 'base':
        raise ValueError('expected candidate directory name')
    trials = work/'next/trials'
    sources = [trials/'base', trials/candidate]
    with np.load(work/'inputs/poses.npz') as poses:
        route = poses['s']
    if route.shape != (8621,) or not np.isfinite(route).all() or np.any(np.diff(route) < 0):
        raise ValueError('invalid front route')
    with np.load(work/'hd/check.npz') as pack:
        photos, ids, s = pack['photos'], pack['ids'], pack['s']
    views = [np.load(folder/'hd.npy', mmap_mode='r') for folder in sources]
    if (ids.shape != (62, 2) or not np.issubdtype(ids.dtype, np.integer)
            or len(np.unique(ids, axis=0)) != 62 or s.shape != (62,) or not np.isfinite(s).all()
            or np.any(s < route[0]) or np.any(s > route[-1])
            or any(x.shape != (62, 576, 960, 3) or x.dtype != np.uint8 for x in [photos, *views])):
        raise ValueError('expected 62 aligned original RGB pairs')
    front, measured = [], []
    assets = out/'pairs'
    assets.mkdir(parents=True, exist_ok=True)

    def save(blob):
        digest = hashlib.sha256(blob).hexdigest()
        dest = assets/(digest+'.png')
        if not dest.exists():
            with dest.open('xb') as f:
                f.write(blob)
        if hashlib.sha256(dest.read_bytes()).hexdigest() != digest:
            raise ValueError('corrupt gallery asset')
        return dest.name

    def original(rgb):
        ok, data = cv.imencode('.png', rgb[:, :, ::-1], [cv.IMWRITE_PNG_COMPRESSION, 1])
        if not ok:
            raise ValueError('RGB encoding failed')
        return save(data)

    def forward(file):
        raw = file.read_bytes()
        im = cv.imdecode(np.frombuffer(raw, np.uint8), cv.IMREAD_UNCHANGED)
        if (not raw.startswith(b'\x89PNG\r\n\x1a\n') or im is None
                or im.shape != (1200, 1920, 3) or im.dtype != np.uint8):
            raise ValueError('expected native 1920 by 1200 RGB front image')
        return save(raw)

    # Base may have front views while an older trial covers measured angles only.
    if (sources[1]/'front-meta.npy').exists() or next(sources[1].glob('front-*.png'), None):
        meta, other = (np.load(folder/'front-meta.npy') for folder in sources)
        if (meta.shape != (16, 2) or not np.array_equal(meta, other) or not np.isfinite(meta).all()
                or len(np.unique(meta[:, 0])) != 16):
            raise ValueError('front views not paired')
        for i, (frame, station) in enumerate(meta):
            j = int(frame)
            if j != frame or not 0 <= j < len(route) or abs(route[j]-station) > .01:
                raise ValueError('misaligned front route')
            pair = [forward(folder/f'front-{i:02}.png') for folder in sources]
            front.append(dict(pair=pair, s=float(station), frame=j))

    for i in np.argsort(s, kind='stable'):
        pair = [original(x[i]) for x in views]
        measured.append(dict(pair=pair, photo=original(photos[i]), camera=int(ids[i, 0]),
                             capture=int(ids[i, 1]), s=float(s[i]), frame=int(np.argmin(abs(route-s[i])))))
    _gallery_pairs([measured, front], seed)
    data = dict(measured=measured, front=front, name=candidate, linked=(out/'explore.html').is_file())
    if motion is not None:
        data['movie'] = _gallery_video(work, candidate, motion, out)
        data['stations'] = route.tolist()
    payload = json.dumps(data, separators=(',', ':'), allow_nan=False)
    tmp = out/'index.part'
    tmp.write_text(_GALLERY.replace('/*DATA*/', payload), encoding='utf-8')
    tmp.replace(out/'index.html')
    return data


_GALLERY = r"""<!doctype html>
<html lang="zh-CN"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>天门山 · 三维场景对照</title>
<style>
:root{color-scheme:dark;--muted:#a5b4bd;--line:#34404a;--accent:#9dedc9}
*{box-sizing:border-box}body{background:#10161b;color:#eef4f7;margin:0;font:15px/1.5 system-ui,"Microsoft YaHei",sans-serif;font-variant-numeric:tabular-nums}
body>main{max-width:1960px;margin:auto;padding:20px clamp(12px,3vw,48px)}
button,select,a,input{font:inherit;color:inherit;cursor:pointer;accent-color:var(--accent)}
button,select,a{display:inline-flex;align-items:center;justify-content:center;background:#1a232a;border:1px solid var(--line);border-radius:8px;min-height:37px;padding:6px 14px;text-decoration:none}
button:hover,a:hover{border-color:#95aeb4;background:#27333b}
button[aria-pressed=true]{color:#101c19;background:var(--accent);border-color:var(--accent)}
a{color:var(--accent)}button:disabled{cursor:default;opacity:.55}small,p{color:var(--muted);font-size:14px}
header,nav,.line,footer,.chips{display:flex;align-items:center;gap:10px;flex-wrap:wrap}
header,nav,.line,footer{justify-content:space-between}
header{padding-bottom:16px;border-bottom:1px solid var(--line)}
h1,h2,p,figure{margin:0}h1{font-size:21px;letter-spacing:.03em}h1 b{font:700 16px monospace;color:var(--accent);margin-right:12px}
nav{margin:18px 0 13px}h2{font-size:23px;line-height:1.35}h2 span{font-size:15px;font-weight:500;color:#c4d0d5;margin-left:14px}
.chips{gap:5px}#mode{display:flex;gap:6px;flex-wrap:wrap}
#stage{display:grid;grid-template-columns:repeat(2,minmax(0,1fr));gap:12px;margin-bottom:15px}
#stage.single{grid-template-columns:minmax(0,1fr)}
figure{min-width:0}figcaption{font-size:14px;font-weight:650;display:flex;gap:8px;align-items:center;margin-bottom:6px}
figcaption b{font:600 15px monospace;color:var(--accent)}
.window{background:#090d10;overflow:auto;border-radius:6px;max-height:65vh;overscroll-behavior:contain;scrollbar-width:thin}
img{display:block;max-width:100%;max-height:65vh;object-fit:contain;margin:auto;user-select:none}
.native img{max-width:none;max-height:none}.native .window{cursor:grab}.native .window:active{cursor:grabbing}
#scrub{flex:1;width:100%;min-width:75px}footer{border-top:1px solid var(--line);margin-top:15px;padding-top:15px}
#note{margin-top:12px}#count{color:var(--accent)}#index{min-width:95px}
#roadview{max-width:min(100%, 1920px, 187vh);margin:auto}
#roadview[data-side=left],#roadview[data-side=right]{max-width:min(100%,960px,94vh)}
#roadview .line{margin:12px 0 6px;color:var(--muted)}
#roadview b{color:var(--accent);font-weight:600}
#roadview[data-side=left] #newLabel,#roadview[data-side=right] #oldLabel{display:none}
#viewport{overflow:hidden;aspect-ratio:16/5;background:#080d11;border-radius:6px;cursor:pointer}
#roadview:not([data-side=both]) #viewport{aspect-ratio:8/5}
#drive{display:block;width:100%;height:auto}
#roadview:not([data-side=both]) #drive{width:200%}
#roadview[data-side=right] #drive{transform:translateX(-50%)}
#timebar{width:100%;margin:14px 0;display:block}#play{min-width:76px}
#kilometers{width:95px;background:#0f151b;padding:6px;border:1px solid var(--line);border-radius:7px}
#segment{max-width:100%}#clock{font:15px monospace}#motion footer{align-items:flex-start}
#motion p.warning{color:#f4b790}#walk{margin-left:6px}
#motion .chips{row-gap:8px}#info{max-width:86ch}#info summary{color:var(--accent);cursor:pointer}
#info p{margin:5px 0}
[hidden]{display:none!important}:focus-visible{outline:2px solid var(--accent);outline-offset:2px}
@media(max-width:760px){body>main{padding-top:12px}#stage{grid-template-columns:minmax(0,1fr);gap:8px}
h1{font-size:18px}h2{font-size:19px}h2 span{font-size:13px;margin-left:8px}
button,select,a{padding:5px 10px;min-height:36px;font-size:14px}
header{padding-bottom:12px}nav{margin-top:12px}.line{gap:6px}#scrub{order:4;flex-basis:100%}
#hint{display:none}small,p{font-size:13px}.native .window{max-height:43vh}
#jump{width:100%}#segment{flex:1;min-width:72px}#kilometers{width:72px}#motion footer{align-items:center}}
</style>
<main>
<header>
<h1><b>TM99</b>天门山 · 三维场景对照</h1>
<div class="chips"><button id="travel" hidden>全线行驶</button><button id="front">前视渲染</button><button id="measured">实拍机位</button></div>
<a id="explore" target="_blank" rel="noopener">进入三维前视 ↗</a>
</header>
<section id="motion" hidden>
<nav>
<div><h2><strong id="distance"></strong><span id="frame"></span></h2><p>历史路线 · 同姿态前视渲染 · 每侧 960 × 600 · 10 帧/秒</p></div>
<div class="chips"><button id="both">同步并排</button><button id="left">冻结版 v1.0</button><button id="right">只看新版</button></div>
</nav>
<div id="roadview" data-side="both">
<div class="line"><span id="oldLabel">冻结版 v1.0</span><b id="newLabel">新版候选</b></div>
<div id="viewport"><video id="drive" muted playsinline preload="metadata" aria-label="全线同姿态配对影片"></video></div>
</div>
<input type="range" id="timebar" min="0" step="1" aria-label="选择路线帧">
<div class="line">
<div class="chips">
<button id="play">播放</button><button id="back">上一帧</button><button id="ahead">下一帧</button>
<select id="speed" aria-label="播放倍速"><option>0.25×</option><option>0.5×</option><option selected>1×</option><option>2×</option><option>4×</option></select>
<span id="clock"></span>
</div>
<form class="chips" id="jump">
<select id="segment" aria-label="路线分区"></select>
<input type="number" id="kilometers" step="0.001" min="0" required placeholder="里程" aria-label="跳转里程">km
<button>跳转</button>
</form>
</div>
<p id="problem" class="warning" role="alert"></p>
<footer>
<details id="info"><summary>如何看这组结果</summary>
<p>沿同一条历史轨迹、使用同一组相机位姿，左侧为 v1.0，右侧为新版。两幅画面合在同一帧，展示版经过视频压缩。可暂停并逐帧查看弯道、树冠、护栏和隧道口。</p>
<p>使用路线分区或输入里程定位。点「进入三维前视」可从当前帧打开新版场景，自由调整相机。箭头键逐帧，空格键播放或暂停。</p>
<p>切到前视渲染，可看 16 处高分辨率盲评。原采集没有同机位前视实拍，62 组斜向相机留有原始参考。过曝或原片缺失位置仍可能模糊。这些画面只用于评估视觉重建。</p>
</details>
<a id="movieLink" target="_blank" rel="noopener">打开配对影片 ↗</a>
</footer>
</section>
<section id="pictures">
<nav>
<div><h2><strong id="station"></strong><span id="camera"></span></h2><p id="desc"></p></div>
<div id="mode">
<button id="pair">并排</button><button id="a">A</button><button id="b">B</button>
<button id="photo">实拍</button><button id="native">1:1 原图</button><button id="reveal">揭晓本组</button><button id="walk" hidden>看此处行驶</button>
</div>
</nav>
<div id="stage">
<figure><figcaption><b></b><span></span></figcaption><div class="window"><img alt="图像 A" draggable="false"></div></figure>
<figure><figcaption><b>B</b><span></span></figcaption><div class="window"><img alt="图像 B" draggable="false"></div></figure>
</div>
<div class="line">
<button id="prev">← 上一组</button><span id="index"></span><input type="range" id="scrub" min="0" aria-label="选择机位">
<button id="next">下一组 →</button>
</div>
<footer>
<div class="chips" id="choices">你的选择　<button data-vote="A">A 更好</button><button data-vote="=">难分高下</button><button data-vote="B">B 更好</button></div>
<small id="count"></small>
<small id="hint">← → 切换机位　1 / 2 切换 A / B　0 并排<span id="realHint">　R 实拍</span></small>
</footer>
<p id="note"></p><p id="error" role="alert"></p>
</section>
</main>
<script type="application/json" id="gallery">/*DATA*/</script>
<script>
'use strict';
const $=id=>document.getElementById(id), data=JSON.parse($('gallery').textContent), figures=[...document.querySelectorAll('figure')];
const windows=figures.map(f=>f.querySelector('.window')), choices=[...document.querySelectorAll('[data-vote]')];
const selected={front:0,measured:0},votes={},open=new Set();
let group=data.front.length?'front':'measured',mode='pair',native=false;
function key(){return group+selected[group]}
function press(button,active){button.setAttribute('aria-pressed',String(active))}
function paint(reset=false){
  const rows=data[group],i=selected[group],item=rows[i],blind=!open.has(key()),photo=group==='measured';
  $('front').hidden=!data.front.length;
  $('front').textContent='前视渲染 · '+data.front.length;$('measured').textContent='实拍机位 · '+data.measured.length;
  for(const id of ['measured','front'])press($(id),group===id);
  $('station').textContent=(item.s/1000).toFixed(3)+' km';
  $('camera').textContent=photo?'实拍相机 '+item.camera+'　采集帧 '+item.capture:'前视相机　路线第 '+(item.frame+1)+' 帧';
  $('desc').textContent=photo?'960 × 576　两版渲染可与同机位实拍对照':'1920 × 1200　两版同位姿渲染，无同机位前视实拍';
  $('explore').href='explore.html?frame='+item.frame+'&hd=1';
  $('note').textContent=(photo?'三维页从附近里程的路线前视打开，与实拍相机角度不同。':'三维页从此路线帧打开。')+
    (data.linked?'':'三维候选文件待合入。')+(native?'按原始像素显示，可拖动查看细节。':'')+'每组独立分配 A / B，选择仅保留到页面关闭或刷新。';
  $('photo').hidden=$('realHint').hidden=!photo;
  $('reveal').textContent=blind?'揭晓本组':'隐藏版本';
  for(const id of ['pair','a','b','photo'])press($(id),mode===id);
  press($('native'),native);
  $('stage').classList.toggle('single',mode!=='pair');
  $('stage').classList.toggle('native',native);
  $('error').textContent='';
  figures.forEach((f,k)=>{
    f.hidden=mode!=='pair'&&k===1;
    if(f.hidden)return;
    const j=mode==='b'?1:k,real=mode==='photo',letter=real?'实拍':'AB'[j];
    f.querySelector('b').textContent=letter;
    f.querySelector('span').textContent=real?'原始参考':blind?'渲染':item.candidate===j?'候选版 · '+data.name:'基线版 · base';
    const img=f.querySelector('img'),path='pairs/'+(real?item.photo:item.pair[j]);
    img.alt=letter+' · '+$('station').textContent;
    if(img.getAttribute('src')!==path)img.src=path;
    if(reset)windows[k].scrollTo(0,0);
  });
  $('index').textContent='第 '+(i+1)+' / '+rows.length+' 组';
  $('scrub').max=rows.length-1;$('scrub').value=i;
  for(const button of choices){
    button.disabled=!blind||mode==='photo';press(button,button.dataset.vote===votes[key()]);
  }
  $('count').textContent='本页已选 '+Object.keys(votes).length+' / '+(data.front.length+data.measured.length);
}
function move(d){selected[group]=(selected[group]+d+data[group].length)%data[group].length;paint(true)}
for(const id of ['measured','front'])$(id).onclick=()=>{group=id;mode='pair';tab(false)};
for(const id of ['pair','a','b','photo'])$(id).onclick=()=>{mode=id;paint()};
$('native').onclick=()=>{native=!native;paint(true)};
$('prev').onclick=()=>move(-1);$('next').onclick=()=>move(1);
$('scrub').oninput=()=>{selected[group]=+$('scrub').value;paint(true)};
$('reveal').onclick=()=>{if(open.has(key()))open.delete(key());else open.add(key());paint()};
for(const button of choices)button.onclick=()=>{votes[key()]=button.dataset.vote;paint()};
for(const [i,w] of windows.entries()){
  w.firstElementChild.onerror=()=>{$('error').textContent='图片读取失败，请确认 pairs 目录与本页在同一位置。'};
  w.onscroll=()=>{if(native&&mode==='pair')windows[1-i].scrollTo(w.scrollLeft,w.scrollTop)};
  w.onpointerdown=e=>{
    if(!native||e.pointerType!=='mouse')return;
    w.setPointerCapture(e.pointerId);
    const x=w.scrollLeft+e.clientX,y=w.scrollTop+e.clientY;
    w.onpointermove=ev=>w.scrollTo(x-ev.clientX,y-ev.clientY);
  };
  w.onlostpointercapture=()=>{w.onpointermove=null};
}
document.onkeydown=e=>{
  if(e.ctrlKey||e.altKey||e.metaKey||e.target.matches('input,select'))return;
  if(moving){
    if(e.key==='ArrowLeft'||e.key==='ArrowRight'){e.preventDefault();seek(frame+(e.key==='ArrowLeft'?-1:1))}
    if(e.code==='Space'&&!e.target.matches('button,a')){e.preventDefault();toggle()}
    return;
  }
  const id={ArrowLeft:'prev',ArrowRight:'next',0:'pair',1:'a',2:'b',r:'photo',R:'photo'}[e.key];
  if(id&&!$(id).hidden){e.preventDefault();$(id).click()}
};
paint(true);
const movie=$('drive'),stations=data.stations;
let moving=false,frame=0;
function tab(driving){
  moving=driving;
  $('pictures').hidden=driving;
  $('motion').hidden=!driving;
  press($('travel'),driving);
  if(driving){
    for(const id of ['front','measured'])press($(id),false);
    showFrame(frame);
  }else{
    movie.pause();
    paint(true);
  }
}
function showFrame(i){
  if(!moving)return;
  frame=Math.max(0,Math.min(stations.length-1,i));
  $('timebar').value=frame;
  $('distance').textContent=(stations[frame]/1000).toFixed(3)+' km';
  $('frame').textContent='路线第 '+(frame+1)+' / '+stations.length+' 帧';
  const fmt=n=>Math.floor(n/600)+':'+String(Math.floor(n/10)%60).padStart(2,'0')+'.'+n%10;
  $('clock').textContent=fmt(frame)+' / '+fmt(stations.length);
  $('segment').selectedIndex=Math.min(221,Math.floor(stations[frame]/48));
  $('explore').href='explore.html?frame='+frame+'&hd=1';
}
function seek(i){
  movie.pause();
  showFrame(i);
  movie.currentTime=(frame+.01)/10;
}
function toggle(){
  if(movie.paused)movie.play().catch(()=>{$('problem').textContent='播放失败，请检查配对影片和浏览器的视频解码支持。'});
  else movie.pause();
}
if(data.movie){
  $('travel').hidden=false;
  $('walk').hidden=false;
  $('travel').onclick=()=>tab(true);
  $('walk').onclick=()=>{tab(true);seek(data[group][selected[group]].frame)};
  $('explore').onclick=()=>movie.pause();
  $('timebar').max=stations.length-1;
  $('timebar').oninput=()=>seek(+$('timebar').value);
  $('play').onclick=$('viewport').onclick=toggle;
  $('back').onclick=()=>seek(frame-1);
  $('ahead').onclick=()=>seek(frame+1);
  $('speed').onchange=()=>{movie.playbackRate=parseFloat($('speed').value)};
  for(const id of ['both','left','right']){
    $(id).onclick=()=>{
      $('roadview').dataset.side=id;
      for(const other of ['both','left','right'])press($(other),other===id);
    };
  }
  $('both').click();
  for(let i=0;i<222;i++){
    const start=stations.findIndex(s=>s>=i*48);
    $('segment').add(new Option('区段 '+String(i+1).padStart(3,'0')+' · '+(i*.048).toFixed(3)+' km',start));
  }
  $('segment').onchange=()=>seek(+$('segment').value);
  $('kilometers').max=Math.ceil(stations.at(-1))/1000;
  $('jump').onsubmit=e=>{
    e.preventDefault();
    const m=+$('kilometers').value*1000;
    seek(stations.reduce((a,s,i)=>Math.abs(s-m)<Math.abs(stations[a]-m)?i:a,0));
  };
  movie.onplay=()=>{$('play').textContent='暂停'};
  movie.onpause=()=>{$('play').textContent='播放';if(!movie.seeking)showFrame(Math.floor(movie.currentTime*10))};
  movie.onseeked=()=>showFrame(Math.floor(movie.currentTime*10));
  movie.onended=()=>showFrame(stations.length-1);
  movie.onerror=()=>{$('problem').textContent='影片无法读取，请确认 TM99-Pair.mp4 与本页位于同一目录。'};
  movie.onloadedmetadata=()=>{
    if(movie.videoWidth!==1920||movie.videoHeight!==600||Math.abs(movie.duration-stations.length/10)>.01){
      $('problem').textContent='影片尺寸或时长不符，无法核对路线帧。';
      return;
    }
    const value=new URLSearchParams(location.search).get('frame');
    if(moving&&value!==null&&Number.isInteger(+value))seek(+value);
  };
  if(movie.requestVideoFrameCallback){
    const update=(_,meta)=>{
      if(!movie.seeking&&!movie.paused)showFrame(Math.round(10*meta.mediaTime));
      movie.requestVideoFrameCallback(update);
    };
    movie.requestVideoFrameCallback(update);
  }else movie.ontimeupdate=()=>{if(!movie.paused)showFrame(Math.floor(10*movie.currentTime))};
  $('movieLink').href=movie.src=data.movie;
  tab(true);
}
</script></html>"""



def detail_negatives(work, visual, inventory, stereo, out, *, workers=4):
    """Decode only registered source observations for offline object-space detail fitting.

    Keep the calibrated lens coordinates at half JPEG size. Never use a pose
    or a JPEG from the independent evaluation cameras as a detail donor.
    """
    import cv2
    import csv
    import hashlib
    import json
    from contextlib import closing
    from concurrent.futures import ThreadPoolExecutor
    from simulation.carmaker.pix_cloud import database
    with np.load(visual/'atlas.npz') as f, np.load(work/'inputs/poses.npz') as track, np.load(work/'hd/check.npz') as checks:
        rows = f['row']
        held = np.unique(np.vstack([track['ids'],checks['ids']]),axis=0)
        forbidden = set(checks['hashes'])
    forbidden.update(r['target'] for r in json.loads((stereo/'split.json').read_text())[:192])
    if len(held)!=251 or set(map(tuple,rows[:,[0,5]])).intersection(map(tuple,held)):
        raise ValueError('unverified observation split')
    out.mkdir(parents=True,exist_ok=True)
    pending, target = out/'observations.partial.npy', out/'observations.npy'
    if target.exists() or pending.exists():
        raise FileExistsError(target)
    cv2.setNumThreads(1)
    photos = np.lib.format.open_memmap(pending,'w+',dtype='u1',shape=(len(rows),768,1024))
    digests = ['']*len(rows)
    def decode(i, raw, expected):
        if hashlib.sha1(raw).hexdigest()!=expected:
            raise ValueError('unregistered JPEG')
        im = cv2.imdecode(np.frombuffer(raw,'u1'),cv2.IMREAD_REDUCED_GRAYSCALE_2)
        if im is None or im.shape!=(768,1024):
            raise ValueError('invalid half-resolution exposure')
        photos[i]=im
        digests[i]=expected
    with ThreadPoolExecutor(workers) as pool:
        for group,tag in enumerate(('uphill','downhill')):
            with (inventory/(tag+'.csv')).open() as file:
                hashes={int(r['id']):r['jpeg_sha1'] for r in csv.DictReader(file)}
            ids=np.flatnonzero(rows[:,0]//2==group)
            with closing(database(tag)) as db:
                todo=[]
                for k,i in enumerate(ids[np.argsort(rows[ids,2])]):
                    seq=int(rows[i,2])
                    digest=hashes[seq]
                    if digest in forbidden:
                        raise ValueError('duplicate or held-out JPEG')
                    forbidden.add(digest)
                    topic,blob=db.execute('select topic_id,data from messages where id=?',(seq,)).fetchone()
                    if topic!=14-rows[i,0]%2:
                        raise ValueError('unexpected camera')
                    todo.append(pool.submit(decode,i,memoryview(blob)[48:],digest))
                    if len(todo)>=workers*3:
                        todo.pop(0).result()
                    if k%2000==0:
                        print('source',tag,k,len(ids),flush=True)
                for item in todo:
                    item.result()
    if not all(digests):
        raise ValueError('missing camera')
    photos.flush()
    np.savez(out/'donors.npz',digests=digests,ids=rows[:,[0,5]],held=held)
    pending.replace(target)
    print('source complete',len(digests),flush=True)


def _split_radiance(engine, encoded, cameras, values, limit):
    """Fit a bounded pair of world-space lobes only where the signed gradient agrees."""
    if (encoded.dtype!=np.uint8 or encoded.ndim!=2 or encoded.shape[1]!=32 or
            cameras.shape!=(len(values),17) or not np.isfinite(cameras).all() or
            not 3<=len(values)<=500 or values.shape[1:]!=(768,1024) or values.dtype!=np.uint8 or
            not 0<limit<=len(encoded)):
        raise ValueError('invalid source field or calibrated cameras')
    left = encoded.copy()
    children = np.empty_like(left)
    score = np.empty(len(left),'i4')
    images = np.ascontiguousarray(values)
    poses = np.ascontiguousarray(cameras,'f')
    func = engine.fit_detail
    func.argtypes = [C.c_int,C.c_void_p,C.c_int,C.c_void_p,C.c_void_p,C.c_void_p,C.c_void_p]
    func.restype = C.c_int
    result = func(len(left),left.ctypes.data,len(images),poses.ctypes.data,images.ctypes.data,
                  children.ctypes.data,score.ctypes.data)
    if result:
        raise RuntimeError(f'detail projection CUDA error {result}')
    ids = np.flatnonzero(score)
    if len(ids)>limit:
        ids = np.sort(ids[np.argsort(-score[ids],kind='stable')[:limit]])
    return ids.astype('i4'),left[ids],children[ids]


def apply_splits(raw, ids, left, right):
    """Apply a sparse refinement, preserving the original page's anchor support."""
    n = len(raw)
    if (raw.dtype!=np.uint8 or raw.shape!=(n,32) or ids.ndim!=1 or ids.dtype.kind!='i' or
            (len(ids) and (ids[0]<0 or ids[-1]>=n or np.any(np.diff(ids)<=0))) or
            len(ids)>n//6 or any(a.shape!=(len(ids),32) or a.dtype!=raw.dtype for a in [left,right])):
        raise ValueError('unsafe split request')
    old = raw[ids]
    def xyz(page):
        return page[:,:12].copy().view('<f4').astype('d')
    center,lo,hi=map(xyz,(old,left,right))
    if (not np.isfinite([center,lo,hi]).all() or not np.allclose((lo+hi)*.5,center,atol=.0002,rtol=0)
            or np.any(np.linalg.norm(lo-hi,axis=1)>.24)
            or any(not np.array_equal(a[:,16:20],old[:,16:20]) or
                   not np.array_equal(a[:,23:],old[:,23:]) for a in (left,right))):
        raise ValueError('inconsistent tangent pair')
    merged = np.concatenate([raw,right])
    merged[ids] = left
    return merged


def refine_pages(source, visual, stations, work, blocks, *, workers=3):
    """One-time detail pass. No dependency on the additional cameras at render time."""
    import json, gzip, time
    from concurrent.futures import ThreadPoolExecutor
    from . import pix_fit as fit, pix_fit_world as world
    t0=time.monotonic()
    engine=C.CDLL(str(work/'refit.so'))
    cs=np.load(stations)
    with np.load(visual/'atlas.npz') as atlas, np.load(work/'donors.npz') as inputs:
        poses=atlas['poses']
        identities=atlas['row'][:,[0,5]]
        if (not np.array_equal(identities,inputs['ids']) or len(cs)!=len(poses)
                or len(set(map(tuple,inputs['held'])))!=251
                or set(map(tuple,identities)).intersection(map(tuple,inputs['held']))):
            raise ValueError('camera mismatch or evaluation leakage')
    images=np.load(work/'observations.npy','r')
    manifest=json.loads((source/'atlas.json').read_text())
    fit._validate_world(manifest)
    for sub in ('tiles','updates','records'):
        (work/sub).mkdir(exist_ok=True)
    def run(j):
        name=f'n{j:03d}'
        item=manifest['fields'][j]
        rec=work/'records'/(name+'.json')
        if rec.exists():
            old=json.loads(rec.read_text())
            if old['source']!=item['sha']:
                raise ValueError('mixed assets')
            world._asset(work/'tiles',old['field'])
            return old
        raw=np.frombuffer(gzip.decompress(world._asset(source/'tiles',item)[0]),'u1').reshape(-1,32)
        use=np.flatnonzero(abs(cs-fit.block_center(j))<26.)
        if item['name']!=name or not np.array_equal(poses[use[::2],:3],manifest['anchors'][j]):
            raise ValueError(f'unsupported cameras {j}')
        ids,a,b=_split_radiance(engine,raw,poses[use],images[use],min(len(raw)//6,78000))
        merged=apply_splits(raw,ids,a,b)
        update=work/'updates'/(name+'.npz')
        np.savez(update,ids=ids,left=a,right=b,source=item['sha'])
        sha=world._emit(work/'tiles',name,gzip.compress(merged.tobytes(),compresslevel=2,mtime=0))
        row=dict(source=item['sha'],cameras=len(use),splits=len(ids),
                 field=dict(item,n=len(merged),sha=sha),update=hashlib.sha256(update.read_bytes()).hexdigest())
        tmp=rec.with_suffix('.part')
        tmp.write_text(json.dumps(row,separators=(',',':')))
        tmp.replace(rec)
        print('detail',j,len(ids),len(raw),round(time.monotonic()-t0,1),flush=True)
        return row
    with ThreadPoolExecutor(workers) as pool:
        return list(pool.map(run,blocks))
