"""Offline SplatSuRe guidance for a frozen Mip-Splatting survey.

The original training cameras determine the sampling ratios. Virtual
production cameras never vote for their own support. The colour targets
are inputs to the 3-D appearance fit, not a run-time frame filter.

The authors' research rasterizer is a separate, explicit dependency.
https://github.com/pranav-asthana/SplatSuRe/blob/splatsure/weight_maps.py
https://github.com/pranav-asthana/splatsure-diff-gaussian-rasterizer
"""
import ctypes as C
from concurrent.futures import ThreadPoolExecutor
import gzip
import hashlib
import json
from pathlib import Path
import subprocess
import time

import numpy as np

from . import pix_fit as fit, pix_fit_detail as detail, pix_fit_world as world


def _frames(path):
    a = np.load(path, mmap_mode='r')
    if a.dtype!=np.uint8 or a.ndim!=4 or a.shape[1:]!=(600,960,3) or not len(a):
        raise ValueError('expected full-resolution RGB production views')
    return a


def infer(source, engine, out):
    """Real-ESRGAN x4v3. The engine pools the 4x residual to 2x before transfer."""
    seq = _frames(source/'drive.npy')
    target = out/'prior2.npy'
    if target.exists():
        raise FileExistsError(target)
    start = time.monotonic()
    tmp = out/'prior2.pending.npy'
    rgb = np.lib.format.open_memmap(tmp,'w+',dtype='u1',shape=(len(seq),1200,1920,3))
    with detail.Detail(engine) as model:
        for i, frame in enumerate(seq):
            value = model(frame.transpose(2,0,1))
            rgb[i] = np.rint(value).clip(0,255).astype('u1')
            if i%10==0:
                print('SR',i,round(time.monotonic()-start,2),flush=True)
    rgb.flush()
    tmp.replace(target)
    print('SR complete',len(rgb),round(time.monotonic()-start,2),flush=True)


# Call the upstream rasterizer with a small C ABI. It returns *both* the
# undilated radius and a per-splat contribution flag after alpha compositing.
# No PyTorch extension, copied rasterizer code, or depth-map heuristic.
_BRIDGE = r"""
#include <cuda_runtime.h>
#include <memory>
#include <stdexcept>
#include "rasterizer.h"

namespace {
void check(cudaError_t status) {
    if (status != cudaSuccess) throw std::runtime_error(cudaGetErrorString(status));
}
struct Buffer {
    char *ptr = nullptr;
    size_t capacity = 0;
    ~Buffer() { if (ptr) cudaFree(ptr); }
    char *get(size_t bytes) {
        if (capacity < bytes) {
            if (ptr) check(cudaFree(ptr));
            ptr = nullptr;
            capacity = 0;
            check(cudaMalloc(&ptr, bytes));
            capacity = bytes;
        }
        return ptr;
    }
};
struct Page {
    int count;
    Buffer data, colors, cam, geometry, binning, image, output, status;
};
}
extern "C" Page *page_open(int n, const float *host) {
    try {
        auto p = std::make_unique<Page>();
        p->count = n;
        check(cudaMemcpy(p->data.get(44*n), host, 44*n, cudaMemcpyHostToDevice));
        check(cudaMemset(p->colors.get(12*n), 0, 12*n));
        return p.release();
    } catch (...) { return nullptr; }
}
extern "C" void page_close(Page *p) { delete p; }
extern "C" int project(Page *p, const float *host, int w, int h,
                       const float *features, float *result) {
    try {
        int n = p->count;
        auto data = (float*)p->data.ptr;
        auto cam = (float*)p->cam.get(160);
        auto colors = (float*)p->colors.ptr;
        auto metrics = (float*)p->status.get(8*n);
        auto raster = (float*)p->output.get(20*w*h);
        check(cudaMemcpy(cam, host, 160, cudaMemcpyHostToDevice));
        check(cudaMemset(metrics, 0, 8*n));
        check(cudaMemset(raster + 3*w*h, 0, 8*w*h));
        if (features) check(cudaMemcpy(colors, features, 12*n, cudaMemcpyHostToDevice));
        CudaRasterizer::Rasterizer::forward(
            [&](size_t b){return p->geometry.get(b);},
            [&](size_t b){return p->binning.get(b);},
            [&](size_t b){return p->image.get(b);},
            n, 0, 0, cam+35, w, h, data, nullptr, colors, data+10*n,
            data+3*n, 1.f, data+6*n, nullptr, cam, cam+16, cam+32, host[38],
            host[39], false, raster, raster+3*w*h, 1, metrics+n, nullptr, false,
            nullptr, metrics, false);
        check(cudaGetLastError());
        check(cudaMemcpy(result, features ? raster : metrics,
                         features ? 12*w*h : 8*n, cudaMemcpyDeviceToHost));
        return 0;
    } catch (...) { return -1; }
}
"""


def build(rasterizer, glm, out, sm=87):
    """Compile the upstream research source under the supplied scratch directory."""
    units = ['forward','backward','rasterizer_impl']
    src = rasterizer/'cuda_rasterizer'
    flags = ['nvcc','-include','cstdint','-std=c++17','-O3','-Xcompiler=-fPIC',
             f'-arch=sm_{int(sm)}','-I'+str(src),'-I'+str(glm)]
    for name in units:
        subprocess.run(flags+['-c',src/(name+'.cu'),'-o',out/(name+'.o')],check=True)
    link(flags, out)


def link(flags,out):
    wrapper = out/'bridge.cu'
    wrapper.write_text(_BRIDGE)
    objects = [out/(name+'.o') for name in ('forward','backward','rasterizer_impl')]
    subprocess.run(flags+['-shared',wrapper,*objects,'-o',out/'raster.so'],check=True)


class Raster:
    def __init__(self, library, model):
        self.lib = lib = C.CDLL(str(library))
        ptr, integer = C.c_void_p, C.c_int
        lib.page_open.argtypes = [integer,ptr]
        lib.page_open.restype = ptr
        lib.page_close.argtypes = [ptr]
        lib.page_close.restype = None
        lib.project.argtypes = [ptr,ptr,integer,integer,ptr,ptr]
        lib.project.restype = integer
        if model.dtype!=np.float32 or not model.flags.c_contiguous or model.ndim!=1 or len(model)%11:
            raise ValueError('malformed SplatSuRe page')
        self.n = len(model)//11
        self.handle = lib.page_open(self.n,model.ctypes.data)
        if not self.handle:
            raise RuntimeError('SplatSuRe GPU upload failed')

    def __enter__(self):
        return self

    def __exit__(self,*_):
        self.lib.page_close(self.handle)
        self.handle = None

    def render(self, camera, width, height, color=None):
        if camera.shape!=(40,) or not np.isfinite(camera).all() or not self.handle:
            raise ValueError('invalid camera or page')
        c = np.ascontiguousarray(camera,'f').copy()
        c[35:38] = 0.
        if color is None:
            output = np.empty((2,self.n),'f')
        else:
            if color.shape!=(self.n,3) or not np.isfinite(color).all():
                raise ValueError('invalid per-Gaussian appearance')
            color = np.ascontiguousarray(color,'f')
            output = np.empty((3,height,width),'f')
        rc = self.lib.project(self.handle,c.ctypes.data,width,height,
                              None if color is None else color.ctypes.data,output.ctypes.data)
        if rc or not np.isfinite(output).all():
            raise RuntimeError('SplatSuRe projection failed')
        return output


def _field(scene,records,origin):
    parts = []
    for rec in records:
        data = gzip.decompress(world._asset(scene/'tiles',rec)[0])
        parts.append(np.frombuffer(data,'u1').reshape(rec['n'],32))
    raw = np.concatenate(parts)
    xyz = raw.view('<f4')[:,:3]-origin
    scale = np.exp2(raw[:,12:15].astype('f')/16.-10.)
    rot = raw[:,16:20].astype('f')-128.
    norm = np.linalg.norm(rot,axis=1)
    if np.min(norm)<1 or not np.isfinite(xyz).all():
        raise ValueError('malformed world geometry')
    rot /= norm[:,None]
    return np.concatenate([xyz.ravel(),scale.ravel(),rot.ravel(),
                          raw[:,15].astype('f')/255.]).astype('f')


def _sampling(renderer, cameras, threshold=1.1):
    """The native low-resolution fit used these 384 x 280 rectified views."""
    n = renderer.n
    low = np.full(n,np.inf,'f')
    high = np.zeros(n,'f')
    owner = np.full(n,-1,'i4')
    hits = np.zeros(n,'i4')
    for i,cam in enumerate(cameras):
        radius,count = renderer.render(cam,384,280)
        keep = (radius>0)&(count>0)
        np.minimum(low,radius,out=low,where=keep)
        owner[keep&(radius>high)] = i
        np.maximum(high,radius,out=high,where=keep)
        hits += keep
    confidence = detail.scale_confidence(low,high,hits,threshold)
    return confidence,owner,hits


def _weight(rendered):
    """Upstream normalization, including the highest-resolution owner's bonus."""
    if rendered.ndim!=3 or rendered.shape[0]!=3 or not np.isfinite(rendered).all():
        raise ValueError('invalid rendered confidence')
    sr = 1.-rendered[0]+rendered[1]
    if sr.max()<.9:
        sr = (sr-sr.min())/(sr.max()-sr.min()+1.e-6)
    return np.clip(sr,0.,1.)


def _feature(confidence,owner,photo=None):
    # A supplementary virtual camera is never the maximum of a real survey.
    color = np.ones((len(owner),3),'f')
    color[:,0] = confidence
    color[:,1] = 0 if photo is None else owner==photo
    return color


def _training(visual,stations,excluded):
    with np.load(visual/'atlas.npz') as archive:
        rows,poses = archive['row'],archive['poses']
    forbidden = set(map(tuple,np.load(excluded)))
    s = np.load(stations)
    if (not forbidden or len(s)!=len(poses) or len(rows)!=len(s)
            or forbidden.intersection(map(tuple,rows[:,[0,5]]))):
        raise ValueError('invalid survey or evaluation camera leakage')
    return poses,s


def weights(source,scene,track,visual,stations,excluded,out,*,threshold=1.1):
    """Bake sampling confidences in survey coordinates, then render the targets.

    Each of the original Mip fits owns a near, ground and background field.
    Overlapping fits use the same acquisition weights as the viewer.
    """
    frames = np.load(source/'frames.npy')
    if frames.ndim!=1 or len(frames)!=len(_frames(source/'drive.npy')) or frames.dtype.kind!='i':
        raise ValueError('camera count or identity mismatch')
    with np.load(track) as t:
        if np.any(frames<0) or np.any(frames>=len(t['eye'])):
            raise ValueError('bad production camera')
        eye,rot = t['eye'][frames],t['rot'][frames]
    return _project_weights(scene,visual,stations,excluded,out,out,threshold,
                            frames,eye,rot,960,600,626.33142,[474.1172,301.8371])


def holdout_weights(scene,visual,stations,excluded,cameras,work,out):
    """Evaluate the same frozen settings in native held poses, without using photos."""
    with np.load(cameras) as a:
        pose = a['hd']
    f = 480./np.tan(np.deg2rad(39.))
    return _project_weights(scene,visual,stations,excluded,work,out,1.1,
                            np.arange(len(pose)),pose[:,:3],pose[:,3:12].reshape(-1,3,3),
                            960,576,f,None)


def _project_weights(scene,visual,stations,excluded,work,out,threshold,
                     frames,eye,rot,width,height,focal,principal):
    tic = time.monotonic()
    poses,s = _training(visual,stations,excluded)
    m = json.loads((scene/'atlas.json').read_text())
    fields = {i['name']:i for i in m['fields']}
    anchors = m['anchors']
    pad = max(map(len,anchors))
    centers = np.array([a+[a[-1]]*(pad-len(a)) for a in anchors])
    support = np.stack([world.visibility(centers,e) for e in eye])
    np.testing.assert_allclose(support.sum(1),1.,atol=1.e-5)
    result = np.zeros((len(frames),height,width),'f')
    stats = []
    cache = out/'confidence'
    cache.mkdir(exist_ok=True)
    for j in np.flatnonzero(support.max(0)>0):
        ids = np.flatnonzero(np.abs(s-fit.block_center(j))<26.)
        p = poses[ids]
        np.testing.assert_array_equal(p[::2,:3],anchors[j])
        origin = p[:,:3].mean(0)
        cams = [fit.camera(v[:3]-origin,v[3:12].reshape(3,3),384,280,195.) for v in p]
        rows = [fields[f'{prefix}{j:03d}'] for prefix in 'ngb']
        x = _field(scene,rows,origin)
        with Raster(work/'raster.so',x) as r:
            prior = work/'confidence'/f'{j:03d}.npz'
            if out!=work and prior.is_file():
                with np.load(prior) as memo:
                    np.testing.assert_array_equal(memo['indices'],ids)
                    np.testing.assert_array_equal(memo['sha'],[v['sha'] for v in rows])
                    np.testing.assert_equal(memo['threshold'].item(),threshold)
                    confidence,owner,hits = memo['confidence'],memo['owner'],memo['hits']
            else:
                confidence,owner,hits = _sampling(r,cams,threshold)
                np.savez(cache/f'{j:03d}.npz',confidence=confidence,hits=hits,owner=owner,
                         indices=ids,sha=[v['sha'] for v in rows],threshold=threshold)
            features = _feature(confidence,owner)
            for k in np.flatnonzero(support[:,j]>0):
                cam = fit.camera(eye[k]-origin,rot[k],width,height,focal,principal)
                result[k] += support[k,j]*_weight(r.render(cam,width,height,features))
            stats.append(dict(page=int(j),count=r.n,cameras=len(cams),
                              seen3=int((hits>=3).sum()),confident=int((confidence>.5).sum())))
        print('confidence',stats[-1],round(time.monotonic()-tic,2),flush=True)
    np.save(out/'weights.npy',result)
    report = dict(pages=stats,threshold=threshold,frames=frames.tolist(),
                  mean=float(result.mean()),percentiles=np.percentile(result,[5,50,95]).tolist())
    (out/'weights.json').write_text(json.dumps(report,indent=2))
    return report


def target(rgb, prior, weight):
    """A bounded colour target for AutoRacer's shared native-size fitter.

    This composes the SR residual with its importance map, while retaining
    the survey exposure. It is an adapter, not the paper's HR training loss.
    The unmodified 2x SR frames and importance maps remain available.
    """
    import cv2
    h,w = rgb.shape[:2]
    if (rgb.shape!=(h,w,3) or prior.shape!=(2*h,2*w,3) or rgb.dtype!=np.uint8
            or prior.dtype!=np.uint8 or weight.shape!=(h,w) or not np.isfinite(weight).all()
            or weight.min()<0 or weight.max()>1.00001):
        raise ValueError('invalid source, SR or sampling confidence')
    restored = cv2.resize(prior.astype('f'),(w,h),interpolation=cv2.INTER_AREA)
    delta = restored-rgb
    band = delta-cv2.GaussianBlur(delta,(19,19),3.)
    return np.rint(rgb+band.clip(-32.,32.)*weight[:,:,None]).clip(0,255).astype('u1')


def compose(source,out):
    import cv2
    cv2.setNumThreads(1)
    rgb = _frames(source/'drive.npy')
    prior = np.load(out/'prior2.npy','r')
    scores = np.load(out/'weights.npy','r')
    ids = np.load(source/'frames.npy')
    meta = json.loads((out/'weights.json').read_text())
    if len(rgb)!=len(prior) or len(rgb)!=len(scores) or meta['frames']!=ids.tolist():
        raise ValueError('misaligned production sequence')
    tmp = out/'drive.pending.npy'
    result = np.lib.format.open_memmap(tmp,'w+',dtype='u1',shape=rgb.shape)
    stats = []
    for i,frame in enumerate(rgb):
        result[i] = target(frame,prior[i],scores[i])
        change = np.abs(result[i].astype('f')-frame)
        stats.append([float(scores[i].mean()),float(change.mean()),
                      float((change.max(2)>0).mean()),float(change.max())])
    result.flush()
    tmp.replace(out/'drive.npy')
    report = dict(frames=len(rgb),input_sha=hashlib.sha256((source/'drive.npy').read_bytes()).hexdigest(),
                  sr_checkpoint=detail.WEIGHTS,columns=['weight','MAE','changed','peak'],
                  mean=np.mean(stats,0).tolist(),stats=stats)
    (out/'targets.json').write_text(json.dumps(report,indent=2))
    return report


def infer_holdout(base,engine,out):
    """Real-ESRGAN evaluation on frozen renders only, without reference pixels."""
    x = np.load(base/'hd.npy','r')
    if x.shape[1:]!=(576,960,3) or x.dtype!=np.uint8:
        raise ValueError('expected native held-camera renders')
    stage = out/'prior2.pending.npy'
    y = np.lib.format.open_memmap(stage,'w+',dtype='u1',shape=(len(x),1152,1920,3))
    with detail.Detail(engine) as model:
        for i,a in enumerate(x):
            # Reflect 12 rows at each end to share the production engine.
            p = np.pad(a,((12,12),(0,0),(0,0)),mode='reflect')
            y[i] = np.rint(model(p.transpose(2,0,1))[24:-24]).clip(0,255).astype('u1')
            if i%10==0:
                print('holdout SR',i,flush=True)
    y.flush()
    stage.replace(out/'prior2.npy')


def _variants(frame,prior,weight,scale):
    """Equal-size unmasked and selective ablations. Weighting is the sole
    difference between 'bounded' and 'selective' in each comparison.
    """
    import cv2
    h,w = frame.shape[:2]
    if scale==1:
        down = cv2.resize(prior.astype('f'),(w,h),interpolation=cv2.INTER_AREA)
        return (frame,np.rint(down).astype('u1'),target(frame,prior,np.ones_like(weight)),
                target(frame,prior,weight))
    if scale!=2:
        raise ValueError('expected native or twice native')
    base = cv2.resize(frame,(w*2,h*2),interpolation=cv2.INTER_CUBIC)
    delta = prior.astype('f')-base
    # Keep the same angular bandwidth at both output resolutions.
    band = (delta-cv2.GaussianBlur(delta,(37,37),6.)).clip(-32.,32.)
    bounded = np.rint(base+band).clip(0,255).astype('u1')
    support = cv2.resize(weight,(2*w,2*h),interpolation=cv2.INTER_LINEAR)
    selective = np.rint(base+band*support[:,:,None]).clip(0,255).astype('u1')
    return base,prior,bounded,selective


def ablate(source,out,*,workers=2):
    """Measure changes to the 100 production views. This is not a fidelity test."""
    import cv2
    cv2.setNumThreads(1)
    x,y,w,z = (_frames(source/'drive.npy'),np.load(out/'prior2.npy','r'),
               np.load(out/'weights.npy','r'),_frames(out/'drive.npy'))
    root = out/'ablation'
    root.mkdir(exist_ok=True)
    direct = np.lib.format.open_memmap(root/'direct.npy','w+',dtype='u1',shape=x.shape)
    selective = np.lib.format.open_memmap(root/'drive2.npy','w+',dtype='u1',shape=y.shape)
    def compare(i):
        pair = []
        for scale in (1,2):
            views = _variants(x[i],y[i],w[i],scale)
            if scale==1:
                np.testing.assert_array_equal(z[i],views[-1])
                direct[i] = views[1]
            else:
                selective[i] = views[3]
            stats = []
            for v in views:
                change = cv2.absdiff(v,views[0])
                g = cv2.cvtColor(v,cv2.COLOR_RGB2GRAY).astype('f')
                high = g-cv2.GaussianBlur(g,(0,0),2.5*scale)
                stats.append([np.mean(cv2.mean(change)[:3]),np.count_nonzero(change)/(3*g.size),
                              np.sqrt(cv2.mean(high*high)[0])])
            pair.append(stats)
        if i%10==0:
            print('ablation',i,flush=True)
        return pair
    with ThreadPoolExecutor(workers) as pool:
        data = np.asarray(list(pool.map(compare,range(len(x)))))
    direct.flush()
    selective.flush()
    np.save(root/'per-camera.npy',data)
    report = dict(views=['input','direct','bounded','selective'],resolutions=[1,2],
                  metrics=['change_mae','changed_channels','detail_rms'],mean=data.mean(0).tolist())
    (root/'summary.json').write_text(json.dumps(report,indent=2))
    return report


def _photo_scores(views,reference):
    """Signed detail correlation, balanced gradient agreement and absolute error."""
    import cv2
    def features(image):
        gray = cv2.cvtColor(image,cv2.COLOR_RGB2GRAY).astype('f')
        high = gray-cv2.GaussianBlur(gray,(15,15),2.5)
        u = cv2.Sobel(gray,cv2.CV_32F,1,0)
        v = cv2.Sobel(gray,cv2.CV_32F,0,1)
        return high,u,v
    def dot(x,y):
        return cv2.mean(cv2.multiply(x,y))[0]
    rh,rx,ry = features(reference)
    rr = dot(rh,rh)
    gg = dot(rx,rx)+dot(ry,ry)
    result = []
    for image in views:
        h,x,y = features(image)
        hh = dot(h,h)
        cosine = dot(h,rh)/np.sqrt(max(1.e-8,hh*rr))
        ratio = np.sqrt(hh/max(1.e-8,rr))
        grad = 2.*(dot(x,rx)+dot(y,ry))/max(1.,gg+dot(x,x)+dot(y,y))
        error = np.mean(cv2.mean(cv2.absdiff(reference,image))[:3])
        result.append([error,cosine,ratio,grad])
    return result


def evaluate(base,cameras,excluded,references,rgb,out,*,workers=2):
    """Score native and 2x held views after freezing every target parameter.

    Use the actual 2048 x 1536 camera JPEG for the 1920 x 1152 reference.
    Reproject it at the output pixel centres, without enlarging the smaller
    reference image. This comparison cannot exceed the sensor's fidelity.
    """
    import cv2
    cv2.setNumThreads(1)
    with np.load(references) as checks, np.load(cameras) as test:
        np.testing.assert_array_equal(checks['poses'][:,:12],test['hd'])
        if not set(map(tuple,checks['ids'])).issubset(set(map(tuple,np.load(excluded)))):
            raise ValueError('reference cameras not held out')
        poses,gt,hashes = checks['poses'],checks['photos'],checks['hashes']
    x = np.load(base/'hd.npy','r')
    y = np.load(out/'prior2.npy','r')
    w = np.load(out/'weights.npy','r')
    if not (len(x)==len(y)==len(w)==len(poses)):
        raise ValueError('incomplete evaluation')
    def score(i):
        raw = (rgb/(str(hashes[i])+'.jpg')).read_bytes()
        if hashlib.sha1(raw).hexdigest()!=hashes[i]:
            raise ValueError('unverified photo')
        sensor = cv2.imdecode(np.frombuffer(raw,'u1'),cv2.IMREAD_COLOR)
        u,v,valid = fit.rectification(poses[i],1920,1152,None)
        if sensor.shape!=(1536,2048,3) or not valid.all():
            raise ValueError('invalid photo footprint')
        high = cv2.remap(sensor,(u*4+1.5).astype('f'),(v*4+1.5).astype('f'),cv2.INTER_LINEAR)
        ref = cv2.cvtColor(high,cv2.COLOR_BGR2RGB)
        score1 = _photo_scores(_variants(x[i],y[i],w[i],1),gt[i])
        score2 = _photo_scores(_variants(x[i],y[i],w[i],2),ref)
        if i%5==0:
            print('evaluated',i,flush=True)
        return score1,score2
    with ThreadPoolExecutor(workers) as pool:
        data = np.asarray(list(pool.map(score,range(len(x)))))
    np.save(out/'metrics.npy',data)
    gain = (data-data[:,:,:1,:])*np.array([-1.,1.,0.,1.])
    report = dict(count=len(data),views=['input','direct','bounded','selective'],resolutions=[1,2],
                  metrics=['mae','detail_correlation','detail_ratio','gradient_fidelity'],
                  mean=data.mean(0).tolist(),improved=(gain>0).sum(0).tolist())
    (out/'summary.json').write_text(json.dumps(report,indent=2))
    return report
