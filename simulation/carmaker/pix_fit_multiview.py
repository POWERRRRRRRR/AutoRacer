"""Research only: link generative features by shared visible TM99 world elements.

DGE (Chen et al., ECCV 2024) motivates correspondence-aware attention transfer.
We use the frozen NVIDIA non-temporal export, with links from measured splat
visibility instead of matching generated images on epipolar lines. No new
observations or network calls are needed by the simulation camera.
"""
import json
from pathlib import Path

import numpy as np

if __package__:
    from . import pix_fit_distill as fields, pix_fit_harmonizer as harmonizer
else:
    import pix_fit_distill as fields, pix_fit_harmonizer as harmonizer


def _levels(spans, keys):
    """1-based Gaussian keys; background, road, and out-of-range IDs are distinct."""
    if (spans.ndim!=2 or spans.shape[1]!=3 or spans[0, 0]!=0
            or np.any(spans[:, 1]<=spans[:, 0]) or np.any(spans[:-1, 1]!=spans[1:, 0])
            or np.any((spans[:, 2]<0)|(spans[:, 2]>5)) or keys.dtype!=np.uint32):
        raise ValueError('invalid visibility atlas')
    ok = (keys>0)&(keys<fields.ROAD)
    if np.any(keys[ok]>spans[-1, 1]):
        raise ValueError('unknown visibility id')
    levels = np.full(keys.shape, -1, 'i1')
    levels[ok] = spans[np.searchsorted(spans[:, 1], keys[ok]), 2]
    return levels


def incidence(draws, spans, *, patch=16):
    """Histogram, per padded model token, of visible scene elements."""
    from scipy.sparse import coo_matrix
    count, h, w = draws.shape
    py, px = harmonizer._padding(h), harmonizer._padding(w)
    height, width = (h+sum(py))//patch, (w+sum(px))//patch
    tokens = height*width
    y, x = np.ogrid[:h, :w]
    coords = ((y+py[0])//patch)*width+(x+px[0])//patch
    keys, inverse = np.unique(draws, return_inverse=True)
    inv = inverse.ravel()
    levels = _levels(spans, keys)
    visible = ((levels>=0)&(levels<=2))[inv]
    rows = np.tile(coords.ravel(), count)[visible]
    mat = coo_matrix((np.ones(len(rows), 'f'), (rows, inv[visible])),
                     shape=(tokens, len(keys))).tocsr()
    mass = mat.sum(axis=1).A1/(patch**2*count)
    # Suppress a single screen-filling, uncertain Gaussian being used as a landmark.
    mat.data = np.minimum(mat.data, .05*patch**2*count)
    norm = np.asarray(mat.multiply(mat).sum(axis=1)).ravel()**.5
    keep = (mass>.34)&(np.diff(mat.indptr)>=3)
    mat.data *= np.repeat(keep/norm.clip(1.e-6), np.diff(mat.indptr))
    mat.eliminate_zeros()
    return keys, mat


def mutual(one, two):
    """Use only reciprocal token matches across distinct cameras."""
    keys, a = one
    other, b = two
    _, x, y = np.intersect1d(keys, other, assume_unique=True, return_indices=True)
    if not len(x):
        return np.array([], int), np.array([], int), np.array([], 'f')
    overlap = (a[:, x]@b[:, y].T).toarray()
    i = np.arange(len(overlap))
    j = overlap.argmax(axis=1)
    strength = overlap[i, j]
    live = (strength>.12)&(overlap.argmax(axis=0)[j]==i)
    return i[live], j[live], strength[live]


def links(samples, spans, radius=3):
    """One clip at a time. Never carry feature state around a camera cut."""
    from concurrent.futures import ThreadPoolExecutor
    if samples.shape!=(16, 3, 600, 960) or samples.dtype!=np.uint32 or not 0<radius<16:
        raise ValueError('expected sixteen independent production poses')
    with ThreadPoolExecutor(4) as pool:
        banks = list(pool.map(lambda s: incidence(s, spans), samples))
        n = banks[0][1].shape[0]
        idx = np.full((16, n, radius*2), -1, 'i4')
        weights = np.zeros(idx.shape, 'f')
        pairs = [(i, j) for i in range(16) for j in range(i+1, min(i+radius+1, 16))]
        for (i, j), (u, v, score) in zip(pairs, pool.map(lambda p: mutual(banks[p[0]], banks[p[1]]), pairs)):
            idx[i, u, j-i-1], idx[j, v, radius+j-i-1] = j*n+v, i*n+u
            weights[i, u, j-i-1] = weights[j, v, radius+j-i-1] = score
    return idx, weights


def _mix(torch, ref, bank, ids, weights, gain):
    """Cosine and geometric confidence, then a norm-preserving residual update."""
    if (ref.ndim!=4 or ref.shape[0]!=1 or bank.ndim!=3 or ids.shape!=weights.shape
            or ids.shape[0]!=ref.shape[2] or not 0<=gain<=1.):
        raise ValueError('attention layout or transfer strength')
    src = ref[0].permute(1, 0, 2).reshape(len(ids), -1).float()
    vals = bank.flatten(0, 1)[ids.clamp_min(0)].float()
    corr = torch.nn.functional.cosine_similarity(src[:, None], vals, dim=-1)
    w = weights*((corr-.32)/.38).clamp(0, 1)
    denom = w.sum(1, keepdim=True)
    mean = (w[..., None]*vals).sum(1)/denom.clamp_min(1.e-6)
    amount = gain*(denom/.9).clamp(0., 1.)
    out = torch.lerp(src, mean, amount)
    out = torch.where(amount>0, out*(src.norm(dim=1, keepdim=True)/
                      out.norm(dim=1, keepdim=True).clamp_min(1.e-6)), src)
    return out.reshape(len(ids), ref.shape[1], ref.shape[3]).permute(1, 0, 2)[None].to(ref.dtype)


class Exchange:
    """Two forward passes. All source features come from the unmodified first pass."""

    def __init__(self, torch, net):
        self.torch = torch
        self.lib = torch.library.Library('tm99_view', 'FRAGMENT')
        self.lib.define('share(Tensor x, int level) -> Tensor')
        self.lib.impl('share', self, 'CompositeExplicitAutograd')
        graph = net.forward.graph
        blocks = [op for op in graph.nodes() if op.kind()=='aten::scaled_dot_product_attention']
        if len(blocks)!=42:
            raise ValueError('unexpected NVIDIA attention graph')
        # Encoder, 20 self/cross attention pairs, decoder. Never share text tokens.
        self.layers = (3, 6, 9, 12, 15, 18)
        for k, layer in enumerate(self.layers):
            block = blocks[1+layer*2]
            with graph.insert_point_guard(block):
                index = graph.insertConstant(k)
            value = block.output()
            share = graph.create('tm99_view::share', [value, index])
            share.insertAfter(block)
            value.replaceAllUsesAfterNodeWith(share, share.output())
        graph.lint()
        self.bank = None

    def begin(self, ids, weights):
        if (ids.shape!=weights.shape or ids.ndim!=3 or ids.shape[:2]!=(16, 2280)
                or np.any((ids<0)!=(weights==0)) or not np.isfinite(weights).all()
                or np.any((weights<0)|(weights>1.00001)) or np.any(ids>=16*2280)
                or np.any(ids//2280==np.arange(16)[:, None, None])):
            raise ValueError('invalid cross-view associations')
        self.ids = self.torch.as_tensor(ids, dtype=self.torch.long, device='cuda:0')
        self.weights = self.torch.as_tensor(weights, device='cuda:0')
        self.bank = [self.torch.empty((16, 2280, 1280), device='cuda:0',
                                      dtype=self.torch.bfloat16) for _ in self.layers]
        self.written = np.zeros((16, len(self.layers)), bool)

    def __call__(self, x, k):
        if self.bank is None or tuple(x.shape)!=(1, 20, 2280, 64):
            raise ValueError('unexpected feature dimensions')
        if self.record:
            self.bank[k][self.index].copy_(x[0].transpose(0, 1).reshape(2280, 1280))
            self.written[self.index, k] = True
            return x
        if not self.written.all():
            raise ValueError('incomplete source features')
        return _mix(self.torch, x, self.bank[k], self.ids[self.index],
                    self.weights[self.index], self.gain)


def generate(net_path, production, output, *, strength=.44):
    """Generate only the 64 production views. Preserve the paired single-view control."""
    import torch
    if harmonizer.digest(net_path)!=harmonizer.MODEL_SHA256:
        raise ValueError('unverified weights')
    if not 0.<strength<=1.:
        raise ValueError('invalid strength')
    ids = np.load(production/'frames.npy')
    train, _ = fields.portions(ids)
    if not np.array_equal(train, np.load(production/'train.npy')):
        raise ValueError('wrong fit camera selection')
    source = np.load(production/'drive.npy','r')
    draws = np.load(production/'surface.npy','r')
    spans = np.load(production/'spans.npy')
    if source.shape!=(100,600,960,3) or source.dtype!=np.uint8 or draws.shape[0]!=len(train):
        raise ValueError('wrong camera batch')
    output.mkdir(parents=True)
    op = harmonizer._operator(torch)
    net = torch.jit.load(str(net_path), map_location='cuda:0').eval()
    exchange = Exchange(torch, net)
    report = []
    with torch.inference_mode(), torch.jit.optimized_execution(False):
        for clip in range(4):
            sl = slice(clip*16,clip*16+16)
            indices = train[sl]
            idx, w = links(draws[sl],spans)
            exchange.begin(idx, w)
            rgb = np.empty((2,len(indices),600,960,3),'u1')
            for pass_id in range(2):
                exchange.record = pass_id==0
                exchange.gain = strength
                for k,row in enumerate(indices):
                    exchange.index = k
                    torch.manual_seed(int(ids[row]))
                    rgb[pass_id,k] = harmonizer._forward(torch,net,source[row])
            # Same inputs and seed, disable transfers on the first pose as a negative control.
            exchange.index, exchange.gain = 0, 0.
            torch.manual_seed(int(ids[indices[0]]))
            check = harmonizer._forward(torch,net,source[indices[0]])
            diff = abs(check.astype('i2')-rgb[0,0])
            if diff.max()!=0:
                raise ValueError(f'non-reproducible control {diff.max()} {diff.mean()}')
            stats = dict(clip=clip, valid=int((w>0).sum()), tokens=int((w.sum(2)>0).sum()),
                         transfer_mae=float(abs(rgb[1].astype('i2')-rgb[0]).mean()), identity_max=int(diff.max()))
            print(stats,flush=True)
            report.append(stats)
            np.savez(output/f'clip-{clip}.npz',frames=ids[indices],control=rgb[0],linked=rgb[1],
                     index=idx,weight=w)
    (output/'report.json').write_text(json.dumps(dict(stats=report,weight=harmonizer.MODEL_SHA256,
          strength=strength,layers=exchange.layers,torch=torch.__version__),indent=2))


def _observations(source, a, b, table):
    """Multiple independent alpha draws estimate the renderer's colour Jacobian."""
    if (a.ndim!=3 or b.ndim!=3 or a.shape[1:]!=b.shape[1:]
            or a.dtype!=np.uint32 or b.dtype!=np.uint32 or a.shape[0]+b.shape[0]!=12):
        raise ValueError('expected 12 visibility draws per ray')
    data = np.concatenate((a,b), axis=0).reshape(12,-1)
    # 0 denotes a fixed element. Road keys have a separate address space.
    sky_or_road = data>=fields.ROAD
    data[sky_or_road] = 0
    if data.max()>=len(table) or table[0]!=0:
        raise ValueError('visibility exceeds world')
    obs = table[data].T
    ok = ((obs>0).sum(1)>=6)&~np.any(sky_or_road, axis=0)
    return source, np.flatnonzero(ok).astype('i4'), np.ascontiguousarray(obs[ok])


def _colour_targets(rgb, pred, *, detail=1., tone=.83):
    """Keep contrast and colour decisions separate. No input from held sensors."""
    import cv2
    if (rgb.shape!=pred.shape or rgb.dtype!=np.uint8 or pred.dtype!=np.uint8
            or not np.isfinite([detail,tone]).all() or not 0<=tone<=1. or not 0<detail<=3):
        raise ValueError('bad colour target')
    delta = pred.astype('f')-rgb
    broad = cv2.GaussianBlur(delta, (0,0), 6.)
    return (detail*(delta-broad)+tone*broad).clip(-40.,40.)


def _projected_solve(torch, masks, inputs, count, iterations, *, device, prior=.055):
    """Constrained least squares over a common RGB field, with bounded residuals.

    Each row has up to 12 nonzero coefficients, including repeats. Forward and
    transpose operators use identical visibility probabilities. Fixed samples
    contribute zero *change*, never a different alpha or a renormalised colour.
    """
    import torch.nn.functional as functional
    if count<2 or not masks or len(inputs)!=len(masks) or iterations<1 or prior<=0:
        raise ValueError('invalid solve')
    dim = inputs[0].shape[1]
    if dim<3 or dim%3:
        raise ValueError('expected stacked RGB targets')
    value = torch.zeros((count,dim),device=device)
    total = torch.zeros(count, device=device)
    lo = torch.full((count,),len(inputs),device=device,dtype=torch.int32)
    hi = torch.full((count,),-1,device=device,dtype=torch.int32)
    for k,(ids,rhs) in enumerate(zip(masks,inputs)):
        if (ids.ndim!=2 or ids.shape[1]!=12 or rhs.shape!=(len(ids),dim)
                or not bool(torch.isfinite(rhs).all())):
            raise ValueError('invalid measurement matrix')
        ix = ids.flatten().long()
        entries = torch.full((len(ix),),k,device=device,dtype=lo.dtype)
        lo.scatter_reduce_(0,ix,entries,'amin')
        hi.scatter_reduce_(0,ix,entries,'amax')
        total.index_add_(0,ix,torch.full((len(ix),),1./12.,device=device))
    eligible = (hi>lo)&(total>0.)
    eligible[0] = False
    inv = eligible.float()/(total*(1.+prior)+.32)
    history = []
    for step in range(iterations):
        grad = -prior*total[:,None]*value
        loss = torch.zeros(dim//3,device=device)
        for ids,y in zip(masks,inputs):
            projected = functional.embedding_bag(ids,value,mode='mean')
            residual = y-projected
            loss += residual.abs().reshape(len(ids),-1,3).sum((0,2))
            adj = residual.clamp(-26.,26.)/12.
            # One observation per ray, including fractional transmittance.
            for j in range(12):
                grad.index_add_(0,ids[:,j],adj)
        history.append((loss/(3.*sum(map(len,inputs)))).tolist())
        value = (value+1.32*grad*inv[:,None]).clamp(-24.,24.)
    if not bool(torch.isfinite(value).all()):
        raise ValueError('invalid field')
    return value.round().to(torch.int8).cpu().numpy(),history


def field_fit(production, extra, guide, output, *, iterations=8, device='cuda:0'):
    """Fit any number of paired generated RGB sets under identical camera support.

    guide maps a trial name to (64 training images, training frame IDs, detail
    strength, tone strength). An atomic file is the offline renderer's input.
    """
    import cv2
    import torch
    cv2.setNumThreads(1)
    train, held = fields.portions(np.load(production/'frames.npy'))
    frames = np.load(production/'frames.npy')[train]
    if not np.array_equal(train,np.load(production/'train.npy')):
        raise ValueError('untrusted rendering order')
    for name,(images,ids,detail,tone) in guide.items():
        if (not name.isidentifier() or images.shape!=(64,600,960,3)
                or images.dtype!=np.uint8 or not np.array_equal(ids,frames)):
            raise ValueError('expected only production views in camera order')
        if (output/name/'color.npz').exists():
            raise FileExistsError(name)
    src = np.load(production/'drive.npy', 'r')
    first = np.load(production/'surface.npy','r')
    more = np.load(extra, 'r')
    spans = np.load(production/'spans.npy')
    if (first.shape!=(64,3,600,960) or more.shape!=(64,9,600,960)
            or src.dtype!=np.uint8 or src.shape!=(100,600,960,3)):
        raise ValueError('mismatched visibility measurements')
    with np.load(production/'visible.npz') as x:
        labels, num = x['labels'], x['num']
    levels = _levels(spans,labels)
    select = (levels>=0)&(levels<=2)&(num>=2)
    keys = labels[select]
    if not len(keys) or np.any(keys[1:]<=keys[:-1]):
        raise ValueError('bad visibility index')
    table = np.zeros(int(spans[-1,1])+1,'i4')
    table[keys] = np.arange(1,len(keys)+1)
    masks, inputs = [], []
    for k,i in enumerate(train):
        _, pixels, rows = _observations(i,first[k],more[k],table)
        data = [_colour_targets(src[i],rgb[k],detail=g,tone=t).reshape(-1,3)[pixels]
                for rgb,_,g,t in guide.values()]
        masks.append(torch.from_numpy(rows).to(device))
        inputs.append(torch.from_numpy(np.column_stack(data)).to(device))
    print('fit',list(guide),len(keys),sum(map(len,inputs)),flush=True)
    result,history = _projected_solve(torch,masks,inputs,len(keys)+1,iterations,device=device)
    for col,(name,(_,_,g,t)) in enumerate(guide.items()):
        rgb = result[1:,3*col:3*col+3]
        changed = (rgb!=0).any(axis=1)
        if not changed.any():
            raise ValueError('empty field')
        dest = output/name
        dest.mkdir(parents=True,exist_ok=True)
        summary = dict(name=name,fit_frames=frames.tolist(),withheld=held.tolist(),
            gain=g,tone=t,loss=[row[col] for row in history],keys=int(changed.sum()),
            saturated=float((abs(rgb[changed])==24).any(1).mean()),
            levels=np.bincount(levels[select][changed],minlength=6).tolist())
        (dest/'fit.json').write_text(json.dumps(summary,indent=2))
        print(name,summary['loss'],summary['levels'],flush=True)
        tmp = dest/'partial.npz'
        np.savez(tmp,keys=keys[changed],rgb=rgb[changed],scene=fields.FROZEN,frames=frames)
        tmp.replace(dest/'color.npz')


def read_features(folder):
    items = []
    for i in range(4):
        with np.load(folder/f'clip-{i}.npz') as r:
            items.append((r['control'], r['linked'], r['frames']))
    return tuple(np.concatenate(parts) for parts in zip(*items))


LENS = (626.33142,626.33142,474.6172,302.3371)


def _xyz(x,y,z,eye,rot):
    """Pixel centres -> world-space surface samples, unfolded on the measured depth."""
    fx,fy,cx,cy = LENS
    return np.column_stack(((x+.5-cx)*z/fx,(y+.5-cy)*z/fy,z))@rot+eye


def _sample(p,eye,rot,depth):
    """Reject hidden proposals on reprojecting into an independent production view."""
    x,y,z = ((p-eye)@rot.T).T
    fx,fy,cx,cy = LENS
    u,v = np.floor(x*fx/z.clip(.2)+cx).astype(int),np.floor(y*fy/z.clip(.2)+cy).astype(int)
    valid = (z>1.)&(u>=0)&(u<depth.shape[1])&(v>=0)&(v<depth.shape[0])
    j = np.flatnonzero(valid)
    keep = abs(depth[v[j],u[j]]-z[j])<.065+.008*z[j]
    j = j[keep]
    return j,v[j],u[j]


def _unique_cell(xyz, confidence, pitch):
    """One owner per 3D cell. A voxel never receives multiple copies of its opacity."""
    if (len(xyz)!=len(confidence) or not np.isfinite(xyz).all()
            or not np.isfinite(confidence).all() or not .005<=pitch<=.1):
        raise ValueError('invalid spatial samples')
    if not len(xyz):
        return np.empty(0,int)
    grid = np.floor((xyz-xyz.min(0))/pitch).astype('i8')
    strides = np.cumprod(np.r_[1,grid.max(0)[:2]+1])
    key = grid@strides
    order = np.lexsort((-confidence,key))
    return order[np.r_[True,np.diff(key[order])!=0]]


def _surface_clip(cloud,eye,rot,predictions):
    """Thin textured samples only on laser-supported, elevated surfaces."""
    import cv2
    if __package__:
        from . import pix_fit_crafter as survey
    else:
        import pix_fit_crafter as survey
    if (len(eye)!=16 or predictions.shape!=(16,600,960,3)
            or predictions.dtype!=np.uint8 or not len(cloud)):
        raise ValueError('expect one complete training segment')
    projection = [survey._front(cloud[:,:3],e,r,(600,960),LENS,3) for e,r in zip(eye,rot)]
    base = np.stack([cv2.GaussianBlur(im.astype('f'),(0,0),2.2) for im in predictions])
    band = predictions.astype('f')-base
    proposals = []
    for k in range(16):
        keys,depth = projection[k]
        # Preserve the carriageway, low barriers, poles and unobserved regions.
        good = (keys>=0)&(depth>2.2)&(depth<39.)&(cloud[keys,8]>1.45)&(cloud[keys,10]>=3)
        y,x = np.nonzero(good)
        ids,z = keys[y,x],depth[y,x]
        pts = _xyz(x,y,z,eye[k],rot[k]).astype('f')
        d = np.linalg.norm(pts-cloud[ids,:3],axis=1)
        here = base[k,y,x]
        high = band[k,y,x].mean(1)
        total,score = np.ones(len(x),'f'),np.zeros(len(x),'f')
        common = here.copy()
        for v in range(max(0,k-4),min(k+5,16)):
            if v==k or np.linalg.norm(eye[k]-eye[v])<.5:
                continue
            j,vv,uu = _sample(pts,eye[v],rot[v],projection[v][1])
            other = base[v,vv,uu]
            err = abs(here[j]-other).mean(1)
            reliable = np.clip(1.-err/30.,0.,1.)
            same = np.clip((np.sign(high[j])*band[v,vv,uu].mean(1)+2.)/5.,0.,1.)
            score[j] += reliable*same
            total[j] += reliable
            common[j] += other*reliable[:,None]
        common /= total[:,None]
        vote = np.clip((total-1.3)/2.2,0.,1.)
        detail = np.clip(score/1.1,0.,1.)
        # Share broad colour, retain one sharp sample instead of averaging
        # misregistered high frequencies from all of the views together.
        texture = band[k,y,x]*np.minimum(.6+detail[:,None],1.45)
        rgb = common+texture
        weight = vote*(.72+.28*detail)*np.clip((.159-d)/.11,0.,1.)
        ok = (weight>.18)&(d<.15)&(np.max(abs(rgb-predictions[k,y,x]),axis=1)<24.)
        proposals.append(np.column_stack([pts[ok],rgb[ok],cloud[ids[ok],3:6],
                                          weight[ok],z[ok],detail[ok]]).astype('f'))
    if not sum(map(len,proposals)):
        raise ValueError('no independently supported samples')
    data = np.concatenate(proposals)
    # Use metric cells, not screen pixels, for spatial ownership.
    keep = _unique_cell(data[:,:3], data[:,9]*(.75+.25*data[:,11])/data[:,10]**.3,.021)
    return data[keep]


def microtexture(production, track, cloud, predictions, frame_ids, out):
    """Store a view-independent optional near layer. Never change the survey."""
    import cv2
    from concurrent.futures import ThreadPoolExecutor
    train,_ = fields.portions(np.load(production/'frames.npy'))
    ids = np.load(production/'frames.npy')[train]
    if (not np.array_equal(ids,frame_ids) or predictions.shape!=(64,600,960,3)
            or not np.array_equal(train,np.load(production/'train.npy'))):
        raise ValueError('not a production batch')
    cv2.setNumThreads(1)
    def run(k):
        sl = slice(k*16,k*16+16)
        f = ids[sl]
        lo,hi = min(track['s'][f]),max(track['s'][f])
        points = cloud[(cloud[:,9]>lo-72)&(cloud[:,9]<hi+72)]
        data = _surface_clip(points,track['eye'][f],track['rot'][f],predictions[sl])
        print('detail',k,len(data),np.percentile(data[:,9],[10,50,90]),flush=True)
        return data
    with ThreadPoolExecutor(3) as pool:
        samples = np.vstack(list(pool.map(run,range(4))))
    if not np.isfinite(samples).all():
        raise ValueError('nonfinite microtexture')
    np.savez(out,values=samples,frames=ids,scene=fields.FROZEN)


def pack_layer(samples,manifest,*,opacity=.78):
    """Append identical microtexture in overlapping near-field acquisition pages."""
    if (samples.ndim!=2 or samples.shape[1]!=12 or not np.isfinite(samples).all()
            or not len(samples) or np.any((samples[:,9]<0)|(samples[:,9]>1.))
            or np.any((samples[:,10]<=2.)|(samples[:,10]>40.)) or not 0.<opacity<=1.):
        raise ValueError('invalid surface proposal')
    radius = np.clip(.74*samples[:,10]/LENS[0],.015,.046)
    splats = fields.world.fit.seeds(samples[:,:3],samples[:,3:6].clip(0.,255.),
        samples[:,6:9],radius,0.,.64,opacity*np.sqrt(samples[:,9]))
    splats[:,14] = .0012
    packed = fields.world.fit.pack_mip(splats)
    if len(packed)!=len(splats):
        raise ValueError('missing layer entries')
    p = samples[:,:3]
    from scipy.spatial import cKDTree
    tree = cKDTree(p)
    for k,anchors in enumerate(manifest['anchors']):
        a = np.array(anchors)
        lo,hi = a.min(0)-64.,a.max(0)+64.
        if np.any(p.min(0)>hi) or np.any(p.max(0)<lo):
            continue
        # A page contributes up to 20m from its anchors. Near detail fades at 44m.
        idx = tree.query_ball_point(a.mean(0),64.+np.linalg.norm(np.ptp(a,axis=0)))
        idx = np.sort(idx).astype(int)
        if len(idx):
            distances = cKDTree(a).query(p[idx],distance_upper_bound=64.)[0]
            which = idx[distances<=64.]
            if len(which):
                yield k,packed[which]
