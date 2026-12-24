"""Offline appearance fitting for the frozen TM99 world. The renderer needs no guidance images."""
import gzip
import hashlib
import json
from pathlib import Path

import numpy as np

if __package__:
    from . import pix_fit_world as world
else:
    import pix_fit_world as world

ROAD = 1 << 31
PAGE = 1 << 22
FROZEN = 'fea56bd847373d322f393667fc92421d676e99b67f63b262f127715f4ce172e0'


def scene(path):
    data = (path/'atlas.json').read_bytes()
    if hashlib.sha256(data).hexdigest() != FROZEN:
        raise ValueError('expected the frozen v1.0 scene')
    return json.loads(data)


def portions(indices):
    """16 guidance and 9 held views per clip. Hold the central frame as well."""
    if (indices.shape != (100,) or indices.dtype.kind not in 'iu'
            or (indices < 0).any() or not (np.diff(indices.astype('i8')) > 0).all()
            or not (np.diff(indices.reshape(4,25),axis=1) == 1).all()):
        raise ValueError('expected four ordered clips of 25 poses')
    slots = np.arange(100)%25
    return np.flatnonzero(slots%3 != 0), np.flatnonzero(slots%3 == 0)


def trace(scene_root, poses, dest):
    """Sample stochastic occlusion assignments at the exact production camera poses."""
    scene(scene_root/'work')
    frames = np.load(dest/'frames.npy')
    train,_ = portions(frames)
    base = np.load(dest/'drive.npy', mmap_mode='r')
    a = world.World(scene_root,visibility_pass=True)
    try:
        a.preload()
        if any(tex.width*tex.height > PAGE for _,tex,_ in a.all_roads.values()):
            raise ValueError('texture exceeds visibility key range')
        out = dest/'surface.tmp.npy'
        buffer = np.lib.format.open_memmap(out,mode='w+',dtype='<u4',shape=(len(train),3,600,960))
        for k,idx in enumerate(train):
            eye,rot = poses['eye'][frames[idx]],poses['rot'][frames[idx]]
            if not np.array_equal(a.render(eye,rot),base[idx]):
                raise ValueError('camera or baseline changed')
            for j in range(3):
                buffer[k,j] = a.render(eye,rot,trial=k*3+j+1)
        buffer.flush()
        np.save(dest/'train.npy',train)
        np.save(dest/'spans.npy',a.all_spans)
        out.replace(dest/'surface.npy')
    finally:
        a.close()


def _compact(pixel_ids):
    unique,inv,counts = np.unique(pixel_ids,return_inverse=True,return_counts=True)
    return unique,inv.ravel().astype('i4'),counts.astype('i4')


def prepare(dest):
    """Each view gets one vote per visible element, irrespective of its screen size."""
    from concurrent.futures import ThreadPoolExecutor
    samples = np.load(dest/'surface.npy','r')
    train,_ = portions(np.load(dest/'frames.npy'))
    if (samples.shape != (len(train),3,600,960) or samples.dtype != np.uint32
            or not np.array_equal(train,np.load(dest/'train.npy'))):
        raise ValueError('visibility split mismatch')
    def compress(k):
        labels,idx,count = _compact(samples[k])
        np.save(dest/f'lookup-{k}.npy',idx)
        return labels,count
    with ThreadPoolExecutor(4) as pool:
        pairs = list(pool.map(compress,range(len(train))))
    labels,idx,num = _compact(np.concatenate([p[0] for p in pairs]))
    lengths = np.array([len(p[0]) for p in pairs])
    np.savez(dest/'visible.npz',labels=labels,idx=idx,num=num,
             counts=np.concatenate([p[1] for p in pairs]),offsets=np.cumsum(np.r_[0,lengths]))


def _solve(labels,index,num,residual):
    # Approximate the colour gradient in object space, with an anchor at the
    # original colour. A single view or opposite residuals must not paint a surface.
    if (residual.shape != (len(index),3) or not np.isfinite(residual).all()
            or len(labels) != len(num) or not np.array_equal(np.bincount(index,minlength=len(num)),num)):
        raise ValueError('invalid visibility reduction')
    delta = np.zeros((len(labels),3),'i1')
    for c in range(3):
        val = np.clip(residual[:,c],-36.,36.)
        total = np.bincount(index,val,minlength=len(num))
        energy = np.bincount(index,np.abs(val),minlength=len(num))
        agreement = np.abs(total)/(energy+1e-6)
        update = total/(num+1.5)*np.minimum(1.,agreement*1.5)
        delta[:,c] = np.clip(np.rint(update),-24,24).astype('i1')
    select = (num >= 2) & (labels != 0) & np.any(delta!=0,axis=1)
    return labels[select],delta[select]


def fit(dest,prior,out):
    """One visibility-weighted update. Only the 64 production views can change colours."""
    train,_ = portions(np.load(dest/'frames.npy'))
    if not np.array_equal(train,np.load(dest/'train.npy')):
        raise ValueError('wrong training set')
    a,b = np.load(dest/'drive.npy','r'),np.load(prior,'r')
    if a.shape != (100,600,960,3) or a.shape!=b.shape or a.dtype!=np.uint8 or b.dtype!=a.dtype:
        raise ValueError('expected aligned RGB8')
    with np.load(dest/'visible.npz') as data:
        index,num,offsets,counts,labels = [data[k] for k in ('idx','num','offsets','counts','labels')]
    if len(offsets)!=len(train)+1 or offsets[-1]!=len(index):
        raise ValueError('inconsistent visibility count')
    residual = np.empty((len(index),3),'f')
    for k,i in enumerate(train):
        view = np.load(dest/f'lookup-{k}.npy','r')
        delta = (b[i].astype('f')-a[i]).reshape(-1,3)
        sl = slice(offsets[k],offsets[k+1])
        for c in range(3):
            sums = np.bincount(view,np.tile(delta[:,c],3))
            residual[sl,c] = sums/counts[sl]
    keys,rgb = _solve(labels,index,num,residual)
    np.savez(out,keys=keys,rgb=rgb,scene=FROZEN,frames=np.load(dest/'frames.npy')[train])
    print('updated splats, road texels',np.sum(keys<ROAD),np.sum(keys>=ROAD),flush=True)


def patches(file,manifest):
    with np.load(file) as data:
        keys,rgb = data['keys'],data['rgb']
        if (data['scene'].item()!=FROZEN or keys.dtype!=np.uint32 or keys.ndim!=1
                or rgb.dtype!=np.int8 or rgb.shape!=(len(keys),3) or not len(keys)
                or keys[0]==0 or np.any(keys[1:]<=keys[:-1]) or np.any(np.abs(rgb.astype(int))>24)):
            raise ValueError('invalid world update')
    ends = np.cumsum([a['n'] for a in manifest['fields']],dtype='i8')
    split = np.searchsorted(keys,ROAD)
    i = keys[:split].astype('i8')-1
    j = keys[split:].astype('i8')-ROAD
    if (len(i) and i[-1]>=ends[-1]) or (len(j) and j[-1]//PAGE>=len(manifest['roads'])):
        raise ValueError('point or road outside manifest')
    for kind,page,ids,delta in [('fields',np.searchsorted(ends,i,side='right'),i,rgb[:split]),
                                 ('roads',j//PAGE,j%PAGE,rgb[split:])]:
        for k in np.unique(page):
            lo,hi = np.searchsorted(page,[k,k+1])
            yield kind,int(k),ids[lo:hi],delta[lo:hi]


def _add(pixels,ids,delta):
    if len(ids) and (ids[0]<0 or ids[-1]>=len(pixels)):
        raise ValueError('bad texel index')
    pixels[ids] = np.clip(pixels[ids].astype('i2') + delta,0,255)


def bake(source,folder,updates):
    """Create spatial pages. Share unchanged immutable assets, never edit the frozen source."""
    import cv2
    import os
    manifest = scene(source)
    if (folder/'tiles').exists():
        raise FileExistsError(folder)
    root = folder/'tiles'
    root.mkdir(parents=True)
    offsets = np.cumsum([0]+[a['n'] for a in manifest['fields']])
    for kind,k,ids,delta in patches(updates,manifest):
        record = manifest[kind][k]
        values = world._asset(source/'tiles',record)
        if kind=='fields':
            raw = np.frombuffer(gzip.decompress(values[0]),'u1').reshape(-1,32).copy()
            _add(raw[:,20:23],ids-offsets[k],delta)
            values = [gzip.compress(raw.tobytes(),compresslevel=3,mtime=0)]
        else:
            tex = cv2.imdecode(np.frombuffer(values[1],'u1'),1)
            _add(tex.reshape(-1,3),ids,delta[:,::-1])
            ok,png = cv2.imencode('.png',tex,[cv2.IMWRITE_PNG_COMPRESSION,2])
            if not ok:
                raise RuntimeError('texture encoding failed')
            values[1] = png.tobytes()
        record['sha'] = world._emit(root,record['name'],*values)
    for item in (source/'tiles').iterdir():
        if not (root/item.name).exists():
            os.link(item,root/item.name)
    folder.joinpath('atlas.json').write_text(json.dumps(manifest,separators=(',',':')))


def paint(a,updates,raw,*,restore=False):
    """Update RGB only in a resident batch renderer. Restore from the immutable bake."""
    import cv2
    stride = 8192
    if not hasattr(a,'all_spans') or a.splattex.width != 2*stride:
        raise ValueError('expected preloaded world')
    if raw.dtype != np.uint8 or raw.shape != (a.splattex.height*stride,32):
        raise ValueError('invalid packed field storage')
    ranges=[]
    for kind,k,idx,delta in patches(updates,a.meta):
        if kind == 'fields':
            ranges.append((idx,delta))
        else:
            item=a.meta['roads'][k]
            tex=a.all_roads[k][1]
            buf=world._asset(a.root,item)[1]
            pixels = cv2.imdecode(np.frombuffer(buf,'u1'),1)[:,:,::-1].copy()
            if not restore:
                _add(pixels.reshape(-1,3),idx,delta)
            tex.write(pixels)
            tex.build_mipmaps()
    if not ranges:
        return
    ids = np.concatenate([r[0] for r in ranges])
    delta = np.concatenate([r[1] for r in ranges])
    # A texture row can straddle several fields. Apply all edits to that row at once.
    blocks = np.unique(ids//stride)
    for run in np.split(blocks,np.flatnonzero(np.diff(blocks)>1)+1):
        lo,hi = run[0]*stride,(run[-1]+1)*stride
        values = raw[lo:hi].copy()
        if not restore:
            b,e = np.searchsorted(ids,[lo,hi])
            _add(values[:,20:23],ids[b:e]-lo,delta[b:e])
        a.splattex.write(values,viewport=(0,int(run[0]),2*stride,len(run)))


def pictures(folder,name,images):
    """Export native comparison frames unchanged. Text controls stay outside the images."""
    from concurrent.futures import ThreadPoolExecutor
    import cv2
    if (images.dtype != np.uint8 or images.ndim!=4 or images.shape[-1]!=3
            or not name.isascii() or not name.isalnum()):
        raise ValueError('invalid image collection')
    root=folder/'frames'/name
    root.mkdir(parents=True,exist_ok=True)
    def write(i):
        path=root/f'{i}.png'
        if not cv2.imwrite(str(path),images[i,:,:,::-1],[cv2.IMWRITE_PNG_COMPRESSION,1]):
            raise OSError('failed to export view')
    with ThreadPoolExecutor(4) as pool:
        list(pool.map(write,range(len(images))))


def comparison(folder,frame_ids,track,photos):
    """The three research candidates never enter the driving stack."""
    train,test=portions(frame_ids)
    if (max(frame_ids)>=len(track['s']) or len(photos['s'])!=62
            or not np.isfinite(track['s']).all() or not np.isfinite(photos['s']).all()):
        raise ValueError('invalid camera index')
    moved = [int(np.argmin(abs(track['s']-s))) for s in photos['s']]
    data=dict(frame=frame_ids.tolist(),s=track['s'][frame_ids].tolist(),reserved=test.tolist(),
              photos=photos['s'].tolist(),nearest=moved)
    for method in ('base','a','b','c'):
        if not (folder/method/'explore.html').is_file():
            raise ValueError('missing spatial viewer '+method)
        for component,n in (('map',100),('offset',100),('photo',62),('native',4),('raw',100)):
            if component=='raw' and method=='base':
                continue
            path=folder/'frames'/(component+method)
            if not all((path/f'{i}.png').is_file() for i in range(n)):
                raise ValueError('incomplete image sequence '+path.name)
    if not all((folder/'frames/real'/f'{i}.png').is_file() for i in range(62)):
        raise ValueError('missing reference photos')
    template=Path(__file__).with_name('pix_fit_distill.html').read_text()
    (folder/'index.html').write_text(template.replace('/*DATA*/',json.dumps(data,allow_nan=False)))
