"""Offline world material atlas in continuous TM99 survey coordinates.

The two lateral sheets share the surveyed station axis. Chunks are just
storage. No producing camera, frame selection, local coordinate system or
view mixture is retained by the material renderer.
"""
from pathlib import Path
import numpy as np

SPACING = .125
PITCH = 6
WIDTH = 85266
HEIGHT = 81
BLOCK = 384
PAD = 12
WINDOWS = (WIDTH-2)//BLOCK+1


def reconcile(first,second):
    """Fuse consistent independent ranges. Do not split a depth discontinuity."""
    import cv2
    if first.shape!=second.shape or first.ndim!=3 or first.shape[-1]!=2:
        raise ValueError('different survey sheets')
    a,b=first[:,:,0],second[:,:,0]
    u,v=first[:,:,1],second[:,:,1]
    if not (np.isfinite(first).all() and np.isfinite(second).all()
            and np.all(first>=0) and np.all(second>=0)):
        raise ValueError('invalid range')
    both=(u>0)&(v>0)
    ok=both&(abs(a-b)<.21)
    z=np.where(ok,(a*u+b*v)/(u+v).clip(.001),np.where(u>=v,a,b))
    z=np.where(~both | ok | (np.maximum(u,v)>3*np.minimum(u,v)),z,0.)
    q=np.where(ok,np.minimum(1.,.52+(u+v)*.067),np.minimum(.68,np.maximum(u,v)*.16))
    # A compact sheet is supported by neighbours on both survey axes.
    # Robust weights on range residuals keep discontinuities separate.
    z=np.ascontiguousarray(z,'f')
    med=cv2.medianBlur(z.T.copy(),3).T
    repair=(med>0)&(z==0)
    z[repair]=med[repair]
    q[repair]=.24
    z0=z.copy()
    count=np.zeros_like(z)
    for _ in range(2):
        num=z0*.9
        den=np.full_like(z,.9)
        count.fill(0)
        border=np.pad(z,1)
        for i,j in ((-1,0),(1,0),(0,1),(0,-1),(-1,1),(-1,-1),(1,1),(1,-1)):
            other=border[1+i:1+i+z.shape[0],1+j:1+j+z.shape[1]]
            delta=abs(other-z)
            w=(other>0)/(1.+(delta/.10)**2)**2
            count+=(delta<.2)&(other>0)
            num+=other*w
            den+=w
        z=np.where(z0>0,num/den,0.)
    valid=(count>=3)&(z>0)
    return np.where(valid,z,0.),np.where(valid,q*np.minimum(1.,count/5.),0.),repair&valid


def section(axis):
    """Single global coordinate grid, including the actual final station."""
    if axis.shape!=(42663,10) or not np.isfinite(axis).all() or np.any(np.diff(axis[:,0])<=0):
        raise ValueError('survey abscissa')
    s=np.minimum(np.arange(WIDTH)*SPACING,axis[-1,0])
    if not np.all(np.diff(s)>0) or abs(s[-1]-axis[-1,0])>1.e-7:
        raise ValueError('unexpected survey length')
    p=np.stack([np.interp(s,axis[:,0],axis[:,k]) for k in range(1,10)],axis=1)
    tangent=np.linalg.norm(p[:,3:5],axis=1)
    if np.any(tangent<1.e-8):
        raise ValueError('degenerate survey tangent')
    p[:,3:5]/=tangent[:,None]
    return p


def read_depth(root,key,fold,side):
    a=np.memmap(root/(key+'.'+fold+'.bin'),'f','r')
    return np.ascontiguousarray(a.reshape(2,WIDTH,HEIGHT,2)[side].transpose(1,0,2))


def geometry(root):
    import cv2
    cv2.setNumThreads(1)
    root=Path(root)
    p=section(np.fromfile(root/'axis.bin','d').reshape(-1,10))
    for side in (0,1):
        z,q,fix=reconcile(*[read_depth(root,k,'train',side) for k in ('up','down')])
        # Reject top-down road returns and sheets invented on the running line.
        h=np.arange(HEIGHT)[:,None]/8.-1.
        d=p[None,:,7+side]
        sign=1.-side*2
        safe=(z>d-.85)&(h-z*p[None,:,5]*sign>.11)
        keep=(q>0)&safe
        x=p[:,0]-sign*z*p[:,4]
        y=p[:,1]+sign*z*p[:,3]
        xyz=np.stack([x,y,p[:,2]+h],axis=2).astype('f')
        xyz[~keep]=0.
        print('side',side,'accepted',int(keep.sum()),'interpolated',int((keep&fix).sum()),flush=True)
        np.save(root/f'grid{side}.npy',np.dstack([xyz,np.where(keep,q,0.),np.broadcast_to(-sign*p[:,4],q.shape),np.broadcast_to(sign*p[:,3],q.shape)]).astype('f'))
        np.save(root/f'range{side}.npy',np.where(keep,z,0.))


def production(atlas,images,station,excluded):
    import json
    import hashlib
    rows=atlas['row']
    poses=atlas['poses']
    ids=json.loads((images/'ids.json').read_text())
    if (excluded.ndim!=2 or excluded.shape[1]!=2 or not len(excluded)
            or set(map(tuple,rows[:,[0,5]]))&set(map(tuple,excluded)) or
            set(ids)!={str(i) for i in range(len(rows))} or
            len(set(ids.values()))!=len(rows) or poses.shape!=(len(rows),17)
            or station.shape!=(len(rows),) or not np.isfinite(poses).all()
            or not np.isfinite(station).all()):
        raise ValueError('invalid production views')
    for i,h in ids.items():
        if hashlib.sha1((images/(i+'.jpg')).read_bytes()).hexdigest()!=h:
            raise ValueError('production input changed')
    return poses


def material_job(root,atlas,station,excluded,indices,workers=4,*,output='material',layered=False):
    """Write disjoint tiles with a common padded support for cross-border filtering."""
    from concurrent.futures import ThreadPoolExecutor
    import ctypes as ct
    import cv2,time
    cv2.setNumThreads(1)
    src=root/'sources'
    poses=production(atlas,src,station,excluded)
    folders=[root/'front',root/'back'] if layered else [root]
    for folder in folders:
        (folder/output).mkdir(exist_ok=True)
    grid=[np.load(folder/'scan'/f'grid{i}.npy','r') for folder in folders for i in (0,1)]
    assert all(q.shape==(HEIGHT,WIDTH,6) and q.dtype==np.float32 for q in grid)
    lib=ct.CDLL(str(root/'tmp/material.so'))
    kernel=lib.material_layers if layered else lib.material
    kernel.argtypes=[ct.c_int]*3+[ct.c_void_p]*2+[ct.c_char_p]+[ct.c_void_p]*3
    kernel.restype=ct.c_int
    def task(i):
        if i<0 or i*BLOCK>=WIDTH-1:raise ValueError('station index')
        destinations=[folder/output/f'{i:03d}.npz' for folder in folders]
        if all(p.exists() for p in destinations):return
        a=i*BLOCK
        ix=np.clip(np.arange(a-PAD,a+BLOCK+PAD+1),0,WIDTH-1)
        x=np.ascontiguousarray(np.stack([g[:,ix] for g in grid]))
        # Empty halo outside the very first/last measurement.
        x[:,:,np.arange(a-PAD,a+BLOCK+PAD+1)<0,3]=0
        x[:,:,np.arange(a-PAD,a+BLOCK+PAD+1)>=WIDTH,3]=0
        sel=np.flatnonzero(abs(station-(a+BLOCK*.5)*SPACING)<(BLOCK*.5+PAD)*SPACING+18.).astype('i')
        p=np.ascontiguousarray(poses[sel],dtype='d')
        delta=np.zeros(x.shape[:3],'f')
        rgba=np.zeros((len(grid),(HEIGHT-1)*PITCH,(len(ix)-1)*PITCH,4),'u1')
        code=kernel(len(sel),len(ix),HEIGHT,sel.ctypes.data,p.ctypes.data,bytes(src),
                    x.ctypes.data,delta.ctypes.data,rgba.ctypes.data)
        if code:raise ValueError(('material failed',code,len(sel),i))
        if layered and delta.any():raise ValueError('layered geometry changed during painting')
        for b,dest in enumerate(destinations):
            bank=slice(2*b,2*b+2)
            temp=dest.with_suffix('.part')
            with temp.open('wb') as stream:
                np.savez_compressed(stream,rgba=rgba[bank],delta=delta[bank],sel=sel)
            temp.rename(dest)
        print(i,len(sel),int((rgba[...,3]>0).sum()),int((x[...,3]>0).sum()),np.count_nonzero(delta),time.ctime(),flush=True)
    with ThreadPoolExecutor(workers) as pool:
        list(pool.map(task,indices))


def guidance(image):
    """Condition a texture prior with observed surroundings in chart space."""
    import cv2
    if image.dtype!=np.uint8 or image.ndim!=3 or image.shape[2]!=4:
        raise ValueError('expected measured colours and confidence')
    h,w=image.shape[:2]
    seed=cv2.resize(image,(w//2,h//2),interpolation=cv2.INTER_AREA)
    weight=seed[:,:,3].astype('f')/255.
    raw=seed[:,:,:3].astype('f')
    filled=raw.copy()
    valid=weight>.08
    for size in (5,15,41,99):
        m=cv2.blur(weight,(size,size))
        available=(m>.008)&~valid
        rgb=cv2.blur(raw*weight[:,:,None],(size,size))
        filled[available]=rgb[available]/m[available,None]
        valid|=available
    filled[~valid]=np.median(raw[weight>.08],axis=0) if (weight>.08).any() else 125
    return np.ascontiguousarray(filled[::-1].clip(0,255).astype('u1'))


def fill_material(image,prediction,geometry):
    """Only synthesise short missing UV intervals. Preserve measured texture exactly."""
    import cv2
    h,w=image.shape[:2]
    if (prediction.shape!=(h//2,w//2,3) or prediction.dtype!=np.uint8 or
            image.dtype!=np.uint8 or image.shape!=(h,w,4) or geometry.shape!=(h,w)):
        raise ValueError('inconsistent texture lattice')
    valid=image[:,:,3]>0
    known=valid&geometry
    distance=cv2.distanceTransform((~known).astype('u1'),cv2.DIST_L2,3)
    donors=cv2.boxFilter(known.astype('f'),-1,(47,47))
    patch=~valid&geometry&(distance<=17.)&(donors>.14)
    out=image.copy()
    origin=np.where(known,1,0).astype('u1')
    if patch.any():
        prior=guidance(image)[::-1].astype('f')
        delta=prediction[::-1].astype('f')-prior
        # Constrain exposure and limit any new high-frequency contrast.
        delta-=cv2.GaussianBlur(delta,(19,19),4.)*.76
        rgb=cv2.resize(prior+np.clip(delta,-24.,24.),(w,h))
        out[patch,:3]=np.rint(rgb[patch]).clip(0,255).astype('u1')
        out[patch,3]=np.rint(np.clip(1-distance[patch]/20.,.04,1.)*112.).astype('u1')
        origin[patch]=2
    out[~geometry]=0
    return out,origin


def triangulate(points,confidence):
    """Only retain local four-corner support. Reject bridges across folds."""
    if points.ndim!=3 or points.shape[-1]!=3 or points.shape[:2]!=confidence.shape:
        raise ValueError('incompatible positions')
    h,w=confidence.shape
    ok=(confidence>.06)&np.isfinite(points).all(2)
    good=ok[:-1,:-1]&ok[1:,:-1]&ok[:-1,1:]&ok[1:,1:]
    for v in (points[1:]-points[:-1],points[:,1:]-points[:,:-1]):
        mask=(v*v).sum(2)<.285**2
        good&=(mask[:,1:]&mask[:,:-1]) if mask.shape[1]==w else (mask[1:,:]&mask[:-1,:])
    return good


def surface_piece(root,i,grids):
    """Solve in a padded chart and cut once per disjoint world interval."""
    import cv2
    start=i*BLOCK
    length=min(BLOCK,WIDTH-1-start)
    if start<0 or length<=0:raise ValueError('end of survey')
    end=i==WINDOWS-1
    tail=end and (root/'tip/222.npz').is_file()
    with np.load(root/('tip' if tail else 'material')/f'{i:03d}.npz') as data:
        raw,delta=data['rgba'],data['delta']
    if np.any(abs(delta)>.037):raise ValueError('excessive photometric offset')
    if not end:
        pred=cv2.imread(str(root/'generated'/f'{i:03d}.png'))
        if pred is None or pred.shape!=(480,1224,3):raise ValueError('missing world completion')
        pred=pred[:,:,::-1].reshape(2,240,1224,3)
    ix=np.clip(np.arange(start-PAD,start+BLOCK+PAD+1),0,WIDTH-1)
    result=[]
    for side,g in enumerate(grids):
        sample=np.ascontiguousarray(g[:,ix])
        # No inferred movement at a shared seam. Both tiles use the same
        # measured vertex and the neighbouring UV gutter is copied verbatim.
        move=cv2.GaussianBlur(delta[side],(3,3),.73)*.62
        move[:,(ix%BLOCK)==0]=0
        xyz=sample[:,:,:3].copy()
        xyz[:,:,:2]+=sample[:,:,4:6]*move[:,:,None]
        q=sample[:,:,3]
        flag=triangulate(xyz,q)
        visible=cv2.resize(flag.astype('u1'),raw.shape[1:3][::-1],interpolation=cv2.INTER_NEAREST)>0
        valid=(raw[side,:,:,3]>0)&visible
        if end:
            image=raw[side].copy()
            image[~visible]=0
            mask=valid.astype('u1')
        else:
            image,mask=fill_material(raw[side],pred[side],visible)
        if not np.array_equal(image[valid],raw[side][valid]):
            raise AssertionError('measured texel overwritten')
        # Taper toward unsupported geometry in world space. No change
        # to the colour or to the shape of the collision surface.
        d=cv2.distanceTransform((mask>0).astype('u1'),cv2.DIST_L2,3)
        alpha=cv2.GaussianBlur(image[:,:,3],(7,7),1.4).astype('f')
        cq=cv2.resize(q,(image.shape[1],image.shape[0]))
        weight=np.minimum(d/4.,1.)*(.51+.42*cq)
        image[:,:,3]=np.rint(alpha*weight).clip(0,255).astype('u1')
        image[mask==0,:]=0
        cut=slice(PITCH*PAD,PITCH*(PAD+length))
        m=mask[:,cut]
        im=image[:,cut].copy()
        f=flag[:,PAD:PAD+length]&((im[:,:,3].reshape(HEIGHT-1,PITCH,length,PITCH)>2).any((1,3)))
        result.append((xyz[:,PAD:PAD+length+1],f,im,m,move[:,PAD:PAD+length+1]))
    return result


def indexed_patch(xyz,valid,texture,gutter):
    """Global UV lattice. A storage boundary never changes a vertex."""
    h,w=xyz.shape[:2]
    if (valid.shape!=(h-1,w-1) or texture.shape!=((h-1)*PITCH,(w-1)*PITCH+2*gutter,4)):
        raise ValueError('chart dimensions')
    if not valid.any():return None
    j,i=np.nonzero(valid)
    k=i+j*w
    faces=np.column_stack([k,k+w,k+1,k+1,k+w,k+w+1]).reshape(-1,3)
    used,inverse=np.unique(faces.ravel(),return_inverse=True)
    x,y=used%w,used//w
    vert=np.column_stack([xyz[y,x],(x*PITCH+gutter)/texture.shape[1],y/(h-1)]).astype('<f4')
    return vert,inverse.reshape(-1,3).astype('<u4'),texture


def padded_texture(strip, left, right, gutter=4*PITCH):
    """Require a common metric edge before sharing neighbouring texture samples."""
    v, rgba = strip
    def edge(other, before):
        if other is None:
            return np.zeros((rgba.shape[0],gutter,4),'u1')
        xyz, image = other
        if not np.array_equal(xyz[:,-1 if before else 0],v[:,0 if before else -1]):
            raise ValueError('noncoincident chart boundary')
        return image[:,-gutter:] if before else image[:,:gutter]
    return np.hstack([edge(left,True),rgba,edge(right,False)])


def supported_rear(xyz, faces, rgba, trusted, front, support):
    """Retain a second measured surface only where all four coordinates agree.

    The secondary texture was photographed with occlusion tests against
    both sides. Its UVs cannot be transferred to a different 3-D sample.
    Remove the colour as well as the faces, including before mip filtering.
    """
    if (xyz.ndim!=3 or xyz.shape[-1]!=3 or front.shape!=xyz.shape
            or trusted.shape!=xyz.shape or support.shape!=xyz.shape[:2]
            or faces.shape!=tuple(i-1 for i in support.shape)
            or rgba.shape!=tuple(i*PITCH for i in faces.shape)+(4,)):
        raise ValueError('incompatible secondary surface')
    fixed=(xyz==trusted).all(2)&support
    separated=(np.linalg.norm(xyz-front,axis=2)>=.37)&np.any(front!=0.,axis=2)
    retain=triangulate(xyz,fixed&separated)&faces
    result=rgba.copy()
    height,width=faces.shape
    result.reshape(height,PITCH,width,PITCH,4).swapaxes(1,2)[~retain]=0
    return retain,result


def bake(root, out, workers=3, *, rear=False):
    """Build the complete near layer from surveyed grids, photos and fixed predictions.

    The destination must be fresh. A missing observation or an incompatible
    neighbouring mesh may not silently inherit material from an earlier bake.
    """
    import cv2
    import json
    from concurrent.futures import ThreadPoolExecutor
    from . import pix_fit_strata
    root,out=Path(root),Path(out)
    out.mkdir(exist_ok=False)
    tiles=out/'tiles'
    strips=out/'strips'
    masks=out/'provenance'
    for folder in (tiles,strips,masks):
        folder.mkdir()
    axis=np.fromfile(root/'scan/axis.bin','d').reshape(-1,10)
    positions=section(axis)
    grids=[np.load(root/'scan'/f'grid{k}.npy','r') for k in range(2)]
    def build(i):
        for side,(v,f,rgba,origin,move) in enumerate(surface_piece(root,i,grids)):
            j=2*i+side
            if not cv2.imwrite(str(masks/f'{j:03d}.png'),origin):
                raise OSError('could not store material provenance')
            np.savez_compressed(strips/f'{j:03d}.npz',v=v,f=f,rgba=rgba,move=move)
    def neighbour(j):
        if 0<=j<2*WINDOWS:
            with np.load(strips/f'{j:03d}.npz') as a:
                return a['v'],a['rgba']
        return None
    def emit(j):
        with np.load(strips/f'{j:03d}.npz') as a:
            v,f,image=a['v'],a['f'],a['rgba']
        texture=padded_texture((v,image),neighbour(j-2),neighbour(j+2))
        packed=indexed_patch(v,f,texture,4*PITCH)
        origin=cv2.imread(str(masks/f'{j:03d}.png'),cv2.IMREAD_UNCHANGED)
        counts=np.bincount(origin[image[:,:,3]>2],minlength=3).tolist()
        row=None
        if packed is not None:
            center=positions[min(WIDTH-1,(j//2)*BLOCK+BLOCK//2),:3]
            row=pix_fit_strata._emit(tiles,j,center,80.,3,packed)
        return dict(side=j%2,j=j,mask=counts,squares=int(f.sum()),asset=row)
    with ThreadPoolExecutor(workers) as pool:
        list(pool.map(build,range(WINDOWS)))
        rows=list(pool.map(emit,range(2*WINDOWS)))
    if not rear and any(all(r['asset'] is None for r in rows[j:j+2]) for j in range(0,len(rows),2)):
        raise ValueError('entire chart window missing')
    (out/'records.json').write_text(json.dumps(rows))
    return rows


def _material_opacity(alpha,kind,weights):
    """Downweight isolated support when a chart and the field share observations."""
    import cv2
    if (kind not in (3,4,5) or alpha.ndim!=2 or alpha.dtype!=np.uint8
            or not alpha.any() or len(weights)!=2):
        raise ValueError('invalid metric chart support')
    floor,gain=weights
    if not (0<=floor and 0<=gain and 0<floor+gain<=1):
        raise ValueError('invalid chart influence')
    # A three-texel radius fits inside the surveyed sidewall gutter. Foliage
    # islands have a narrower border and a lower peak confidence.
    width,scale=(5,167) if kind==4 else (7,237)
    local=cv2.blur(alpha,(width,width))
    support=np.minimum(local.astype('f')/scale,1.)
    out=np.rint(alpha*(floor+gain*support*support)).astype('u1')
    return out if out.any() else (alpha>0).astype('u1')


def _weight_material(data,kind,weights):
    """Re-encode only the opacity channel. Preserve UVs, positions and colour."""
    import base64
    import cv2
    mesh,sep,png=data.rpartition(b'","')
    if not sep or not png.endswith(b'")'):
        raise ValueError('missing surface material')
    raw=base64.b64decode(png[:-2],validate=True)
    image=cv2.imdecode(np.frombuffer(raw,'u1'),cv2.IMREAD_UNCHANGED) if raw else None
    if image is None or image.ndim!=3 or image.shape[2]!=4:
        raise ValueError('missing surface opacity')
    image[:,:,3]=_material_opacity(image[:,:,3],kind,weights)
    ok,buf=cv2.imencode('.png',image,[cv2.IMWRITE_PNG_COMPRESSION,2])
    if not ok:
        raise ValueError('material encoding failed')
    return mesh+sep+base64.b64encode(buf)+b'")'


def compose(base, horizon, near, tiles, *, rear=None, foliage=None, support_weights=None):
    """Extend a frozen atlas in the same frame, rejecting stale or missing pages.

    The caller provides the original field and road pages in the export
    directory. Return a manifest for pix_fit.course_browser. No reference
    image, test pose, or frame-indexed lookup is needed by this step.
    Optional (floor, gain) weights affect only metric foreground opacity.
    """
    import hashlib
    import json
    from . import pix_fit
    base,horizon,near,tiles=map(Path,(base,horizon,near,tiles))
    manifest=json.loads((base/'atlas.json').read_text())
    if 'relief' in manifest:
        raise ValueError('expected the unmodified field and road atlas')
    distant=json.loads((horizon/'pages.json').read_text())['relief']
    strips=json.loads((near/'records.json').read_text())
    if ({r['kind'] for r in distant}!={1,2} or len(strips)!=2*WINDOWS
            or any((r['j'],r['side'])!=(j,j%2) for j,r in enumerate(strips))
            or any(not any(r['asset'] for r in strips[j:j+2])
                   for j in range(0,len(strips),2))):
        raise ValueError('incomplete horizon or metric chart')
    behind=[]
    trees=[]
    if rear is not None:
        rear=Path(rear)
        behind=json.loads((rear/'records.json').read_text())
        # Only a genuinely visible second sheet earns material. Empty
        # intervals behind an opaque wall must remain empty.
        if (len(behind)!=len(strips) or not any(r['asset'] for r in behind)
                or any((r['j'],r['side'])!=(j,j%2) for j,r in enumerate(behind))):
            raise ValueError('invalid secondary depth grid')
    if foliage is not None:
        foliage=Path(foliage)
        trees=json.loads((foliage/'pages.json').read_text())['relief']
        if not behind or not trees or any(r['kind']!=4 for r in trees):
            raise ValueError('invalid independent vegetation layer')
    pages=[]
    def append(folder, row):
        old=row['name']
        if len(old)!=5 or old[0]!='u' or not old[1:].isdigit():
            raise ValueError('invalid chart name')
        data=(folder/'tiles'/(old+'.js')).read_bytes()
        header=('tileAsset("'+old+'"').encode()
        if not data.startswith(header) or hashlib.sha256(data).hexdigest()!=row['sha']:
            raise ValueError('surface page checksum mismatch')
        if support_weights is not None and row['kind'] in (3,4,5):
            data=_weight_material(data,row['kind'],support_weights)
        key=f'u{len(pages):04d}'
        data=('tileAsset("'+key+'"').encode()+data[len(header):]
        target=tiles/(key+'.js')
        if target.exists():
            if target.read_bytes()!=data:
                raise ValueError('conflicting world page')
        else:
            with target.open('xb') as out:
                out.write(data)
        pages.append(dict(row,name=key,sha=hashlib.sha256(data).hexdigest()))
    for row in distant:
        append(horizon,row)
    for folder,records,kind in ((near,strips,3),(rear,behind,5)):
        for r in records:
            if r['asset'] is not None:
                if r['asset']['kind']!=3 or r['asset']['name']!=f"u{r['j']:04d}":
                    raise ValueError('near surface must be fixed in world space')
                append(folder,dict(r['asset'],kind=kind))
    for row in trees:
        append(foliage,row)
    manifest['relief']=pages
    pix_fit._validate_world(manifest)
    return manifest
