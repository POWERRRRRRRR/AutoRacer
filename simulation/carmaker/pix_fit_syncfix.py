"""Offline TM99 multi-view guidance with the published SyncFix checkpoint.

Official sources:
https://github.com/Deming77/SyncFix/tree/1ed1efeb6f2485f8ce107f4989f00a4562ecc614
https://drive.google.com/drive/folders/1Nj0g68OhoMLlPR6gBplj-ttfdAfFh3Be

The model sees only training renders of the frozen Mip scene. It has no
access to camera photographs or held renders through the conditioning API.
The output is a set of targets for a separate world-space fitting experiment.
"""
import hashlib
import json
from pathlib import Path
import tempfile
import time

import numpy as np

if __package__:
    from . import pix_fit_distill as distill, pix_fit_harmonizer as harmonizer
else:
    import pix_fit_distill as distill
    import pix_fit_harmonizer as harmonizer


REVISION = '1ed1efeb6f2485f8ce107f4989f00a4562ecc614'
CODE = 'fd12b42e5cc8607c3262bd9b4187a653c0b2b99d926c9075e8194b376c4b6b06'
MODEL = 'fb615820d40bc5675b06da492dfe02f86320f18b2d435258bbf60c290d6c0f30'
ASSETS = {
    'config.yaml': 'ba9670b2891b9b0a6d8edff77367b5575da9904207b0b0dba79d2d1ffdb60331',
    'sdxl/vae/config.json': '0b331c8ac22ded5f9997a144a575c1d113d6169aff262c353f39015bd24a6264',
    'sdxl/scheduler/scheduler_config.json': 'af3e45a949aff8b8341ab8b811429ec03fee857a700a1d9477363e4fff9666e2',
    'model.safetensors': MODEL,
}
FRAMES = '1bc0a1c15d364ca9003ceac9069c5f6387c235f83b6e0a05253cd53e57a20699'
TRAIN_RGB = '880fdd5d40f4432e7350f3fd913d08576d947efd3e082e431a8d04551b9393a9'


def _select(frames, train, renders):
    """Check the split before reading any pixels. Slice once, before grouping."""
    production, _ = distill.portions(frames)
    if (train.dtype.kind not in 'iu' or not np.array_equal(train, production)
            or hashlib.sha256(frames.astype('<i8')).hexdigest()!=FRAMES):
        raise ValueError('unverified production poses')
    if renders.dtype!=np.uint8 or renders.shape!=(100, 600, 960, 3):
        raise ValueError('expected the frozen full-size RGB camera renders')
    rgb = np.ascontiguousarray(renders[production])
    if hashlib.sha256(rgb).hexdigest()!=TRAIN_RGB:
        raise ValueError('production views differ from the frozen Mip render')
    return rgb


def _windows():
    """Exactly one result per training view, with no windows across cuts."""
    for clip in range(4):
        for pos in range(14):
            first = 16*clip + pos
            take = (0, 1) if pos==0 else (1, 2) if pos==13 else (1,)
            yield (first, first+1, first+2), take


def _verify(root):
    """Verify the upstream Python package, weights and codec configuration."""
    if (root/'revision').read_text().strip()!=REVISION:
        raise ValueError('unexpected upstream revision')
    h = hashlib.sha256()
    package = root/'src/src/syncfix'
    for script in sorted(package.rglob('*.py')):
        h.update(script.relative_to(package).as_posix().encode()+b'\0'+script.read_bytes())
    if h.hexdigest()!=CODE:
        raise ValueError('unverified SyncFix inference package')
    for name, sha in ASSETS.items():
        if harmonizer.digest(root/name)!=sha:
            raise ValueError('unverified SyncFix asset '+name)


def _build(root, *, scratch=None):
    """Recreate the released inference model offline and strictly load every tensor.

    The release includes both UNet and SDXL VAE weights. The upstream helper
    downloads a second VAE before loading them with strict=False, and may
    fetch VGG for a training loss. Use the included VAE with the upstream
    builder and omit all training-only losses. No SDXL text encoder is used.
    """
    import torch
    import yaml
    from diffusers import FlowMatchEulerDiscreteScheduler
    from safetensors.torch import load_file, save_file
    from syncfix.models import builder
    from syncfix.models.syncfix import SyncFixConfig, SyncFixModel
    from syncfix import inference
    package = (root/'src/src/syncfix').resolve()
    if not all(Path(mod.__file__).resolve().is_relative_to(package) for mod in (inference, builder)):
        raise ValueError('unexpected SyncFix import location')
    cfg = yaml.safe_load((root/'config.yaml').read_text())
    state = load_file(str(root/'model.safetensors'), device='cpu')
    if len(state)!=1924 or any(v.dtype!=torch.bfloat16 for v in state.values()):
        raise ValueError('unexpected SyncFix tensor inventory')
    # Empty initialization avoids a full FP32 copy of the denoiser on the host.
    with torch.device('meta'):
        den = builder.build_denoiser(unet_input_channels=cfg['unet_input_channels'],
                                     vae_num_channels=cfg['vae_num_channels'])
    with tempfile.TemporaryDirectory(dir=root if scratch is None else scratch) as temp:
        codec = Path(temp)/'vae'
        codec.mkdir()
        (codec/'config.json').write_bytes((root/'sdxl/vae/config.json').read_bytes())
        vae_state = {k.removeprefix('vae.vae_model.'): t for k, t in state.items()
                     if k.startswith('vae.vae_model.')}
        save_file(vae_state, str(codec/'diffusion_pytorch_model.safetensors'), metadata={'format':'pt'})
        vae = builder.build_vae(backbone_signature=temp)
    config = SyncFixConfig(timestep_sampling=cfg['timestep_sampling'],
                           selected_timesteps=cfg['selected_timesteps'], prob=cfg['prob'],
                           bridge_noise_sigma=cfg['bridge_noise_sigma'], pixel_loss_weight=0.)
    scheduler = FlowMatchEulerDiscreteScheduler.from_pretrained(
        str(root/'sdxl'), subfolder='scheduler', local_files_only=True)
    model = SyncFixModel(config, denoiser=den, vae=vae,
                         conditioner=builder.build_conditioner([], []),
                         sampling_noise_scheduler=scheduler)
    # The upstream export omits this frozen training counter.
    state['num_iterations'] = model.num_iterations.detach()
    model.load_state_dict(state, strict=True, assign=True)
    if any(p.is_meta for p in model.parameters()):
        raise ValueError('uninitialised SyncFix tensor')
    model.vae.vae_model.enable_slicing()
    return model.eval().requires_grad_(False), inference.evaluate_batch


def _predict(images, evaluate):
    """Keep original pixel centres and focal length. Pad only the vertical axis."""
    from PIL import Image
    if images.shape!=(3, 600, 960, 3) or images.dtype!=np.uint8:
        raise ValueError('expected three full-size RGB renders')
    pad = np.pad(images, ((0,0),(4,4),(0,0),(0,0)), mode='reflect')
    result = evaluate([Image.fromarray(x) for x in pad], num_sampling_steps=1,
                      resize_hw=(608, 960), num_reference_samples=0)
    out = np.stack([np.asarray(image) for image in result])
    if out.shape!=pad.shape or out.dtype!=np.uint8:
        raise ValueError('unexpected multi-view output')
    return out[:, 4:-4].copy()


def _control(images, output, predict):
    """Reject a model that ignores neighbours, or changes the seeded result."""
    if not np.array_equal(output, predict(images)):
        raise ValueError('non-repeatable SyncFix inference')
    single = predict(images[[1,1,1]])
    diff = abs(output[1].astype('i2')-single[1])
    if not diff.any():
        raise ValueError('no cross-view influence')
    return float(diff.mean())


def run(production, root, dest):
    """Publish a checked pilot first, then complete the 64 production views."""
    from functools import partial
    import torch
    started = time.monotonic()
    dest.mkdir(parents=True, exist_ok=True)
    if any((dest/(name+suffix)).exists() for name in ('pilot','sync') for suffix in ('.json','.npy')):
        raise ValueError('use a fresh SyncFix output')
    frames = np.load(production/'frames.npy', allow_pickle=False)
    train = np.load(production/'train.npy', allow_pickle=False)
    drive = np.load(production/'drive.npy', mmap_mode='r', allow_pickle=False)
    rgb = _select(frames, train, drive)
    del drive
    _verify(root)
    capacity = torch.cuda.get_device_properties(0).total_memory
    torch.cuda.set_per_process_memory_fraction(min(1., (12<<30)/capacity), 0)
    torch.cuda.reset_peak_memory_stats()
    model, evaluate = _build(root)
    model.to(device='cuda', dtype=torch.bfloat16)
    evaluate = partial(evaluate, model)
    choices, windows, results = [], [], []
    def publish(name, selected, data, entries, influence):
        output = dest/(name+'.npy')
        np.save(output, data)
        record = dict(
            model=MODEL, upstream=REVISION, source=CODE, assets=ASSETS, torch=torch.__version__,
            input_rgb=TRAIN_RGB, real_references=0, guidance_rows=train[selected].tolist(),
            frames=frames[train[selected]].tolist(), windows=entries, pad_y=[4,4], steps=1,
            output_sha256=harmonizer.digest(output), seconds=time.monotonic()-started,
            peak_reserved_bytes=torch.cuda.max_memory_reserved(), repeat_identical=True,
            neighbour_mae=influence, change_mae=float(abs(rgb[selected].astype('i2')-data).mean()))
        (dest/(name+'.json')).write_text(json.dumps(record, indent=2))
        print('verified', output.name, record['output_sha256'], 'reserved',
              record['peak_reserved_bytes'], 'change', record['change_mae'], flush=True)
    with torch.inference_mode():
        for indices, take in _windows():
            rows = np.array(indices)
            poses = frames[train[rows]]
            seed = int(poses[1])
            def predict(batch):
                torch.manual_seed(seed)
                return _predict(batch, evaluate)
            images = rgb[rows]
            batch = predict(images)
            event = dict(poses=poses.tolist(), rows=train[rows].tolist(), seed=seed)
            if not windows:
                influence = _control(images, batch, predict)
                print('repeat exact, centre change with duplicate neighbours', influence, flush=True)
                publish('pilot', rows, batch, [dict(event, selected=[0,1,2])], influence)
            results.extend(batch[list(take)])
            choices.extend(rows[list(take)])
            windows.append(dict(event, selected=list(take)))
            print('sync', len(windows), poses, take, round(time.monotonic()-started, 2), flush=True)
    if choices!=list(range(64)):
        raise ValueError('incomplete or duplicate guidance')
    publish('sync', choices, np.stack(results), windows, influence)
    return dest/'sync.npy'


def _native_input(production, native, expected):
    """Require exactly the approved HD production batch, never the holdout set."""
    frames = np.load(production/'frames.npy', allow_pickle=False)
    train = np.load(production/'train.npy', allow_pickle=False)
    official, _ = distill.portions(frames)
    if (train.dtype.kind not in 'iu' or not np.array_equal(train, official)
            or hashlib.sha256(frames.astype('<i8')).hexdigest()!=FRAMES):
        raise ValueError('unverified native production poses')
    images = np.load(native, mmap_mode='r', allow_pickle=False)
    if (images.shape!=(len(official),1200,1920,3) or images.dtype!=np.uint8
            or harmonizer.digest(native)!=expected):
        raise ValueError('native RGB or digest mismatch')
    return frames[official], official, images


def _consensus(proposals):
    """Robust mode of overlapping triplet predictions of the *same* latent.

    Condition on both neighbouring views when possible. Distant predictions
    receive bounded influence. All comparisons use a single target camera,
    prior to decoding. Never average pixels across camera positions.
    """
    x = np.asarray(proposals, dtype='f')
    if (x.ndim!=4 or x.shape[1]!=4 or not 1<=len(x)<=3
            or not np.isfinite(x).all()):
        raise ValueError('invalid latent hypotheses')
    if len(x)==1:
        return x[0], np.zeros(x.shape[2:], 'f')
    centre = np.median(x, axis=0)
    for _ in range(3):
        delta = ((x-centre)**2).mean(1, keepdims=True)
        weight = 1./np.sqrt(delta+.015**2)
        centre = (x*weight).sum(0)/weight.sum(0)
    return centre, np.sqrt(((x-centre)**2).mean((0,1)))


def _native_latent(model, tensor):
    """One published flow step with attention shared across three cameras."""
    scheduler = model.sampling_noise_scheduler
    scheduler.set_timesteps(sigmas=np.array([1.]))
    t = scheduler.timesteps[0]
    cond = model._get_conditioning({}, set_ucg_rate_zero=True, device=tensor.device)
    if cond!={'cond':{}}:
        raise ValueError('expected unconditioned SyncFix export')
    field = model.denoiser(sample=tensor, timestep=t.to(tensor.device).repeat(3),
                           conditioning=cond, num_views=3)
    return scheduler.step(field, t, tensor, return_dict=False)[0]


def run_native(production, native, expected, root, dest, *, prepared=None):
    """Offline native-resolution guidance. Each pose is encoded and decoded once.

    A unique seed per camera fixes its VAE draw across all its triplets. Share
    attention across views, then reconcile overlapping windows in latent space.
    """
    import torch
    started = time.monotonic()
    dest.mkdir(parents=True, exist_ok=True)
    if any((dest/name).exists() for name in ('guide.npy','guide.json','guide.part.npy')):
        raise FileExistsError('use a fresh native output directory')
    poses, train, images = _native_input(production, native, expected)
    cap = torch.cuda.get_device_properties(0).total_memory
    torch.cuda.set_per_process_memory_fraction(min(1., (14<<30)/cap), 0)
    torch.cuda.reset_peak_memory_stats()
    if prepared is None:
        _verify(root)
        prepared, _ = _build(root, scratch=dest)
    model = prepared.to(device='cuda', dtype=torch.bfloat16)
    # One complete image per VAE call. Avoid the release's 128x128 latent tiles.
    model.vae.tiling_size = (152,240)
    def encode(frame, seed):
        inp = np.pad(frame, ((8,8),(0,0),(0,0)), mode='reflect')
        data = torch.from_numpy(inp).permute(2,0,1)[None].to('cuda').float()
        torch.manual_seed(int(seed))
        return model.vae.encode((data/127.5-1).bfloat16())
    def decode(latent):
        z = torch.from_numpy(latent)[None].to(device='cuda', dtype=torch.bfloat16)
        image = model.vae.decode(z)[0,:,8:-8,:].permute(1,2,0).float()
        if image.shape!=(1200,1920,3) or not bool(torch.isfinite(image).all()):
            raise ValueError('invalid native SyncFix output')
        return ((image.clamp(-1,1)+1)*127.5).byte().cpu().numpy()
    windows, choices, uncertainty = [], [], []
    pending = np.lib.format.open_memmap(dest/'guide.part.npy', mode='w+', dtype='u1',
                                        shape=images.shape)
    with torch.inference_mode():
        for clip in range(4):
            lo = 16*clip
            codes = {}
            candidates = {j:[] for j in range(lo,lo+16)}
            for group,_ in _windows():
                if group[0]//16!=clip:
                    continue
                for k in group:
                    if k not in codes:
                        codes[k] = encode(images[k],poses[k])
                z = torch.cat([codes[k] for k in group])
                if z.shape!=(3,4,152,240):
                    raise ValueError('unexpected native latent shape')
                latent = _native_latent(model,z)
                if not windows:
                    if not torch.equal(latent,_native_latent(model,z)):
                        raise ValueError('non-repeatable native result')
                    no_neighbours = _native_latent(model,z[[1,1,1]])
                    change = abs(latent[1].float()-no_neighbours[1].float()).mean().item()
                    if not change>0.:
                        raise ValueError('no cross-view influence on latent')
                    print('repeat exact, neighbour latent MAE',change,flush=True)
                for j,k in enumerate(group):
                    candidates[k].append(latent[j].float().cpu().numpy())
                del codes[group[0]]
                windows.append(dict(rows=train[list(group)].tolist(),
                                    frames=poses[list(group)].tolist()))
                print('native',len(windows),group,torch.cuda.max_memory_reserved(),
                      round(time.monotonic()-started,2),flush=True)
            for k, proposals in candidates.items():
                fused, spread = _consensus(proposals)
                pending[k] = decode(fused)
                uncertainty.append(spread)
                choices.append(k)
            pending.flush()
            print('decoded',clip,torch.cuda.max_memory_reserved(),time.ctime(),flush=True)
    if choices!=list(range(64)) or len(windows)!=56:
        raise ValueError('incomplete native coverage')
    edits = [float(abs(pending[i].astype('i2')-images[i]).mean()) for i in choices]
    del pending
    if min(edits)<=0.:
        raise ValueError('unchanged native view')
    np.save(dest/'spread.npy',np.stack(uncertainty))
    meta = dict(model=MODEL, upstream=REVISION, source=CODE, assets=ASSETS, torch=torch.__version__,
                input_sha256=expected, real_references=0, guidance_rows=train.tolist(),
                frames=poses.tolist(), windows=windows, pad_y=[8,8], steps=1, tiling=False,
                view_seeds=poses.tolist(), input_shape=images.shape, repeat_identical=True,
                neighbour_latent_mae=change, per_view_mae=edits, change_mae=float(np.mean(edits)),
                peak_reserved_bytes=torch.cuda.max_memory_reserved(),
                spread_sha256=harmonizer.digest(dest/'spread.npy'),
                output_sha256=harmonizer.digest(dest/'guide.part.npy'),
                seconds=time.monotonic()-started)
    (dest/'guide.part.npy').replace(dest/'guide.npy')
    (dest/'guide.part.json').write_text(json.dumps(meta,indent=2))
    (dest/'guide.part.json').replace(dest/'guide.json')
    print('native verified',meta['output_sha256'],meta['seconds'],flush=True)
    return dest/'guide.npy'
