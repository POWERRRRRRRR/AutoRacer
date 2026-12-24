"""Offline per-frame NVIDIA Harmonizer evaluation. No observations leave the job.

Official TorchScript export, https://huggingface.co/nvidia/Harmonizer
20ca33d4612b1e98e0526b3a7ee604af5b289f58/harmonizer_nontemporal.pt.
The checkpoint is supplied separately. It includes the full single-image model.
Do not treat the output as measurements, temporal predictions or a 3D scene.
"""

import argparse
import hashlib
import json
from pathlib import Path
import time

import numpy as np


MODEL_SHA256 = 'ece8e2daa914e8c2a027a2da94e0eb2064491d5b3fd8514009fae9a442e06e90'


def digest(path):
    sha = hashlib.sha256()
    with path.open('rb') as file:
        for block in iter(lambda: file.read(4 << 20), b''):
            sha.update(block)
    return sha.hexdigest()


def _rmsnorm(x, weight, eps, sm_margin, zero_centered_gamma):
    # Transformer Engine's exported inference kernel uses float accumulation.
    # Its SM reservation affects scheduling only.
    y = x.float()
    scale = weight.float() + float(zero_centered_gamma)
    return (y * (y.square().mean(-1, keepdim=True) + eps).rsqrt() * scale).to(x.dtype)


def _operator(torch):
    """Expose the single non-ATen op when running without Transformer Engine."""
    if hasattr(torch.ops.tex_ts, 'rmsnorm_fwd_inf_ts'):
        return None
    lib = torch.library.Library('tex_ts', 'FRAGMENT')
    lib.define('rmsnorm_fwd_inf_ts(Tensor x, Tensor weight, float eps, int sm_margin, '
               'bool zero_centered_gamma) -> Tensor')
    lib.impl('rmsnorm_fwd_inf_ts', _rmsnorm, 'CompositeExplicitAutograd')
    return lib


def _inputs(path, frames):
    images = np.load(path, mmap_mode='r', allow_pickle=False)
    if (images.dtype != np.uint8 or images.ndim != 4 or images.shape[-1] != 3
            or len(images) == 0 or min(images.shape[1:3]) < 16):
        raise ValueError('expected nonempty uint8 RGB array (N,H,W,3)')
    if frames is not None:
        ids = np.load(frames, allow_pickle=False)
        if (ids.shape != (len(images),) or ids.dtype.kind not in 'iu' or np.any(ids < 0)
                or np.any(ids[1:] <= ids[:-1])):
            raise ValueError('expected ordered frame numbers paired with input')
    return images


def _padding(length):
    extra = -length % 16
    return extra//2, extra-extra//2


def _forward(torch, module, image, device='cuda:0'):
    h, w, _ = image.shape
    dy, dx = _padding(h), _padding(w)
    # VAE plus DiT patchification requires multiples of 16. Keep the original
    # sampling grid and discard only the padded margins, even at 600 pixels high.
    rgb = np.pad(image, (dy, dx, (0, 0)), mode='edge')
    x = torch.from_numpy(rgb).permute(2, 0, 1).contiguous().to(device)
    # NVIDIA inference_pix2pix_turbo_harmonizer.py: normalized RGB in B,C,T,H,W.
    x = (x.float()/255. - .5) * 2.
    y = module(x[None, :, None].to(torch.bfloat16))
    if tuple(y.shape) != (1, 3, 1, *rgb.shape[:2]) or not bool(torch.isfinite(y).all()):
        raise ValueError('invalid Harmonizer output shape or values')
    y = y[0, :, 0, dy[0]:dy[0]+h, dx[0]:dx[0]+w]
    return ((y.float()*.5+.5).clamp(0, 1)*255).byte().permute(1, 2, 0).contiguous().cpu().numpy()


def enhance(model, source, output, *, frames=None, memory_gib=None):
    """Process one ordered RGB batch without labels or blending. Refuse overwrite."""
    if output.suffix != '.npy':
        raise ValueError('expected .npy output')
    sidecar = output.with_suffix('.json')
    partial = output.with_suffix('.npy.part')
    if any(p.exists() for p in (output, sidecar, partial)):
        raise FileExistsError(output)
    images = _inputs(source, frames)
    if digest(model) != MODEL_SHA256:
        raise ValueError('unexpected NVIDIA Harmonizer export')
    import torch
    if not torch.cuda.is_available() or not torch.cuda.is_bf16_supported():
        raise RuntimeError('Harmonizer requires CUDA with bfloat16')
    if memory_gib is not None:
        fraction = memory_gib*2**30/torch.cuda.get_device_properties(0).total_memory
        if not 0 < fraction <= 1:
            raise ValueError('memory budget outside the available CUDA device')
        torch.cuda.set_per_process_memory_fraction(fraction, 0)
    adapter = _operator(torch)  # retain the library registration through the last forward
    module = torch.jit.load(str(model), map_location='cuda:0').eval()
    output.parent.mkdir(parents=True, exist_ok=True)
    dest = np.lib.format.open_memmap(partial, mode='w+', dtype=np.uint8, shape=images.shape)
    durations = []
    with torch.inference_mode(), torch.jit.optimized_execution(False):
        for i, image in enumerate(images):
            t = time.perf_counter()
            dest[i] = _forward(torch, module, image)
            durations.append((time.perf_counter()-t)*1000)
            if not i or (i+1) % 10 == 0 or i+1 == len(images):
                print(f'Harmonizer {i+1}/{len(images)} {durations[-1]:.1f} ms', flush=True)
    dest.flush()
    del dest
    report = dict(model='nvidia/Harmonizer/harmonizer_nontemporal.pt', temporal=False,
                  model_sha256=MODEL_SHA256, input_sha256=digest(source),
                  frames_sha256=digest(frames) if frames else None, output_sha256=digest(partial),
                  script_sha256=digest(Path(__file__)), shape=list(images.shape),
                  torch=str(torch.__version__), device=torch.cuda.get_device_name(0),
                  rmsnorm='pytorch' if adapter is not None else 'tex_ts',
                  padding_yx=[_padding(n) for n in images.shape[1:3]],
                  wall_ms=durations, peak_vram_bytes=torch.cuda.max_memory_allocated(0))
    with sidecar.open('x') as file:
        json.dump(report, file, indent=2, allow_nan=False)
    partial.rename(output)
    return report


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('--model', '--input', '--output', '--frames'):
        parser.add_argument(name, required=name != '--frames', type=Path)
    parser.add_argument('--memory-gib', type=float, help='optional process-local CUDA allocation cap')
    args = parser.parse_args()
    enhance(args.model, args.input, args.output, frames=args.frames, memory_gib=args.memory_gib)
