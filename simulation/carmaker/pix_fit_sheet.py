"""Two ordered, multi-return visual surfaces in the shared survey grid."""
from pathlib import Path
import numpy as np

from . import pix_fit_ribbon as ribbon


def supported_sheet(depth, weight, floor, maximum, *, front=None):
    """Bridge only isolated grid holes surrounded by a consistent sheet."""
    import cv2
    if (depth.ndim != 2 or depth.shape != weight.shape or not np.isfinite(depth).all()
            or not np.isfinite(weight).all() or np.any(depth < 0)
            or np.any(weight < 0) or np.any(weight > 1)):
        raise ValueError("invalid selected ranges")
    def safe(z):
        ok = (z > floor) & (z < maximum)
        if front is not None:
            ok &= (front > 0) & (z >= front+.399)
        return ok
    active = (weight > 0) & safe(depth)
    z = np.where(active, depth, 0.).astype('f')
    q = np.where(active, weight, 0.).astype('f')
    median = cv2.medianBlur(z.T.copy(), 3).T
    rows, columns = np.where((z == 0) & (median > 0) & safe(median))
    candidate = median[rows, columns]
    support = np.zeros(rows.shape, 'u1')
    padded = np.pad(z, 1)
    for i in range(3):
        for j in range(3):
            if (i,j) != (1,1):
                support += np.abs(padded[rows+i, columns+j] - candidate) < .155
    interpolated = np.zeros_like(active)
    interpolated[rows[support >= 5], columns[support >= 5]] = True
    z[interpolated] = median[interpolated]
    q[interpolated] = .23
    return z, q, interpolated


def grids(axis, selected, output):
    """Build both grid pairs from the training-only C++ mode selection."""
    import cv2
    cv2.setNumThreads(1)
    p = ribbon.section(np.fromfile(axis, 'd').reshape(-1, 10))
    data = np.memmap(selected, 'f', 'r').reshape(2, ribbon.WIDTH, ribbon.HEIGHT, 2, 2)
    output = Path(output)
    for side in (0, 1):
        h = np.arange(ribbon.HEIGHT)[:, None]/8.-1.
        sign = 1.-side*2
        # The same height threshold as the single surface. A positive bank
        # caps the possible depth. A negative bank sets a lower bound.
        bank = p[None, :, 5]*sign
        threshold = (h-.11)/np.where(bank == 0, 1., bank)
        maximum = np.where(bank > 0, threshold, np.where((bank == 0)&(h <= .11), 0., 18.))
        floor = np.maximum(p[None, :, 7+side]-.85, np.where(bank < 0, threshold, 0.))
        front = None
        for k, layer in enumerate(('front', 'back')):
            folder = output/layer
            folder.mkdir(parents=True, exist_ok=True)
            z, q, fill = supported_sheet(*data[side, :, :, k, :].T, floor, maximum, front=front)
            if k == 0:
                front = z
            grid = np.empty(z.shape+(6,), 'f')
            grid[..., 0] = p[:, 0]-sign*z*p[:, 4]
            grid[..., 1] = p[:, 1]+sign*z*p[:, 3]
            grid[..., 2] = p[:, 2]+h
            grid[..., 3] = q
            grid[..., 4] = -sign*p[:, 4]
            grid[..., 5] = sign*p[:, 3]
            grid[q == 0, :3] = 0.
            if not np.isfinite(grid).all():
                raise ValueError("nonfinite world vertex")
            for name, value in (('range', z), ('interpolated', fill), ('grid', grid)):
                tmp = folder/f'{name}{side}.tmp'
                with tmp.open('wb') as stream:
                    np.save(stream, value)
                tmp.replace(tmp.with_suffix('.npy'))
            print(layer, side, "positions", int((q>0).sum()), "interpolated", int(fill.sum()), flush=True)


def select_behind(primary, candidates, passes):
    """Preserve an existing sheet, retaining only credible returns behind it.

    The primary may be the dominant wall rather than the nearest foliage.
    Nothing from evaluation can change its depth. Each secondary return
    must have strong spatial support or corroboration from another scan pass.
    """
    if len(candidates) != 2 or len(passes) != 2 or primary.ndim != 2:
        raise ValueError("need two candidates and two acquisition passes")
    depth = np.zeros(primary.shape, 'f')
    score = np.zeros_like(depth)
    for z, q in candidates:
        if z.shape != primary.shape or q.shape != z.shape:
            raise ValueError("incompatible sheets")
        support = np.zeros(z.shape, 'u1')
        for sample in passes:
            if sample.shape != z.shape+(2,):
                raise ValueError("incompatible acquisition")
            support += ((sample[..., 1] > 0) & (np.abs(sample[..., 0]-z) < .17))
        confidence = np.minimum(1., q+.12*support)
        take = ((primary > 0) & (z >= primary+.40) & (q >= .27)
                & (confidence >= .54) & (confidence > score))
        depth[take] = z[take]
        score[take] = confidence[take]
    return depth, score


def stable(scan, layered, output):
    """Keep the original front layer byte-for-byte, including its coverage."""
    import shutil
    import cv2
    cv2.setNumThreads(1)
    scan, layered, output = map(Path, (scan, layered, output))
    if output.resolve() in (scan.resolve(), layered.resolve()):
        raise ValueError("keep the input grids")
    for layer in ('front','back'):
        (output/layer).mkdir(parents=True, exist_ok=True)
    p = ribbon.section(np.fromfile(scan/'axis.bin', 'd').reshape(-1, 10))
    for side in (0, 1):
        grid = np.load(scan/f'grid{side}.npy', 'r')
        original = np.load(scan/f'range{side}.npy', 'r')
        for name in ('range','grid'):
            source = scan/f'{name}{side}.npy'
            shutil.copyfile(source, output/'front'/source.name)
        choices = [(np.load(layered/layer/f'range{side}.npy', 'r'),
                    np.load(layered/layer/f'grid{side}.npy', 'r')[..., 3])
                   for layer in ('front','back')]
        passes = [ribbon.read_depth(scan, key, 'train', side) for key in ('up','down')]
        z, q = select_behind(original, choices, passes)
        sign = 1.-2.*side
        h = np.arange(ribbon.HEIGHT)[:,None]/8.-1.
        bank = p[None,:,5]*sign
        maximum = np.where(bank>0, (h-.11)/np.maximum(bank,1.e-12), 18.)
        z, q, fill = supported_sheet(z,q,original,maximum,front=original)
        back = grid.copy()
        back[..., 0] = p[:,0]-sign*z*p[:,4]
        back[..., 1] = p[:,1]+sign*z*p[:,3]
        back[..., 3] = q
        back[q == 0, :3] = 0.
        for name,value in (('range',z),('interpolated',fill),('grid',back)):
            path = output/'back'/f'{name}{side}.tmp'
            with path.open('wb') as stream:
                np.save(stream,value)
            path.replace(path.with_suffix('.npy'))
        print('stable',side,'positions',int((q>0).sum()),'interpolated',int(fill.sum()),flush=True)
