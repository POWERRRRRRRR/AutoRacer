"""Two-pass static registration for the TM99 reconstruction study."""

from pathlib import Path

import numpy as np
from scipy.ndimage import gaussian_filter1d as blur, median_filter
from scipy.spatial import cKDTree

from .pix_cloud import BAGS, check, save
from .pix_course import inputs, road_samples


def frames(out, key):
    f = np.load(out / (key + "-scans.npy"))
    pc = np.memmap(out / (key + ".f32"), "f4", mode="r").reshape(-1, 4)
    check(np.all(f[1:, 2] == (f[:-1, 2] + f[:-1, 3])) and f[-1, 2] + f[-1, 3] == len(pc), "点数不匹配")
    pose = np.load(out / (key + "-poses.npz"))
    t = pose["time"]
    times = f[:, 0] + 0.05
    p = np.stack([np.interp(times, t, x) for x in pose["pos"].T], axis=1)
    fixed = np.interp(times, t, pose["fixed"].astype(float))
    return f, pc, p, fixed


def reference():
    r, _, _, _ = road_samples(inputs()[0])
    # Preserve the original coordinate frame, start, finish and cross section widths.
    d = np.gradient(r[:, :2], axis=0)
    d = blur(d, 4.5, axis=0, mode="nearest")
    t = d / np.linalg.norm(d, axis=1)[:, None]
    return r, t


def quant(x, p=(50, 95, 100)):
    return np.percentile(x, p).tolist()


def windows(out, key, r, anchors):
    f, pc, p, fixed = frames(out, key)
    ids = cKDTree(r).query(p)[1]
    # Training and validation frames are never shared in the new reconstruction.
    groups = np.where(f[:, 4] == 0)[0]
    groups = groups[ids[groups].argsort()]
    track = ids[groups]
    rng = np.random.default_rng(420 if key == "uphill" else 421)
    for idx in anchors:
        start, stop = np.searchsorted(track, [idx - 112, idx + 113])
        subset = groups[start:stop]
        if not len(subset):
            yield np.empty((0, 3)), 0.0
            continue
        pts = np.vstack([pc[int(f[i, 2]) : int(f[i, 2] + f[i, 3]) : 43, :3] for i in subset])
        pts = pts[np.all(abs(pts - r[idx]) < [14, 14, 6], axis=1)]
        if len(pts) > 5500:
            pts = pts[rng.choice(len(pts), 5500, replace=False)]
        yield pts.astype(float) - r[idx], float(np.mean(fixed[subset]))


def register(up, down):
    """Robust point-to-plane translation, prior retained along poorly observed axes."""
    if min(len(up), len(down)) < 120:
        return np.zeros(3), 0, np.nan, np.nan
    tree = cKDTree(up)
    distances, j = tree.query(up, k=9)
    ns = up[j]
    ns -= ns.mean(1, keepdims=True)
    vals, vecs = np.linalg.eigh(ns.transpose(0, 2, 1) @ ns)
    eligible = (distances[:, -1] < 1.25) & (vals[:, 0] < 0.15 * vals[:, 1])
    normals = vecs[:, :, 0]
    src = down[::2]
    delta = np.zeros(3)
    before = 0
    for it in range(9):
        d, idx = tree.query(src + delta)
        mask = (d < 1.3) & eligible[idx]
        n = normals[idx[mask]]
        if len(n) < 60:
            return np.zeros(3), 0, np.nan, np.nan
        err = np.sum(n * (up[idx[mask]] - src[mask] - delta), axis=1)
        if it == 0:
            before = float(np.median(d))
        if it == 8:
            break
        w = (1 + (err / (0.30 if it < 3 else 0.10)) ** 2) ** -1
        reg = len(n) * 0.002
        step = np.linalg.solve((n.T * w) @ n + np.eye(3) * reg, n.T @ (err * w) - reg * delta)
        delta += step
    return delta, len(n), before, float(np.median(d))


def align_clouds(out):
    r, _ = reference()
    anchors = np.arange(0, len(r), 56)
    records = []
    for m, (a, b) in enumerate(zip(*(windows(out, k, r, anchors) for k in BAGS))):
        (up, q), (down, p) = a, b
        d, n, before, after = register(up, down)
        records.append([anchors[m], *d, n, before, after, q, p])
        if m % 100 == 0:
            print("match", m, len(anchors), flush=True)
    tab = np.array(records)
    ok = (
        (tab[:, 4] >= 60)
        & (np.linalg.norm(tab[:, 1:4], axis=1) <= 1.8)
        & (tab[:, 6] <= tab[:, 5] + 0.025)
    )
    check(ok.mean() > 0.8, "静态配准支持不足")
    d = np.column_stack([np.interp(anchors, anchors[ok], line[ok]) for line in tab[:, 1:4].T])
    d = blur(median_filter(d, size=(3, 1), mode="nearest"), 0.85, axis=0, mode="nearest")
    # The pass with better local positioning quality moves less.
    up_weight = (0.25 + tab[:, 7]) / (0.5 + tab[:, 7] + tab[:, 8])
    offset = np.stack([-d * (1 - up_weight[:, None]), d * up_weight[:, None]])
    np.savez(out / "alignment.npz", anchors=anchors, offset=offset, measure=tab, ok=ok)
    save(
        out / "alignment.json",
        dict(
            windows=len(tab),
            accepted=int(ok.sum()),
            before_m=quant(tab[ok, 5]),
            after_m=quant(tab[ok, 6]),
            shift_m=quant(np.linalg.norm(d, axis=1)),
        ),
    )
    print("registration", (out / "alignment.json").read_text(), flush=True)


def registered(out, key, r):
    f, pc, p, fixed = frames(out, key)
    a = np.load(out / "alignment.npz")
    station = cKDTree(r).query(p)[1]
    delta = np.column_stack(
        [np.interp(station, a["anchors"], x) for x in a["offset"][list(BAGS).index(key)].T]
    )
    return f, pc, p + delta, station, delta.astype("f4")


def voxelize(out):
    import subprocess

    r, t = reference()
    np.savetxt(out / "axis.txt", np.c_[r, t], fmt="%.10f")
    for key in BAGS:
        f, pc, p, station, shift = registered(out, key, r)
        np.savetxt(
            out / (key + ".frames"), np.c_[station, f[:, 3:5], shift, p], fmt=["%d"] * 3 + ["%.9f"] * 6
        )
    binary = out / "tmp/voxelize"
    subprocess.run(
        [
            "/usr/bin/g++",
            "-std=c++17",
            "-O3",
            str(Path(__file__).with_name("pix_voxel.cpp")),
            "-o",
            str(binary),
        ],
        check=True,
    )
    subprocess.run([str(binary.resolve())], cwd=out, check=True)
    n = (out / "registered.f32").stat().st_size // 16
    check(n > 0 and (out / "support.bin").stat().st_size == 2 * n, "体素文件不完整")
    header = (
        "# .PCD v0.7 - Point Cloud Data file format\nVERSION 0.7\nFIELDS x y z intensity\n"
        "SIZE 4 4 4 4\nTYPE F F F F\nCOUNT 1 1 1 1\n"
        f"WIDTH {n}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {n}\nDATA binary\n"
    )
    dest = out / "localization"
    dest.mkdir(exist_ok=True)
    import shutil
    from .pix_cloud import DATA

    with (dest / "pointcloud_map.pcd").open("wb") as f, (out / "registered.f32").open("rb") as raw:
        f.write(header.encode())
        shutil.copyfileobj(raw, f, 8 << 20)
    shutil.copyfile(DATA / "map/TM99_uphill/map_origin.yaml", dest / "map_origin.yaml")
