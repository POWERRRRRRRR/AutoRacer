"""Compare finished PCDs in their declared ENU frame, using identical queries."""

import numpy as np
from scipy.spatial import cKDTree
from .pix_cloud import BAGS, PCDS, check, digest, save
from .pix_course import inputs
from .pix_fusion import reference, registered, quant


def cloud(path):
    with path.open("rb") as f:
        header = {}
        for _ in range(20):
            k, _, v = f.readline(255).strip().partition(b" ")
            header[k] = v
            if k == b"DATA":
                break
        check(
            header.get(b"DATA") == b"binary"
            and header.get(b"FIELDS") == b"x y z intensity"
            and header.get(b"TYPE") == b"F F F F"
            and header.get(b"SIZE") == b"4 4 4 4"
            and header.get(b"COUNT") == b"1 1 1 1",
            "unexpected point layout",
        )
        n = int(header[b"POINTS"])
        check(n > 0 and f.tell() + n * 16 == path.stat().st_size, "point count")
        return np.memmap(path, "<f4", mode="r", offset=f.tell(), shape=(n, 4))


def queries(out):
    r, _ = reference()
    rows = []
    for k, key in enumerate(BAGS):
        f, pc, p, _, shift = registered(out, key, r)
        rng = np.random.default_rng(904 + k)
        for j in np.flatnonzero(f[:, 4]):
            first, n = f[j, 2:4].astype(int)
            pts = pc[first + rng.choice(n, min(220, n), replace=False), :3] + shift[j]
            d = np.linalg.norm(pts - p[j], axis=1)
            valid = (d > 3) & (d < 20)
            pts = pts[valid]
            rows.append(np.column_stack((pts, np.full(len(pts), k), np.full(len(pts), j))))
    return np.vstack(rows)


def measure(pc, q, axis):
    # Use a 2.1 m overlap so every accepted match belongs to the search slab.
    # The scan-to-map NN distance is right-censored at 1 m.
    z = np.ascontiguousarray(pc[:, 2])
    check(np.isfinite(z).all(), "bad PCD height")
    nearest = np.full(len(q), np.inf)
    center = np.full(len(axis), np.inf)
    n = np.zeros(len(axis), int)
    for lo in np.arange(-50, 800, 25):
        ii = np.flatnonzero((q[:, 2] >= lo) & (q[:, 2] < lo + 25))
        jj = np.flatnonzero((axis[:, 2] >= lo) & (axis[:, 2] < lo + 25))
        if not (len(ii) or len(jj)):
            continue
        tree = cKDTree(
            pc[(z >= lo - 2.1) & (z <= lo + 27.1), :3], balanced_tree=False, compact_nodes=False
        )
        nearest[ii] = tree.query(q[ii, :3], distance_upper_bound=1.0, workers=4)[0]
        for j, ids in zip(jj, tree.query_ball_point(axis[jj], np.sqrt(5))):
            d = tree.data[ids] - axis[j]
            d = d[(np.sum(d[:, :2] ** 2, axis=1) <= 1) & (abs(d[:, 2]) <= 2)]
            n[j] = len(d)
            if n[j]:
                center[j] = np.linalg.norm(d, axis=1).min()
        del tree
    return nearest, center, n


def compare(out):
    q = queries(out)
    axis = inputs()[0][::10, :4]
    save(out / "query-info.json", dict(sample_count=len(q), radius_m=1, range_m=[3, 20]))
    results = {}
    paths = {"joint": out / "localization/pointcloud_map.pcd", **{k: v[0] for k, v in PCDS.items()}}
    for k, path in paths.items():
        pc = cloud(path)
        d, c, n = measure(pc, q, axis[:, 1:])
        np.savetxt(
            out / (k + "-distances.csv"),
            np.c_[axis, n, c],
            delimiter=",",
            fmt="%.7f",
            header="s_m,x,y,z,n,distance_m",
            comments="",
        )
        np.save(out / (k + "-matches.npy"), d)
        ok = np.isfinite(c)
        r = results[k] = dict(
            points=len(pc),
            sha256=digest(path),
            route_covered=int(ok.sum()),
            route_50cm=int((c <= 0.5).sum()),
            route_m=quant(c[ok]),
        )
        for j, name in enumerate(BAGS):
            select = q[:, 3] == j
            a = d[select]
            r[name] = dict(
                queries=len(a),
                frames=len(np.unique(q[select, 4])),
                clipped_m=quant(np.minimum(a, 1)),
                within_20cm=float((a <= 0.20).mean()),
                outside_1m=int((a >= 1).sum()),
            )
        print(k, r, flush=True)
        save(out / "quality.json", results)


def tail_regions(out, q=None):
    """Distinguish sparse peripheral returns from misses close to the driving surface."""
    if q is None:
        q = queries(out)
    a, e, _ = inputs()
    idx = cKDTree(a[:, 1:4]).query(q[:, :3], workers=4)[1]
    d = q[:, :3] - a[idx, 1:4]
    y = d[:, 1] * np.cos(a[idx, 4]) - d[:, 0] * np.sin(a[idx, 4])
    lane = (y <= e[idx, 6]) & (y >= -e[idx, 7]) & (abs(d[:, 2]) < 1.5)
    road = np.load(out / "surface.npz")
    center = np.c_[road["xy"], road["z"]]
    j = cKDTree(center).query(q[:, :3], workers=4)[1]
    delta = abs(q[:, 2] - center[j, 2])
    result = {}
    for key in ("official", "current", "joint"):
        dist = np.load(out / (key + "-matches.npy"))
        check(len(dist) == len(q), "unexpected query sample count")
        result[key] = {}
        for k, name in enumerate(BAGS):
            use = q[:, 3] == k
            misses = use & (dist >= 1)
            hist = np.bincount((a[idx[misses], 0] // 100).astype(int))
            top = np.argsort(hist)[::-1][:5]
            bins = np.unique((a[idx[use & lane], 0] // 100).astype(int))
            hit = use & lane & (dist <= 0.2)
            step = (a[idx, 0] // 100).astype(int)
            rate = np.bincount(step[hit], minlength=len(a))[bins] / np.bincount(step[use & lane])[bins]
            result[key][name] = dict(
                total_misses=int(misses.sum()),
                lane_misses=int((misses & lane).sum()),
                lane_queries=int((use & lane).sum()),
                lane_near_ground_misses=int((misses & lane & (delta < 0.3)).sum()),
                lane_within_20cm=float(hit.sum() / (use & lane).sum()),
                observed_100m_bins=len(bins),
                lowest_lane_20cm=[round(float(min(rate)), 4), int(bins[rate.argmin()] * 100)],
                worst_100m_counts=[[int(x * 100), int(hist[x])] for x in top],
            )
    save(out / "tail.json", result)
    print(result["joint"], flush=True)
