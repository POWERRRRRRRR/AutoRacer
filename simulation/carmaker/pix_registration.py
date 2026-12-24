"""Independent pose trials on ideal boundaries and held-out TM99 lidar sweeps."""

import numpy as np
from scipy.spatial import cKDTree


def rotation(yaw):
    c, s = np.cos(yaw), np.sin(yaw)
    return np.array([[c, -s], [s, c]])


def match(tree, normals, scan, prior, z, *, method):
    """Point-to-line ICP, with an optional motion prior and robust range weights."""
    pose = prior.copy()
    if method not in ("icp", "prior_icp", "weighted", "lidar"):
        raise ValueError("unknown ICP method")
    if len(scan) < 6:
        return None if method == "lidar" else pose
    distance = np.linalg.norm(scan, axis=1)
    for _ in range(5):
        arm = scan @ rotation(pose[2]).T
        world = arm + pose[:2]
        query = np.column_stack([world, np.broadcast_to(z, (len(scan),))])
        if method == "lidar":
            # Robust point-to-plane residual in 3D with roll/pitch/height fixed to the INS.
            d, idx = tree.query(query)
            normal = normals[idx]
            n = normal[:, :2]
            residual = np.sum(normal * (query - tree.data[idx]), axis=1)
        else:
            _, idx = tree.query(query)
            n = normals[idx]
            residual = np.sum(n * (world - tree.data[idx, :2]), axis=1)
        J = np.column_stack([n, arm[:, 0] * n[:, 1] - arm[:, 1] * n[:, 0]])
        if method in ("weighted", "lidar"):
            # Longer range samples have larger transverse uncertainty. Soft
            # rejection of outliers. Weak directions retain the motion prior.
            sigma = 0.04 + 0.002 * distance
            w = 1.0 / (sigma**2 * (1.0 + (residual / (0.12 + sigma)) ** 2))
            prior_info = np.diag(1.0 / np.array([0.22, 0.22, 0.012]) ** 2)
            if method == "lidar":
                w[(d > 0.85) | (np.sum(n * n, axis=1) < 0.12)] = 0
                if np.count_nonzero(w) < 45:
                    return None
        elif method == "prior_icp":
            w = np.full(len(scan), 1.0 / 0.075**2)
            prior_info = np.diag(1.0 / np.array([0.22, 0.22, 0.012]) ** 2)
        else:
            w = np.ones(len(scan))
            prior_info = np.eye(3) * 1.0e-7
        # Same correspondence gate for all three estimators.
        w[np.linalg.norm(world - tree.data[idx, :2], axis=1) > 0.85] = 0.0
        if np.count_nonzero(w) < 6:
            return None if method == "lidar" else prior.copy()
        info = (J.T * w) @ J + prior_info
        rhs = J.T @ (w * residual) + prior_info @ (pose - prior)
        correction = np.linalg.solve(info, rhs)
        pose -= np.clip(correction, [-0.4, -0.4, -0.035], [0.4, 0.4, 0.035])
        if np.linalg.norm(correction) < 1.0e-5:
            break
    return pose


def evaluate_registration(a, e, q, seed=20261219):
    """Synthetic 1 Hz independent snapshots, same perturbations for each method."""
    normal = np.column_stack([-np.sin(a[:, 4]), np.cos(a[:, 4])])
    borders = []
    normals = []
    for d in (e[:, 6], -e[:, 7]):
        xy = a[:, 1:3] + normal * d[:, None]
        borders.append(np.column_stack([xy, a[:, 3]]))
        tangent = np.gradient(xy, axis=0)
        normals.append(
            np.column_stack([-tangent[:, 1], tangent[:, 0]]) / np.linalg.norm(tangent, axis=1)[:, None]
        )
    edges = np.vstack(borders)
    normals = np.vstack(normals)
    tree = cKDTree(edges)
    rng = np.random.default_rng(seed)
    errors = {}
    for row in q[::50]:
        x, y, z, yaw = row[1:5]
        truth = np.array([x, y, yaw])
        # Coarse height estimate selects the local layer of the map.
        layer = z + rng.normal(0, 0.18)
        ids = tree.query_ball_point([x, y, z], 24.0)
        local = edges[ids, :2] - truth[:2]
        clean = local @ rotation(yaw)
        distance = np.linalg.norm(clean, axis=1)
        prior = truth + rng.normal(0, [0.22, 0.22, 0.012])
        noisy = clean + rng.normal(size=clean.shape) * (0.04 + 0.002 * distance[:, None])
        # Sensor-relative elevation is available even though registration is planar.
        heights = layer + (edges[ids, 2] - z) + rng.normal(0, 0.05, len(ids))
        for label in ("dense", "sparse"):
            scan, obs_z = noisy, heights
            if label == "sparse":
                mask = (distance < 12.0) & (rng.random(len(distance)) < 0.30)
                scan, obs_z = noisy[mask].copy(), heights[mask]
                bad = rng.random(len(scan)) < 0.12
                scan[bad] += rng.normal(0, 0.8, (bad.sum(), 2))
            sample = {"prior": prior}
            for name in ("icp", "prior_icp", "weighted"):
                sample[name] = match(tree, normals, scan, prior, obs_z, method=name)
            for name, pose in sample.items():
                delta = pose - truth
                errors.setdefault((label, name), []).append(
                    [
                        np.linalg.norm(delta[:2]),
                        abs(delta[:2] @ rotation(yaw)[:, 1]),
                        abs(np.degrees(delta[2])),
                        abs(delta[:2] @ rotation(yaw)[:, 0]),
                        len(scan),
                    ]
                )
    results = []
    for (label, name), values in errors.items():
        d, lat, ang, along, n = np.array(values).T
        results.append(
            dict(
                scene=label,
                method=name,
                count=len(d),
                under_six=int((n < 6).sum()),
                position_p95_m=float(np.percentile(d, 95)),
                lateral_p95_m=float(np.percentile(lat, 95)),
                along_p95_m=float(np.percentile(along, 95)),
                yaw_p95_deg=float(np.percentile(ang, 95)),
                position_max_m=float(d.max()),
            )
        )
    return dict(synthetic=True, feedback=False, seed=seed, results=results)


def build_tiles(out, path):
    """Sort once. Runtime opens a bounded neighborhood of the memory-mapped file."""
    from .pix_validation import cloud
    from .pix_cloud import digest, save

    pc = cloud(path)
    keys = np.empty(len(pc), np.int64)
    scale = np.array([1, 1 << 16, 1 << 32], np.int64)
    for i in range(0, len(pc), 500000):
        xyz = pc[i : i + 500000, :3]
        keys[i : i + len(xyz)] = np.floor(xyz / 24).astype(np.int64) @ scale
    order = keys.argsort(kind="stable")
    keys = keys[order]
    start = np.r_[0, np.flatnonzero(np.diff(keys)) + 1]
    # Offline voxelization and normals let a live scan use one nearest
    # neighbour lookup instead of five per-point covariance decompositions.
    index = []
    count = 0
    with (out / "tiles.xyz").open("wb") as f:
        for lo, hi in zip(start, np.r_[start[1:], len(pc)]):
            xyz = pc[order[lo:hi], :3].astype(float)
            label = np.floor(xyz / 0.25).astype(np.int64) @ scale
            o = label.argsort()
            idx = np.r_[0, np.flatnonzero(np.diff(label[o])) + 1]
            xyz = np.add.reduceat(xyz[o], idx, axis=0) / np.diff(np.r_[idx, len(o)])[:, None]
            normal = np.zeros_like(xyz)
            if len(xyz) >= 9:
                tree = cKDTree(xyz)
                d, nn = tree.query(xyz, k=9)
                patch = xyz[nn]
                patch -= patch.mean(axis=1, keepdims=True)
                val, vec = np.linalg.eigh(patch.transpose(0, 2, 1) @ patch)
                ok = (d[:, -1] < 1.25) & (val[:, 0] < 0.23 * val[:, 1]) & (val[:, 1] > 0.01)
                normal[ok] = vec[ok, :, 0]
            np.c_[xyz, normal].astype("<f4").tofile(f)
            index.append([int(keys[lo]), count, count + len(xyz)])
            count += len(xyz)
    save(
        out / "tiles.json",
        dict(source=digest(path), sha=digest(out / "tiles.xyz"), count=count, index=index),
    )


class LocalMap:
    def __init__(self, out):
        import json
        from .pix_cloud import check, digest

        info = json.loads((out / "tiles.json").read_text())
        check(digest(out / "tiles.xyz") == info["sha"], "changed tile file")
        idx = np.asarray(info["index"])
        check(
            len(idx) > 0
            and idx[0, 1] == 0
            and np.all(np.diff(idx[:, 0]) > 0)
            and np.all(idx[:, 2] > idx[:, 1])
            and np.array_equal(idx[1:, 1], idx[:-1, 2])
            and idx[-1, 2] == info["count"],
            "invalid tile index",
        )
        self.ranges = {k: (a, b) for k, a, b in info["index"]}
        self.xyz = np.memmap(out / "tiles.xyz", "<f4", mode="r").reshape(-1, 6)
        check(len(self.xyz) == info["count"], "incomplete map")
        self.center = None
        self.tree = None
        self.loads = 0
        self.peak = 0

    def get(self, center):
        import itertools

        if self.center is not None and np.linalg.norm(center - self.center) < 10:
            return self.tree
        self.center = center.copy()
        self.loads += 1
        bounds = np.floor(np.c_[center - 32, center + 32] / 24).astype(int)
        pieces = []
        for x, y, z in itertools.product(*(range(a, b + 1) for a, b in bounds)):
            pair = self.ranges.get(x + (y << 16) + (z << 32))
            if pair:
                a, b = pair
                p = self.xyz[a:b]
                d = p[:, :3] - center
                pieces.append(p[np.einsum("ij,ij->i", d, d) < 32**2])
        self.tree = None
        if pieces and sum(map(len, pieces)) > 128:
            local = np.vstack(pieces)
            self.tree = (cKDTree(local[:, :3], balanced_tree=False, compact_nodes=False), local[:, 3:])
            self.peak = max(self.peak, len(local))
        return self.tree


def observed_pose(tree, scan, prior):
    if tree is None or len(scan) < 120 or not np.isfinite(prior).all() or not np.isfinite(scan).all():
        return None, 0.0
    tree, normals = tree
    pose = match(tree, normals, scan[:, :2], prior, scan[:, 2], method="lidar")
    if pose is None:
        return None, 0.0
    world = scan[:, :2] @ rotation(pose[2]).T + pose[:2]
    d = tree.query(np.c_[world, scan[:, 2]], distance_upper_bound=0.28)[0]
    ratio = float(np.isfinite(d).mean())
    if ratio < 0.60 or np.linalg.norm(pose[:2] - prior[:2]) > 0.65 or abs(pose[2] - prior[2]) > 0.04:
        return None, ratio
    return pose, ratio


def select_returns(v, rng):
    # Road samples constrain height but hardly constrain XY or yaw. Fit an
    # approximate sloping plane just for sampling, never to correct a pose.
    if len(v) <= 1750:
        return v.copy()
    x = v[rng.choice(len(v), min(len(v), 6400), replace=False)]
    A = np.c_[x[:, :2], np.ones(len(x))]
    z = x[:, 2]
    w = (abs(z + 0.9) < 1.2).astype(float)
    for _ in range(3):
        c = np.linalg.solve((A.T * w) @ A + np.eye(3) * 0.01, A.T @ (w * z))
        w = 1.0 / (1.0 + ((z - A @ c) / 0.24) ** 2)
    wall = np.flatnonzero(np.abs(z[510:] - A[510:] @ c) > 0.32) + 510
    return np.vstack([x[:510], x[rng.choice(wall, min(1240, len(wall)), replace=False)]])


def recover_support(local, available, prior, rng):
    """Choose informative returns in the same sweep. Never borrow a neighbouring pose."""
    if local is None or len(available) < 120:
        return None, 0.0
    tree, normals = local
    scan = available[rng.choice(len(available), min(len(available), 7600), replace=False)]
    world = scan[:, :2] @ rotation(prior[2]).T + prior[:2]
    d, idx = tree.query(np.c_[world, scan[:, 2]])
    useful = np.flatnonzero((d < 0.85) & (np.sum(normals[idx, :2] ** 2, axis=1) >= 0.12))
    # Score the new estimate on independent, uniformly selected returns.
    useful = useful[useful >= 600]
    if len(useful) < 120:
        return None, 0.0
    estimate, ratio = observed_pose(local, scan[useful[:1500]], prior)
    if estimate is None:
        return None, ratio
    test = scan[:600]
    xy = test[:, :2] @ rotation(estimate[2]).T + estimate[:2]
    score = float((tree.query(np.c_[xy, test[:, 2]])[0] < 0.28).mean())
    if score < 0.6:
        return None, score
    return estimate, min(ratio, score)


def match_packet(path, position, returns, axis, station, seed, j, rng, retry):
    import time

    normal = np.array([-axis[1], axis[0]])
    start = np.array([*position[:2], 0.0])
    prior = start + np.clip(rng.normal(size=3), -2, 2) * [0.16, 0.16, 0.010]
    before = time.perf_counter()
    sample = select_returns(returns, rng)
    # The map query, including refresh decisions, sees only the prior.
    sample[:, 2] += position[2]
    tree = path.get(np.r_[prior[:2], position[2]])
    pose, ratio = observed_pose(tree, sample, prior)
    if pose is None and ratio == 0:
        available = returns.copy()
        available[:, 2] += position[2]
        pose, ratio = recover_support(tree, available, prior, np.random.default_rng([seed, j, 1]))
        retry.append(dict(frame=int(j), accepted=pose is not None))
    elapsed = 1000 * (time.perf_counter() - before)
    haze = sample[
        (rng.random(len(sample)) < 0.34) & (np.linalg.norm(sample[:, :2], axis=1) < 11)
    ].copy()
    if len(haze):
        bad = rng.random(len(haze)) < 0.32
        haze[bad] += rng.normal(0, 0.8, (bad.sum(), 3))
    impaired, score = observed_pose(tree, haze, prior)
    row = [
        station,
        j,
        elapsed,
        (prior[:2] - start[:2]) @ normal,
        (prior[:2] - start[:2]) @ axis,
        prior[2],
    ]
    for val, conf in [(pose, ratio), (impaired, score)]:
        if val is None:
            row.extend([0, conf, 0, 0, 0])
        else:
            d = val - start
            row.extend([1, conf, d[:2] @ normal, d[:2] @ axis, d[2]])
    return row


def clock_candidates(times):
    """Hypothesize a single clock step. Use no map, path, or trajectory score to pick its size."""
    from .pix_cloud import check

    dt = np.diff(times)
    jump = np.flatnonzero(dt > 0.5)
    check(len(jump) == 1 and np.all(dt > 0), "ambiguous scan clock")
    step = float(dt[jump[0]] - 0.1)
    starts = np.array(times) - times[0]
    check(
        len(starts) > 12 and abs(starts[-1] - 0.1 * (len(starts) - 1)) < 0.003, "missing clock anchor"
    )
    shifts = np.array([0.0, -step])
    candidates = starts[:, None] + shifts
    cycle = np.rint(candidates * 10).astype(int)
    valid = (abs(candidates - 0.1 * cycle) < 0.003) & (cycle >= 0) & (cycle < len(times))
    counts = np.bincount(cycle[valid], minlength=len(times))
    return [
        (int(cycle[i, j]), i, float(shifts[j]))
        for i, j in zip(*np.where(valid))
        if counts[cycle[i, j]] == 1 and valid[i].sum() == 1
    ]


def replay_gap(src, tiles, out, course):
    """Offline-only sensitivity arm for quarantined scans. Keep the frozen map and stream intact."""
    import json
    import hashlib
    from contextlib import closing
    from . import pix_cloud as cloud
    from .pix_fusion import reference
    from .pix_cloud import check, digest, save

    expected = {
        "downhill-poses.npz": "849edfcb3e30675c17edbcf9a75ee88684d1318c846fffebb10480f4d4679f53",
        "alignment.npz": "74450a10db80343079a84395d4ce258855e8dbd92ebca351afdbcaec7593aceb",
    }
    for name, sha in expected.items():
        file = src / name
        check(
            file.is_file() and not file.is_symlink() and digest(file) == sha,
            "missing or changed " + name,
        )
    poses = np.load(src / "downhill-poses.npz")
    transform = np.ascontiguousarray(poses["transforms"])
    ts, positions = poses["time"], poses["pos"]
    align = np.load(src / "alignment.npz")
    anchors, offsets = align["anchors"], align["offset"][1]
    road, tangent = reference()
    axis = cKDTree(road)
    track = cKDTree(course[:, 1:4])
    path = LocalMap(tiles)
    (out / "tmp").mkdir(exist_ok=True)
    process = cloud.scan_code(out)
    ids = json.loads((tiles / "downhill-excluded.json").read_text())
    seeds = [
        json.loads((tiles / q / "local-match.json").read_text())["seed"] for q in ("", "replicate")
    ]
    rows = [[], []]
    audit = []

    def project(raw, stamp, n, shift):
        buf = bytearray(raw)
        clock = np.ndarray((n,), "<f8", buf, 18, (26,))
        check(np.isfinite(clock).all() and max(abs(clock - stamp)) < 0.11, "malformed ray clock")
        clock += shift
        start = stamp + shift
        lo, hi = ts.searchsorted([start - 0.2, start + 0.2])
        check(hi > lo + 2 and hi <= len(ts), "missing INS")
        points = np.empty((n, 4), np.float32)
        size = process(
            bytes(buf), n, transform[lo:].ctypes.data, int(hi - lo), start, points.ctypes.data
        )
        check(1200 < size <= n, "invalid deskew")
        x = np.array([np.interp(start + 0.05, ts, col) for col in positions.T])
        j = axis.query(x)[1]
        v = points[:size, :3] - x
        x += np.array([np.interp(j, anchors, col) for col in offsets.T])
        v = v[(np.linalg.norm(v, axis=1) > 3) & (np.linalg.norm(v, axis=1) < 19)]
        # Reserve one disjoint subset to test map support before registration.
        test = np.arange(len(v)) % 13 == 0
        tree = path.get(x)
        check(tree is not None and test.sum() > 120, "insufficient scan validation")
        d = tree[0].query(v[test] + x)[0]
        return float(np.mean(d < 0.28)), v[~test], x, j

    with closing(cloud.database("downhill")) as db:
        topic = db.execute("select id from topics where name='/lidar_points_compressed'").fetchone()[0]
        times = (
            np.array(
                [
                    db.execute(
                        "select timestamp from messages where id=? and topic_id=?", (i, topic)
                    ).fetchone()[0]
                    for i in ids
                ]
            )
            / 1e9
        )
        slots = clock_candidates(times)
        for cycle, i, shift in sorted(slots):
            if cycle % 15 != 6:
                continue
            data = db.execute("select data from messages where id=?", (ids[i],)).fetchone()[0]
            stamp, n, raw = cloud.layout(data)
            check(abs(stamp - times[i]) < 0.00001, "stamp mismatch")
            ticks = np.ndarray((n,), "<f8", raw, 18, (26,))
            if not (0.095 < np.ptp(ticks) < 0.105):
                continue
            before = project(raw, stamp, n, 0)[0]
            after, v, x, j = project(raw, stamp, n, shift)
            valid = after >= 0.80 and (shift == 0.0 or after >= before + 0.10)
            audit.append(
                dict(
                    id=ids[i],
                    scan_sha256=hashlib.sha256(data).hexdigest(),
                    cycle=cycle,
                    shift_s=shift,
                    before=before,
                    after=after,
                    accepted=valid,
                )
            )
            if not valid:
                continue
            station = course[track.query(x)[1], 0]
            for records, seed in zip(rows, seeds):
                records.append(
                    match_packet(
                        path,
                        x,
                        v,
                        tangent[j],
                        station,
                        seed,
                        ids[i],
                        np.random.default_rng([seed, ids[i]]),
                        [],
                    )
                )
    save(out / "clock-audit.json", dict(inputs=expected, seeds=seeds, excluded=len(ids), scans=audit))
    check(len(rows[0]) >= 10, "no qualified clock reconstruction")
    return [np.array(batch) for batch in rows]


def lidar_replay(src, out, seed=3920, *, tiles=None):
    """Independent corrections to perturbed INS poses, plus missing/fake points. No ground truth."""
    from .pix_fusion import reference, registered, quant
    from .pix_cloud import save
    from .pix_course import inputs

    r, t = reference()
    f, pc, p, station, delta = registered(src, "downhill", r)
    course = inputs()[0]
    idx = cKDTree(course[:, 1:4]).query(p)[1]
    path = LocalMap(out if tiles is None else tiles)
    rows = []
    retry = []
    for j in np.flatnonzero(f[:, 4]):
        rng = np.random.default_rng([seed, j])
        lo, n = f[j, 2:4].astype(int)
        v = pc[lo : lo + n, :3] + delta[j] - p[j]
        dist = np.linalg.norm(v, axis=1)
        good = np.flatnonzero((dist > 3) & (dist < 19))
        row = match_packet(path, p[j], v[good], t[station[j]], course[idx[j], 0], seed, j, rng, retry)
        rows.append(row)
    a = np.asarray(rows)
    np.savetxt(
        out / "observations.csv",
        a,
        delimiter=",",
        comments="",
        fmt="%.8f",
        header="s,frame,ms,prior_side,prior_along,prior_yaw,valid,confidence,side,along,yaw,haze_valid,haze_confidence,haze_side,haze_along,haze_yaw",
    )
    result = dict(
        seed=seed,
        frames=len(a),
        retry=retry,
        refresh=path.loads,
        peak_points=path.peak,
        ms_p50_p95_p99_max=quant(a[:, 2], (50, 95, 99, 100)),
        prior_side_m=quant(abs(a[:, 3])),
    )
    for k, name in [(6, "clear"), (11, "thinned_clutter")]:
        b = a[a[:, k] == 1]
        result[name] = dict(
            valid=len(b),
            lateral_m=quant(abs(b[:, k + 2])) if len(b) else None,
            yaw_deg=quant(abs(np.degrees(b[:, k + 4]))) if len(b) else None,
        )
    save(out / "local-match.json", result)
    return result
