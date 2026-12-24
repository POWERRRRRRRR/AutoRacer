"""Offline small-angle calibration from overlapping sections of opposite traversals."""

import numpy as np
from scipy.spatial import cKDTree
from scipy.optimize import least_squares
from .pix_cloud import BAGS, check, save
from .pix_fusion import reference, registered, quant


def sensors(out, r, anchors, held=False):
    for key in BAGS:
        f, pc, pos, station, offset = registered(out, key, r)
        pose = np.load(out / (key + "-poses.npz"))
        R = pose["transforms"][:, 4:].reshape(-1, 3, 3)
        # Remove the fixed primary sensor rotation from the stored ray-to-world matrix.
        body = R @ np.array([[0, 1, 0], [-1, 0, 0], [0, 0, 1]])
        subset = np.flatnonzero(f[:, 4] == int(held))
        idx = subset[cKDTree(station[subset, None]).query(anchors[:, None])[1]]
        j = pose["time"].searchsorted(f[idx, 0] + 0.05).clip(0, len(body) - 1)
        yield f, pc, pos, station, offset, idx, body[j]


def points(batch, i, center, max_count=5200):
    f, pc, p, sta, shift, idx, body = batch
    j = idx[i]
    lo, n = f[j, 2:4].astype(int)
    xyz = pc[lo : lo + n, :3].astype(float) + shift[j]
    keep = np.flatnonzero(
        (np.sum((xyz - center) ** 2, axis=1) < 144) & (np.sum((xyz - p[j]) ** 2, axis=1) > 9)
    )
    if len(keep) > max_count:
        keep = np.random.default_rng(389 + j).choice(keep, max_count, replace=False)
    return xyz[keep] - center, p[j] - center, body[i], shift[j]


def fit_angles(x, y):
    # Robust relative point-to-plane alignment. Translation is free in each window.
    a, pa, U, s = x
    b, pb, D, t = y
    if min(len(a), len(b)) < 700:
        return None
    tree = cKDTree(a)
    dist, idx = tree.query(a, k=10)
    local = a[idx]
    local -= local.mean(1, keepdims=True)
    eig, E = np.linalg.eigh(local.transpose(0, 2, 1) @ local)
    ok = (dist[:, -1] < 1.4) & (eig[:, 0] < 0.12 * eig[:, 1])
    norm = E[:, :, 0]
    sol = np.zeros(6)
    for it in range(7):
        src = b + sol[:3] + np.cross(sol[3:], b)
        d, j = tree.query(src)
        use = (d < 0.65) & ok[j]
        if use.sum() < 250:
            return None
        n = norm[j[use]]
        A = np.c_[n, np.cross(b[use], n)]
        obs = np.sum((a[j[use]] - b[use]) * n, axis=1)
        err = A @ sol - obs
        w = 1 / (1 + (err / (0.10 if it < 3 else 0.045)) ** 2)
        H = (A.T * w) @ A
        sol = np.linalg.solve(H + np.diag([1, 1, 1, 15, 15, 15]), A.T @ (w * obs))
    return sol, np.median(abs(err)), np.linalg.eigvalsh(H)[0] / len(n)


def ties(out, stride=1):
    r, _ = reference()
    m = np.load(out / "alignment.npz")
    anchors = m["anchors"]
    a, b = sensors(out, r, anchors)
    rows = []
    for i in range(0, len(anchors), stride):
        if not m["ok"][i]:
            continue
        c = r[anchors[i]]
        x = points(a, i, c)
        y = points(b, i, c)
        result = fit_angles(x, y)
        if result is None:
            continue
        sol, err, cond = result
        rows.append([i, *sol, err, cond, *x[1], *y[1], *x[2].ravel(), *y[2].ravel(), *x[3], *y[3]])
    return np.asarray(rows)


def intrinsic_audit(out):
    """Inspect embedded XYZ geometry and CameraInfo. Never infer a factory calibration file."""
    import struct
    from .pix_cloud import database, layout, msg_string

    report = {}
    for key in BAGS:
        db = database(key)
        try:
            topic = db.execute("select id from topics where name='/camera_info'").fetchone()[0]
            count = usable = nonstandard = 0
            for (d,) in db.execute("select data from messages not indexed where topic_id=?", (topic,)):
                count += 1
                _, l = msg_string(d, 12)
                _, l = msg_string(d, l + 8)
                (n,) = struct.unpack_from("<I", d, l)
                start = 4 + ((l + 7) // 8) * 8 + n * 8
                if start + 9 * 8 > len(d):
                    nonstandard += 1
                    continue
                K = np.frombuffer(d, "<f8", count=9, offset=start)
                usable += int(K[0] > 0 and K[4] > 0 and np.isfinite(K).all())
            f = np.load(out / (key + "-scans.npy"))
            ids = np.flatnonzero(f[:, 4] == 0)
            angles = []
            for idx in ids[np.linspace(0, len(ids) - 1, 48).astype(int)]:
                (data,) = db.execute(
                    "select data from messages where id=?", (int(f[idx, 1]),)
                ).fetchone()
                _, n, raw = layout(data)
                a = np.frombuffer(raw, dtype="3f4,f4,u2,f8", count=n)
                pts = a["f0"]
                r = np.linalg.norm(pts, axis=1)
                keep = (r > 8) & (r < 40)
                ring = a["f2"][keep]
                check(max(ring) < 64, "unexpected beam number")
                v = np.rad2deg(np.arcsin(pts[keep, 2] / r[keep]))
                angles.append(
                    [np.median(v[ring == i]) if np.sum(ring == i) > 10 else np.nan for i in range(64)]
                )
            med = np.nanmedian(angles, axis=0)
            support = np.isfinite(angles).sum(axis=0)
            report[key] = dict(
                camera_messages=count,
                positive_focal_lengths=usable,
                unsupported=nonstandard,
                scan_samples=len(angles),
                ring_observations=support.tolist(),
                median_elevation_deg=[float(z) if np.isfinite(z) else None for z in med],
            )
        finally:
            db.close()
    a, b = [np.asarray(report[k]["median_elevation_deg"], float) for k in BAGS]
    common = np.isfinite(a) & np.isfinite(b)
    report["common_rings"] = int(common.sum())
    report["between_pass_ring_deg"] = quant(np.abs(a[common] - b[common]))
    save(out / "intrinsic-check.json", report)
    return report


def estimate(rows):
    """Two observable body angles and horizontal lever correction, with whole-block holdout."""
    ok = (rows[:, 8] > 0.015) & (rows[:, 7] < 0.055) & (np.linalg.norm(rows[:, 4:7], axis=1) < 0.1)
    a = rows[ok]
    check(len(a) >= 120 and len(a) > 0.6 * len(rows), "insufficient observable cross-pass windows")
    U, D = a[:, 15:24].reshape(-1, 3, 3), a[:, 24:33].reshape(-1, 3, 3)
    B = (D - U)[:, :, :2]
    folds = a[:, 0].astype(int) // 20 % 5

    def solve(train):
        angle = least_squares(
            lambda q: (B[train] @ q - a[train, 4:7]).ravel(), np.zeros(2), loss="soft_l1", f_scale=0.002
        ).x
        v = np.r_[angle, 0]
        shift = (
            a[:, 36:39]
            - a[:, 33:36]
            + a[:, 1:4]
            + np.cross(D @ v, a[:, 12:15])
            - np.cross(U @ v, a[:, 9:12])
        )
        arm = least_squares(
            lambda q: (B[train] @ q - shift[train]).ravel(), np.zeros(2), loss="soft_l1", f_scale=0.09
        ).x
        return angle, arm, shift

    scores = []
    for k in range(5):
        sel = folds == k
        check(sel.sum() >= 10, "missing calibration fold")
        angle, arm, shift = solve(~sel)

        def med(x):
            return float(np.median(np.linalg.norm(x[sel], axis=1)))

        scores.append(
            dict(
                angles_deg=np.rad2deg(angle).tolist(),
                arm_m=arm.tolist(),
                before_rad=med(a[:, 4:7]),
                after_rad=med(a[:, 4:7] - B @ angle),
                before_m=med(shift),
                after_m=med(shift - B @ arm),
            )
        )
    angle, arm, _ = solve(np.ones(len(a), bool))
    check(
        max(abs(angle)) < 0.035
        and np.linalg.norm(arm) < 0.35
        and all(e["after_rad"] < e["before_rad"] and e["after_m"] < e["before_m"] for e in scores)
        and np.max(np.ptp([x["angles_deg"] for x in scores], axis=0)) < 0.15
        and np.max(np.ptp([x["arm_m"] for x in scores], axis=0)) < 0.08,
        "unreliable calibration",
    )
    return dict(
        angles_deg=np.rad2deg(angle).tolist(),
        arm_m=arm.tolist(),
        support=len(a),
        total=len(rows),
        folds=scores,
    )


def apply(out, src, key, fit):
    """Reproject raw rays with an effective residual transform. Keep original navigation intact."""
    from scipy.spatial.transform import Rotation

    pose = np.load(src / (key + "-poses.npz"))
    tf = pose["transforms"].copy()
    R = tf[:, 4:].reshape(-1, 3, 3)
    mount = np.array([[0.0, -1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]])
    body = R @ mount.T
    correction = Rotation.from_rotvec(np.deg2rad([*fit["angles_deg"], 0.0])).as_matrix()
    # Angle about the navigation reference and an additional horizontal offset.
    delta = tf[:, 1:4] - pose["pos"]
    tf[:, 1:4] += body @ np.r_[fit["arm_m"], 0.0] + np.einsum(
        "ijk,ik->ij", body @ correction @ body.transpose(0, 2, 1) - np.eye(3), delta
    )
    tf[:, 4:] = (body @ correction @ mount).reshape(-1, 9)
    np.savez(
        out / (key + "-poses.npz"),
        **{k: pose[k] for k in pose.files if k != "transforms"},
        transforms=tf,
    )


def compare_passes(first, out):
    """Use the same held-out raw rays, intact timestamps and paired station windows in both maps."""
    from .pix_cloud import database, layout

    r, _ = reference()
    anchors = np.load(first / "alignment.npz")["anchors"]
    sensors_by_map = [list(sensors(path, r, anchors, held=True)) for path in (first, out)]
    matrices = [
        [np.load(path / (k + "-poses.npz"))["transforms"] for k in BAGS] for path in (first, out)
    ]
    databases = [database(k) for k in BAGS]

    def returns(i, k):
        f, _, _, _, _, idx, _ = sensors_by_map[0][k]
        j = idx[i]
        msg = int(f[j, 1])
        raw = databases[k].execute("select data from messages where id=?", (msg,)).fetchone()[0]
        stamp, n, buf = layout(raw)
        a = np.frombuffer(buf, "3f4,f4,u2,f8", count=n)
        radius = np.linalg.norm(a["f0"], axis=1)
        use = np.flatnonzero((radius > 3) & (radius < 16) & (abs(a["f3"] - stamp) < 0.16))
        keep = np.random.default_rng(msg).choice(use, min(6000, len(use)), replace=False)
        rays = a["f0"][keep].astype(float)
        time = a["f3"][keep]
        pts = []
        for v in range(2):
            ff, _, _, _, shift, _, _ = sensors_by_map[v][k]
            check(ff[j, 1] == msg and ff[j, 4] == 1, "cross-pass holdout leak")
            tf = matrices[v][k]
            ts = tf[:, 0]
            m = ts.searchsorted(time).clip(1, len(ts) - 1)
            u = (time - ts[m - 1]) / (ts[m] - ts[m - 1])
            row = tf[m - 1] * (1 - u[:, None]) + tf[m] * u[:, None]
            pts.append(
                row[:, 1:4] + np.einsum("ijk,ik->ij", row[:, 4:].reshape(-1, 3, 3), rays) + shift[j]
            )
        valid = (
            (np.linalg.norm(pts[0] - r[anchors[i]], axis=1) < 12) & (time >= ts[0]) & (time <= ts[-1])
        )
        return [p[valid][:3400] for p in pts]

    a, b = sensors_by_map[0]
    x, y = a[3][a[5]], b[3][b[5]]
    good = (abs(x - anchors) <= 32) & (abs(y - anchors) <= 32) & (abs(y - x) <= 24)
    errors = []
    try:
        for i in np.flatnonzero(good):
            up = returns(i, 0)
            down = returns(i, 1)
            if min(len(up[0]), len(down[0])) < 550:
                continue
            pair = [i]
            for xa, xb in zip(up, down):
                d = np.r_[
                    cKDTree(xa).query(xb, distance_upper_bound=1.0)[0],
                    cKDTree(xb).query(xa, distance_upper_bound=1.0)[0],
                ]
                pair.extend([np.median(np.minimum(d, 1)), np.mean(d <= 0.20)])
            errors.append(pair)
    finally:
        for db in databases:
            db.close()
    a = np.asarray(errors)
    check(len(a) > 500, "too few holdouts")
    np.savetxt(
        out / "paired-rays.csv",
        a,
        delimiter=",",
        fmt="%.8f",
        header="anchor,before_m,before_hit20,after_m,after_hit20",
        comments="",
    )
    result = dict(
        pairs=len(a),
        before_m=quant(a[:, 1]),
        after_m=quant(a[:, 3]),
        better=int((a[:, 1] > a[:, 3]).sum()),
        before_hit20=float(np.median(a[:, 2])),
        after_hit20=float(np.median(a[:, 4])),
    )
    save(out / "paired-rays.json", result)
    return result
