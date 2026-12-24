"""Camera-only diagnostics. No vehicle data, VIO prior or control interface."""

import math
from pathlib import Path

import numpy as np

from autoracer.common import canonical, file_hash, require


def opencv():
    try:
        import cv2 as cv
    except ImportError:
        require(False, "--roles 需要系统 OpenCV Python 接口")
    require(hasattr(cv, "solvePnPRefineLM"), "--roles 需要 OpenCV solvePnPRefineLM")
    return cv


def intrinsics(meta):
    scale = meta["depth_step"]
    fx, fy, cx, cy = (meta[k] / scale for k in ("fx_px", "fy_px", "cx_px", "cy_px"))
    require(scale == 2 and min(fx, fy) > 0 and np.isfinite([fx, fy, cx, cy]).all(),
            "缺少有效双目内参")
    return np.array([[fx, 0., cx], [0., fy, cy], [0., 0., 1.]])


def project(uv, depth, k):
    """Left optical frame (right, down, forward). ZED DEPTH is axial in mm here."""
    u, v = np.rint(uv).astype(int).T
    z = depth[v, u] * .001
    return np.column_stack(((uv - k[:2, 2]) / k.diagonal()[:2] * z[:, None], z))


def cloud(depth, k, stride=4):
    v, u = np.nonzero(depth[::stride, ::stride])
    optical = project(np.column_stack((u, v)) * stride, depth, k)
    return optical[:, [2, 0, 1]] * [1., -1., -1.]


def plane(xyz):
    """Local road hypothesis. Reject narrow, short, steep and poorly supported fits."""
    x, y, z = xyz.T
    mask = (x >= 1.5) & (x <= 7) & (np.abs(y) <= 1.2) & (z > -1.8) & (z < .6)
    a = np.column_stack((x[mask], y[mask], np.ones(mask.sum())))
    b = z[mask]
    keep = np.ones(len(b), dtype=bool)
    for tol in (.18, .09, .06, .06):
        if keep.sum() < 80:
            return None
        coeff = np.linalg.lstsq(a[keep], b[keep], rcond=None)[0]
        keep = np.abs(a @ coeff - b) < tol
    if (keep.sum() < max(80, .6 * len(b)) or np.ptp(a[keep, 0]) < 2.
            or np.ptp(a[keep, 1]) < 1. or np.linalg.norm(coeff[:2]) > .35
            or not .08 <= -coeff[2] <= 1.8):
        return None
    return dict(slope=coeff[:2].tolist(), height_m=float(-coeff[2]), support=int(keep.sum()))


def stereo_motion(cv, before, after, depth, k, dt):
    """Sparse stereo VO. Back-project the earlier frame and track in the next image."""
    # An advancing timestamp cannot make a repeated image a zero-speed measurement.
    if np.array_equal(before, after):
        return None
    mask = ((depth >= 1300) & (depth <= 20000)).astype('uint8')
    p = cv.goodFeaturesToTrack(before, 350, .01, 8, mask=mask)
    if p is None or len(p) < 15:
        return None
    opts = dict(winSize=(17, 17), maxLevel=3)
    q, ok, _ = cv.calcOpticalFlowPyrLK(before, after, p, None, **opts)
    r, back, _ = cv.calcOpticalFlowPyrLK(after, before, q, None, **opts)
    good = (ok & back).ravel().astype(bool) & (np.linalg.norm((p-r)[:, 0], axis=1) < 1.)
    if good.sum() < 15:
        return None
    xyz, uv = project(p[good, 0], depth, k), q[good, 0]
    valid, rot, trans, idx = cv.solvePnPRansac(
        xyz, uv, k, None, iterationsCount=70, reprojectionError=1.5,
        confidence=.99, flags=cv.SOLVEPNP_EPNP)
    if not valid or idx is None or len(idx) < max(15, len(xyz)*.5):
        return None
    i = idx.ravel()
    rot, trans = cv.solvePnPRefineLM(xyz[i], uv[i], k, None, rot, trans)
    inverse = cv.Rodrigues(rot)[0].T
    delta = (-inverse @ trans).ravel()
    if not np.isfinite(delta).all() or not np.isfinite(inverse).all():
        return None
    flu = np.array([[0., 0., 1.], [-1., 0., 0.], [0., -1., 0.]])
    rotation = flu @ inverse @ flu.T
    return dict(forward_mps=float(delta[2] / dt),
                yaw_rate_rad_s=math.atan2(rotation[1, 0], rotation[0, 0]) / dt,
                displacement_m=(flu @ delta).tolist(), rotation=rotation.tolist(),
                tracked=len(xyz), inliers=len(idx))


def imu_stats(rows):
    start, end = rows[0]["stamp_ns"], rows[-1]["stamp_ns"]
    samples = [s["stamp_ns"] for row in rows for s in row["batch"] if start <= s["stamp_ns"] <= end]
    bad_order = int(np.sum(np.diff(samples) <= 0))
    times = np.unique(samples)
    gaps = np.diff([start, *times, end]) / 1e6
    return dict(unique=len(times), nonmonotonic=bad_order, duplicate=len(samples)-len(times),
                future_in_batch=sum(s["stamp_ns"] > row["stamp_ns"] for row in rows for s in row["batch"]),
                mean_hz=len(times)*1e9/(end-start), max_gap_ms=float(gaps.max()),
                empty_batches=sum(not r["batch"] for r in rows))


def analyze(meta, rows, out):
    cv = opencv()
    k = intrinsics(meta)
    size = (len(rows), meta["height"], meta["width"])
    shape = (len(rows), (size[1]+1)//2, (size[2]+1)//2)
    left, depth = out / "left.u8", out / "depth.u16"
    require(left.stat().st_size == np.prod(size) and depth.stat().st_size == 2*np.prod(shape),
            "双目帧长度不一致")
    images = np.memmap(left, dtype='u1', mode='r', shape=size)
    depths = np.memmap(depth, dtype='<u2', mode='r', shape=shape)
    valid, heights, speeds = [], [], []
    vo_bad = repeats = 0
    previous_repeat = False
    log = out / "roles.jsonl"
    prior_threads = cv.getNumThreads()
    try:
        cv.setNumThreads(1)
        with log.open("xb") as f:
            for i, row in enumerate(rows):
                gray = np.ascontiguousarray(images[i, ::2, ::2])
                stamp = row["stamp_ns"]
                vo = None
                repeated = False
                if i:
                    dt = (stamp - rows[i-1]["stamp_ns"]) * 1e-9
                    if not previous_repeat and 0 < dt <= 1.5 / meta["fps"]:
                        vo = stereo_motion(cv, prev, gray, depths[i-1], k, dt)
                        if vo:
                            speeds.append(abs(vo["forward_mps"]))
                            vo_bad += speeds[-1] > 2 * 60 / 3.6
                    repeated = vo is None and np.array_equal(prev, gray)
                    repeats += repeated
                prev, previous_repeat = gray, repeated
                d = depths[i]
                require(np.count_nonzero(d) == row["depth_valid"], "深度掩码计数不一致")
                valid.append(row["depth_valid"] / d.size)
                ground = None if repeated else plane(cloud(d, k))
                if ground:
                    heights.append(ground["height_m"])
                f.write(canonical(dict(stamp_ns=stamp, vo=vo, ground=ground, repeated=repeated,
                                       depth_fraction=valid[-1])) + b"\n")
    finally:
        cv.setNumThreads(prior_threads)
    imu = imu_stats(rows)
    return dict(imu=imu, stereo_intervals=len(speeds), stereo_gross_jumps=vo_bad,
                repeated_frames=repeats,
                observed=dict(batch_imu=imu["unique"] >= 2, stereo_motion=bool(speeds),
                              road_plane=bool(heights)),
                stereo_peak_mps=max(speeds, default=None), plane_frames=len(heights),
                height_median_m=float(np.median(heights)) if heights else None,
                depth_fraction_p05_p50=np.percentile(valid, [5, 50]).tolist(),
                opencv=cv.__version__, frame=meta["frame"], offline_only=True,
                sha256={p.name: file_hash(p) for p in (log, left, depth, Path(__file__))})
