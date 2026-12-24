"""Reconstruct the TM99 contact surface independently of any driving results."""

import numpy as np
from scipy.ndimage import gaussian_filter1d, median_filter

from .pix_cloud import BAGS, check, save
from .pix_course import ROUTE, arc, car, checked
from .pix_fusion import reference, quant

ROAD = "TM99_joint.rd5"
GROUND = np.dtype([("index", "i4"), ("lat", "f4"), ("z", "f4"), ("along", "f4")])


def smooth(a, sigma):
    """Linear continuation at the endpoints avoids an artificial flat stretch."""
    n = int(4 * sigma) + 1
    b = np.pad(a, [(n, n)] + [(0, 0)] * (a.ndim - 1), mode="reflect", reflect_type="odd")
    return gaussian_filter1d(b, sigma, axis=0)[n:-n]


def prior(out, key, r):
    frames = np.loadtxt(out / (key + ".frames"))
    i = frames[:, 0].astype(int)
    # Coarse height gate only. The measured section intercept is free.
    correction = frames[:, 8] - r[i, 2] - 2.0
    j = np.argsort(i)
    idx = np.arange(len(r))
    return smooth(r[:, 2] + np.interp(idx, i[j], correction[j]), 5)


def measurements(out, key, suffix, h):
    a = np.fromfile(out / (key + "." + suffix), GROUND)
    i, y, z, s = (a[f] for f in GROUND.names)
    dz = z - (h[i] + np.gradient(h, 0.25)[i] * s)
    keep = (abs(dz) < 0.38) & (abs(y) < 2.25)
    return i[keep], y[keep], z[keep], s[keep], dz[keep], len(a)


def sections(out, key, r, h):
    i, y, z, s, dz, _ = measurements(out, key, "ground", h)
    # One vote per 0.5 m x 0.5 m cell, so a foreground wall cannot outvote the road.
    grid = (i // 2) * 9 + np.floor((y + 2.25) * 2).astype(int)
    order = np.lexsort((dz, grid))
    edges = np.r_[0, np.flatnonzero(np.diff(grid[order])) + 1, len(grid)]
    ids = order[(edges[:-1] + edges[1:]) // 2][np.diff(edges) >= 3]
    row = i[ids] // 2
    lat = y[ids].astype(float)
    dh = dz[ids]
    n = (len(r) + 1) // 2

    def sums(a):
        return np.bincount(row, a, minlength=n)

    w = np.ones(len(row))
    for _ in range(4):
        a, b, c = sums(w), sums(w * lat), sums(w * lat * lat)
        d, e = sums(w * dh), sums(w * dh * lat)
        det = np.maximum(a * c - b * b, 1e-6)
        v = (a * e - b * d) / det
        u = (c * d - b * e) / det
        w = 1 / (1 + ((dh - u[row] - v[row] * lat) / 0.07) ** 2)
    good = (a >= 3) & (det > 4) & (abs(v) < 0.17) & (abs(u) < 0.30)
    return np.c_[h[::2] + u, v], good


def corrected_axis(out, r):
    """Match original stations to raw downhill fixes, then transfer their corrected motion."""
    from scipy.spatial import cKDTree

    p = np.load(out / "downhill-poses.npz")
    raw = p["raw"]
    _, j = cKDTree(raw).query(r + [0, 0, 2.0])
    residual = np.linalg.norm(r[:, :2] - raw[j, :2], axis=1)
    check(
        max(residual) < 0.3 and max(abs(np.diff(j))) <= 100, "unconfirmed reference to INS association"
    )
    a = np.load(out / "alignment.npz")
    idx = np.arange(len(r))
    bias = np.column_stack([np.interp(idx, a["anchors"], v) for v in a["offset"][1, :, :2].T])
    correction = p["pos"][j, :2] - raw[j, :2] + bias
    # Taper at the pinned nodes, retaining the original approach and exit headings.
    taper = np.minimum(1, np.minimum(idx, idx[::-1]) / 80.0) ** 2
    xy = r[:, :2] + taper[:, None] * (smooth(r[:, :2] + correction, 4) - r[:, :2])
    return xy, residual


def fit(out):
    r, t = reference()
    priors = [prior(out, k, r) for k in BAGS]
    data, ok = zip(*(sections(out, k, r, h) for k, h in zip(BAGS, priors)))
    count = np.sum(ok, axis=0)
    use = np.flatnonzero(count)
    overlap = count == 2
    gaps = np.diff(np.r_[-1, use, len(count)]) - 1
    summary = dict(
        sections=len(count),
        both=int(overlap.sum()),
        single=int((count == 1).sum()),
        interpolated=int((count == 0).sum()),
        longest_gap_m=float(max(gaps) * 0.5),
        dz_between_passes_m=quant(abs(data[0][overlap, 0] - data[1][overlap, 0])),
    )
    print(summary, flush=True)
    check(len(use) > 0.96 * len(count) and max(gaps) <= 24, "joint section coverage too low")
    means = np.sum(np.where(np.array(ok)[:, :, None], data, 0.0), axis=0)[use] / count[use, None]
    h, b = [np.interp(np.arange(len(r)), use * 2, x) for x in means.T]
    # Preserve wavelengths relevant to grade and banking. No speed-based patching.
    h = smooth(median_filter(h, size=5, mode="nearest"), 8)
    b = smooth(median_filter(b, size=9, mode="nearest"), 12)
    xy, residual = corrected_axis(out, r)
    summary["downhill_station_match_m"] = quant(residual)
    # Change the origin of each fitted cross section, preserving its world elevation.
    old_s = arc(r[:, :2])
    shift = xy - r[:, :2]
    along = old_s + np.sum(shift * t, axis=1)
    side = shift[:, 1] * t[:, 0] - shift[:, 0] * t[:, 1]
    b = np.interp(along, old_s, b)
    h = np.interp(along, old_s, h) + b * side
    s = arc(xy)
    grade = np.gradient(h, s)
    summary.update(
        z_change_m=quant(abs(h - r[:, 2])),
        xy_change_m=quant(np.linalg.norm(xy - r[:, :2], axis=1)),
        grade=quant(abs(grade)),
        bank=quant(abs(b)),
        vertical_curvature=quant(abs(np.gradient(grade, s))),
    )
    for name, p in [("original", r[:, :2]), ("joint", xy)]:
        a = np.unwrap(np.arctan2(*np.diff(p, axis=0).T[::-1]))
        summary[name + "_step_deg"] = quant(abs(np.rad2deg(np.diff(a))))
    np.savez(
        out / "surface.npz",
        xy=xy,
        z=h,
        bank=b,
        s=s,
        original=r,
        support=count,
        estimates=data,
        valid=ok,
        priors=priors,
    )
    save(out / "surface.json", summary)
    print(summary, flush=True)


def validate(out):
    model = np.load(out / "surface.npz")
    z, s, b, r = (model[k] for k in ("z", "s", "bank", "original"))
    from .pix_score import project

    xy = model["xy"]
    _, t = reference()
    axis = np.c_[xy, z]
    direction = np.unwrap(np.arctan2(*np.gradient(xy, axis=0).T[::-1]))
    result = {}
    for key, h in zip(BAGS, model["priors"]):
        i, y, q, d, _, total = measurements(out, key, "validation", h)
        wheel = abs(abs(y) - 0.7325) < 0.20
        original = r[i, 2] + np.gradient(r[:, 2], 0.25)[i] * d
        pos = r[i, :2] + t[i] * d[:, None] + np.c_[-t[i, 1], t[i, 0]] * y[:, None]
        j = project(np.c_[pos, q], axis)

        def at(x):
            return np.interp(j, np.arange(len(s)), x)

        joint = at(z)
        lat = (pos[:, 1] - at(xy[:, 1])) * np.cos(at(direction)) - (pos[:, 0] - at(xy[:, 0])) * np.sin(
            at(direction)
        )
        result[key] = dict(
            candidate_points=total,
            road_gate=len(i),
            wheel_points=int(wheel.sum()),
            half_m_bins=len(np.unique(i[wheel] // 2)),
        )
        for label, p in [
            ("original_center", original),
            ("joint_no_bank", joint),
            ("joint", joint + at(b) * lat),
        ]:
            result[key][label] = dict(all_m=quant(abs(q - p)), wheel_m=quant(abs(q - p)[wheel]))
    save(out / "validation.json", result)
    print(result, flush=True)


def write_road(out):
    """Use native IPGRoad elevation polynomials and a continuous, single plane crossfall."""
    model = np.load(out / "surface.npz")
    xy, z, s, b = (model[k] for k in ("xy", "z", "s", "bank"))
    az = np.gradient(z, s)
    check(
        np.all(np.isfinite(np.c_[xy, z, s, b]))
        and np.min(np.diff(s)) > 0.15
        and max(abs(az)) < 0.25
        and max(abs(b)) < 0.13,
        "unsafe profile export",
    )
    raw = checked(ROUTE / car.ROAD, car.ROAD_HASH).decode().splitlines()
    n = len(z)
    start = raw.index("Link.0.Seg.0.Curve.Points:") + 1
    elev = raw.index("Link.0.ElevationProfile.Height.Points:") + 1
    tail = next(float(v.split()[2]) for v in raw if v.startswith("Link.0.Seg.1.Param ="))
    check(n == 42663 and raw[elev + n + 1].startswith("GlobalRL."), "unexpected road layout")
    step = np.diff(s)
    sec = np.diff(z) / step
    c = (3 * sec - 2 * az[:-1] - az[1:]) / step
    d = (az[:-1] + az[1:] - 2 * sec) / step**2
    for i in range(n):
        row = raw[start + i].split()
        row[2:4] = ["%.10f" % x for x in xy[i]]
        row[-1] = "%.10f" % s[i]
        raw[start + i] = "\t" + " ".join(row)
        u, v = (c[i], d[i]) if i + 1 < n else (0.0, 0.0)
        raw[elev + i] = f"\t{42710 + i} 2 {s[i]:.10f} 0 {z[i]:.10f} {az[i]:.10f} {u:.10f} {v:.10f} 4"
    raw[elev + n] = f"\t85373 2 0 1 {z[-1] + tail * az[-1]:.10f} {az[-1]:.10f} 0 0 4"
    key = "Link.0.CrossSectionSurface"
    lines = [
        key + ".ID = 85378",
        key + ".Param = 0 1 0 0",
        key + ".OuterLeftLinear.ID = 85379",
        key + ".OuterLeftLinear.Param = 0",
        key + ".OuterLeftLinear.Points:",
    ]
    for j, i in enumerate(range(0, n - 2, 4)):
        slope = "0" if not j else "-999"
        lines.append(f"\t{85380 + j} 85378 {s[i]:.10f} 0 {b[i]:.9f} {slope} -999 -999 0")
    last = 85381 + j
    lines.append(f"\t{last} 85378 0 1 {b[-1]:.9f} 0 -999 -999 0")
    cut = next(i for i, v in enumerate(raw) if v.startswith("RL.1.Bump."))
    check(sum(".Type = RaisedProfile" in v for v in raw[cut:]) == 262, "unexpected legacy overlay")
    raw = raw[: elev + n + 1] + lines + raw[elev + n + 1 : cut] + [f"MaxUsedObjId = {last}"]
    for i, v in enumerate(raw):
        if v.startswith(("RoadNetworkLength =", "Route.0.Length =")):
            raw[i] = v.split(" =")[0] + f" = {s[-1] + tail:.8f}"
        if v.startswith("nObjects ="):
            raw[i] = f"nObjects = {last + 1}"
    raw[4:8] = ["\tTM99 joint LiDAR surface, Hooke diagnostic, original widths and route ID"]
    path = out / ROAD
    path.write_text("\n".join(v for v in raw if ".TerrainFName =" not in v) + "\n")
    return path


def freeze(out):
    from .pix_cloud import digest, PCDS
    from pathlib import Path
    import json

    for name, (_, sha) in PCDS.items():
        check(json.loads((out / "quality.json").read_text())[name]["sha256"] == sha, "PCD provenance")
    files = [
        "localization/pointcloud_map.pcd",
        "localization/map_origin.yaml",
        ROAD,
        "quality.json",
        "validation.json",
        "alignment.json",
        "surface.json",
        "surface.npz",
        "tail.json",
        "scene.glb",
        "scene.json",
        "support.bin",
        "preflight.sha256",
    ]
    files += [k + "-excluded.json" for k in BAGS]
    if (out / "calibration.json").exists():
        files.extend(
            [
                "intrinsic-check.json",
                "calibration.json",
                "ties.npy",
                "paired-rays.json",
                "paired-rays.csv",
                "observations.csv",
                "local-match.json",
                "tiles.json",
                "tiles.xyz",
                "replicate/observations.csv",
                "replicate/local-match.json",
            ]
        )
    manifest = dict(
        source={k: v[-1] for k, v in BAGS.items()},
        base_road=car.ROAD_HASH,
        products={f: digest(out / f) for f in files},
        builder={
            f.name: digest(f)
            for f in Path(__file__).parent.iterdir()
            if f.stem
            in (
                "pix_cloud",
                "pix_scan",
                "pix_voxel",
                "pix_fusion",
                "pix_surface",
                "pix_scene",
                "pix_view",
                "pix_validation",
                "pix_course",
                "pix_calibration",
                "pix_registration",
            )
        },
    )
    save(out / "manifest.json", manifest)


def refine_passes(first, process):
    from . import pix_calibration as calibration, pix_fusion, pix_cloud
    import shutil

    out = first / "calibrated"
    out.mkdir()
    (out / "tmp").mkdir()
    shutil.copyfile(first / "preflight.sha256", out / "preflight.sha256")
    audit = calibration.intrinsic_audit(first)
    save(out / "intrinsic-check.json", audit)
    check(
        audit["common_rings"] == 64 and audit["between_pass_ring_deg"][-1] < 0.02,
        "unexpected primary lidar geometry",
    )
    rows = calibration.ties(first)
    np.save(out / "ties.npy", rows)
    settings = calibration.estimate(rows)
    save(out / "calibration.json", settings)
    for key in BAGS:
        calibration.apply(out, first, key, settings)
        pix_cloud.scans(out, key, process)
        name = key + "-scans.npy"
        check(
            np.array_equal(np.load(first / name)[:, [0, 1, 4]], np.load(out / name)[:, [0, 1, 4]]),
            "different holdout frames",
        )
    pix_fusion.align_clouds(out)
    pair = calibration.compare_passes(first, out)
    check(
        pair["better"] > pair["pairs"] * 0.8
        and all(a < b for a, b in zip(pair["after_m"][:2], pair["before_m"][:2])),
        "calibration did not improve held out geometry",
    )
    return out


def reconstruct(archive, *, refine=False):
    """Build all layers from pinned sources in a fresh off-root workspace."""
    import os
    from pathlib import Path
    import shutil
    import tempfile
    from . import pix_cloud, pix_fusion, pix_validation, pix_scene
    from .pix_cloud import DATA, PCDS, digest

    archive.mkdir(parents=True, exist_ok=True)
    required = 32 if refine else 16
    check(
        archive.stat().st_dev != Path("/").stat().st_dev
        and shutil.disk_usage(archive).free > required * (1 << 30),
        f"建图需非系统盘且至少 {required} GiB 空间",
    )
    out = Path(tempfile.mkdtemp(dir=archive, prefix="rebuild-assets-")).resolve()
    print(out, flush=True)
    (out / "tmp").mkdir()
    previous = {k: os.environ.get(k) for k in ("TMPDIR", "TMP", "TEMP", "SQLITE_TMPDIR")}
    try:
        for key in previous:
            os.environ[key] = str(out / "tmp")
        sources = [(v[0], v[-1]) for v in (*BAGS.values(), *PCDS.values())]
        sources += [
            (
                DATA / "db3_to_mcap_converter/sensor_tf_no_camera.yaml",
                "0e038c5592bcd10376594aaa35702615b155414a49aa4f1121790130f18bd34b",
            ),
            (
                DATA / "map/TM99_uphill/map_origin.yaml",
                "42d5840cf6ccbd5a9c8bb92eb4fc19d3fa9145da9a35d25ced713d1748688cb6",
            ),
        ]
        with (out / "preflight.sha256").open("w") as log:
            for src, expected in sources:
                check(not src.is_symlink() and digest(src) == expected, "输入不匹配 " + str(src))
                print(expected, src, file=log, flush=True)
        process = pix_cloud.scan_code(out)
        for key in BAGS:
            pix_cloud.navigation(out, key)
            pix_cloud.scans(out, key, process)
        pix_fusion.align_clouds(out)
        if refine:
            out = refine_passes(out, process)
        pix_fusion.voxelize(out)
        fit(out)
        validate(out)
        write_road(out)
        pix_validation.compare(out)
        pix_validation.tail_regions(out)
        pix_scene.build(out)
        if refine:
            from .pix_registration import build_tiles, lidar_replay

            build_tiles(out, out / "localization" / "pointcloud_map.pcd")
            lidar_replay(out, out)
            (out / "replicate").mkdir()
            lidar_replay(out, out / "replicate", seed=618903, tiles=out)
        freeze(out)
    finally:
        for key, value in previous.items():
            if value is None:
                del os.environ[key]
            else:
                os.environ[key] = value
    return out
