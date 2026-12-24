"""Offline evidence for TM99 road limits. No dependence on simulated vehicle traces."""

from pathlib import Path
import subprocess
import numpy as np
from scipy.ndimage import gaussian_filter1d, median_filter, uniform_filter1d
from .pix_cloud import check, save, digest


def extract(src, out):
    geom = np.load(src / "surface.npz")
    xy, z, b, s = [geom[k] for k in ("xy", "z", "bank", "s")]
    t = np.gradient(xy, axis=0)
    t /= np.linalg.norm(t, axis=1)[:, None]
    ribbon = np.c_[xy, z, t, b, np.gradient(z, s)]
    check(ribbon.shape == (42663, 7) and np.isfinite(ribbon).all(), "unexpected road axis")
    ribbon.tofile(out / "ribbon.bin")
    binary = (out / "tmp" / "edges").resolve()
    subprocess.run(
        [
            "/usr/bin/g++",
            "-std=c++17",
            "-O3",
            str(Path(__file__).with_suffix(".cpp")),
            "-o",
            str(binary),
        ],
        check=True,
    )
    subprocess.run([str(binary), str(src.resolve())], cwd=out, check=True)


def grid(out, key, held=False):
    file = out / (key + (".held" if held else ".train"))
    return np.memmap(file, mode="r", dtype="<f4").reshape(10666, 320, 10)


def detect(p, sign, *, profiles=False):
    """First supported step above, or fall below, the sloping pavement, looking outwards."""
    q = p[:, 120:] if sign > 0 else p[:, 119::-1]

    def area(a, w, axis=1):
        return uniform_filter1d(a, w, axis=axis, mode="constant") * w

    def count(k):
        return area(area(q[:, :, k], 3, 0), 3)

    n = count(0)
    floor = count(2)
    high = count(5)
    low = count(4)
    wall = count(3)
    # Require nearby road on the inside. A solitary missing return is not an edge.
    inside = area(((floor >= 3) & ((low + high) < 0.35 * n)).astype("f"), 9)
    inside = np.roll(inside, 6, axis=1)
    obstacle = (
        ((wall > 0.18 * n) & (wall >= 4))
        | ((high > 0.55 * n) & (high >= 6))
        | ((low > 0.55 * n) & (low >= 6))
    )
    onset = (area(obstacle.astype("f"), 3) > 1.5) & obstacle & (inside >= 3)
    onset[:, :14] = False
    onset[:, -3:] = False
    if profiles:
        return onset, (floor >= 5) & ((low + high) < 0.20 * n)
    index = onset.argmax(axis=1)
    return np.where(index, (index + 0.5) * 0.05, np.nan)


def gaps(m):
    e = np.flatnonzero(np.diff(np.r_[False, m, False]))
    return e.reshape(-1, 2)


def consolidate(a, b):
    both = np.isfinite(a) & np.isfinite(b)
    # Distant returns beyond an earlier wall are not evidence of more pavement.
    y = np.fmin(a, b)
    agree = both & (abs(a - b) <= 0.30)
    y[agree] = (a[agree] + b[agree]) * 0.5
    idx = np.arange(len(y))
    v = np.isfinite(y)
    check(v.sum() > 0.55 * len(y), "insufficient measured edge")

    def interp(mask):
        return np.interp(idx, idx[mask], y[mask])

    trend = median_filter(interp(v), size=9, mode="nearest")
    valid = v & (abs(y - trend) < 0.42)
    # Short gaps are modelled and remain explicitly tagged, never reported as measurements.
    raw = interp(valid)
    edge = gaussian_filter1d(median_filter(raw, 3, mode="nearest"), 1.4, mode="nearest")
    code = np.where(valid, np.where(agree, 3, np.where(both, 1, 2)), 0)
    for lo, hi in gaps(~valid):
        if hi - lo > 8:
            code[lo:hi] = -1
    return edge, code


def evidence(out, held=False):
    from scipy.ndimage import maximum_filter1d

    a, b = [], []
    for sign in (1, -1):
        up, down = [detect(grid(out, k, held), sign, profiles=True) for k in ("uphill", "downhill")]

        def select(this, other):
            match = this[0] & (maximum_filter1d(other[0].astype("u1"), 11, axis=1) > 0)
            # A step seen from only one direction cannot override continuous
            # pavement in the opposite scan. This filters transient traffic.
            open_road = uniform_filter1d(other[1].astype("f"), 7, axis=1)
            independent = this[0] & (open_road < 0.65)
            choices = np.where(match.any(1)[:, None], match, independent)
            i = choices.argmax(axis=1)
            return np.where(i, (i + 0.5) * 0.05, np.nan)

        a.append(select(up, down))
        b.append(select(down, up))
    return np.column_stack(a), np.column_stack(b)


def compute(out):
    a, b = evidence(out)
    y, c = zip(*(consolidate(a[:, i], b[:, i]) for i in range(2)))
    edges, code = np.stack(y, axis=1), np.stack(c, axis=1)
    np.savez(out / "edges.npz", edges=edges, code=code, up=a, down=b)
    return edges, code


def export_road(src, out):
    """Keep the fitted axis, grade and bank. Change the two road edges only."""
    from .pix_surface import ROAD
    from scipy.interpolate import PchipInterpolator

    geom = np.load(src / "surface.npz")
    station = geom["s"]
    m = np.load(out / "edges.npz")
    edges = m["edges"]
    check(
        np.isfinite(edges).all() and np.min(edges) > 0.55 and np.min(edges.sum(1)) > 3.4,
        "unusable limits",
    )
    knots = np.arange(0, len(station) - 1, 8)
    s = station[knots]
    l, r = [np.interp((knots - 1.5) / 4.0, np.arange(len(col)), col) for col in edges.T]
    axis = (l - r) * 0.5
    # The simulator spawns on the centre of the right lane. Align that lane
    # with the start of the reference for the unmarked start apron.
    axis += np.clip((25.0 - s) / 17.0, 0.0, 1.0) * (r - axis)
    lines = (src / ROAD).read_text().splitlines()
    lines = [v for v in lines if not v.startswith("RL.1.RoadMarking.")]
    last = int(lines[-1].split()[-1])
    keys = [
        "Link.0.LateralCenterLineOffset",
        "Link.0.LaneSection.0.LaneL.0.Width",
        "Link.0.LaneSection.0.LaneR.0.Width",
    ]
    for name, y in zip(keys, [axis, l - axis, r + axis]):
        j = lines.index(name + ".Points:") + 1
        old = lines[j].split()
        final = lines[j + 1].split()[0]
        check(
            old[2:4] == ["0", "0"] and lines[j + 1].split()[2:4] == ["0", "1"], "unexpected width table"
        )
        curve = PchipInterpolator(s, y)
        records = []
        for k, x in enumerate(s):
            if k:
                last += 1
            obj = last if k else old[0]
            d, c, b = curve.c[:3, k] if k + 1 < len(y) else (0.0, 0.0, 0.0)
            records.append(f"\t{obj} {old[1]} {x:.8f} 0 {y[k]:.8f} {b:.10f} {c:.10f} {d:.10f} 4")
        records.append(f"\t{final} {old[1]} 0 1 {y[-1]:.8f} 0 0 0 4")
        lines[j : j + 2] = records
    lines[-1] = f"MaxUsedObjId = {last}"
    (out / ROAD).write_text("\n".join(lines) + "\n")


def decode(lines, station):
    """Independently evaluate the cubics in the shipped road, in signed IPGRoad coordinates."""

    def read(name, owner):
        j = lines.index(name + ".Points:") + 1
        end = j
        while end < len(lines) and lines[end].startswith("\t"):
            end += 1
        table = np.loadtxt(lines[j:end], ndmin=2)
        check(
            table.shape[0] > 3
            and table.shape[1] == 9
            and np.isfinite(table).all()
            and np.all(table[:, 1] == owner)
            and np.all(table[:, 8] == 4)
            and table[0, 2] == 0
            and np.all(table[:-1, 3] == 0)
            and table[-1, 3] == 1
            and np.all(np.diff(table[:-1, 2]) > 0)
            and table[-2, 2] <= station[-1],
            "invalid lateral geometry",
        )
        t = table[:-1]

        def evaluate(k, h):
            return t[k, 4] + h * (t[k, 5] + h * (t[k, 6] + h * t[k, 7]))

        step = np.diff(np.r_[t[:, 2], station[-1]])
        check(
            np.max(abs(evaluate(np.arange(len(t)), step) - table[1:, 4])) < 1e-5,
            "discontinuous lateral geometry",
        )
        k = np.searchsorted(t[:, 2], station, side="right") - 1
        return evaluate(k, station - t[k, 2])

    offset = read("Link.0.LateralCenterLineOffset", 0)
    l, r = [
        read(f"Link.0.LaneSection.0.Lane{side}.0.Width", owner)
        for side, owner in zip("LR", [42677, 42689])
    ]
    edge = np.c_[l + offset, r - offset]
    check(
        min(l.min(), r.min()) > 0 and edge.min() > 0.5 and np.min(l + r) > 3.4, "invalid measured road"
    )
    return edge


def stripe_score(p):
    """Narrow bright bands surrounded by pavement. Exclude vertical surfaces."""

    def area(x):
        return uniform_filter1d(uniform_filter1d(x, 3, axis=1), 3, axis=0) * 9

    weight = area(p[:, :, 2])
    albedo = area(p[:, :, 1]) / np.maximum(weight, 1)
    flat = (weight >= 5) & (weight > 0.85 * area(p[:, :, 0]))
    left, right = np.roll(albedo, 5, axis=1), np.roll(albedo, -5, axis=1)
    contrast = albedo - np.maximum(left, right)
    plausible = (
        flat & np.roll(flat, 5, axis=1) & np.roll(flat, -5, axis=1) & (albedo > 6) & (contrast > 1.8)
    )
    plausible[:, :7] = False
    plausible[:, -7:] = False
    return np.where(plausible, contrast, 0.0)


def paint(out, edges, held=False):
    from scipy.ndimage import maximum_filter1d

    a, b = [stripe_score(grid(out, k, held)) for k in ("uphill", "downhill")]
    # Candidate markings only. Require a matching contrast peak on both passes.
    score = np.maximum(
        np.minimum(a, maximum_filter1d(b, 5, axis=1)), np.minimum(b, maximum_filter1d(a, 5, axis=1))
    )
    y = np.arange(320) * 0.05 - 5.975
    inside = (y[None, :] > -edges[:, 1, None] + 0.22) & (y[None, :] < edges[:, 0, None] - 0.22)
    score[~inside] = 0
    # Do not extrapolate a paint stripe through a gap.
    peak = (score == maximum_filter1d(score, 7, axis=1)) & (score > 0)
    prior = maximum_filter1d(peak.astype("f"), 9, axis=1)
    good = peak & (uniform_filter1d(prior, 5, axis=0, mode="constant") > 0.59)
    k = np.where(good, score, 0).argmax(1)
    return np.where(k, y[k], np.nan)


def validate(out):
    from .pix_surface import ROAD
    from .pix_score import read_surface

    geom = np.load(out / "edges.npz")
    edges = geom["edges"]
    code = geom["code"]
    center, bounds = read_surface((out / ROAD).read_bytes(), variable=True)
    g = np.arange(len(edges)) * 4 + 1.5
    model = np.stack([np.interp(g, np.arange(len(bounds)), col) for col in bounds.T], axis=1)
    u, d = evidence(out, True)
    both = np.isfinite(u + d) & (abs(u - d) <= 0.30)
    check(np.all(both.mean(axis=0) > 0.80), "insufficient held-out observations")
    residual = (u + d) * 0.5 - model
    stripes = paint(out, edges)
    repeat = paint(out, edges, True)

    def metrics(x):
        return np.round(np.percentile(x, [5, 50, 95, 99, 100]), 5).tolist()

    summary = dict(
        sections=len(code),
        width_m=metrics(model.sum(1)),
        min_width_m=float(np.min(model.sum(1))),
        mark_candidates=int(np.isfinite(stripes).sum()),
        mark_held=int(np.isfinite(repeat + stripes).sum()),
        mark_same=int(np.sum(abs(repeat - stripes) <= 0.2)),
    )
    for i, k in enumerate(("left", "right")):
        good = both[:, i]
        error = residual[good, i]
        summary[k] = dict(
            both=int((code[:, i] == 3).sum()),
            single=int((code[:, i] == 2).sum()),
            disputed=int((code[:, i] == 1).sum()),
            inferred=int((code[:, i] <= 0).sum()),
            long_gaps=gaps(code[:, i] < 0).tolist(),
            holdout=int(good.sum()),
            error_m=metrics(abs(error)),
            prior_error_m=metrics(abs((u[good, i] + d[good, i]) * 0.5 - [5.25, 1.75][i])),
            unsafe_overestimate_30cm=int(np.sum(error < -0.30)),
        )
    np.savez(
        out / "checks.npz",
        bounds=bounds,
        held_up=u,
        held_down=d,
        held_ok=both,
        residual=residual,
        stripes=stripes,
        repeat=repeat,
    )
    np.savetxt(
        out / "sections.csv",
        np.c_[g, edges, model, code, u, d, stripes, repeat],
        fmt="%.5f",
        delimiter=",",
        comments="",
        header="axis_index,left,right,export_left,export_right,left_evidence,right_evidence,held_up_l,held_up_r,held_down_l,held_down_r,reflector,held_reflector",
    )
    save(out / "verification.json", summary)
    for key in ("left", "right"):
        check(
            summary[key]["error_m"][2] <= 0.20 and summary[key]["both"] >= 0.85 * len(code),
            "insufficient edge consistency: " + key,
        )
    return summary


def freeze(src, out):
    from .pix_surface import ROAD
    import json

    manifest = json.loads((src / "manifest.json").read_text())
    products = manifest["products"]
    for name in (ROAD, "surface.npz", "localization/pointcloud_map.pcd", "support.bin"):
        check(digest(src / name) == products[name], "source changed: " + name)
    products = [
        ROAD,
        "verification.json",
        "ribbon.bin",
        "edges.npz",
        "checks.npz",
        "sections.csv",
        "scene.json",
        "scene.glb",
    ]
    files = [Path(__file__).with_suffix(ext) for ext in (".cpp", ".py")]
    files.extend(Path(__file__).with_name(k) for k in ("pix_scene.py", "pix_score.py", "pix_view.html"))
    save(
        out / "manifest.json",
        dict(
            source_manifest=digest(src / "manifest.json"),
            scans={
                f: digest(src / f)
                for key in ("uphill", "downhill")
                for f in (key + ".frames", key + ".f32")
            },
            builder={f.name: digest(f) for f in files},
            products={f: digest(out / f) for f in products},
        ),
    )


def prepare(src):
    from .pix_scene import build
    import tempfile, shutil

    check(
        src.stat().st_dev != Path("/").stat().st_dev and shutil.disk_usage(src).free > 2 * (1 << 30),
        "boundary extraction requires 2 GiB off root",
    )
    out = Path(tempfile.mkdtemp(prefix="edges-assets-", dir=src.parent)).resolve()
    print(out, flush=True)
    (out / "tmp").mkdir()
    extract(src, out)
    compute(out)
    export_road(src, out)
    validate(out)
    build(out, source=src)
    freeze(src, out)
    return out
