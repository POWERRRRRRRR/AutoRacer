"""Progress-constrained comparison of TM99 references. No writes to the source courses."""

import hashlib
import io
import json
from pathlib import Path

import numpy as np
from scipy.ndimage import gaussian_filter1d
from scipy.optimize import least_squares

from . import pix_vehicle as car

ROOT = Path(__file__).resolve().parents[2] / "data/references/hooke"
ROUTE = ROOT / "TM99-b450b1ad5fd98106"
THU = ROOT / "THU/pix/src"
CSV = (
    THU
    / "planning/race_global_static_planner/config/tianmen_down_pre_map/Tianmen_raceline_Oct_16min10s.csv"
)
TIMER = THU / "common/competition_timer/config/pix_tianmen_final.yaml"
HASHES = {
    ROUTE / "manifest.json": "0099f8d149ac8b7289cfd35a16ebb244ac7c5953efa52045b248a7f20edc6602",
    CSV: "2816c00b76288291119cb6488016f174481568f902090b7801da931361d45e4d",
    TIMER: "608239a2a9d33422b195d8e5a95fbef4cb2037f3cc3856d9d479c94c963953a9",
}
CAP = 15.0
ROUTE_FORMAT = "tm99-map-csv-v1"
ROUTE_HEADER = "east_m,north_m,target_mps,grade_dz_ds"
LEARNED_HEADER = ROUTE_HEADER + ",curvature_correction_per_m"
SAMPLES = 21305


def checked(p, sha):
    from autoracer.common import require

    require(p.is_file() and not p.is_symlink(), "缺少或链接了车模输入 " + str(p))
    raw = p.read_bytes()
    if hashlib.sha256(raw).hexdigest() != sha:
        raise ValueError(f"changed asset {p.name}")
    return raw


def inputs():
    assets = json.loads(checked(ROUTE / "manifest.json", HASHES[ROUTE / "manifest.json"]))["assets"]

    def read(p, sha):
        a = np.loadtxt(io.BytesIO(checked(p, sha)), delimiter=",", skiprows=1)
        if not np.isfinite(a).all():
            raise ValueError("invalid course")
        return a

    a, e = [read(ROUTE / n, assets[n]["sha256"]) for n in ("course.csv", "road_extents.csv")]
    b = read(CSV, HASHES[CSV])
    if not (np.allclose(e[:, 1:4], a[:, :3]) and np.all(e[:, 5] == 1) and np.all(np.diff(a[:, 0]) > 0)):
        raise ValueError("road bounds mismatch")
    checked(TIMER, HASHES[TIMER])
    return a, e, b


def arc(xy):
    return np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(xy, axis=0), axis=1))]


def geometry(xy):
    ds = arc(xy)
    if np.any(np.diff(ds) < 0.05):
        raise ValueError("duplicate reference samples")
    dx, dy = np.gradient(xy, ds, axis=0).T
    heading = np.unwrap(np.arctan2(dy, dx))
    return ds, heading, np.gradient(heading, ds)


def profile(a, xy, planned, *, lateral=3.6, braking=2.35, acceleration=1.75):
    ds, _, curvature = geometry(xy)
    grade = gaussian_filter1d(np.gradient(a[:, 3], ds), 4)
    # Common conservative envelope, kept separate from the requested speed.
    v = np.minimum(np.minimum(planned, CAP), np.sqrt(lateral / np.maximum(abs(curvature), 0.0001)))
    v[0] = v[-1] = 0.0
    delta = np.diff(ds)
    braking = np.broadcast_to(braking, delta.shape)
    for i in range(len(v) - 2, -1, -1):
        v[i] = min(v[i], np.sqrt(v[i + 1] ** 2 + 2 * braking[i] * delta[i]))
    for i in range(1, len(v)):
        v[i] = min(v[i], np.sqrt(v[i - 1] ** 2 + 2 * acceleration * delta[i - 1]))
    return np.c_[xy, v, grade]


def validate_route(ref, learning):
    if (ref.shape != (SAMPLES, 5 if learning else 4)
            or not np.isfinite(ref).all() or np.any(ref[:, 2] < 0)):
        raise ValueError("invalid TM99 route dimensions, coordinates or speed")


def encode(ref):
    """TM99 map frame (CarMaker Fr0). Preserve the simulator's seven decimal places."""
    learning = ref.ndim == 2 and ref.shape[1] == 5
    validate_route(ref, learning)
    raw = io.BytesIO()
    np.savetxt(raw, ref, fmt="%.7f", delimiter=",", comments="",
               header=LEARNED_HEADER if learning else ROUTE_HEADER)
    return raw.getvalue()


def decode(data, *, learning=False):
    header, _, rows = data.partition(b"\n")
    expected = LEARNED_HEADER if learning else ROUTE_HEADER
    if header != expected.encode() or len(rows.splitlines()) != SAMPLES:
        raise ValueError("wrong TM99 CSV header or sample count")
    ref = np.loadtxt(io.BytesIO(rows), delimiter=",", comments=None, ndmin=2)
    validate_route(ref, learning)
    return ref


def archived_csv(path, sha, *, learning=False):
    """Import a digest-bound historical table. Never guess the format of a live input."""
    rows = checked(path, sha)
    header = LEARNED_HEADER if learning else ROUTE_HEADER
    data = header.encode() + b"\n" + rows.replace(b" ", b",")
    decode(data, learning=learning)
    return data


def historical(plan):
    if "route_format" not in plan and "pix_reference.h" not in plan["source"]:
        return True
    if plan.get("route_format") != ROUTE_FORMAT:
        raise ValueError("unknown TM99 route format")
    return False


def recorded_csv(root, plan, sha, stem="reference", *, learning=False):
    """Select evidence by plan version, never by probing for a missing CSV."""
    if historical(plan):
        return archived_csv(root / stem, sha, learning=learning)
    return checked(root / (stem + ".csv"), sha)


def recorded_digest(plan, data):
    """Compare regenerated CSV with the original byte hash when rescoring old telemetry."""
    if historical(plan):
        data = data.partition(b"\n")[2].replace(b",", b" ")
    return hashlib.sha256(data).hexdigest()


def align(a, e, b):
    """Fit one rigid planar transform. An arc-length prior prevents matching across switchbacks."""
    from scipy.spatial import cKDTree

    s, xy, src = a[:, 0], a[:, 1:3], b[:, :2]
    t = arc(src)

    def transform(x, y):
        u, _, vt = np.linalg.svd((x - x.mean(0)).T @ (y - y.mean(0)))
        rot = u @ vt
        if np.linalg.det(rot) < 0:
            raise ValueError("reflected track")
        return rot, y.mean(0) - x.mean(0) @ rot

    # Estimate correspondence only. There is no coordinate scale or nonrigid warp.
    def residual(params):
        guess = s[::20] * params[0] + params[1]
        x = np.column_stack([np.interp(guess, t, v) for v in src.T])
        y = xy[::20]
        r, d = transform(x, y)
        return (x @ r + d - y).ravel()

    init = least_squares(
        residual, [1.0, (t[-1] - s[-1]) / 2], loss="soft_l1", bounds=([0.97, -100], [1.04, 300])
    )
    scale, shift = init.x
    if not init.success or np.median(abs(init.fun)) > 20:
        raise ValueError("wrong direction or unmatched track")
    x = np.column_stack([np.interp(s * scale + shift, t, v) for v in src.T])
    r, d = transform(x, xy)
    tangent = np.c_[np.cos(a[:, 4]), np.sin(a[:, 4])]
    normal = tangent[:, ::-1] * [-1, 1]

    def match():
        mapped = src @ r + d
        j = cKDTree(np.c_[mapped, (t - shift) / scale * 0.25]).query(np.c_[xy, s * 0.25])[1]
        diff = mapped[j] - xy
        return (diff * normal).sum(1), (diff * tangent).sum(1), j

    # Fit perpendicular residuals to the midpoint of the measured road bounds.
    design = np.c_[normal, (xy[:, 0] * normal[:, 1] - xy[:, 1] * normal[:, 0]) / 1000]
    for _ in range(6):
        lat, _, _ = match()
        dx, dy, angle = np.linalg.lstsq(design, (e[:, 6] - e[:, 7]) / 2 - lat, rcond=None)[0]
        c, h = np.cos(angle / 1000), np.sin(angle / 1000)
        delta = np.array([[c, h], [-h, c]])
        r, d = r @ delta, d @ delta + [dx, dy]
    lat, lon, j = match()
    headings = b[j, 3] + np.arctan2(r[0, 1], r[0, 0]) - a[:, 4]
    delta = np.angle(np.exp(1j * headings))
    # Intersect the mapped tangent with each road normal. Treat ambiguous crossings
    # and nonmonotone matches as unsupported, never copy a neighbouring road level.
    along = t[j] - lon / np.maximum(0.5, np.cos(delta))
    lat = lat - lon * np.tan(np.clip(delta, -1.0, 1.0))
    jump = np.diff(along)
    bad = (jump <= 0) | (jump > 1.5)
    trusted = (
        (abs(delta) < 0.55)
        & (abs(lon) < 1.75)
        & (abs(lat) < 6)
        & ~(np.r_[bad, False] | np.r_[False, bad])
        & (along >= 0)
        & (along <= t[-1])
    )
    if np.mean(trusted) < 0.97:
        raise ValueError("insufficient continuous overlap")
    raw_margin = clearance(e, lat, delta)
    # Gates from the hash-locked pix_tianmen_final.yaml. Reproject only in supported sections.
    gates = []
    for g in ((-100.5, 86.5), (-811.0, 1485.5)):
        k = np.argmin(np.linalg.norm(src - g, axis=1))
        i = np.argmin(abs(along - t[k]))
        if not trusted[i] or abs(along[i] - t[k]) > 1.0 or np.linalg.norm(src[k] - g) > 1.0:
            raise ValueError("ambiguous gate")
        gates.append(float(s[i]))
    if gates[0] >= gates[1]:
        raise ValueError("reversed gates")
    # Retain raw deviations for inspection. Blend back towards our reference at
    # gaps, the start and the finish. Keep a tracking reserve inside the road.
    weight = np.clip(np.minimum(s, s[-1] - s) / 25.0, 0, 1)
    inset = car.WIDTH / 2 + 0.20 + 0.65
    offset = np.clip(lat, -e[:, 7] + inset, e[:, 6] - inset)
    offset = gaussian_filter1d(np.where(trusted, offset, 0.0) * weight, 8)
    corrected = xy + normal * offset[:, None]
    planned = np.where(trusted, np.interp(along, t, b[:, 4]), a[:, 8])
    # Keep both vehicles on the same start and finish procedure.
    planned = weight * planned + (1 - weight) * a[:, 8]
    _, yaw, curv = geometry(corrected)
    adapted_margin = clearance(e, offset, yaw - a[:, 4])
    if np.min(adapted_margin) < 0.20 or np.max(abs(curv)) > 0.32:
        raise ValueError(f"invalid adapted line {adapted_margin.min()} {abs(curv).max()}")
    stats = dict(
        gates_s_m=gates,
        rotation_rad=float(np.arctan2(r[0, 1], r[0, 0])),
        translation_m=d.tolist(),
        samples=len(a),
        unsupported=int((~trusted).sum()),
        raw_margin_failures=int(np.sum(trusted & (raw_margin < 0.2))),
        raw_min_margin_m=float(np.min(raw_margin[trusted])),
        raw_eligible=bool(trusted.all() and raw_margin.min() >= 0.2),
        adapted_min_margin_m=float(adapted_margin.min()),
        adapted_peak_curvature=float(np.max(abs(curv))),
        adjusted_over_20cm=int((trusted & (abs(lat - offset) > 0.2)).sum()),
    )
    return (
        stats,
        np.c_[s, along, lat, delta, trusted, raw_margin, offset, adapted_margin],
        corrected,
        planned,
    )


def clearance(e, offset, heading):
    return (
        np.minimum(e[:, 6] - offset, e[:, 7] + offset)
        - car.WIDTH / 2
        - car.LENGTH / 2 * np.abs(np.sin(heading))
    )


def references():
    a, e, b = inputs()
    stats, matches, xy, speed = align(a, e, b)
    return (
        a,
        e,
        stats,
        matches,
        {
            "ours": profile(a, a[:, 1:3], a[:, 8]),
            "thu_speed": profile(a, a[:, 1:3], speed),
            "thu_adapted": profile(a, xy, speed),
            "thu_geometry": profile(a, xy, a[:, 8]),
        },
    )


def fit_thu(a, e, matches, corridor, baseline):
    """Fit the public line on the same cross sections as pace, without using holdout scans."""
    from scipy.sparse import diags, eye

    s = a[:, 0]
    n = len(s)
    if (corridor.shape != (n, 2) or not np.isfinite(corridor).all()
            or not np.array_equal(s, matches[:, 0]) or not np.all(np.diff(s) > 0)):
        raise ValueError("invalid THU cross sections")
    normal = np.c_[-np.sin(a[:, 4]), np.cos(a[:, 4])]
    anchor = np.sum((baseline[:, :2] - a[:, 1:3]) * normal, axis=1)
    near = np.minimum(corridor, e[:, 6:8])
    # Keep the previous 20 cm plus 65 cm tracking allowance where space permits.
    slack = np.minimum(.85, near.sum(axis=1) / 2 - car.WIDTH / 2 - .05)
    left, right = (near - car.WIDTH / 2 - slack[:, None]).T
    end = np.minimum(s, s[-1] - s)
    fixed = (end < 8) | (matches[:, 4] == 0)
    if (slack.min() < .4 or np.any((anchor > left)[fixed]) or np.any((anchor < -right)[fixed])):
        raise ValueError("infeasible THU road or anchor")
    left[fixed], right[fixed] = anchor[fixed], -anchor[fixed]
    weight = np.clip((end - 8) / 17, 0., 1.)
    target = np.clip(matches[:, 2], -right, left) * weight + anchor * (1 - weight)
    # Penalize the second spatial derivative of offset on a 3 m scale.
    # Box constraints apply *after* smoothing too, including at ambiguous hairpins.
    d2 = diags([1., -2., 1.], [0, 1, 2], shape=(n - 2, n))
    H = eye(n) + (3. / np.median(np.diff(s))) ** 4 * (d2.T @ d2)
    offset = box_step(H, -target, left, right, True)
    xy = a[:, 1:3] + normal * offset[:, None]
    xy[fixed] = baseline[fixed, :2]
    _, heading, curvature = geometry(xy)
    margin = clearance(e, offset, heading - a[:, 4])
    if margin.min() < .4 or np.max(abs(curvature)) > .32:
        raise ValueError("THU alignment outside clearance or curvature limits")
    return xy, np.c_[matches[:, :6], offset, margin]


def adaptive(a, planned):
    """Reduce speed only at overlapping curve, braking and descent loads."""
    from scipy.ndimage import maximum_filter1d

    xy = a[:, 1:3]
    base = profile(a, xy, planned)
    length, _, curvature = geometry(xy)
    v2 = base[:, 2] ** 2
    brake = np.maximum(0.0, -np.gradient(0.5 * v2, length) - 9.81 * base[:, 3])
    load = np.hypot(curvature * v2, brake)
    # Trial budget in m/s², not a tire calibration. Spread peak demands over
    # the steering/brake response window. No route IDs or per-corner overrides.
    spacing = np.median(np.diff(length))
    span = int(np.ceil(0.4 * CAP / spacing))
    peak = maximum_filter1d(load, 2 * span + 1)
    risk = gaussian_filter1d(np.clip((peak - 3.9) / 0.8, 0.0, 1.0), span / 2)
    goal = base[:, 2] * np.sqrt(1.0 - 0.26 * risk)
    return profile(a, xy, goal, braking=2.35 - 0.85 * risk[1:])


def road_samples(a):
    """Use the original road sample spacing; a smoothed racing line loses sharp road normals."""
    from scipy.spatial import cKDTree

    raw = checked(ROUTE / car.ROAD, car.ROAD_HASH).decode().splitlines()

    def table(key):
        start = raw.index(key) + 1
        end = start
        while raw[end].startswith("\t"):
            end += 1
        return np.loadtxt(raw[start:end])

    plan = table("Link.0.Seg.0.Curve.Points:")
    height = table("Link.0.ElevationProfile.Height.Points:")[:-1]
    station = plan[:, -1]
    if not np.allclose(station, height[:, 2]) or np.any(np.diff(station) <= 0):
        raise ValueError("non-matching road elevation samples")
    road = np.c_[plan[:, 2:4], height[:, 4]]
    _, index = cKDTree(a[:, 1:4]).query(road)
    if np.max(np.abs(np.diff(index))) > 5:
        raise ValueError("road geometry discontinuity")
    direction = np.diff(road[:, :2], axis=0)
    angle = np.unwrap(np.arctan2(direction[:, 1], direction[:, 0]))
    k = np.gradient(angle, station[:-1])
    return road, index, np.r_[k, k[-1]], height[:, 5]


def rough_limit(a, *, max_speed=CAP):
    from scipy.ndimage import maximum_filter1d

    _, index, k, grade = road_samples(a)
    peak = np.zeros(len(a))
    np.maximum.at(peak, index, abs(k))
    peak = maximum_filter1d(peak, 11)
    return np.select([peak > 0.60, peak > 0.4, peak > 0.30], [0.55, 1.4, 2.1], default=max_speed)


def curvature_system(xy, normal, regularization):
    """Linearize about this pass, preserving the station correspondence."""
    from scipy.sparse import diags, eye

    ds = arc(xy)
    n = len(xy)
    d = np.diff(ds)
    D = diags([-1 / d, 1 / d], [0, 1], shape=(n - 1, n))
    D2 = diags([-2 / (d[1:] + d[:-1]), 2 / (d[1:] + d[:-1])], [0, 1], shape=(n - 2, n - 1)) @ D
    # Linear variation of signed curvature under a normal displacement
    # is offset'' + kappa² * offset. Penalize large moves at hairpins.
    k = np.sum((D2 @ xy) * normal[1:-1], axis=1)
    J = D2 + diags(k * k, 1, shape=D2.shape)
    H = J.T @ J + eye(n) * regularization + 0.002 * (D.T @ D)
    f = J.T @ k
    return H, f


def tracking_buffer(k, speed):
    """Additional lateral room for one latency horizon and the swept body in a bend."""
    from scipy.ndimage import maximum_filter1d

    if (
        speed.shape != k.shape
        or not np.isfinite(speed).all()
        or not np.isfinite(k).all()
        or np.any((speed < 0) | (speed > CAP))
    ):
        raise ValueError("invalid speed or curvature for tracking buffer")
    # Allow 0.25 s of travel at 0.025 rad of heading uncertainty, plus
    # the chord sagitta over a half-second preview. Bound the additional shrink.
    return maximum_filter1d(0.00625 * speed + np.minimum(0.22, 0.045 * abs(k) * speed**2), 17)


def racing_line(a, e, *, reserve=0.0, corridor=None, seed=None, tracking_speed=None):
    """Single-pass baseline or successive minimum-curvature steps in the same corridor."""
    from scipy.ndimage import maximum_filter1d

    xy = a[:, 1:3]
    ds, h, curvature = geometry(xy)
    if tracking_speed is not None and corridor is None:
        raise ValueError("tracking buffer requires measured road limits")
    normal = np.c_[-np.sin(h), np.cos(h)]
    n = len(a)
    # Preserve extra room for the four corners and tracking error, especially on the right.
    left = np.minimum(1.25, e[:, 6] - car.WIDTH / 2 - 0.75)
    right = np.minimum(0.48, e[:, 7] - car.WIDTH / 2 - 0.75)
    if min(left.min(), right.min()) < 0:
        raise ValueError("insufficient road for racing line")
    if reserve:
        # Retain an extra uncertainty buffer on the narrow side.
        right = np.maximum(0.0, right - reserve)
    fixed = (
        (ds < 8) | (ds > ds[-1] - 8) | (maximum_filter1d((rough_limit(a) < CAP).astype(float), 49) > 0)
    )
    left[fixed] = right[fixed] = 0
    if corridor is not None:
        # The physical limits can require a displacement even where the
        # original line was fixed. Preserve the start and finish anchors.
        if corridor.shape != (n, 2) or not np.isfinite(corridor).all():
            raise ValueError("invalid racing corridor")
        near = np.minimum(corridor, e[:, 6:8])
        required = 0.97 if tracking_speed is None else 0.97 + tracking_buffer(curvature, tracking_speed)
        slack = np.minimum(required, near.sum(axis=1) / 2 - car.WIDTH / 2 - 0.05)
        pinned = (ds < 8) | (ds > ds[-1] - 8)
        slack[pinned] = np.minimum(slack[pinned], near[pinned].min(1) - car.WIDTH / 2)
        if slack.min() < 0.32:
            raise ValueError("intersection too narrow")
        physical = near - car.WIDTH / 2 - slack[:, None]
        l, r = physical.T
        around = maximum_filter1d(((l < 0) | (r < 0)).astype(float), 61) > 0
        left = np.minimum(np.where(around & ~pinned, 1.25, left), l)
        right = np.minimum(np.where(around & ~pinned, 0.85, right), r)
        if np.any(left + right < -1e-8) or np.any(np.abs(np.c_[left, right][pinned]) > 1e-8):
            raise ValueError("infeasible physical road at fixed ends")
    if seed is None:
        H, f = curvature_system(xy, normal, 0.0008)
        z = box_step(H, f, left, right, corridor is not None)
    else:
        if corridor is None or seed.shape != xy.shape or not np.isfinite(seed).all():
            raise ValueError("invalid IQP seed")
        z = ((seed - xy) * normal).sum(1)
        if np.max(np.maximum(z - left, -right - z)) > 1e-5:
            raise ValueError("initial line outside corridor")
        for _ in range(3):
            path = xy + normal * z[:, None]
            heading = geometry(path)[1]
            unit = np.c_[-np.sin(heading), np.cos(heading)]
            H, f = curvature_system(path, unit, 0.00012)
            # Project the next normal increment back onto the immutable map cross sections.
            cosine = (unit * normal).sum(1)
            if cosine.min() < 0.85:
                raise ValueError("racing line rotated beyond linearization")
            step = box_step(
                H,
                f,
                np.minimum(0.22, (left - z) * cosine),
                np.minimum(0.22, (right + z) * cosine),
                True,
            )
            z = np.clip(z + step / cosine, -right, left)
            if abs(step).max() < 0.003:
                break
    return xy + normal * z[:, None]


def box_step(H, f, left, right, adaptive):
    from scipy.sparse import eye
    from scipy.sparse.linalg import factorized

    n = len(left)
    rho = 0.14
    solve = factorized((H + rho * eye(n)).tocsc())
    u = np.zeros(n)
    x = np.zeros(n)
    for iteration in range(12000 if adaptive else 2800):
        y = solve(rho * (x - u) - f)
        z = np.clip(y + u, -right, left)
        u += y - z
        primal = np.max(abs(y - z))
        movement = np.max(abs(x - z))
        if primal < 1e-4 and movement < 1e-5 and rho * movement < 1e-5:
            break
        if adaptive and iteration % 100 == 99:
            scale = primal / max(rho * movement, 1e-12)
            ratio = 2 if scale > 20 else (0.5 if scale < 0.2 else 1)
            if ratio != 1:
                rho *= ratio
                u /= ratio
                solve = factorized((H + rho * eye(n)).tocsc())
        x = z
    else:
        raise ValueError("racing line QP did not converge")
    return z


def apparent_limit(k, grade, bank, vertical, speed):
    """Normalized normal acceleration. Positive crossfall means higher pavement on the left."""
    load = (1 + speed**2 * (vertical - bank * k) / 9.81) / np.sqrt(1 + grade**2 + bank**2)
    return np.clip(load, 0.78, 1.06)


def envelope(a, xy, *, lateral=4.5, elevation=None, bank=None, max_speed=CAP, requested=None):
    """Open-course forward/backward speed pass. Assumed budgets, no fitted tire data."""
    import math

    ds, _, k = geometry(xy)
    grade = gaussian_filter1d(np.gradient(a[:, 3] if elevation is None else elevation, ds), 4)
    cap = np.maximum(rough_limit(a, max_speed=max_speed), 2.35)
    if requested is not None:
        if requested.shape != cap.shape or not np.isfinite(requested).all() or requested.min() < 0:
            raise ValueError("invalid requested speed profile")
        # Apply before both integration passes so braking starts upstream of a slower request.
        cap = np.minimum(cap, requested)
    v = np.minimum(cap, np.sqrt(lateral / np.maximum(0.0001, abs(k))))
    if bank is not None:
        if bank.shape != k.shape or not np.isfinite(bank).all() or np.max(abs(bank)) > 0.14:
            raise ValueError("invalid banking")
        vertical = gaussian_filter1d(np.gradient(grade, ds), 5)
        # Apparent lateral demand is k*v^2+g*bank. Keep the straight speed cap.
        for _ in range(4):
            load = apparent_limit(k, grade, bank, vertical, v)
            budget = load * lateral - 9.81 * bank * np.sign(k)
            v = np.minimum(cap, np.sqrt(budget / np.maximum(abs(k), 0.0001)))
    v[0] = v[-1] = 0.0
    delta = np.diff(ds)
    # An inscribed longitudinal/lateral ellipse with downhill gravity.
    for indices, direction in [(range(len(a) - 2, -1, -1), -1), (range(1, len(a)), 1)]:
        for i in indices:
            j = i - direction
            v2 = v[j] ** 2
            grip = math.sqrt(max(0.0, 1.0 - (v2 * k[j] / 5.6) ** 2))
            if bank is not None:
                normal = apparent_limit(k[j], grade[j], bank[j], vertical[j], v[j])
                ay = abs(k[j] * v2 + 9.81 * bank[j])
                # Superellipse (Rowold et al., Eq. 9). Reserve grip for braking.
                ratio = ay / ((lateral + 1.5) * normal)
                grip = normal * max(0.0, 1.0 - ratio**1.7) ** (1.0 / 1.7)
            g = 9.81 * grade[j]
            limit = min(2.6, 4.0 * grip + g) if direction < 0 else min(1.85, 1.85 * grip - g)
            v[i] = min(v[i], math.sqrt(v2 + 2 * max(0.0, limit) * delta[min(i, j)]))
    return np.c_[xy, v, grade]


def learned_correction(a, ref, q):
    """One spatial Q-filtered PD learning step from a completed nominal trace."""
    from .pix_score import project

    ds, h, _ = geometry(ref[:, :2])
    idx = project(q[:, 1:4], np.c_[ref[:, :2], a[:, 3]])
    if idx[0] > 6 or idx[-1] < len(ref) - 4 or np.max(abs(np.diff(idx))) > 3:
        raise ValueError("training needs a complete ordered lap")
    j = np.arange(len(a))
    angle = np.interp(idx, j, h)
    err = (q[:, 2] - np.interp(idx, j, ref[:, 1])) * np.cos(angle) - (
        q[:, 1] - np.interp(idx, j, ref[:, 0])
    ) * np.sin(angle)
    lateral = gaussian_filter1d(np.interp(j, np.maximum.accumulate(idx), err), 3)
    speed = ref[:, 2]
    # Compensate for actuator delay in distance, suppress high spatial frequencies.
    update = -(0.75 * lateral + 1.1 * np.gradient(lateral, ds)) / (9.0 + 0.15 * speed**2)
    ff = np.interp(ds + 0.22 * speed, ds, gaussian_filter1d(update, 2))
    ff *= np.clip((speed - 3.0) / 2.0, 0.0, 1.0)
    return np.c_[ref[:, :4], np.clip(ff, -0.009, 0.009)]


def steering_map(q):
    """Steady-turn inverse map over speed and lateral acceleration, fitted on one lap."""
    v, yaw = q[:, 5], q[:, 6]
    k = yaw / np.maximum(v, 1.0)
    keep = (
        (v > 4.0)
        & (abs(yaw) > 0.13)
        & (abs(np.gradient(yaw, 0.02)) < 0.10)
        & (abs(np.gradient(v, 0.02)) < 1.0)
    )
    if keep.sum() < 100:
        raise ValueError("insufficient steady turns")
    ratio = np.clip(q[keep, 9] / k[keep], 0.80, 1.20)
    table = []
    for speed in (5, 7.5, 10, 12.5, 15):
        for ay in (0, 2, 4, 6):
            weights = np.exp(
                -0.5 * (((v[keep] - speed) / 1.5) ** 2 + ((abs(v[keep] * yaw[keep]) - ay) / 1.5) ** 2)
            )
            table.append(float((np.dot(weights, ratio) + 25) / (weights.sum() + 25)))
    return table
