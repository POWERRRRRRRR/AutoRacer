"""Offline planning on sampled, open roads in a local metric frame.

All distances are in metres, angles in radians and speeds in m/s. Each
station corresponds to one XY point, one elevation, and left/right edge
distances measured along its fixed normal. Generated references contain
[x, y, speed, grade]. Source formats and vehicle parameters are supplied
by the caller. No recorded trace is used during online control.
"""

import numpy as np
from scipy.ndimage import gaussian_filter1d
from scipy.optimize import least_squares


def arc(xy):
    return np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(xy, axis=0), axis=1))]


def geometry(xy):
    if xy.ndim != 2 or xy.shape[1] != 2 or len(xy) < 3 or not np.isfinite(xy).all():
        raise ValueError("invalid reference coordinates")
    ds = arc(xy)
    if np.any(np.diff(ds) < 0.05):
        raise ValueError("duplicate reference samples")
    dx, dy = np.gradient(xy, ds, axis=0).T
    heading = np.unwrap(np.arctan2(dy, dx))
    return ds, heading, np.gradient(heading, ds)


def _grade(elevation, ds):
    if elevation.shape != ds.shape or not np.isfinite(elevation).all():
        raise ValueError("invalid road elevation")
    return gaussian_filter1d(np.gradient(elevation, ds), 4)


def profile(xy, elevation, planned, *, max_speed, lateral=3.6, braking=2.35, acceleration=1.75):
    ds, _, curvature = geometry(xy)
    grade = _grade(elevation, ds)
    if planned.shape != ds.shape or not np.isfinite(planned).all() or np.any(planned < 0):
        raise ValueError("invalid requested speed profile")
    if not all(np.isfinite(x) and x > 0 for x in (max_speed, lateral, acceleration)):
        raise ValueError("invalid speed or acceleration limits")
    # Common conservative envelope, kept separate from the requested speed.
    v = np.minimum(np.minimum(planned, max_speed), np.sqrt(lateral / np.maximum(abs(curvature), 0.0001)))
    v[0] = v[-1] = 0.0
    delta = np.diff(ds)
    braking = np.broadcast_to(braking, delta.shape)
    if not np.isfinite(braking).all() or np.any(braking <= 0):
        raise ValueError("invalid braking limits")
    for i in range(len(v) - 2, -1, -1):
        v[i] = min(v[i], np.sqrt(v[i + 1] ** 2 + 2 * braking[i] * delta[i]))
    for i in range(1, len(v)):
        v[i] = min(v[i], np.sqrt(v[i - 1] ** 2 + 2 * acceleration * delta[i - 1]))
    return np.c_[xy, v, grade]


def adaptive(xy, elevation, planned, *, max_speed):
    """Reduce speed only at overlapping curve, braking and descent loads."""
    from scipy.ndimage import maximum_filter1d

    base = profile(xy, elevation, planned, max_speed=max_speed)
    length, _, curvature = geometry(xy)
    v2 = base[:, 2] ** 2
    brake = np.maximum(0.0, -np.gradient(0.5 * v2, length) - 9.81 * base[:, 3])
    load = np.hypot(curvature * v2, brake)
    # Trial budget in m/s², not a tire calibration. Spread peak demands over
    # the steering/brake response window. No route IDs or per-corner overrides.
    spacing = np.median(np.diff(length))
    span = int(np.ceil(0.4 * max_speed / spacing))
    peak = maximum_filter1d(load, 2 * span + 1)
    risk = gaussian_filter1d(np.clip((peak - 3.9) / 0.8, 0.0, 1.0), span / 2)
    goal = base[:, 2] * np.sqrt(1.0 - 0.26 * risk)
    return profile(xy, elevation, goal, max_speed=max_speed, braking=2.35 - 0.85 * risk[1:])


def rough_limit(count, index, k, *, max_speed):
    from scipy.ndimage import maximum_filter1d

    if not np.isfinite(max_speed) or max_speed <= 0:
        raise ValueError("invalid speed limit")
    peak = np.zeros(count)
    np.maximum.at(peak, index, abs(k))
    peak = maximum_filter1d(peak, 11)
    limits = np.select([peak > 0.60, peak > 0.4, peak > 0.30], [0.55, 1.4, 2.1], default=max_speed)
    return np.minimum(limits, max_speed)


def apparent_limit(k, grade, bank, vertical, speed):
    """Normalized normal acceleration. Positive crossfall means higher pavement on the left."""
    load = (1 + speed**2 * (vertical - bank * k) / 9.81) / np.sqrt(1 + grade**2 + bank**2)
    return np.clip(load, 0.78, 1.06)


def envelope(xy, elevation, speed_limit, *, lateral=4.5, bank=None, requested=None):
    """Open-course forward/backward speed pass. Assumed budgets, no fitted tire data."""
    import math

    ds, _, k = geometry(xy)
    grade = _grade(elevation, ds)
    if not np.isfinite(lateral) or lateral <= 0:
        raise ValueError("invalid lateral acceleration limit")
    cap = np.asarray(speed_limit, dtype=float)
    if cap.shape != k.shape or not np.isfinite(cap).all() or np.any(cap < 0):
        raise ValueError("invalid speed limits")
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
            if np.any(budget < 0):
                raise ValueError("banking exceeds lateral acceleration limit")
            v = np.minimum(cap, np.sqrt(budget / np.maximum(abs(k), 0.0001)))
    v[0] = v[-1] = 0.0
    delta = np.diff(ds)
    # An inscribed longitudinal/lateral ellipse with downhill gravity.
    for indices, direction in [(range(len(xy) - 2, -1, -1), -1), (range(1, len(xy)), 1)]:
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


def track_bounds(xy, bounds, center, station, limits, *, road_bounds, window):
    """Intersect left/right widths at fractional centerline indices.

    Bounds use the reference normal, while road_bounds and optional sampled
    limits use the centerline normal. Keep the filtered limits separate so
    the planner can apply its own reserve before intersecting both corridors.
    """
    from scipy.ndimage import minimum_filter1d

    if (xy.ndim != 2 or xy.shape[1] != 2 or bounds.shape != xy.shape
            or center.ndim != 2 or center.shape[1] != 2 or len(center) < 2
            or station.shape != (len(xy),) or np.shape(road_bounds) != (2,)
            or not all(np.isfinite(a).all() for a in (xy, bounds, center, station, road_bounds))
            or np.any(station < 0) or np.any(station > len(center) - 1)
            or type(window) is not int or window < 1):
        raise ValueError("invalid road projection")
    b = np.arange(len(center))
    theta = np.unwrap(np.arctan2(*np.gradient(center, axis=0).T[::-1]))
    x, y = [np.interp(station, b, r) for r in center.T]
    h = np.interp(station, b, theta)
    lat = (xy[:, 1] - y) * np.cos(h) - (xy[:, 0] - x) * np.sin(h)
    edges = np.minimum(bounds, np.c_[road_bounds[0] - lat, road_bounds[1] + lat])
    corridor = None
    if limits is not None:
        if limits.shape != center.shape or not np.isfinite(limits).all():
            raise ValueError("invalid road limits")
        left, right = [np.interp(station, b, w) for w in limits.T]
        corridor = minimum_filter1d(np.c_[left - lat, right + lat], window, axis=0)
    return edges, corridor


def clearance(bounds, offset, heading, *, width, length):
    return (
        np.minimum(bounds[:, 0] - offset, bounds[:, 1] + offset)
        - width / 2
        - length / 2 * np.abs(np.sin(heading))
    )


def align(s, xy, heading, planned_speed, bounds, src, source_heading, source_speed, *,
          width, length, timing_gates=()):
    """Fit one rigid planar transform. An arc-length prior prevents matching across switchbacks."""
    from scipy.spatial import cKDTree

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
    tangent = np.c_[np.cos(heading), np.sin(heading)]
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
        dx, dy, angle = np.linalg.lstsq(design, (bounds[:, 0] - bounds[:, 1]) / 2 - lat, rcond=None)[0]
        c, h = np.cos(angle / 1000), np.sin(angle / 1000)
        delta = np.array([[c, h], [-h, c]])
        r, d = r @ delta, d @ delta + [dx, dy]
    lat, lon, j = match()
    headings = source_heading[j] + np.arctan2(r[0, 1], r[0, 0]) - heading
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
    raw_margin = clearance(bounds, lat, delta, width=width, length=length)
    # Reproject timing gates only in supported sections.
    gates = []
    for g in timing_gates:
        k = np.argmin(np.linalg.norm(src - g, axis=1))
        i = np.argmin(abs(along - t[k]))
        if not trusted[i] or abs(along[i] - t[k]) > 1.0 or np.linalg.norm(src[k] - g) > 1.0:
            raise ValueError("ambiguous gate")
        gates.append(float(s[i]))
    if np.any(np.diff(gates) <= 0):
        raise ValueError("reversed gates")
    # Retain raw deviations for inspection. Blend back towards our reference at
    # gaps, the start and the finish. Keep a tracking reserve inside the road.
    weight = np.clip(np.minimum(s, s[-1] - s) / 25.0, 0, 1)
    inset = width / 2 + 0.20 + 0.65
    offset = np.clip(lat, -bounds[:, 1] + inset, bounds[:, 0] - inset)
    offset = gaussian_filter1d(np.where(trusted, offset, 0.0) * weight, 8)
    corrected = xy + normal * offset[:, None]
    planned = np.where(trusted, np.interp(along, t, source_speed), planned_speed)
    # Keep both vehicles on the same start and finish procedure.
    planned = weight * planned + (1 - weight) * planned_speed
    _, yaw, curv = geometry(corrected)
    adapted_margin = clearance(bounds, offset, yaw - heading, width=width, length=length)
    if np.min(adapted_margin) < 0.20 or np.max(abs(curv)) > 0.32:
        raise ValueError(f"invalid adapted line {adapted_margin.min()} {abs(curv).max()}")
    stats = dict(
        gates_s_m=gates,
        rotation_rad=float(np.arctan2(r[0, 1], r[0, 0])),
        translation_m=d.tolist(),
        samples=len(s),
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


def fit_reference(s, xy, heading, bounds, matches, corridor, baseline, *, width, length):
    """Fit the public line on the same cross sections as pace, without using holdout scans."""
    from scipy.sparse import diags, eye

    n = len(s)
    if (corridor.shape != (n, 2) or not np.isfinite(corridor).all()
            or not np.array_equal(s, matches[:, 0]) or not np.all(np.diff(s) > 0)):
        raise ValueError("invalid reference cross sections")
    normal = np.c_[-np.sin(heading), np.cos(heading)]
    anchor = np.sum((baseline[:, :2] - xy) * normal, axis=1)
    near = np.minimum(corridor, bounds)
    # Keep the previous 20 cm plus 65 cm tracking allowance where space permits.
    slack = np.minimum(.85, near.sum(axis=1) / 2 - width / 2 - .05)
    left, right = (near - width / 2 - slack[:, None]).T
    end = np.minimum(s, s[-1] - s)
    fixed = (end < 8) | (matches[:, 4] == 0)
    if (slack.min() < .4 or np.any((anchor > left)[fixed]) or np.any((anchor < -right)[fixed])):
        raise ValueError("infeasible reference road or anchor")
    left[fixed], right[fixed] = anchor[fixed], -anchor[fixed]
    weight = np.clip((end - 8) / 17, 0., 1.)
    target = np.clip(matches[:, 2], -right, left) * weight + anchor * (1 - weight)
    # Penalize the second spatial derivative of offset on a 3 m scale.
    # Box constraints apply *after* smoothing too, including at ambiguous hairpins.
    d2 = diags([1., -2., 1.], [0, 1, 2], shape=(n - 2, n))
    H = eye(n) + (3. / np.median(np.diff(s))) ** 4 * (d2.T @ d2)
    offset = box_step(H, -target, left, right, True)
    xy = xy + normal * offset[:, None]
    xy[fixed] = baseline[fixed, :2]
    _, yaw, curvature = geometry(xy)
    margin = clearance(bounds, offset, yaw - heading, width=width, length=length)
    if margin.min() < .4 or np.max(abs(curvature)) > .32:
        raise ValueError("reference alignment outside clearance or curvature limits")
    return xy, np.c_[matches[:, :6], offset, margin]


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


def tracking_buffer(k, speed, *, max_speed):
    """Additional lateral room for one latency horizon and the swept body in a bend."""
    from scipy.ndimage import maximum_filter1d

    if (
        speed.shape != k.shape
        or not np.isfinite(speed).all()
        or not np.isfinite(k).all()
        or np.any((speed < 0) | (speed > max_speed))
    ):
        raise ValueError("invalid speed or curvature for tracking buffer")
    # Allow 0.25 s of travel at 0.025 rad of heading uncertainty, plus
    # the chord sagitta over a half-second preview. Bound the additional shrink.
    return maximum_filter1d(0.00625 * speed + np.minimum(0.22, 0.045 * abs(k) * speed**2), 17)


def racing_line(xy, bounds, *, width, max_speed, rough, reserve=0.0, corridor=None,
                seed=None, tracking_speed=None):
    """Single-pass baseline or successive minimum-curvature steps in the same corridor."""
    from scipy.ndimage import maximum_filter1d

    if not np.isfinite(width) or width <= 0 or not np.isfinite(max_speed) or max_speed <= 0:
        raise ValueError("invalid vehicle width or speed limit")
    if bounds.shape != (len(xy), 2) or not np.isfinite(bounds).all():
        raise ValueError("invalid road bounds")
    if rough.shape != (len(xy),) or rough.dtype != bool:
        raise ValueError("invalid rough road mask")
    ds, h, curvature = geometry(xy)
    if tracking_speed is not None and corridor is None:
        raise ValueError("tracking buffer requires measured road limits")
    normal = np.c_[-np.sin(h), np.cos(h)]
    n = len(xy)
    # Preserve extra room for the four corners and tracking error, especially on the right.
    left = np.minimum(1.25, bounds[:, 0] - width / 2 - 0.75)
    right = np.minimum(0.48, bounds[:, 1] - width / 2 - 0.75)
    if min(left.min(), right.min()) < 0:
        raise ValueError("insufficient road for racing line")
    if reserve:
        # Retain an extra uncertainty buffer on the narrow side.
        right = np.maximum(0.0, right - reserve)
    fixed = (
        (ds < 8) | (ds > ds[-1] - 8) | (maximum_filter1d(rough.astype(float), 49) > 0)
    )
    left[fixed] = right[fixed] = 0
    if corridor is not None:
        # The physical limits can require a displacement even where the
        # original line was fixed. Preserve the start and finish anchors.
        if corridor.shape != (n, 2) or not np.isfinite(corridor).all():
            raise ValueError("invalid racing corridor")
        near = np.minimum(corridor, bounds)
        required = 0.97 if tracking_speed is None else 0.97 + tracking_buffer(curvature, tracking_speed, max_speed=max_speed)
        slack = np.minimum(required, near.sum(axis=1) / 2 - width / 2 - 0.05)
        pinned = (ds < 8) | (ds > ds[-1] - 8)
        slack[pinned] = np.minimum(slack[pinned], near[pinned].min(1) - width / 2)
        if slack.min() < 0.32:
            raise ValueError("intersection too narrow")
        physical = near - width / 2 - slack[:, None]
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


def learned_correction(ref, measured_xy, idx):
    """One spatial Q-filtered PD learning step from a completed nominal trace."""

    ds, h, _ = geometry(ref[:, :2])
    if (len(idx) < 2 or measured_xy.shape != (len(idx), 2)
            or not np.isfinite(idx).all() or not np.isfinite(measured_xy).all()):
        raise ValueError("invalid training trace")
    if idx[0] > 6 or idx[-1] < len(ref) - 4 or np.max(abs(np.diff(idx))) > 3:
        raise ValueError("training needs a complete ordered lap")
    j = np.arange(len(ref))
    angle = np.interp(idx, j, h)
    err = (measured_xy[:, 1] - np.interp(idx, j, ref[:, 1])) * np.cos(angle) - (
        measured_xy[:, 0] - np.interp(idx, j, ref[:, 0])
    ) * np.sin(angle)
    lateral = gaussian_filter1d(np.interp(j, np.maximum.accumulate(idx), err), 3)
    speed = ref[:, 2]
    # Compensate for actuator delay in distance, suppress high spatial frequencies.
    update = -(0.75 * lateral + 1.1 * np.gradient(lateral, ds)) / (9.0 + 0.15 * speed**2)
    ff = np.interp(ds + 0.22 * speed, ds, gaussian_filter1d(update, 2))
    ff *= np.clip((speed - 3.0) / 2.0, 0.0, 1.0)
    return np.c_[ref[:, :4], np.clip(ff, -0.009, 0.009)]


def identify_response(t, xy, angle, v, rate, commanded_curvature, *, period_s, baseline):
    """Fit inverse yaw response and sideslip on the first 60% of a uniform trace.

    The five baseline terms describe understeer, lag, its speed dependence,
    and the constant and quadratic speed coefficients of slip per curvature.
    """
    if (t.ndim != 1 or len(t) < 2 or xy.shape != (len(t), 2)
            or not all(a.shape == t.shape for a in (angle, v, rate, commanded_curvature))
            or not all(np.isfinite(a).all() for a in (t, xy, angle, v, rate, commanded_curvature))
            or not np.isfinite(period_s) or period_s <= 0
            or not np.allclose(np.diff(t), period_s, atol=1e-6, rtol=0)):
        raise ValueError("invalid steering observations")
    if np.shape(baseline) != (5,) or not np.isfinite(baseline).all():
        raise ValueError("invalid response baseline")
    understeer, lag, speed_lag, slip, speed_slip = baseline
    t = t - t[0]
    x, y = xy.T

    def slope(values):
        return np.gradient(gaussian_filter1d(values, 2), period_s)

    speed = np.maximum(v, 2)
    beta = np.arctan2(-slope(x) * np.sin(angle) + slope(y) * np.cos(angle), speed)
    curvature = gaussian_filter1d(rate, 2) / speed
    derivative = slope(curvature)
    active = (v >= 3) & (abs(curvature) * v * v > 1.0)
    # Keep the centered derivative kernel on its own side of the split.
    train = active & (t < t[-1] * 0.60 - 0.5)
    test = active & (t > t[-1] * 0.60 + 0.5)
    if train.sum() <= 500 or test.sum() <= 500:
        raise ValueError("insufficient steering excitation")
    out = dict(train=int(train.sum()), test=int(test.sum()), response=[])
    for label, X, Y in (
        ("inverse_per_m", np.c_[curvature * v * v, derivative, derivative * v], commanded_curvature - curvature),
        ("sideslip_rad", np.c_[curvature, curvature * v * v], beta),
    ):
        coeff, _, rank, _ = np.linalg.lstsq(X[train], Y[train], rcond=None)
        if rank != X.shape[1]:
            raise ValueError("singular response fit")
        out["response"].extend(coeff.tolist())
        old = (
            understeer * v * v * curvature + (lag + speed_lag * v) * (1 + understeer * v * v) * derivative
            if label == "inverse_per_m"
            else (slip + speed_slip * v * v) * curvature
        )
        out[label] = [float(np.sqrt(np.mean((pred[test] - Y[test]) ** 2))) for pred in (old, X @ coeff)]
    # Timed first differences are causal, including at the validation boundary.
    k = rate / speed
    dk = np.zeros_like(k)
    for i in range(1, len(k)):
        delta = max(-0.4, min(0.4, (k[i] - k[i - 1]) / period_s))
        dk[i] = 0.6 * dk[i - 1] + 0.4 * delta
    features = np.c_[k, k * v * v, dk, dk * v, dk * v * v]
    coeff, _, rank, _ = np.linalg.lstsq(features[train], beta[train], rcond=None)
    if rank != features.shape[1]:
        raise ValueError("singular transient slip fit")
    out["transient"] = coeff.tolist()
    out["slip_validation_rad"] = [
        float(np.sqrt(np.mean((prediction[test] - beta[test]) ** 2)))
        for prediction in (features[:, :2] @ out["response"][3:], features @ coeff)
    ]
    return out


def steering_map(v, yaw, commanded_curvature, *, period_s):
    """Steady-turn inverse map over speed and lateral acceleration, fitted on one lap."""
    if (not np.isfinite(period_s) or period_s <= 0 or v.ndim != 1 or len(v) < 2
            or not all(x.shape == v.shape and np.isfinite(x).all()
                       for x in (v, yaw, commanded_curvature))):
        raise ValueError("invalid steering observations")
    k = yaw / np.maximum(v, 1.0)
    keep = (
        (v > 4.0)
        & (abs(yaw) > 0.13)
        & (abs(np.gradient(yaw, period_s)) < 0.10)
        & (abs(np.gradient(v, period_s)) < 1.0)
    )
    if keep.sum() < 100:
        raise ValueError("insufficient steady turns")
    ratio = np.clip(commanded_curvature[keep] / k[keep], 0.80, 1.20)
    table = []
    for speed in (5, 7.5, 10, 12.5, 15):
        for ay in (0, 2, 4, 6):
            weights = np.exp(
                -0.5 * (((v[keep] - speed) / 1.5) ** 2 + ((abs(v[keep] * yaw[keep]) - ay) / 1.5) ** 2)
            )
            table.append(float((np.dot(weights, ratio) + 25) / (weights.sum() + 25)))
    return table
