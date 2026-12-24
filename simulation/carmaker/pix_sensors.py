"""Offline TM99 sensor adapter. No registered downhill points, route, INS poses or vehicle state."""

import hashlib
import struct

import numpy as np
from scipy.spatial import cKDTree

from .pix_cloud import DATA, check, database, digest, layout, save

# Fixed offsets from the beginning of the recording, not a reference station.
OFFSETS = (195, 310, 420, 550, 940, 1250)
WARMUP = 10
SCANS = 220 + WARMUP
UP = {
    "uphill.f32": "b207959be8d2e9abc73080533a9f7492bfb6c570d950f6b30bd1adfcea93b65e",
    "uphill-scans.npy": "6d0e698023095f2f2161e8db1c1342c0c8910380a6c75e8a3fd368ac5c30acb3",
    "uphill-poses.npz": "3dd9fd20ae19a9c9a245836a9a3eb5dafe2a8b230ce2307fa3d79effea882295",
}


def enu():
    import pyproj
    import yaml

    cfg = yaml.safe_load((DATA / "map/TM99_uphill/map_origin.yaml").read_text())["origin"]
    return pyproj.Transformer.from_pipeline(
        "+proj=pipeline +step +proj=cart +ellps=WGS84 +step +proj=topocentric +ellps=WGS84 "
        "+lat_0={latitude} +lon_0={longitude} +h_0={altitude}".format(**cfg)
    )


def bootstrap(gps, velocity, imu, end):
    """Bring asynchronous fixes to the end of the very first scan using only past gyro."""

    def latest(a):
        return asof([[t, arr, t, *z] for t, arr, *z in a], [end], 0.8)[0]

    ts, x, y, h = latest(gps)
    tv, speed, yaw = latest(velocity)
    stamps = np.arange(min(ts, tv), end, 0.01)
    rates = asof(imu, stamps, 0.08)[:, 0]
    angles = np.cumsum(rates * np.diff(np.r_[stamps, end]))
    start = np.searchsorted(stamps, tv)
    angles = np.r_[0.0, angles]
    angles += yaw - angles[start]
    dt = np.diff(np.r_[stamps, end]) * (stamps >= ts)
    x += speed * np.sum(np.cos(angles[:-1]) * dt)
    y += speed * np.sum(np.sin(angles[:-1]) * dt)
    return [x, y, h], angles[-1], speed


def extract(db, root, w, offset):
    # An 200 ms offline arrival budget after the end of the scan. No interpolation from future samples.
    epoch = db.execute("select min(timestamp) from messages").fetchone()[0]
    start = epoch + (offset - 1) * 10**9
    tr = enu()
    topics = dict(db.execute("select name,id from topics"))
    sha = hashlib.sha256()

    def read(name, before=0):
        for arrival, data in db.execute(
            "select timestamp,data from messages where timestamp between ? and ? and topic_id=? order by timestamp,id",
            (start - before * 10**9, start + 24 * 10**9, topics[name]),
        ):
            sha.update(struct.pack("<q", arrival))
            sha.update(data)
            sec, ns = struct.unpack_from("<iI", data, 4)
            yield sec + ns * 1e-9, arrival * 1e-9, data

    imu, gps, velocity = [], [], []
    for t, a, d in read("/pp7/rawimu", 1):
        check(len(d) == 316 and d[16:20] == b"imu\0", "IMU layout")
        imu.append([t, a, struct.unpack_from("<d", d, 140)[0]])
    for t, a, d in read("/pp7/fix", 1):
        check(len(d) == 128 and d[16:20] == b"imu\0", "NavSatFix layout")
        lat, lon, h = struct.unpack_from("<ddd", d, 28)
        if d[20] != 255 and np.isfinite([lat, lon, h]).all():
            gps.append([t, a, *tr.transform(lon, lat, h)])
    for t, a, d in read("/pp7/bestvel", 1):
        if b"SOL_COMPUTED" in d:
            speed, course = struct.unpack_from("<dd", d, len(d) - 24)
            velocity.append([t, a, speed, np.deg2rad(90 - course)])
    scans = []
    for t, a, d in read("/lidar_points_compressed"):
        _, n, raw = layout(d)
        times = np.ndarray((n,), "<d", raw, 18, (26,))
        end = float(times.max())
        check(
            t - 0.001 <= times.min() <= end <= t + 0.115 and a <= end + 0.20,
            "scan timing",
        )
        xyz = np.ndarray((n, 3), "<f", raw, 0, (26, 4))
        r2 = np.einsum("ij,ij->i", xyz, xyz)
        k = np.flatnonzero((r2 > 2.5**2) & (r2 < 40**2))[::3]
        # Same fixed primary mount convention as the original uphill projection,
        # expressed with the positive x-axis along forward travel.
        x, y, z = xyz[k].T
        points = np.c_[y, -x + 0.175, z + 0.13, times[k] - end].astype("<f4")
        np.save(root / f"scan{w}_{len(scans)}.npy", points)
        scans.append(end)
        if len(scans) == SCANS:
            break
    check(
        len(scans) == SCANS and np.max(abs(np.diff(scans) - 0.1)) < 0.015,
        "incomplete scan window",
    )
    # Align velocity updates to the completion of each real scan.
    grid = (np.asarray(scans)[:, None] + np.arange(5) * 0.02).ravel()
    rate = asof(imu, grid, 0.08)[:, 0]
    first, yaw, v = bootstrap(gps, velocity, imu, grid[0])
    check(2 < v < 35 and abs(yaw) <= 5, "no moving GNSS initialization")
    fix = asof(gps, grid, 0.32, once=True)
    # GNSS is not made available to NDT after initialization.
    np.save(root.parent / f"fix{w}.npy", fix[:, :2])
    np.save(root.parent / f"clock{w}.npy", grid)
    np.save(root / f"gyro{w}.npy", rate)
    return dict(
        window=w,
        start=offset,
        initial=[*first, yaw, v],
        samples=[len(imu), len(gps)],
        sha256=sha.hexdigest(),
    )


def asof(samples, times, age, once=False):
    a = np.asarray(samples)
    check(len(a) > 0 and np.isfinite(a).all(), "missing sensor")
    out = np.full((len(times), a.shape[1] - 2), np.nan)
    last = -np.inf
    for i, now in enumerate(times):
        good = (
            (a[:, 0] <= now) & (now - a[:, 0] <= age) & (a[:, 1] <= now + 0.20) & (a[:, 0] > last)
        )
        ids = np.flatnonzero(good)
        if len(ids):
            j = ids[np.argmax(a[ids, 0])]
            out[i] = a[j, 2:]
            if once:
                last = a[j, 0]
    check(once or np.isfinite(out).all(), "no fresh sample")
    return out


def prepare(out, offsets=OFFSETS):
    source = out.parent / "rebuild-20261219"
    root = out / "lidar"
    root.mkdir()
    with database("downhill") as db:
        rows = []
        for w, offset in enumerate(offsets):
            row = extract(db, root, w, offset)
            rows.append(row)
            print("sensors", row, flush=True)
    # This is the original uphill-only projection before two-traversal calibration.
    for name, expected in UP.items():
        check(digest(source / name) == expected, "changed uphill asset " + name)
    f = np.load(source / "uphill-scans.npy")
    poses = np.load(source / "uphill-poses.npz")
    p = poses["pos"][np.searchsorted(poses["time"], f[:, 0]).clip(0, len(poses["time"]) - 1)]
    pc = np.memmap(source / "uphill.f32", "f4", mode="r").reshape(-1, 4)
    for row in rows:
        origin = row["initial"][:3]
        indices = np.flatnonzero(np.linalg.norm(p - origin, axis=1) < 355)
        check(len(indices) > 0, "no uphill map near GNSS fix")
        tile = np.vstack([pc[int(f[j, 2]) : int(f[j, 2] + f[j, 3]) : 24, :3] for j in indices])
        np.save(root / ("map%d.npy" % row["window"]), tile)
    save(root / "windows.json", rows)


def speed_step(current, previous, dyaw, v):
    """Estimate forward motion from consecutive scans using point-to-plane ICP."""
    tree = cKDTree(previous)
    q = current[::9]
    c, s = np.cos(dyaw), np.sin(dyaw)
    q = q @ np.array([[c, s, 0], [-s, c, 0], [0, 0, 1]])
    direction = np.array([np.cos(dyaw / 2), np.sin(dyaw / 2), 0])
    delta = 0.1 * v * direction
    # Fit a 3D displacement with orientation constrained by the gyro.
    for _ in range(3):
        u = q + delta
        d, idx = tree.query(u, k=6)
        keep = (d[:, -1] < 1.0) & (d[:, 0] < 0.6)
        check(keep.sum() > 60, "insufficient scan overlap")
        points = previous[idx[keep]]
        mean = points.mean(axis=1)
        z = points - mean[:, None, :]
        normal = np.linalg.eigh(z.transpose(0, 2, 1) @ z)[1][:, :, 0]
        b = np.sum((mean - u[keep]) * normal, axis=1)
        weights = np.minimum(1, 0.05 / (1.0e-8 + abs(b)))
        delta += np.linalg.solve(
            (normal.T * weights) @ normal + np.eye(3) * 2, normal.T @ (b * weights)
        )
    return float(np.clip(delta @ direction * 10, v - 0.65, v + 0.65))


def scan(root, w, i, v, rate):
    a = np.load(root / f"scan{w}_{i}.npy")
    x, y, z, t = a.T
    c, s = np.cos(t * rate), np.sin(t * rate)
    return np.c_[c * x - s * y + v * t, s * x + c * y, z]


def packets(root):
    """The ONLY input to a fusion worker: v, gyro, NDT xy/yaw, GNSS xy, availability flags."""
    a = np.load(root / "packets.npy", allow_pickle=False)
    check(
        a.ndim == 3
        and len(a) > 0
        and a.shape[1:] == (1100, 9)
        and a.dtype == np.float64
        and np.isfinite(a).all()
        and np.isin(a[:, :, 7:], [0, 1]).all()
        and (a[:, 0, 7] == 1).all()
        and (a[:, :, 2:5][a[:, :, 7] == 0] == 0).all()
        and (a[:, :, 5:7][a[:, :, 8] == 0] == 0).all(),
        "invalid or unmasked sensor input",
    )
    return a


# First three seconds are for settling. Position outages cover [3,19) or [7,15).
# Protection checks concern position sources. Scan-relative velocity remains available.
CASES = (
    "clear",
    "stock",
    "dense",
    "long",
    "drift",
    "sparse",
    "sparse_clear",
    "bias_10",
    "bias_-10",
    "bias_25",
    "bias_-25",
    "bias_45",
    "ramp_25",
    "ramp_-25",
    "gnss_jump",
    "gnss_drift",
    "gnss_return_jump",
    "ndt_gap",
    "wrong_road",
    "stale",
    "reordered",
    "dual",
    "clock_jump",
    "spike",
)
EXIT = {"bias_25", "bias_-25", "bias_45", "wrong_road", "stale", "dual", "clock_jump"}


def fault(x, name):
    check(name in CASES, "unplanned condition")
    a = x.copy()
    t = np.arange(len(x)) / 50.0
    outage = (t >= 3) & (t < 19)
    if name in ("stock", "dense"):
        outage = (t >= 7) & (t < 15)
    if name in ("clear", "gnss_jump", "gnss_drift", "sparse_clear", "ndt_gap"):
        outage[:] = False
    a[outage, 8] = 0
    if name == "drift":
        a[:, 0] *= 1.004
        a[:, 1] += 0.004 * (0.45 + 0.35 * np.sin(0.37 * t))
    if name.startswith(("bias_", "ramp_")) or name in ("spike", "wrong_road"):
        amount = {"spike": 0.45, "wrong_road": 5.0}.get(name)
        if amount is None:
            amount = int(name.split("_")[-1]) * 0.01
        amount = amount * ((t >= 6) & outage)
        if name.startswith("ramp_"):
            amount *= np.clip((t - 6) / 4, 0, 1)
        if name == "spike":
            amount *= t < 6.1
        # Fault direction depends on the actual NDT observation, never a reference heading.
        a[:, 2] -= np.sin(a[:, 4]) * amount
        a[:, 3] += np.cos(a[:, 4]) * amount
    if name == "gnss_jump":
        a[:, 5] += 3 * ((t >= 6) & (t < 9))
    if name == "gnss_return_jump":
        a[:, 5] -= 3 * ((t >= 19) & (t < 20))
    if name == "gnss_drift":
        a[:, 6] += np.clip((t - 6) / 4, 0, 1) * 1.5
    if name in ("dual", "ndt_gap"):
        a[(t >= 6) & (t < 9), 7] = 0
    stamp = np.arange(len(x))
    damaged = (t >= 6) & (t < 9)
    if name == "stale":
        stamp[damaged] -= 20
    if name == "clock_jump":
        stamp[damaged] += 50
    if name == "reordered":
        stamp[damaged & (stamp % 10 == 0)] -= 5
    rejected = 0
    last = -1
    for j in np.flatnonzero(a[:, 7]):
        if stamp[j] <= last or stamp[j] > j or j - stamp[j] > 8:
            a[j, 7] = 0
            rejected += 1
        else:
            last = stamp[j]
    a[a[:, 7] == 0, 2:5] = 0
    a[a[:, 8] == 0, 5:7] = 0
    return a, outage, rejected


def load_scans(out, mode):
    from json import loads

    records = [loads(line) for line in (out / (mode + ".jsonl")).read_text().splitlines()]
    check(len(records) == len(OFFSETS) * SCANS, "incomplete scan stream " + mode)
    streams = []
    stats = []
    for w in range(len(OFFSETS)):
        rows = records[w * SCANS : (w + 1) * SCANS]
        start = WARMUP * 5
        stream = np.zeros((1100, 9))
        stream[:, 1] = np.load(out / "lidar" / f"gyro{w}.npy")[start:]
        fix = np.load(out / f"fix{w}.npy")[start:]
        stream[:, 5:7] = np.nan_to_num(fix)
        stream[:, 8] = np.isfinite(fix).all(axis=1)
        for i, r in enumerate(rows):
            check(
                (r["window"], r["frame"]) == (w, i) and r["size"] == (3 if mode == "coarse" else 1),
                "wrong scan",
            )
            if i < WARMUP:
                continue
            k = (i - WARMUP) * 5
            stream[k : k + 5, 0] = r["speed"]
            if r["pose"] is not None:
                stream[k, 2:5] = r["pose"][:3]
                stream[k, 7] = 1
        streams.append(stream)
        stats.append(
            dict(
                window=w,
                accepted=int(stream[:, 7].sum()),
                gnss=int(stream[:, 8].sum()),
                first=next((r["frame"] for r in rows if r["pose"] is not None), None),
                match_ms_p95=float(np.percentile([r["elapsed"] * 1000 for r in rows], 95)),
            )
        )
    return streams, stats


def assemble(out):
    modes = {m: load_scans(out, m) for m in ("ndt", "coarse", "sparse")}
    inputs = []
    plan = []
    for w, offset in enumerate(OFFSETS):
        for name in CASES:
            mode = "coarse" if name == "stock" else "sparse" if name.startswith("sparse") else "ndt"
            x, loss, rejected = fault(modes[mode][0][w], name)
            ok = bool(x[0, 7])
            paired = name in CASES[:5] or (CASES.index(name) - 5) % len(OFFSETS) == w
            plan.append(
                dict(
                    window=w,
                    offset=offset,
                    name=name,
                    ndt=mode,
                    expected="stop" if name in EXIT else "continue",
                    paired=paired,
                    rejected=rejected,
                    batch=len(inputs) if ok else None,
                    outage=np.flatnonzero(loss)[[0, -1]].tolist() if loss.any() else [],
                )
            )
            if ok:
                inputs.append(x)
    save(
        out / "schedule.json",
        dict(cases=plan, scans={k: s for k, (_, s) in modes.items()}),
    )
    np.save(out / "packets.npy", np.stack(inputs))
    all_packets = packets(out)
    np.save(
        out / "paired.npy",
        all_packets[[r["batch"] for r in plan if r["paired"] and r["batch"] is not None]],
    )


def receiver_mount(archive):
    """Estimate only the antenna-to-INS displacement on the uphill acquisition.
    A held-out block measures dispersion. No downhill reference is read here.
    """
    path = archive / "rebuild-20261219/uphill-poses.npz"
    check(digest(path) == UP[path.name], "wrong mount calibration source")
    u = np.load(path)
    t = u["time"]
    fixed = u["fixed"]
    tf = u["transforms"][:, 4:].reshape(-1, 3, 3)
    # Original primary mount has forward along +sensor Y, cf. scan conversion.
    yaw = np.arctan2(tf[:, 1, 1], tf[:, 0, 1])
    raw = u["raw"]
    tr = enu()
    sha = hashlib.sha256()
    fixes = {}
    with database("uphill") as db:
        (topic,) = db.execute("select id from topics where name='/pp7/fix'").fetchone()
        for (d,) in db.execute("select data from messages not indexed where topic_id=?", (topic,)):
            check(len(d) == 128 and d[16:20] == b"imu\0", "unexpected GNSS layout")
            sha.update(d)
            sec, ns = struct.unpack_from("<iI", d, 4)
            lat, lon, h = struct.unpack_from("<ddd", d, 28)
            if d[20] != 255:
                fixes.setdefault(sec + ns * 1e-9, tr.transform(lon, lat, h))
    samples = []
    for stamp, xyz in fixes.items():
        j = np.searchsorted(t, stamp)
        if j == len(t) or not fixed[j] or abs(t[j] - stamp) > 1.0e-5:
            continue
        dx, dy, dz = xyz - raw[j]
        c, s = np.cos(yaw[j]), np.sin(yaw[j])
        samples.append([(stamp - t[0]) // 60, dx * c + dy * s, dy * c - dx * s, dz])
    x = np.asarray(samples)
    check(len(x) > 1000 and np.isfinite(x).all(), "too few simultaneous uphill receiver fixes")
    keep = x[:, 0] % 2 == 0
    arm = np.median(x[keep, 1:3], axis=0)
    validation = x[~keep, 1:3] - arm
    check(len(validation) > 300, "too few validation fixes")
    return dict(
        source="uphill",
        input_sha256=sha.hexdigest(),
        train=int(keep.sum()),
        validation=len(validation),
        displacement_m=arm.tolist(),
        validation_p95_m=float(np.percentile(np.linalg.norm(validation, axis=1), 95)),
        held_median_m=np.median(x[~keep, 1:3], axis=0).tolist(),
    )


def translate_fix(stream, arm):
    """Mount sensitivity run. Use only accepted matched yaw up to this tick and gyro since then."""
    a = stream.copy()
    check(a[0, 7] and len(arm) == 2 and np.isfinite(arm).all(), "missing heading or offset")
    yaw = a[0, 4]
    for p in a:
        yaw = p[4] if p[7] else yaw + 0.02 * p[1]
        if p[8]:
            c, s = np.cos(yaw), np.sin(yaw)
            p[5:7] -= np.array([c * arm[0] - s * arm[1], s * arm[0] + c * arm[1]])
    return a


def receiver_epochs(db, grid, fixes):
    """Cross-check raw fix epochs against BESTPOS using the replay's 200 ms arrival budget."""
    from .pix_cloud import msg_string
    from .pix_gnss import quality

    topics = dict(db.execute("select name,id from topics"))
    nav, best = (topics[name] for name in ("/pp7/fix", "/pp7/bestpos"))
    tr = enu()
    raw, statuses = [], {}
    for topic, received, d in db.execute(
        "select topic_id,timestamp,data from messages where timestamp between ? and ? "
        "and topic_id in (?,?) order by timestamp,id",
        (int((grid[0] - 1) * 1e9), int((grid[-1] + 1) * 1e9), nav, best),
    ):
        sec, ns = struct.unpack_from("<iI", d, 4)
        epoch = sec * 10**9 + ns
        if topic == nav:
            lat, lon, h = struct.unpack_from("<ddd", d, 28)
            if d[20] != 255 and np.isfinite([lat, lon, h]).all():
                raw.append([sec + ns * 1e-9, received * 1e-9, sec, ns, *tr.transform(lon,lat,h)[:2]])
        else:
            name, j = quality(d)
            datum, j = msg_string(d, 4 + ((j - 4 + 7) // 8) * 8 + 28)
            check(datum == "WGS84", "unexpected receiver datum")
            _, j = msg_string(d, j + 12)
            tracked, used = struct.unpack_from("<BB", d, j + 8)
            valid = name in ("NARROW_INT", "INS_RTKFIXED") and min(tracked, used) > 0
            statuses.setdefault(epoch, []).append((received * 1e-9, valid))
    obs = asof(raw, grid, 0.32, once=True)
    check(np.allclose(obs[:, 2:], fixes, rtol=0, atol=1e-6, equal_nan=True), "fix epoch mismatch")
    ages = np.full(len(grid), np.nan)
    for j in np.flatnonzero(np.isfinite(fixes[:, 0])):
        sec, ns = map(int, obs[j, :2])
        votes = [v for arrival, v in statuses.get(sec * 10**9 + ns, []) if arrival <= grid[j] + .20]
        age = grid[j] - (sec + ns * 1e-9)
        if votes and all(votes) and 0 <= age <= .16:
            ages[j] = age
    return ages[WARMUP * 5:]


def register_cloud(tree, points, center, rotation, iterations):
    """Robust point-to-plane ICP. Reject underconstrained or implausibly large corrections."""
    from scipy.spatial.transform import Rotation

    original, initial = center.copy(), rotation
    ok = False
    for _ in range(iterations):
        moved = rotation.apply(points)
        query = moved + center
        distance, idx = tree.query(query, k=9, distance_upper_bound=.8)
        keep = distance[:, -1] < .8
        if keep.sum() < max(140, len(points) * .4):
            return original, initial, False
        neighbors = tree.data[idx[keep]]
        mean = neighbors.mean(axis=1)
        delta = neighbors - mean[:, None]
        eig, axes = np.linalg.eigh(delta.transpose(0, 2, 1) @ delta)
        normal = axes[:, :, 0]
        jac = np.c_[normal, np.cross(moved[keep], normal)]
        b = np.sum(normal * (mean - query[keep]), axis=1)
        planar = np.clip(1 - eig[:, 0] / (eig[:, 1] + 1e-8), 0, 1)
        weights = planar**2 * np.minimum(1., .09 / (abs(b) + 1e-8))
        info = jac.T * weights
        q = info @ jac
        change = np.linalg.solve(q + np.diag([3, 3, 3, 15, 15, 15]), info @ b)
        center = center + change[:3]
        rotation = Rotation.from_rotvec(change[3:]) * rotation
        ok = (np.median(abs(b)) < .085 and np.linalg.norm(center - original) < .65
              and (initial.inv() * rotation).magnitude() < .14
              and np.linalg.eigvalsh(q[:3, :3])[0] > 4)
    return (center, rotation, True) if ok else (original, initial, False)


def course_angle(archive):
    """Direction of motion relative to sensor yaw on the uphill run.

    Fit velocity cross-track = beta * forward speed + arm * yaw rate.
    The second term separates cornering at an offset sensor from a fixed
    yaw correction. Fit only on fixed even-minute pairs. Hold out odd minutes.
    """
    path = archive / "rebuild-20261219/uphill-poses.npz"
    check(digest(path) == UP[path.name], "wrong motion calibration source")
    with np.load(path) as u:
        t, xy, fixed = u["time"], u["raw"][:, :2], u["fixed"]
        rotation = u["transforms"][:, 4:].reshape(-1, 3, 3)
    yaw = np.unwrap(np.arctan2(rotation[:, 1, 1], rotation[:, 0, 1]))
    span = 30
    h = .5 * (yaw[span:] + yaw[:-span])
    dt = t[span:] - t[:-span]
    check(np.all(dt > 0), "nonmonotonic motion calibration")
    x, y = ((xy[span:] - xy[:-span]) / dt[:, None]).T
    speed = x * np.cos(h) + y * np.sin(h)
    cross = y * np.cos(h) - x * np.sin(h)
    rate = (yaw[span:] - yaw[:-span]) / dt
    blocks = (t - t[0]) // 60
    keep = (
        fixed[span:] & fixed[:-span] & (blocks[span:] == blocks[:-span]) &
        (speed > 3) & (speed < 15) & (abs(dt - .3) < .02) & (abs(rate) < 1)
    )
    fit = keep & (blocks[:-span] % 2 == 0)
    hold = keep & ~fit
    check(min(fit.sum(), hold.sum()) > 300, "insufficient fixed uphill motion")
    design = np.c_[speed, rate]
    model = np.linalg.lstsq(design[fit], cross[fit], rcond=None)[0]
    for _ in range(4):
        weights = np.minimum(1., .04 / np.maximum(abs(design @ model - cross), 1.e-8))[fit]
        model = np.linalg.lstsq(design[fit] * weights[:, None], cross[fit] * weights, rcond=None)[0]
    error = (cross - design @ model)[hold]
    return dict(
        source=UP[path.name], angle_rad=float(np.arctan(model[0])), arm_m=float(model[1]),
        fit=int(fit.sum()), held=int(hold.sum()),
        held_p95_mps=float(np.percentile(abs(error), 95)),
        baseline_p95_mps=float(np.percentile(abs(cross[hold]), 95)),
    )


def start_search(tree, points, origin):
    """Bounded search around the receiver sample. Require two convergent initializations."""
    from scipy.spatial.transform import Rotation

    if len(points) < 140:
        return None
    x, y, z, heading = origin
    trials = []
    for theta in (0., -.08, .08):
        for pitch in (0., -.08, .08):
            rotation = Rotation.from_euler("xyz", [0., pitch, heading + theta])
            moved = rotation.apply(points[::4])
            for lateral in (0., -.6, .6, -1.2, 1.2):
                for dz in (0., -.45, .45):
                    center = np.array([x, y, z]) + np.r_[rotate_xy(0., lateral, heading), dz]
                    distance = tree.query(moved + center, distance_upper_bound=.7)[0]
                    trials.append((np.minimum(distance, .7).mean(), center, rotation))
    accepted = []
    for _, center, rotation in sorted(trials, key=lambda entry: entry[0])[:12]:
        c, r, ok = register_cloud(tree, points, center, rotation, 12)
        if not ok:
            continue
        cost = np.median(tree.query(r.apply(points) + c, distance_upper_bound=.5)[0])
        if cost < .22:
            accepted.append((cost, c, r))
    if len(accepted) < 2:
        return None
    accepted.sort(key=lambda entry: entry[0])
    cost, c, r = accepted[0]
    agree = 0
    for other, a, b in accepted[1:]:
        if np.linalg.norm(c - a) < .12 and (r.inv() * b).magnitude() < .025:
            agree += 1
        elif other <= cost + .03:
            return None
    return (c, r) if agree else None


def align_scans(root, window, rows, mode, tree):
    """Independent uphill tile, downhill scans and past inertial and scan motion only."""
    import json
    from scipy.spatial.transform import Rotation

    initial = json.loads((root / "windows.json").read_text())[window]["initial"]
    v0 = initial[4]
    # One second of initialization is outside the scored window. If NDT
    # never acquired a pose, retry from the *first* raw scan and its
    # receiver sample. A failed search supplies no position.
    retry = not any(r["pose"] is not None for r in rows[:WARMUP])
    gyro = np.load(root / f"gyro{window}.npy")
    fits = np.zeros((SCANS - WARMUP, 7))
    center = rotation = None
    for j, row in enumerate(rows):
        check((row["window"], row["frame"]) == (window, j), "unordered NDT stream")
        rate = gyro[max(0, j * 5 - 4):j * 5 + 1].mean()
        v = rows[j - 1]["speed"] if j else v0
        pts = scan(root, window, j, v, rate)
        if mode == "sparse" and 40 <= j < 200:
            pts = pts[np.linalg.norm(pts, axis=1) < 18][::3]
        r2 = np.sum(pts**2, axis=1)
        pts = pts[(r2 > 9.) & (r2 < 900.)]
        pts = pts[np.linspace(0, len(pts) - 1, min(950, len(pts)), dtype=int)].astype(float)
        if center is None:
            if row["pose"] is not None:
                x, y, yaw, z = row["pose"]
            elif j == 0 and retry:
                seed = start_search(tree, pts, initial[:4])
                if seed is None:
                    continue
                (x, y, z), attitude = seed
                yaw = attitude.as_euler("xyz")[2]
            else:
                continue
            center = np.array([x, y, z], dtype=float)
            rotation = Rotation.from_euler("xyz", [0., 0., yaw])
        else:
            # The second fit must remain independent of a later NDT jump.
            center += rotation.apply([v * .1, .005 * v * rate, 0.])
            rotation = rotation * Rotation.from_rotvec([0., 0., .1 * rate])
        center, rotation, ok = register_cloud(tree, pts, center, rotation, 6 if j < WARMUP else 4)
        if j >= WARMUP:
            fits[j - WARMUP] = [*center, *rotation.as_euler("xyz"), int(ok)]
    return fits


def rotate_xy(x, y, heading):
    import math

    c, s = math.cos(heading), math.sin(heading)
    return np.array([x * c - y * s, x * s + y * c])


def verify_matches(stream, fits, name):
    """Check agreement before fusion. Two consecutive faults require two fresh confirmations."""
    repaired = stream.copy()
    for j, fit in enumerate(fits):
        if fit[-1] and not repaired[j * 5, 7]:
            repaired[j * 5, 2:5] = fit[[0, 1, 5]]
            repaired[j * 5, 7] = 1
    x, _, _ = fault(repaired, name)
    residuals = []
    failures = 0
    confirmation = -10
    for k in np.flatnonzero(x[:, 7]):
        fit = fits[k // 5]
        if not fit[-1]:
            if failures >= 2:
                x[k, 7] = 0
                x[k, 2:5] = 0
            continue
        dy = rotate_xy(*(x[k, 2:4] - fit[:2]), -fit[5])[1]
        mismatch = len(residuals) >= 4 and abs(dy) > .125 and abs(dy - np.median(residuals[-5:])) > .17
        if mismatch:
            confirmation = -10
            failures += 1
        elif failures >= 2 and k - confirmation != 5:
            confirmation = k
        else:
            failures = 0
        if failures:
            x[k, 7] = 0
            x[k, 2:5] = 0
            continue
        residuals.append(dy)
        x[k, 2:5] = fit[[0, 1, 5]]
    return x


def receiver_alignment(stream, ages, arm):
    """Estimate the reference offset causally. Never interpolate through an outage."""
    check(stream[0, 7] == 1 and len(ages) == len(stream), "no alignment bootstrap")
    x = stream.copy()
    offsets = np.zeros((len(x), 2))
    samples = []
    position = None
    for j, row in enumerate(x):
        speed, rate, _, _, yaw, _, _, laser, fix = row
        if position is not None:
            position += rotate_xy(.02 * speed, 0., heading + .01 * rate)
            heading += .02 * rate
        if laser:
            position = row[2:4].copy()
            heading, last = yaw, j
        if j:
            offsets[j] = offsets[j - 1]
        if not fix:
            continue
        age = ages[j]
        if not np.isfinite(age) or not 0 <= age <= .16:
            row[5:7] = 0
            row[8] = 0
            continue
        row[5:7] += rotate_xy(speed * age, 0., heading - .5 * rate * age)
        row[5:7] -= rotate_xy(*arm, heading - rate * age)
        if j - last <= 5:
            sample = rotate_xy(*(row[5:7] - position), -heading)
            if j < 150 and np.linalg.norm(sample) < 1.25:
                samples.append(sample)
                if len(samples) >= 2:
                    offsets[j] = np.median(samples, axis=0)
            elif j >= 150 and np.linalg.norm(sample - offsets[j]) < .19:
                samples.append(sample)
                error = np.median(samples[-5:], axis=0) - offsets[j]
                offsets[j] += .4 * np.clip(error, -.055, .055)
        row[5:7] -= rotate_xy(*offsets[j], heading)
    return x, offsets
