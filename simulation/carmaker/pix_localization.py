"""NDT and fusion replay on sealed TM99 assets. ROS runs only inside the isolation harness."""

import json
import tempfile
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree

from . import pix, pix_course, pix_fusion, pix_performance
from . import pix_sensors as sensors
from .pix_cloud import check, digest, save

# Alternate unseen test sections with development sections. Metres on the frozen course.
WINDOWS = (1500, 3100, 4300, 5500, 7100, 9400)


def prepare(out, complete=False):
    base = out.parent / pix_performance.TRACK
    _, plan = pix_performance.baseline(base)
    folder = out.parent / plan["reconstruction"]
    src = base / plan["reconstruction"]
    pcd = src / "localization/pointcloud_map.pcd"
    meta = {
        p: digest(folder / p)
        for p in ("downhill.f32", "downhill-scans.npy", "downhill-poses.npz", "alignment.npz")
    }
    route = pix_course.inputs()[0]
    r, _ = pix_fusion.reference()
    f, points, pos, _, offset = pix_fusion.registered(folder, "downhill", r)
    idx = cKDTree(route[:, 1:4]).query(pos)[1]
    s = route[idx, 0]
    with pcd.open("rb") as reader:
        header = [reader.readline(120) for _ in range(11)]
        check(
            header[-1] == b"DATA binary\n" and header[2] == b"FIELDS x y z intensity\n",
            "PCD schema",
        )
        cloud = np.memmap(pcd, dtype="<f4", mode="r", offset=reader.tell()).reshape(-1, 4)
    lidar = out / "lidar"
    lidar.mkdir()
    windows = []
    rows = []
    sections = list(range(180, 10800, 360)) if complete else WINDOWS
    for w, station in enumerate(sections):
        group = np.flatnonzero((f[:, 4] == 1) & (s >= station - 180) & (s < station + 180))
        check(len(group) >= (1 if complete else 10), "too few held-out scans")
        center = np.mean(pos[group, :2], axis=0)
        # Load the same local map throughout a window. No test observations or
        # held-out boundaries enter the map. Clip by a square covering all scans.
        bounds = np.max(abs(pos[group, :2] - center), axis=0) + 95
        keep = (abs(cloud[:, 0] - center[0]) < bounds[0]) & (
            abs(cloud[:, 1] - center[1]) < bounds[1]
        )
        np.save(lidar / f"map{w}.npy", cloud[keep, :3])
        scans = []
        for j in group:
            lo, n = f[j, 2:4].astype(int)
            v = points[lo : lo + n, :3] + offset[j] - pos[j]
            yaw = route[idx[j], 4]
            c, b = np.cos(yaw), np.sin(yaw)
            v = v @ np.array([[c, -b, 0], [b, c, 0], [0, 0, 1.0]])
            v = v[np.all((v > [-60, -60, -30]) & (v < [60, 60, 50]), axis=1)]
            np.save(lidar / f"frame{j}.npy", v.astype("<f4"))
            rows.append(dict(window=w, frame=int(j), station=float(s[j]), pose=[*pos[j], yaw]))
            scans.append(dict(frame=int(j), prior=component_prior(j, pos[j], yaw)))
        windows.append(dict(window=w, scans=scans, sizes=[1] if complete else [3, 1]))
    save(lidar / "windows.json", windows)
    if complete:
        check(len(rows) == 935, "incomplete map sweep")
    save(
        out / "inputs.json",
        dict(
            map_sha256=digest(pcd), inputs=meta, frames=rows, sections=sections, complete=complete
        ),
    )


def component_prior(frame, position, yaw):
    """Fixed perturbations for the registered-scan benchmark only. Not live localization."""
    dx, dy, da = np.random.default_rng([452, int(frame)]).normal(0, [0.14, 0.14, 0.012])
    return [position[0] + dx, position[1] + dy, position[2], yaw + da]


def voxel(xyz, size, seed):
    """Centroids of occupied cells, then a reproducible subset shared by all estimators."""
    k = np.floor(xyz / size).astype(np.int64)
    index = (k[:, 0] * 2048 + k[:, 1]) * 2048 + k[:, 2]
    _, inv, n = np.unique(index, return_inverse=True, return_counts=True)
    m = np.column_stack([np.bincount(inv.ravel(), weights=x) / n for x in xyz.T])
    if len(m) > 1500:
        m = m[np.random.default_rng(seed).choice(len(m), 1500, replace=False)]
    return m.astype("<f4")


# Component measurements on the same frozen sections, independent of the raw sensor study.
SCENARIOS = (
    ("stock", 3, 8, 1),
    ("dense", 1, 8, 1),
    ("clear", 1, 0, 1),
    ("long", 1, 16, 1),
    ("drift", 1, 16, 4),
)
SOURCE = "performance-series-yayxowxa"
SUMMARY = "a06cc54de11016fd550d5f212cc24cd857a7fa37e0989da5233bf76fcd475055"


def residuals(out):
    frames = json.loads((out / "inputs.json").read_text())["frames"]
    full = json.loads((out / "inputs.json").read_text()).get("complete", False)
    expected = {
        (frame["frame"], size): frame for frame in frames for size in ((1,) if full else (1, 3))
    }
    errors = []
    for line in (out / "ndt.jsonl").read_text().splitlines():
        run = json.loads(line)
        frame = expected.pop((run["frame"], run["size"]))
        check(run["window"] == frame["window"], "wrong scan window")
        x, y, _, yaw = frame["pose"]
        if run["pose"] is None:
            raise ValueError(f"NDT rejected input frame {run['frame']}, keep the failed comparison")
        dx, dy, da = np.asarray(run["pose"]) - [x, y, yaw]
        c, b = np.cos(yaw), np.sin(yaw)
        errors.append(
            [
                frame["window"],
                run["size"],
                frame["station"],
                dx * c + dy * b,
                dy * c - dx * b,
                np.arctan2(np.sin(da), np.cos(da)),
                run["elapsed"],
            ]
        )
    check(not expected and np.isfinite(errors).all(), "missing or non-finite NDT results")
    return np.array(errors)


STRESS_WINDOWS = (650, 2450, 6700)
STRESS_SCENARIOS = tuple((f"bias_{cm}", 1, 16, 1) for cm in (0, 10, 25, 45))
CHECK_WINDOWS = (1950, 4960, 8910)
CHECK_SCENARIOS = tuple((tag, 1, 16, 1) for tag in ("late_0", "late_-10", "late_-25", "ramp_25"))
AUDIT_WINDOWS = (
    1000,
    2750,
    3500,
    3890,
    4620,
    5930,
    6350,
    7510,
    7960,
    8560,
    9870,
    10300,
)
AUDIT_SCENARIOS = (("drift", 1, 16, 4),)
LIMITS = dict(cross_p95_m=0.20, cross_max_m=0.40, heading_p95_deg=1.5)


def motion(out, *, sweep=None, challenge=False, audit=False):
    from . import pix_score

    source = out.parent / SOURCE
    check(digest(source / "summary.json") == SUMMARY, "changed CarMaker telemetry index")
    results = json.loads((source / "summary.json").read_text())["results"]
    r = next(item for item in results if item["key"] == "mixed_protected")
    run = out.parent / r["run"]
    q = pix_score.load(run, r["variant"], digest(run / "reference"))
    import hashlib

    check(hashlib.sha256(q.tobytes()).hexdigest() == r["trace_sha256"], "changed telemetry")
    road = pix_course.inputs()[0]
    station = np.interp(
        pix_score.project(q[:, 1:4], road[:, 1:4]), np.arange(len(road)), road[:, 0]
    )
    windows, scenarios = (
        (WINDOWS, SCENARIOS) if sweep is None else (STRESS_WINDOWS, STRESS_SCENARIOS)
    )
    if challenge:
        check(sweep is not None, "challenge requires full scan sweep")
        windows, scenarios = CHECK_WINDOWS, CHECK_SCENARIOS
    if audit:
        check(sweep is not None and not challenge, "invalid validation source")
        windows, scenarios = AUDIT_WINDOWS, AUDIT_SCENARIOS
    residual = residuals(out if sweep is None else sweep)
    np.save(out / "residuals.npy", residual)
    batches = []
    commands = []
    for w, s in enumerate(windows):
        start = np.searchsorted(station, s) - 550
        data = q[start : start + 1100]
        x, y, heading, v, rate = data[:, [1, 2, 4, 5, 6]].T
        side, along = np.sin(heading), np.cos(heading)
        # 50 Hz vehicle sensors. Bounded deterministic excitation shared by all filters.
        t = np.arange(len(data)) * 0.02
        rng = np.random.default_rng((9124 if audit else 5207 if challenge else 1801) + w)
        gn = rng.normal(0, 0.035, (len(t), 2))
        wheel = rng.normal(0, 0.014, len(t))
        gyro = rng.normal(0, 0.0015, len(t))
        for tag, size, seconds, factor in scenarios:
            candidates = (
                residual[(residual[:, 0] == w) & (residual[:, 1] == size)]
                if sweep is None
                else residual
            )
            distance = abs(station[start : start + 1100, None] - candidates[:, 2])
            check(distance.min(1).max() < 32, "outside sampled NDT range")
            dx, dy, dtheta = candidates[distance.argmin(1), 3:6].T
            ndt_x = x + dx * along - dy * side
            ndt_y = y + dy * along + dx * side
            outage = (abs(t - 11) < seconds / 2) & (seconds > 0)
            if sweep is not None and not audit:
                # Additional signed lateral registration bias only during the outage.
                amount = float(tag.split("_")[-1]) * 0.01 * outage
                if challenge:
                    amount *= (
                        np.clip((t - 6.0) / 4.0, 0.0, 1.0) if tag.startswith("ramp") else t >= 6.0
                    )
                ndt_x -= side * amount
                ndt_y += along * amount
            # Columns 0:3 reserved for independent scoring. Neither filter sees them.
            batch = np.c_[
                x,
                y,
                heading,
                v * (1 + 0.001 * factor) + wheel,
                rate + factor * (0.00045 + 0.00035 * np.sin(0.37 * t)) + gyro,
                ndt_x,
                ndt_y,
                heading + dtheta,
                x + gn[:, 0],
                y + gn[:, 1],
                outage,
            ]
            batches.append(batch)
            commands.append(np.r_[0.0, data[:-1, 9]])
    save(
        out / "schedule.json",
        dict(
            scenarios=scenarios,
            windows=windows,
            development=[0, 2, 4] if sweep is None else [],
            evaluation=[1, 3, 5] if sweep is None else list(range(len(windows))),
            source=SUMMARY,
            scope="Residual replay at 10 Hz from held-out scans, shared 50 Hz recorded simulated motion. No closed loop.",
            limits=LIMITS,
        ),
    )
    np.save(out / "motion.npy", np.stack(batches))
    np.save(out / "commands.npy", np.stack(commands))
    # Only the masked observations, never reference poses, enter the ROS and C++ workers.
    np.save(out / "packets.npy", component_packets(np.stack(batches)))


def component_packets(batches):
    check(batches.ndim == 3 and batches.shape[1:] == (1100, 11), "wrong component input")
    a = np.zeros((*batches.shape[:2], 9), dtype=np.float64)
    a[:, :, :2] = batches[:, :, 3:5]
    a[:, ::5, 2:5] = batches[:, ::5, 5:8]
    a[:, ::5, 7] = 1
    a[:, ::5, 8] = batches[:, ::5, 10] == 0
    use_gnss = a[:, :, 8] == 1
    a[:, :, 5:7][use_gnss] = batches[:, :, 8:10][use_gnss]
    return a


# Matched planar EKF with and without Lee et al. update selection (0 disables it).
SELECTION = {
    f"{'iac' if gate else 'planar'}_{xy}_{yaw}_{gate}": (xy, yaw, gate)
    for xy in (0.06, 0.10, 0.16)
    for yaw in (0.012, 0.04, 0.10)
    for gate in (0, 5.99, 9.21, 25.0)
}


def observer_replay(out, name, *, scan_grid=False, commands=None, integrity=False, **settings):
    import io
    import subprocess

    from .pix_vehicle import performance_header

    fits = json.loads((out / "models.json").read_text())
    cfg = performance_header(
        response=fits["nominal"]["response"],
        innovation=True,
        slow=fits["combined"]["response"],
        telemetry=True,
        **settings,
    )
    data = sensors.packets(out)
    if commands is None:
        commands = np.full(data.shape[:2], np.nan)
    else:
        check(
            commands.shape == data.shape[:2] and np.isfinite(commands).all(),
            "invalid prior steering commands",
        )
    a = data.reshape(-1, data.shape[-1])
    ticks = np.tile(np.arange(data.shape[1]), len(data))
    payload = np.c_[ticks, a[:, :7], a[:, 8], a[:, 7], commands.ravel()]
    if integrity:
        check(not scan_grid and settings.get("consistency"), "unguarded recorded arm")
        # The 6D registration was already verified at the observation interface.
        payload = np.c_[payload, np.zeros((len(payload), 3))]
    f = io.BytesIO()
    np.savetxt(f, payload, fmt="%.15g")
    with tempfile.TemporaryDirectory(dir=out) as d:
        src = Path(d)
        (src / "spec.h").write_text(cfg)
        exe = src / "replay"
        subprocess.run(
            [
                "g++",
                "-O2",
                "-std=c++17",
                "-Wall",
                "-Werror",
                "-I",
                str(src),
                "-I",
                str(pix.HERE),
                "-I",
                str(pix.FILTER.parent),
                str(pix.HERE.parents[1] / "tests/tm99_observer.cpp"),
                "-o",
                str(exe),
            ],
            check=True,
        )
        for label, params in SELECTION.items() if scan_grid else [(name, ())]:
            raw = subprocess.check_output(
                [
                    "bwrap",
                    "--unshare-all",
                    "--die-with-parent",
                    "--clearenv",
                    "--ro-bind",
                    "/usr",
                    "/usr",
                    "--ro-bind",
                    "/lib",
                    "/lib",
                    "--ro-bind",
                    str(exe.resolve()),
                    "/filter",
                    "--chdir",
                    "/",
                    "/filter",
                    *map(str, params),
                    *(["--integrity"] if integrity else []),
                ],
                input=f.getvalue(),
            )
            result = np.loadtxt(io.BytesIO(raw)).reshape(*data.shape[:2], 4)
            np.save(out / (label + ".npy"), result)
            if not scan_grid:
                return result


def evaluate(batch, prediction, limits):
    # Ignore a fixed 3 s initialization period. A stop at any time still fails.
    check(
        batch.shape == (1100, 11)
        and np.isfinite(batch).all()
        and np.isin(batch[:, 10], [0, 1]).all()
        and prediction.shape in ((1100, 3), (1100, 4))
        and np.isfinite(prediction).all(),
        "incomplete estimate",
    )
    stopped = prediction.shape[1] == 4 and bool(np.any(prediction[:, 3]))
    dx, dy, da = (prediction[:, :3] - batch[:, :3]).T
    lateral = abs(np.cos(batch[:, 2]) * dy - np.sin(batch[:, 2]) * dx)
    heading = abs(np.degrees(np.arctan2(np.sin(da), np.cos(da))))
    cut = np.arange(len(batch)) >= 150
    lost = (batch[:, 10] > 0) & cut
    recovery = np.flatnonzero(lost)
    post = (
        np.arange(len(batch)) > recovery[-1] if len(recovery) else np.zeros(len(batch), dtype=bool)
    )
    result = dict(
        cross_p95_m=float(np.percentile(lateral[cut], 95)),
        cross_max_m=float(max(lateral[cut])),
        xy_p95_m=float(np.percentile(np.hypot(dx, dy)[cut], 95)),
        heading_p95_deg=float(np.percentile(heading[cut], 95)),
        outage_max_m=float(lateral[lost].max()) if lost.any() else None,
        return_peak_m=float(lateral[post].max()) if post.any() else None,
        stopped=stopped,
    )
    result["passed"] = not stopped and all(result[k] <= v for k, v in limits.items())
    return result


def ros_results(out, mode, batches):
    rows = [json.loads(line) for line in (out / (mode + ".jsonl")).read_text().splitlines()]
    check(len(rows) == len(batches), "incomplete ROS run")
    noise = {"fast": [0.12, 0.24, 0.48], "response": [0.015, 0.06, 0.24]}.get(
        mode, [None, 0.04, 0.12]
    )
    std = {"fusion": 0.4, "covariance": 0.12, "response": 0.085, "fast": 0.05}[mode]
    for i, (r, x) in enumerate(zip(rows, batches)):
        check(
            r["batch"] == i
            and r["counts"] == [int(x[:, 7].sum()), int(x[:, 8].sum())]
            and (
                "queued_callbacks" not in r
                or r["queued_callbacks"] == 3 * (len(x) + sum(r["counts"]))
            )
            and r.get("noise", [None, 0.04, 0.12]) == noise
            and r.get("ndt_std", 0.4) == std
            and r.get("smoothing", 2) == (1 if mode == "fast" else 2),
            "wrong ROS measurements",
        )
        if (out / "paired.npy").exists():
            check("queued_callbacks" in r and "delivered" in r, "missing EKF receipt evidence")
        if mode in ("response", "fast") or "delivered" in r:
            check(len(r["delivered"]) == len(x), "missing sampled inputs")
            for j, (v, w, ndt, gnss) in enumerate(r["delivered"]):
                check(
                    (v, w) == tuple(x[j, :2])
                    and (ndt is not None) == bool(x[j, 7])
                    and (gnss is not None) == bool(x[j, 8]),
                    "wrong sensor cadence",
                )
                if ndt:
                    check(
                        np.allclose(ndt[:2], x[j, 2:4], rtol=0, atol=1.0e-8)
                        and abs(np.sin((ndt[2] - x[j, 4]) / 2)) < 1.0e-8,
                        "wrong ROS NDT input",
                    )
                if gnss:
                    check(gnss == list(x[j, 5:7]), "wrong ROS GNSS input")
    y = np.asarray([r["outputs"] for r in rows])
    check(y.shape == (len(batches), 1100, 3, 3), "wrong ROS result shape")
    return {f"ekf_{std}_{n or 'stock'}": y[:, :, i] for i, n in enumerate(noise)}


def summarize(out):
    x = np.load(out / "motion.npy")
    schedule = json.loads((out / "schedule.json").read_text())
    check(
        len(x) == len(WINDOWS) * len(SCENARIOS)
        and schedule["scenarios"] == [list(s) for s in SCENARIOS]
        and schedule["windows"] == list(WINDOWS)
        and schedule["source"] == SUMMARY
        and schedule["development"] == [0, 2, 4]
        and schedule["evaluation"] == [1, 3, 5]
        and schedule["limits"] == LIMITS,
        "changed comparison",
    )
    methods = {}
    for mode in ("fusion", "covariance", "response", "fast"):
        methods.update(ros_results(out, mode, component_packets(x)))
    for name in (
        "previous",
        "corrected_static",
        "corrected",
        "hybrid",
        "guarded",
        "sensor_only",
        *SELECTION,
    ):
        methods[name] = np.load(out / (name + ".npy"))
    results = {}
    for name, y in methods.items():
        check(len(x) == len(y), "missing batch")
        rows = []
        for j, (b, pred) in enumerate(zip(x, y)):
            window, k = divmod(j, len(SCENARIOS))
            rows.append(
                dict(
                    window=window, scenario=SCENARIOS[k][0], **evaluate(b, pred, schedule["limits"])
                )
            )
        results[name] = rows

    def compare(indices):
        ans = {}
        for method, rows in results.items():
            matched = [r for r in rows if r["window"] in indices]
            ans[method] = dict(
                passed=sum(r["passed"] for r in matched),
                total=len(matched),
                worst_p95_m=max(r["cross_p95_m"] for r in matched),
                peak_m=max(r["cross_max_m"] for r in matched),
                worst_heading_p95_deg=max(r["heading_p95_deg"] for r in matched),
                worst_xy_p95_m=max(r["xy_p95_m"] for r in matched),
                mean_p95_m=float(np.mean([r["cross_p95_m"] for r in matched])),
            )
        return ans

    development = compare(schedule["development"])

    def choose(names):
        return min(
            names,
            key=lambda key: (
                -development[key]["passed"],
                development[key]["worst_p95_m"],
                development[key]["peak_m"],
            ),
        )

    nominated = [
        choose([k for k in methods if k.startswith(prefix)])
        for prefix in ("ekf_", "iac_", "planar_")
    ]
    nominated.append(choose(["previous", "corrected_static", "corrected", "sensor_only"]))
    held = compare(schedule["evaluation"])
    report = dict(
        scope=schedule["scope"],
        nominated=nominated,
        development=development,
        evaluation=held,
        results=results,
    )
    save(out / "summary.json", report)
    return report


def references(out):
    from . import pix_resilience as rs
    from . import pix_score

    base = out.parent / pix_performance.TRACK
    series, _ = pix_performance.baseline(base)
    source = out.parent / SOURCE
    check(
        digest(source / "plan.json")
        == "f569be2982fd58dc75c569d5af940b47677423ae73492eb96917bb72e2840577",
        "unknown control study",
    )
    plan = json.loads((source / "plan.json").read_text())
    road = out.parent / plan["geometry"]
    raw = (road / "TM99_joint.rd5").read_bytes()
    check(rs.sha(raw) == plan["joint_sha256"], "changed frozen road")
    (out / "TM99_joint.rd5").write_bytes(raw)
    center, limits = pix_score.read_surface(raw, variable=True)
    a, e, _ = pix_course.inputs()
    edges, corridor = rs.track_bounds(a, e, center, limits)
    for name, key in (("race", "clean_protected"), ("race_rain", "shadow_protected")):
        data = pix_course.archived_csv(source / (name + ".txt"), plan["profiles"][key])
        (out / (name + ".csv")).write_bytes(data)
    tracking = pix_course.decode((out / "race.csv").read_bytes())[:, 2]
    args = dict(reserve=0.21, corridor=corridor, tracking_speed=tracking)
    seed = pix_course.racing_line(a, edges, **args)
    line = pix_course.racing_line(a, edges, seed=seed, **args)
    ribbon = np.fromfile(road / "ribbon.bin", "<f8").reshape(-1, 7)
    for name, limit in (("buffer", 4.7), ("buffer_rain", 3.95)):
        (out / (name + ".csv")).write_bytes(pix_performance.speeds(a, line, center, ribbon, limit))
    models = {k: pix_performance.training(base, series, k) for k in ("nominal", "combined")}
    save(out / "models.json", models)


FINALISTS = {"iac": "iac_0.06_0.1_25.0", "planar": "planar_0.06_0.1_0"}


def road_inputs(out):
    """Bind observed NDT residuals to the fixed simulation and controller inputs."""
    import gzip

    from . import pix_resilience as rs
    from . import pix_score

    source = out.parent / SOURCE
    plan = json.loads((source / "plan.json").read_text())
    check(
        digest(source / "plan.json")
        == "f569be2982fd58dc75c569d5af940b47677423ae73492eb96917bb72e2840577",
        "wrong source plan",
    )
    check(digest(out / "TM99_joint.rd5") == plan["joint_sha256"], "wrong track")
    a, e, _ = pix_course.inputs()
    raw = (out / "TM99_joint.rd5").read_bytes()
    center, limits = pix_score.read_surface(raw, variable=True)
    joint = gzip.compress(raw, compresslevel=5, mtime=0)
    models = json.loads((out / "models.json").read_text())
    fits = [models[k] for k in ("nominal", "combined")]
    check(
        all(x["slip_validation_rad"][1] < x["slip_validation_rad"][0] for x in fits),
        "slip validation",
    )
    errors = residuals(out)
    check(len(errors) == 935 and np.all(errors[:, 1] == 1), "missing NDT sweep")
    # No corrections fabricated in the clock gap. Use an absolute measurement only
    # within the same 32-index support as earlier studies. No synthetic haze rows.
    table = np.zeros((len(errors), 16))
    table[:, 0] = errors[:, 2]
    table[:, 1] = np.arange(len(errors))
    table[:, 6:8] = 1.0
    table[:, 8:11] = errors[:, [4, 3, 5]]
    np.savetxt(
        out / "ndt.csv",
        table,
        delimiter=",",
        header="station,ordinal,unused,unused,unused,unused,valid,accepted,lateral,along,yaw,unused,unused,unused,unused,unused",
    )
    stream = rs.packets(a, out / "ndt.csv")
    (out / "observations").write_bytes(stream)
    records = []
    for key in (
        "shadow_protected",
        "shadow_control",
        "clean_protected",
        "clean_control",
        "blackout_protected",
        "expired_protected",
    ):
        case = next(r for r in plan["cases"] if r["key"] == key)
        new = case["candidate"]
        case["profile"] = ("buffer" if new else "race") + (
            "_rain" if case["variant"] == "combined" else ""
        )
        case["label"] = (
            ("平面 EKF＋保护" if new else "上版") + " · " + case["label"].split(" · ")[1]
        )
        case["tuning"] = dict(
            telemetry=True,
            spatial=True,
            innovation=True,
            response=fits[0]["response"],
            slow=fits[1]["response"],
            resilient=False,
            selection=list(SELECTION[FINALISTS["planar"]]) if new else None,
            consistency=new,
            slip=[f["transient"] for f in fits] if new else None,
        )
        records.append(case)
        if case["mode"] == 7:
            for tag, offset in (("left", 0.25), ("right", -0.25)):
                records.append(
                    dict(
                        case,
                        key=tag + "_displaced",
                        tuning=dict(case["tuning"], displaced=offset),
                        label=f"平面 EKF＋保护 · 断星和横向突变 {offset * 100:+.0f} cm",
                    )
                )
        if new and case["mode"] <= 2:
            # Fix profile, speed envelope, plant, input outages and controller.
            # The preceding fully paired baseline also changes its planned path.
            for tag, title in (
                ("iac", "IAC 改编"),
                ("planar", "平面 EKF"),
                ("previous", "上版同线"),
                ("guarded", "改进版"),
            ):
                settings = dict(case["tuning"], consistency=False, resilient=False, selection=None)
                if tag in FINALISTS:
                    settings["selection"] = list(SELECTION[FINALISTS[tag]])
                elif tag == "guarded":
                    settings.update(resilient=True, consistency=True)
                else:
                    settings["slip"] = None
                records.append(
                    dict(
                        case,
                        key=key.replace("protected", tag),
                        tuning=settings,
                        label=title + " · " + case["label"].split(" · ")[1],
                    )
                )
    plan.update(
        cases=records,
        training=models,
        observations_sha256=rs.sha(stream),
        replicate_sha256=None,
        comparison="spatial",
        finalist="hybrid",
        route_format=pix_course.ROUTE_FORMAT,
        clock_sha256=None,
        ndt_sha256=digest(out / "ndt.jsonl"),
        source={
            p.name: digest(p)
            for p in (*pix.HERE.iterdir(), pix.FILTER)
            if p.suffix in (".py", ".cpp", ".h", ".hpp", ".html")
        },
        profiles={r["key"]: digest(out / (r["profile"] + ".csv")) for r in records},
        methods={r["key"]: ["lqt", "native"] for r in records},
    )
    plan["limits"].update(
        held_min_m=0.40,
        pose_p95_m=0.20,
        pose_peak_m=0.40,
        pose_yaw_p95_deg=1.5,
        time_gain=None,
        max_time_increase=0.01,
    )
    return plan, stream, joint, (a, e, center, limits)


def road_study(out):
    """B1 C++ comparison on identical paths. Autoware remains a separate ROS replay."""
    from . import pix_resilience as rs

    plan, stream, joint, geometry = road_inputs(out)
    save(out / "plan.json", plan)
    rows = []
    for case in plan["cases"]:
        result = pix_performance.execute(
            case,
            plan,
            (out / (case["profile"] + ".csv")).read_bytes(),
            stream,
            joint,
            out,
            geometry,
        )
        rows.append(result)
        save(out / "partial.json", dict(results=rows))
    return road_summary(out, plan, rows, rs.check_trajectories(out, dict(results=rows)))


def review(out):
    """Reconstruct planned inputs and rescore the B1 telemetry without starting B1 or ROS."""
    from . import pix_resilience as rs

    plan = json.loads((out / "plan.json").read_text())
    before = json.loads((out / "summary.json").read_text())
    manifest = (out / "runs.txt").read_text().splitlines()
    check(
        plan.get("finalist") == "hybrid" and len(plan["cases"]) == len(manifest) == 16,
        "incomplete comparison",
    )
    with tempfile.TemporaryDirectory(dir=out.parent, prefix=".localization-review-") as d:
        work = Path(d)
        for name in ("ndt.jsonl", "inputs.json"):
            (work / name).write_bytes((out / name).read_bytes())
        references(work)
        rebuilt, _, _, geometry = road_inputs(work)
        # Reporting and analysis can evolve. All compiled and packed files must match.
        packed = (
            "pix_driver.cpp",
            "pix_plant.py",
            "native.py",
            "pix_vehicle.py",
            "pose_filter.hpp",
            "pix_observer.h",
            "pix_selection.h",
        )
        # Only the pinned archive may be rescored across the receiver and CSV changes.
        # audit_study still checks each original deployment against its own plan.
        from .pix_gnss import PLAN_HASH

        historical = digest(out / "plan.json") == PLAN_HASH
        if historical:
            rebuilt.pop("route_format")
            packed = tuple(k for k in packed if k not in ("pix_observer.h", "pix_driver.cpp", "pix_plant.py"))
        else:
            packed += ("pix_reference.h",)
        for case in rebuilt["cases"]:
            key, name = case["key"], case["profile"]
            data = (work / (name + ".csv")).read_bytes()
            if historical:
                rebuilt["profiles"][key] = pix_course.recorded_digest(plan, data)
                original = pix_course.archived_csv(out / (name + ".txt"), plan["profiles"][key])
            else:
                original = pix_course.checked(out / (name + ".csv"), plan["profiles"][key])
            check(data == original, "changed planned route")
        check(
            all(plan["source"][k] == rebuilt["source"][k] for k in packed),
            "changed deployment",
        )
        rebuilt["source"] = plan["source"]
        check(
            plan == rebuilt
            and all(
                digest(work / name) == digest(out / name)
                for name in (
                    "TM99_joint.rd5",
                    "observations",
                    "models.json",
                    "ndt.csv",
                )
            ),
            "changed planned inputs",
        )
    a, e, center, limits = geometry
    used = set()
    rows = []
    for line, c in zip(manifest, plan["cases"]):
        key, name = line.split()
        run = out.parent / name
        check(
            key == c["key"]
            and name.startswith(c["variant"] + "-")
            and Path(name).name == name
            and name not in used
            and not run.is_symlink(),
            "invalid comparison run",
        )
        used.add(name)
        rows.append(rs.score(a, e, center, plan, c, run, limits))
    check(rows == before["results"], "changed telemetry scores")
    edge = digest(out / "edge-holdout.json")
    held = rs.check_trajectories(out, dict(results=rows))
    check(edge == digest(out / "edge-holdout.json"), "changed held-out margins")
    check(road_summary(out, plan, rows, held, write=False) == before, "different checks")
    save(
        out / "review.json",
        dict(
            kind="developer rescore",
            plan=digest(out / "plan.json"),
            summary=digest(out / "summary.json"),
            edge=edge,
            traces=[r["trace_sha256"] for r in rows],
            inputs={k: plan["source"][k] for k in packed},
        ),
    )
    return before


def road_summary(out, plan, rows, held, *, write=True):
    m = {r["key"]: r for r in rows}
    hybrid = plan.get("finalist") == "hybrid"
    check(
        [r["key"] for r in rows] == [c["key"] for c in plan["cases"]]
        and len(m) == len(rows)
        and (len(m) == 16 if hybrid else len(m) in (6, 12)),
        "incomplete road series",
    )
    alt = {r["key"]: r["stricter_m"] for r in held}
    pairs = []
    limits = plan["limits"]
    matched = []
    for name, title in (("clean", "常规"), ("shadow", "按里程中断卫星")):
        b, c = m[name + "_control"], m[name + "_protected"]
        checks = dict(
            complete=c["passed"] and b["passed"],
            holdout=alt[c["key"]] >= limits["held_min_m"],
            error=c["lateral_max_m"] <= 0.40,
        )
        checks.update(
            {k: c[k] <= limits[k] for k in ("pose_p95_m", "pose_peak_m", "pose_yaw_p95_deg")}
        )
        delta = None
        if c["finished"] and b["finished"]:
            delta = b["full_s"] - c["full_s"]
            checks.update(time=delta >= -b["full_s"] * limits["max_time_increase"])
        else:
            checks["time"] = False
        pairs.append(
            dict(
                name=name,
                title=title,
                checks=checks,
                passed=all(checks.values()),
                seconds_saved=delta,
            )
        )
        if len(m) >= 12:
            tags = ["previous", "planar", "iac", "protected"]
            if hybrid:
                tags.insert(1, "guarded")
            for tag in tags:
                r = m[name + "_" + tag]
                check(
                    plan["profiles"][r["key"]] == plan["profiles"][c["key"]]
                    and r["variant"] == c["variant"]
                    and r["mode"] == c["mode"],
                    "different comparison arms",
                )
                ok = (
                    r["passed"]
                    and alt[r["key"]] >= limits["held_min_m"]
                    and r["lateral_max_m"] <= 0.40
                    and all(
                        r[k] <= limits[k] for k in ("pose_p95_m", "pose_peak_m", "pose_yaw_p95_deg")
                    )
                )
                matched.append(dict(key=r["key"], passed=ok, minimum_m=alt[r["key"]]))
    stops = sum(r["passed"] for r in rows if r["mode"] > 6)
    result = dict(
        diagnostic_only=True,
        results=rows,
        pairs=pairs,
        stops=stops,
        candidate_passed=stops == (4 if hybrid else 2) and all(r["passed"] for r in pairs),
    )
    if matched:
        result["same_path"] = matched
    if write:
        save(out / "summary.json", result)
    return result


def filters(out, *, commands=None):
    model = json.loads((out / "models.json").read_text())
    slip = [model[k]["transient"] for k in ("nominal", "combined")]
    observer_replay(out, "previous", commands=commands)
    observer_replay(out, "corrected_static", resilient=True, commands=commands)
    observer_replay(out, "corrected", resilient=True, slip=slip, commands=commands)
    observer_replay(out, "guarded", resilient=True, slip=slip, consistency=True, commands=commands)
    observer_replay(out, "sensor_only", resilient=True, slip=slip)
    observer_replay(out, None, scan_grid=True, resilient=True, slip=slip, commands=commands)
    hybrid(out, commands=commands)


def hybrid(out, *, commands=None):
    model = json.loads((out / "models.json").read_text())
    slip = [model[k]["transient"] for k in ("nominal", "combined")]
    return observer_replay(
        out,
        "hybrid",
        selection=SELECTION[FINALISTS["planar"]],
        consistency=True,
        spatial=True,
        slip=slip,
        commands=commands,
    )


def stress_results(out, *, challenge=False, audit=False):
    x = np.load(out / "motion.npy")
    settings = json.loads((out / "schedule.json").read_text())
    windows, scenarios = (
        (CHECK_WINDOWS, CHECK_SCENARIOS) if challenge else (STRESS_WINDOWS, STRESS_SCENARIOS)
    )
    if audit:
        check(not challenge, "invalid evaluation")
        windows, scenarios = AUDIT_WINDOWS, AUDIT_SCENARIOS
    check(
        len(x) == len(windows) * len(scenarios)
        and settings["windows"] == list(windows)
        and settings["limits"] == LIMITS
        and settings["source"] == SUMMARY
        and settings["scenarios"] == [list(s) for s in scenarios],
        "wrong stress samples",
    )
    legacy = component_packets(x)
    methods = {} if challenge or audit else ros_results(out, "response", legacy)
    methods.update(ros_results(out, "fast", legacy))
    for name in (
        "previous",
        "corrected",
        "guarded",
        "hybrid",
        "sensor_only",
        "corrected_static",
        *SELECTION,
    ):
        methods[name] = np.load(out / (name + ".npy"))
    results = {}
    for name, y in methods.items():
        check(len(y) == len(x), "missing stress estimate")
        metrics = []
        for j, (b, pred) in enumerate(zip(x, y)):
            i, k = divmod(j, len(scenarios))
            metrics.append(
                dict(
                    window=i,
                    scenario=scenarios[k][0],
                    **evaluate(b, pred, settings["limits"]),
                )
            )
        results[name] = metrics
    save(out / "stress.json", results)
    return results


def bias_comparison(out, stress, challenge, audit):
    """Keep missed integrity faults separate from valid laps and from latched stop requests."""
    checks = []
    selected = [
        "ekf_0.05_0.48",
        *FINALISTS.values(),
        "previous",
        "corrected",
        "guarded",
        "hybrid",
    ]
    for path, scenarios, extra in (
        (stress, STRESS_SCENARIOS, False),
        (challenge, CHECK_SCENARIOS, True),
    ):
        results = stress_results(path, challenge=extra)
        for scenario, *_ in scenarios:
            counts = {}
            for key in selected:
                group = [r for r in results[key] if r["scenario"] == scenario]
                check(len(group) == 3, "missing independent challenge")
                counts[key] = dict(
                    passed=sum(r["passed"] for r in group),
                    stopped=sum(r["stopped"] for r in group) if not key.startswith("ekf") else None,
                )
            checks.append(dict(scenario=scenario, counts=counts))
    rows = stress_results(audit, audit=True)
    blind = {}
    for key in selected:
        batch = rows[key]
        blind[key] = dict(
            passed=sum(r["passed"] for r in batch),
            total=len(batch),
            stopped=sum(r["stopped"] for r in batch) if not key.startswith("ekf") else None,
            failed_at_m=[AUDIT_WINDOWS[r["window"]] for r in batch if not r["passed"]],
            worst_p95_m=max(r["cross_p95_m"] for r in batch),
        )
    result = dict(
        sources={p.name: digest(p / "stress.json") for p in (stress, challenge, audit)},
        audit=blind,
        checks=checks,
        passed=all(r["counts"]["hybrid"]["passed"] == 3 for r in checks)
        and blind["hybrid"]["passed"] == len(AUDIT_WINDOWS),
    )
    save(out / "bias.json", result)
    return result


def probe(out, mode, *, component=False):
    import subprocess

    root = pix.HERE.parents[1]
    with (
        (out / (mode + ".jsonl")).open("x") as result,
        (out / (mode + ".err")).open("x") as log,
    ):
        status = subprocess.run(
            [
                "bash",
                "tests/verify_isolation.sh",
                "--tm99-component" if component else "--tm99",
                mode,
                out.name,
            ],
            cwd=root,
            stdout=result,
            stderr=log,
        )
    check(status.returncode == 0, f"ROS replay failed, see {out}/{mode}.err")


ROS_MODES = ("fusion", "covariance", "response", "fast")
CPP = (
    "previous",
    "corrected_static",
    "corrected",
    "guarded",
    "sensor_only",
    "hybrid",
    *SELECTION,
)


def frozen(out):
    # Static coefficients only. Never ingest the underlying simulation trajectory.
    src = out.parent / "localization-series-485fkbwe/models.json"
    check(
        digest(src) == "3d27d4a635f3f13a48250870f6a13acf21d54c4b6e4f80a8a1f4cc25d1fc0055",
        "unrecognized vehicle coefficients",
    )
    (out / "models.json").write_bytes(src.read_bytes())
    files = [
        pix.FILTER,
        pix.HERE / "pix_selection.h",
        pix.HERE / "pix_observer.h",
        pix.HERE / "pix_vehicle.py",
        pix.HERE / "pix_sensors.py",
        Path(__file__),
        *(
            pix.HERE.parents[1] / "tests" / k
            for k in ["tm99_nodes.py", "verify_isolation.sh", "tm99_observer.cpp"]
        ),
    ]
    save(
        out / "plan.json",
        dict(
            scope="Engineering regression, independent uphill map and downhill packets. No absolute truth or driving.",
            coefficients=digest(src),
            inputs=sensors.UP,
            source={p.name: digest(p) for p in files},
            windows=sensors.OFFSETS,
            cases=sensors.CASES,
            stop=sorted(sensors.EXIT),
            limits=LIMITS,
            methods=CPP,
            ros=ROS_MODES,
            paired="5 base cases x 6 windows, other cases round-robin by window",
            timing="50 Hz replay grid, past samples only, offline 200 ms arrival buffer",
            steering="not recorded, no adaptive command updates",
            speed="scan relative ICP",
            scoring="withheld PP7 INSPVAX, receiver and frame errors shared, not absolute accuracy",
        ),
    )


def replay(out):
    from concurrent.futures import ThreadPoolExecutor

    sensors.assemble(out)
    save(
        out / "inputs.json",
        {
            f: digest(out / f)
            for f in (
                "packets.npy",
                "paired.npy",
                "models.json",
                "schedule.json",
                "ndt.jsonl",
                "coarse.jsonl",
                "sparse.jsonl",
                "plan.json",
            )
        },
    )
    with ThreadPoolExecutor(max_workers=5) as pool:
        work = [pool.submit(probe, out, mode) for mode in ROS_MODES]
        work.append(pool.submit(filters, out))
        for future in work:
            future.result()


def isolation_check(out):
    """Compare against the first run, which had no scorer output available."""
    import shutil

    group = Path(tempfile.mkdtemp(prefix="localization-series-", dir=out.parent))
    print("isolation", group, flush=True)
    # Misleading inputs live outside every worker mount, including files used by the old path.
    data = sensors.packets(out)
    cases = json.loads((out / "schedule.json").read_text())["cases"]
    ix = [
        next(c["batch"] for c in cases if c["name"] == name and c["batch"] is not None)
        for name in ("clear", "long", "dual")
    ]
    np.save(group / "packets.npy", data[ix])
    np.save(group / "paired.npy", np.load(out / "paired.npy")[:1])
    np.save(group / "receiver.npy", np.full((6, 1100, 3), -987654.0))
    np.save(group / "motion.npy", np.full((3, 1100, 11), 123456.0))
    (group / "inputs.json").write_text('{"pose":[999999,999999,999999]}')
    shutil.copyfile(out / "models.json", group / "models.json")
    filters(group)
    tests = {}
    for name in CPP:
        tests[name] = bool(
            np.array_equal(
                np.load(group / (name + ".npy")), np.load(out / (name + ".npy"), mmap_mode="r")[ix]
            )
        )
    pix.shadow(group)
    commands = {}
    for p in (group / "commands").glob("*.npy"):
        commands[p.stem] = bool(
            np.array_equal(np.load(p), np.load(out / "commands" / p.name, mmap_mode="r")[ix])
        )
    save(group / "cpp.json", dict(checks=tests, commands=commands))
    for mode in ROS_MODES:
        probe(group, mode)
        with (out / (mode + ".jsonl")).open() as f:
            base = json.loads(f.readline())
        replayed = json.loads((group / (mode + ".jsonl")).read_text())
        before, after = map(lambda row: np.asarray(row["outputs"]), [base, replayed])
        check(
            before.shape == after.shape == (1100, 3, 3)
            and base["delivered"] == replayed["delivered"],
            "inconsistent ROS input",
        )
        tests[mode] = dict(
            identical=[bool(np.array_equal(before[:, i], after[:, i])) for i in range(3)],
            max_xy_m=np.max(np.linalg.norm((before - after)[:, :, :2], axis=2), axis=0).tolist(),
            max_angle_rad=np.max(abs((before - after)[:, :, 2]), axis=0).tolist(),
        )
    save(
        out / "isolation.json",
        dict(
            repeat=group.name,
            cpp_cases=ix,
            ros_cases=[0],
            checks=tests,
            commands=commands,
            scope="fixed matched observations, no NDT or plant determinism claim",
            passed=all(tests[k] for k in CPP)
            and all(commands.values())
            and len(commands) == 15
            and all(all(tests[k]["identical"]) for k in ROS_MODES),
        ),
    )


def campaign(road=False):
    from autoracer.common import require
    from autoracer.simulation import MESSAGE, SOCKET

    from . import pix_report, pix_scene

    if road:
        require(SOCKET.is_socket(), MESSAGE)
    require((pix.ARCHIVE / pix_performance.TRACK / "SHA256SUMS").is_file(), "缺少 TM99-Track-v1.0")
    out = Path(tempfile.mkdtemp(dir=pix.ARCHIVE, prefix="localization-series-"))
    print(out, flush=True)
    prepare(out, complete=road)
    probe(out, "ndt", component=True)
    if road:
        references(out)
        groups = []
        for settings in ({}, {"challenge": True}, {"audit": True}):
            group = Path(tempfile.mkdtemp(dir=pix.ARCHIVE, prefix="localization-series-"))
            groups.append(group)
            print(group, flush=True)
            motion(group, sweep=out, **settings)
            (group / "models.json").write_bytes((out / "models.json").read_bytes())
            if not settings:
                probe(group, "response", component=True)
            probe(group, "fast", component=True)
            filters(group, commands=np.load(group / "commands.npy"))
        comparison = bias_comparison(out, *groups)
        summary = road_study(out)
        pix_report.render(out, summary, bias=comparison)
        plan = json.loads((out / "plan.json").read_text())
        viewer = pix_scene.replay(out.parent / plan["geometry"], out, summary)
        bias_pass = comparison["passed"]
        return dict(
            scope="CarMaker closed-loop component study with synthetic observations",
            summary=str(out / "summary.json"),
            passed=summary["candidate_passed"] and bias_pass,
            road_passed=summary["candidate_passed"],
            bias_passed=bias_pass,
            stress=str(out / "bias.json"),
            viewer=str(viewer),
        )
    motion(out)
    base = out.parent / pix_performance.TRACK
    series, _ = pix_performance.baseline(base)
    save(
        out / "models.json",
        {k: pix_performance.training(base, series, k) for k in ("nominal", "combined")},
    )
    for mode in ("fusion", "covariance", "response", "fast"):
        probe(out, mode, component=True)
    filters(out, commands=np.load(out / "commands.npy"))
    report = summarize(out)
    return dict(
        summary=str(out / "summary.json"),
        scope="Registered NDT scan and synthetic motion benchmark",
        nominated=report["nominated"],
        passed=any(report["evaluation"][k]["passed"] == 15 for k in report["nominated"]),
    )


def sensor_campaign():
    from . import pix_report, pix_score

    pix.ARCHIVE.mkdir(parents=True, exist_ok=True)
    out = Path(tempfile.mkdtemp(dir=pix.ARCHIVE, prefix="localization-series-"))
    print(out, flush=True)
    frozen(out)
    sensors.prepare(out)
    for mode in ("ndt", "coarse", "sparse"):
        probe(out, mode)
    replay(out)
    pix.shadow(out)
    isolation_check(out)
    repeat_matching(out, out.parent / json.loads((out / "isolation.json").read_text())["repeat"])
    result = pix_score.sensor_report(out)
    mount_study(out)
    alignment = aligned_replay(out, out / "alignment")
    report = pix_report.sensor_view(out)
    return dict(
        summary=str(out / "summary.json"),
        alignment=str(out / "alignment/summary.json"),
        report=str(report),
        passed=result["passed"] and alignment["passed"],
        scope=result["scope"],
    )


def mount_study(out):
    """Exploratory receiver reference-point sensitivity; never silently correct the paired baseline."""
    from . import pix_score

    work = out / "mount"
    work.mkdir()
    mount = sensors.receiver_mount(out.parent)
    check(mount["validation_p95_m"] < 0.25, "inconsistent uphill antenna offset")
    save(work / "calibration.json", mount)
    x = sensors.packets(out)
    adjusted = np.stack([sensors.translate_fix(a, mount["displacement_m"]) for a in x])
    check(
        np.array_equal(x[:, :, :5], adjusted[:, :, :5])
        and np.array_equal(x[:, :, 7:], adjusted[:, :, 7:]),
        "unrelated observation changed",
    )
    np.save(work / "packets.npy", adjusted)
    (work / "models.json").write_bytes((out / "models.json").read_bytes())
    save(
        work / "plan.json",
        dict(
            source=digest(out / "packets.npy"),
            input=digest(work / "packets.npy"),
            methods=CPP,
            limits=LIMITS,
            calibrated=digest(work / "calibration.json"),
            inputs={
                p.name: digest(p)
                for p in [Path(__file__), pix.HERE / "pix_sensors.py", pix.HERE / "pix_score.py"]
            },
        ),
    )
    filters(work)
    refs = [pix_score.receiver_reference(out, w)[0] for w in range(len(sensors.OFFSETS))]
    cases = json.loads((out / "schedule.json").read_text())["cases"]
    result = {}
    with (work / "scores.jsonl").open("x") as f:
        for name in CPP:
            predictions = np.load(work / (name + ".npy"))
            rows = []
            for case in cases:
                if case["batch"] is None:
                    continue
                r = pix_score.pose_trial(
                    case, refs[case["window"]], predictions[case["batch"]], LIMITS
                )
                rows.append(dict(config=name, **case, **r))
                f.write(json.dumps(rows[-1], allow_nan=False) + "\n")
            result[name] = {}
            for tag in ("clear", "long", "basic", "continue", "stop"):
                si = [
                    r
                    for r in rows
                    if r["name"] == tag
                    or r["expected"] == tag
                    or (tag == "basic" and r["name"] in sensors.CASES[:5])
                ]
                result[name][tag] = dict(
                    n=len(si),
                    within=sum(r["passed"] for r in si),
                    stops=sum(r["stopped"] for r in si),
                    median_cross_p95_m=float(np.median([r["cross_p95_m"] for r in si])),
                )
    save(
        work / "summary.json",
        dict(scope="uphill antenna offset sensitivity, no NDT recalibration", methods=result),
    )
    return result


def repeat_matching(out, group):
    """Keep every ray and GNSS seed of the first window. Compare pose output, never wall time."""
    import shutil

    lidar = out / "lidar"
    target = group / "lidar"
    target.mkdir()
    rows = json.loads((lidar / "windows.json").read_text())
    save(target / "windows.json", rows[:1])
    for p in [lidar / "map0.npy", lidar / "gyro0.npy", *sorted(lidar.glob("scan0_*.npy"))]:
        shutil.copyfile(p, target / p.name)
    results = {}
    for mode in ("ndt", "coarse", "sparse"):
        probe(group, mode)

        def outputs(path):
            rows = [
                json.loads(line) for line in (path / (mode + ".jsonl")).read_text().splitlines()
            ]
            return [r for r in rows if r["window"] == 0]

        before, after = outputs(out), outputs(group)
        check(len(before) == len(after) == sensors.SCANS, "incomplete repeat")
        changed = 0
        gap = 0
        differences = []
        for a, b in zip(before, after):
            check(
                a["frame"] == b["frame"]
                and a["points"] == b["points"]
                and a["speed"] == b["speed"],
                "changed matching inputs",
            )
            changed += a["pose"] != b["pose"]
            gap += (a["pose"] is None) != (b["pose"] is None)
            if a["pose"] and b["pose"]:
                differences.append(float(np.linalg.norm(np.subtract(a["pose"][:2], b["pose"][:2]))))
        results[mode] = dict(
            changed_frames=changed,
            availability_changes=gap,
            scans=len(after),
            max_xy_m=max(differences, default=None),
        )
    save(
        out / "repeat_matching.json",
        dict(
            group=group.name,
            results=results,
            passed=all(r["changed_frames"] == 0 for r in results.values()),
        ),
    )
    return results


def aligned_replay(out, work):
    """Replay a second registration and alignment arm without changing any baseline packet."""
    from . import pix_score

    pix_score.check_scan_receipts(out)
    frozen_inputs = json.loads((out / "inputs.json").read_text())
    check(all(digest(out / k) == v for k, v in frozen_inputs.items()), "archived observations changed")
    calibration = out / "mount/calibration.json"
    mount = json.loads(calibration.read_text())
    check(mount["source"] == "uphill" and mount["validation_p95_m"] < .25, "receiver mount")
    schedule = json.loads((out / "schedule.json").read_text())["cases"]
    check([(c["window"], c["name"]) for c in schedule] ==
          [(w, name) for w in range(len(sensors.OFFSETS)) for name in sensors.CASES],
          "reordered recorded inputs")
    motion = sensors.course_angle(out.parent)
    angle = motion["angle_rad"]
    check(len(schedule) == len(sensors.OFFSETS) * len(sensors.CASES), "incomplete replay")
    work.mkdir()
    (work / "models.json").write_bytes((out / "models.json").read_bytes())
    save(work / "plan.json", dict(
        scope="Recorded downhill / uphill only / 200 ms offline arrival budget / no wheel sensors",
        source=out.name, inputs=frozen_inputs, calibration=digest(calibration), limits=LIMITS,
        motion=motion, slip="zero transient coefficients for recording vehicle",
        warmup_s=3, window_s=22, ages_s=.16, expected_cases=len(schedule),
        programs={p.name:digest(p) for p in (
            Path(__file__), Path(sensors.__file__), pix.HERE / "pix_selection.h",
            pix.HERE / "pix_observer.h", pix.FILTER, pix.HERE.parents[1] / "tests/tm99_observer.cpp",
        )},
    ))
    modes = {}
    for mode in ("ndt", "coarse", "sparse"):
        stream, _ = sensors.load_scans(out, mode)
        rows = [json.loads(line) for line in (out / (mode + ".jsonl")).read_text().splitlines()]
        modes[mode] = stream, rows
    data, shifts, counts, indices = [], [], [], {}
    with sensors.database("downhill") as db:
        for w in range(len(sensors.OFFSETS)):
            grid = np.load(out / f"clock{w}.npy")
            fixes = np.load(out / f"fix{w}.npy")
            ages = sensors.receiver_epochs(db, grid, fixes)
            np.save(work / f"ages{w}.npy", ages)
            tree = cKDTree(np.load(out / f"lidar/map{w}.npy"), balanced_tree=False, compact_nodes=False)
            fits = {}
            first = w * sensors.SCANS
            for mode, (_, rows) in modes.items():
                fit = sensors.align_scans(out / "lidar", w, rows[first:first+sensors.SCANS], mode, tree)
                np.save(work / f"alignment-{w}-{mode}.npy", fit)
                fits[mode] = fit
            counts.append(dict(window=w, fixes=int(np.isfinite(ages).sum()),
                               lidar={k:int(v[:, -1].sum()) for k,v in fits.items()}))
            for index, case in enumerate(schedule):
                if case["window"] != w:
                    continue
                mode = case["ndt"]
                stream = sensors.verify_matches(modes[mode][0][w], fits[mode], case["name"])
                if not stream[0, 7]:
                    continue
                x, offset = sensors.receiver_alignment(stream, ages, mount["displacement_m"])
                x[:, 4] += angle * x[:, 7]
                indices[index] = len(data)
                data.append(x)
                shifts.append(offset)
    save(work / "alignment-index.json", [indices.get(i) for i in range(len(schedule))])
    check(data, "no recorded window initialized")
    np.save(work / "packets.npy", np.stack(data))
    shift = np.stack(shifts)
    np.save(work / "offsets.npy", shift)
    prediction = observer_replay(
        work, "local", integrity=True, selection=SELECTION[FINALISTS["planar"]], consistency=True,
        spatial=True, slip=[[0.] * 5, [0.] * 5],
    )
    # The odometry direction is for propagation only. Return to the sensor
    # yaw before rotating the receiver lever and reporting heading.
    prediction[:, :, 2] = np.angle(np.exp(1j * (prediction[:, :, 2] - angle)))
    cos, sin = np.cos(prediction[:, :, 2]), np.sin(prediction[:, :, 2])
    prediction[:, :, 0] += shift[:, :, 0] * cos - shift[:, :, 1] * sin
    prediction[:, :, 1] += shift[:, :, 1] * cos + shift[:, :, 0] * sin
    np.save(work / "aligned.npy", prediction)
    # PP7 reference is opened after every prediction and decision has been written.
    refs = np.load(out / "receiver.npy")
    results = []
    for index, case in enumerate(schedule):
        if index in indices:
            result = pix_score.pose_trial(case, refs[case["window"]], prediction[indices[index]], LIMITS)
        else:
            result = dict(outcome="init_failed", passed=False, request_tick=None)
        results.append(case | dict(alignment_batch=indices.get(index)) | result)
    with (work / "scores.jsonl").open("x") as log:
        for row in results:
            print(json.dumps(row, allow_nan=False), file=log)
    summary = dict(
        scope="PP7 consistency, repeated windows, post-registration faults. No vehicle or independent truth.",
        counts=counts, planned=len(results), passed=all(r["passed"] for r in results),
        initialization_failures=len(schedule) - len(data),
        passed_clear=sum(r["passed"] and r["name"] == "clear" for r in results),
        passed_continue=sum(r["passed"] and r["expected"] == "continue" for r in results),
        unexpected_stops=sum(r["outcome"] == "unexpected_stop" for r in results),
        timely_stops=sum(r["passed"] and r["expected"] == "stop" for r in results),
        evidence={k:digest(work / k) for k in ("plan.json", "alignment-index.json", "packets.npy", "offsets.npy", "aligned.npy",
                                             "scores.jsonl")},
    )
    save(work / "summary.json", summary)
    return summary
