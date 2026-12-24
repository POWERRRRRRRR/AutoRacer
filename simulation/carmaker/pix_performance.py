"""Matched simulation studies on the sealed TM99 track. Never rebuild the map here."""

import gzip
import json
import tarfile
import tempfile
from pathlib import Path

import numpy as np
from scipy.ndimage import gaussian_filter1d

from . import pix, pix_score
from . import pix_course as course
from . import pix_resilience as rs
from . import pix_vehicle as car
from .pix_cloud import check, digest, save
from .pix_surface import ROAD

TRACK = "tm99-track-v1.0"
SEAL = "5d827ef0a5093fdecde8f150685f3d4fc399fc33820bd5e6667eeb5a7cf40398"


def baseline(root):
    sums = root / "SHA256SUMS"
    check(
        sums.is_file() and not sums.is_symlink() and digest(sums) == SEAL,
        "missing or changed TM99 v1.0 seal",
    )
    for row in sums.read_text().splitlines():
        h, name = row.split("  ", 1)
        path = root / name
        check(
            path.resolve() == path and path.is_file() and digest(path) == h, "changed baseline " + name
        )
    index = json.loads((root / "baseline.json").read_text())
    s = root / index["evidence"]["series"]
    plan = json.loads((s / "plan.json").read_text())
    check(plan["joint_sha256"] == index["track"]["road"]["sha256"], "wrong track")
    rs.check_geometry(root / plan["geometry"], plan)
    return s, plan


def identify(q):
    """Inverse yaw response and CG slip regression using the first 60% of one run."""
    t, x, y, _, angle, v, rate = q[:, :7].T

    def slope(values):
        return np.gradient(gaussian_filter1d(values, 2), 0.02)

    speed = np.maximum(v, 2)
    beta = np.arctan2(-slope(x) * np.sin(angle) + slope(y) * np.cos(angle), speed)
    curvature = gaussian_filter1d(rate, 2) / speed
    derivative = slope(curvature)
    active = (v >= 3) & (abs(curvature) * v * v > 1.0)
    # Keep the centered derivative kernel on its own side of the split.
    train = active & (t < t[-1] * 0.60 - 0.5)
    test = active & (t > t[-1] * 0.60 + 0.5)
    check(train.sum() > 500 and test.sum() > 500, "insufficient steering excitation")
    out = dict(train=int(train.sum()), test=int(test.sum()), response=[])
    for label, X, Y in (
        ("inverse_per_m", np.c_[curvature * v * v, derivative, derivative * v], q[:, 9] - curvature),
        ("sideslip_rad", np.c_[curvature, curvature * v * v], beta),
    ):
        coeff, _, rank, _ = np.linalg.lstsq(X[train], Y[train], rcond=None)
        check(rank == X.shape[1], "singular response fit")
        out["response"].extend(coeff.tolist())
        old = (
            0.00032 * v * v * curvature + (0.145 + 0.005 * v) * (1 + 0.00032 * v * v) * derivative
            if label == "inverse_per_m"
            else (0.34 - 0.0085 * v * v) * curvature
        )
        out[label] = [float(np.sqrt(np.mean((pred[test] - Y[test]) ** 2))) for pred in (old, X @ coeff)]
    car.performance_header(out["response"])
    # Timed first differences are causal, including at the validation boundary.
    k = rate / speed
    dk = np.zeros_like(k)
    for i in range(1, len(k)):
        delta = max(-0.4, min(0.4, (k[i] - k[i - 1]) / 0.02))
        dk[i] = 0.6 * dk[i - 1] + 0.4 * delta
    features = np.c_[k, k * v * v, dk, dk * v, dk * v * v]
    coeff, _, rank, _ = np.linalg.lstsq(features[train], beta[train], rcond=None)
    check(rank == features.shape[1], "singular transient slip fit")
    out["transient"] = coeff.tolist()
    out["slip_validation_rad"] = [
        float(np.sqrt(np.mean((prediction[test] - beta[test]) ** 2)))
        for prediction in (features[:, :2] @ out["response"][3:], features @ coeff)
    ]
    return out


def training(root, series, variant="nominal"):
    key = {"nominal": "clean_protected", "combined": "mixed_protected"}[variant]
    (row,) = [
        r for r in json.loads((series / "summary.json").read_text())["results"] if r["key"] == key
    ]
    check(row["variant"] == variant and row["passed"], "wrong training run")
    with tarfile.open(root / "runs.tar.gz", "r:gz") as archive:
        path = row["run"] + "/states.txt"
        for entry in archive:
            if entry.name == path and entry.isfile():
                with archive.extractfile(entry) as f:
                    q = np.loadtxt((s[2:] for s in f if s.startswith(b"S ")))
                break
        else:
            raise ValueError("missing training trace")
    check(rs.sha(q.tobytes()) == row["trace_sha256"], "changed training trace")
    return dict(sha256=row["trace_sha256"], **identify(q))


def speeds(a, xy, center, ribbon, lateral, *, max_speed=course.CAP, requested=None):
    """Interpolate the frozen surface at the planned XY, including crossfall."""
    check(
        ribbon.shape == (len(center), 7) and np.allclose(ribbon[:, :3], center, atol=0.0001, rtol=0),
        "different road axis",
    )
    u = pix_score.project(np.c_[xy, a[:, 3]], center)
    x, y, z, tx, ty, bank = [np.interp(u, np.arange(len(center)), col) for col in ribbon.T[:6]]
    elevation = z + bank * ((xy[:, 1] - y) * tx - (xy[:, 0] - x) * ty)
    return course.encode(course.envelope(a, xy, lateral=lateral, elevation=elevation,
                                        bank=bank, max_speed=max_speed, requested=requested))


def execute(case, plan, ref, packets, joint, out, geometry, *, receiver=None):
    key = case["key"]
    print("CASE", key, flush=True)
    check(rs.sha(ref) == plan["profiles"][key], "changed reference")
    run = pix.trial(
        case["variant"],
        ref,
        plan["source"],
        True,
        controller="lqt",
        research=True,
        joint=joint,
        replay=(case["mode"], True, packets),
        tuning=case["tuning"],
        **({"receiver": (case["receiver"], receiver)} if receiver is not None else {}),
    )
    with (out / "runs.txt").open("a") as f:
        print(key, run.name, file=f)
    a, e, center, limits = geometry
    result = rs.score(
        a,
        e,
        center,
        plan,
        case,
        run,
        limits,
        **({"receiver_profiles": out / "profiles.json"} if receiver is not None else {}),
    )
    print(
        key,
        result["passed"],
        result["full_s"],
        result["lateral_p95_m"],
        result["lateral_max_m"],
        result["min_margin_m"],
        result["peak_speed_mps"],
        [k for k, v in result["checks"].items() if not v],
        flush=True,
    )
    return result


# All cars see the same track, observation processing, fault times and score gates
# within a pair. Preserve the stock run order for repeatability.
PAIRS = (
    ("clean", "nominal", 1, "常规"),
    ("mixed", "combined", 6, "重载低附着与观测退化"),
    ("bias", "drift", 5, "卫星缓慢偏移与雷达跳变"),
    ("delay", "loaded", 4, "载重与定位延时"),
    ("haze", "wet", 3, "低附着与稀疏杂点"),
    ("shadow", "combined", 2, "卫星中断"),
    ("soft", "compliant", 1, "偏软悬架与轮胎"),
    ("rigid", "firm", 1, "偏硬悬架与轮胎"),
    ("second", "combined", 6, "第二组初值扰动"),
)
EXTRA = (
    ("repeat", "nominal", 1, "常规复跑"),
    ("blackout", "combined", 7, "两路中断"),
    ("expired", "loaded", 8, "过期量测"),
)


def cases(models):
    rows = []
    for label, variant, mode, title in PAIRS + EXTRA:
        rain = variant in ("wet", "combined")
        for new in (True,) if (label, variant, mode, title) in EXTRA else (True, False):
            arm = "protected" if new else "control"
            profile = ("race" if new else "edge") + ("_rain" if rain else "")
            tuning = dict(bias=label == "bias")
            if new:
                tuning.update(
                    innovation=True,
                    response=models["nominal"]["response"],
                    slow=models["combined"]["response"],
                )
            rows.append(
                dict(
                    key=label + "_" + arm,
                    variant=variant,
                    mode=mode,
                    profile=profile,
                    protected=True,
                    candidate=new,
                    second=label == "second",
                    tuning=tuning,
                    label=("候选" if new else "冻结版") + " · " + title,
                )
            )
    return rows


def prepare(out):
    from .pix_registration import replay_gap

    root = out.parent / TRACK
    series, plan = baseline(root)
    assets = root / plan["reconstruction"]
    road = root / plan["geometry"]
    raw = (road / ROAD).read_bytes()
    joint = gzip.compress(raw, compresslevel=5, mtime=0)
    check(rs.sha(joint) == plan["payload_sha256"], "unexpected native road payload")
    a, e, _ = course.inputs()
    center, limits = pix_score.read_surface(raw, variable=True)
    geometry = (a, e, center, limits)
    fits = {v: training(root, series, v) for v in ("nominal", "combined")}
    records = cases(fits)
    frozen = json.loads((root / "baseline.json").read_text())["reference"]
    refs = {}
    for name, key in (("edge", "standard"), ("edge_rain", "low_grip")):
        entry = frozen[key]
        refs[name] = course.archived_csv(root / entry["path"], entry["sha256"])
    edges, corridor = rs.track_bounds(a, e, center, limits)
    seed = course.decode(refs["edge"])[:, :2]
    xy = course.racing_line(a, edges, reserve=0.21, corridor=corridor, seed=seed)
    ribbon = np.fromfile(road / "ribbon.bin", dtype="<f8").reshape(-1, 7)
    budgets = {"race": 4.7, "race_rain": 3.95}
    refs.update({name: speeds(a, xy, center, ribbon, limit) for name, limit in budgets.items()})
    for name, ref in refs.items():
        (out / (name + ".csv")).write_bytes(ref)
    extra = replay_gap(out.parent / plan["reconstruction"], assets, out, a)
    streams = {}
    for name, folder, batch in zip(
        ("observations", "replicate"), (assets, assets / "replicate"), extra
    ):
        base = folder / "observations.csv"
        check(rs.packets(a, base) == (series / name).read_bytes(), "drifted raw observations")
        streams[name] = rs.packets(a, base, batch)
        (out / name).write_bytes(streams[name])
        np.save(out / (name + "-gap.npy"), batch)
    check(streams["observations"] != streams["replicate"], "missing replicate")
    (out / ROAD).write_bytes(raw)
    plan.update(
        study="performance",
        route_format=course.ROUTE_FORMAT,
        seal=SEAL,
        training=fits,
        cases=records,
        budgets=budgets,
        geometry=str(road.relative_to(out.parent)),
        reconstruction=str(assets.relative_to(out.parent)),
        source={
            p.name: digest(p)
            for p in (*pix.HERE.iterdir(), pix.FILTER)
            if p.suffix in (".py", ".cpp", ".h", ".hpp", ".html")
        },
        model_variants={k: vars(v) for k, v in (car.VARIANTS | car.HOLDOUT | car.COMPLIANCE).items()},
        observations_sha256=rs.sha(streams["observations"]),
        replicate_sha256=rs.sha(streams["replicate"]),
        clock_sha256=digest(out / "clock-audit.json"),
        methods={r["key"]: ["lqt", "native"] for r in records},
        profiles={r["key"]: rs.sha(refs[r["profile"]]) for r in records},
    )
    plan["limits"].update(
        lateral_p95_m=0.28,
        lateral_max_m=0.50,
        p95_regression_m=0.04,
        steering_limit_fraction=0.001,
        brake_limit_fraction=0.001,
        held_min_m=0.20,
        time_gain=0.01,
    )
    save(out / "plan.json", plan)
    return plan, geometry, refs, streams, joint


def compare(plan, results, validation):
    """No faster time can compensate for an early stop or a failed paired safety gate."""
    rows = {r["key"]: r for r in results}
    expected = plan["cases"]
    check(expected == cases(plan["training"]), "changed paired methods")
    check(
        len(rows) == len(results) and list(rows) == [r["key"] for r in expected[: len(results)]],
        "trial order",
    )
    limits = plan["limits"]
    for result, case in zip(results, expected):
        check(all(result[k] == v for k, v in case.items()), "changed scenario")
    pairs = []
    alternate = {r["key"]: r["stricter_m"] for r in validation}
    for name, _, _, title in PAIRS:
        new = rows.get(name + "_protected")
        old = rows.get(name + "_control")
        if not new or not old:
            continue
        checks = dict(candidate=new["passed"], baseline=old["passed"])
        if new["finished"] and old["finished"]:
            delta = old["full_s"] - new["full_s"]
            checks.update(
                time=delta >= old["full_s"] * limits["time_gain"],
                gates=new["gate_interval_s"] < old["gate_interval_s"],
                tracking=new["lateral_p95_m"] <= old["lateral_p95_m"] + limits["p95_regression_m"],
                holdout=alternate.get(new["key"], -1) >= limits["held_min_m"],
            )
        else:
            delta = None
            checks["finish"] = False
        pairs.append(
            dict(
                name=name, title=title, seconds_saved=delta, checks=checks, passed=all(checks.values())
            )
        )
    repeat = rows.get("repeat_protected")
    identical = bool(repeat and repeat["trace_sha256"] == rows["clean_protected"]["trace_sha256"])
    complete = len(rows) == len(expected) and len(pairs) == len(PAIRS)
    return dict(
        diagnostic_only=True,
        results=results,
        recorded=len(results),
        planned=len(expected),
        expected_laps=2 * len(PAIRS) + 1,
        expected_stops=2,
        unstarted=[c["key"] for c in expected[len(results) :]],
        pairs=pairs,
        identical_repeats=identical,
        laps=sum(r["passed"] for r in results if r["mode"] <= 6),
        stops=sum(r["passed"] for r in results if r["mode"] > 6),
        candidate_passed=complete
        and identical
        and all(r["passed"] for r in results)
        and all(p["passed"] for p in pairs),
    )


def review(out):
    plan = json.loads((out / "plan.json").read_text())
    # Rebuild from the seal, including both packet sets. Never rescore into the frozen directory.
    with tempfile.TemporaryDirectory(dir=out.parent, prefix=".performance-check-") as tmp:
        work = Path(tmp)
        expected, geometry, refs, streams, joint = prepare(work)
        check(plan == expected, "changed performance study")
        for file in (
            ROAD,
            "clock-audit.json",
            "observations",
            "replicate",
            *[k + ".csv" for k in refs],
        ):
            check(digest(out / file) == digest(work / file), "changed performance asset " + file)
        for name in streams:
            batch = np.load(out / (name + "-gap.npy"))
            original = np.load(work / (name + "-gap.npy"))
            check(
                batch.shape == original.shape
                and np.array_equal(np.delete(batch, 2, axis=1), np.delete(original, 2, axis=1)),
                "changed supplementary poses",
            )
    runs = [line.split() for line in (out / "runs.txt").read_text().splitlines()]
    check(
        len(runs) == len(plan["cases"]) == len(set(n for _, n in runs)), "incomplete or duplicate run"
    )
    rows = []
    a, e, center, limits = geometry
    for (key, name), case in zip(runs, plan["cases"]):
        run = out.parent / name
        check(
            key == case["key"]
            and Path(name).name == name
            and name.startswith(case["variant"] + "-")
            and not run.is_symlink(),
            "invalid run",
        )
        rows.append(rs.score(a, e, center, plan, case, run, limits))
    held = rs.check_trajectories(out, dict(results=rows))
    result = compare(plan, rows, held)
    check(json.loads((out / "summary.json").read_text()) == result, "score mismatch")
    return result


def campaign():
    from . import pix_report, pix_scene

    check((pix.ARCHIVE / TRACK).is_dir(), "missing TM99 v1.0")
    out = Path(tempfile.mkdtemp(dir=pix.ARCHIVE, prefix="performance-series-"))
    print(out, flush=True)
    plan, geometry, refs, streams, joint = prepare(out)
    results = []
    save(out / "summary.json", compare(plan, results, []))
    for case in plan["cases"]:
        stream = streams["replicate" if case["second"] else "observations"]
        result = execute(case, plan, refs[case["profile"]], stream, joint, out, geometry)
        results.append(result)
        save(out / "summary.json", compare(plan, results, []))
    held = rs.check_trajectories(out, dict(results=results))
    summary = compare(plan, results, held)
    save(out / "summary.json", summary)
    pix_report.render(out, summary)
    viewer = pix_scene.replay(out.parent / plan["geometry"], out, summary)
    return dict(
        report=str(out / "report.html"),
        viewer=str(viewer),
        summary=str(out / "summary.json"),
        recorded=len(results),
        passed=summary["candidate_passed"],
    )
