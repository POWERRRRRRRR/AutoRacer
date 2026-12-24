"""Paired Hooke diagnostics. Synthetic measurements use errors from withheld lidar frames."""

import gzip
import hashlib
import io
import json
import tempfile
from pathlib import Path

import numpy as np

from . import pix, pix_score
from .pix_cloud import check, digest, save
from .pix_course import (HASHES, ROUTE_FORMAT, car, decode, encode, envelope, racing_line,
                         recorded_csv, recorded_digest, references)
from .pix_surface import ROAD

CASES = (
    ("nominal", 1, "clean"),
    ("combined", 6, "mixed"),
    ("wet", 3, "haze"),
    ("loaded", 4, "delay"),
    ("drift", 5, "jump"),
    ("combined", 2, "shadow"),
    ("nominal", 1, "repeat"),
    ("combined", 7, "blackout"),
    ("loaded", 8, "expired"),
)


def sha(data):
    return hashlib.sha256(data).hexdigest()


def packets(a, path, supplement=None):
    u = np.loadtxt(path, delimiter=",", skiprows=1)
    check(
        u.shape == (935, 16)
        and np.isfinite(u).all()
        and np.all(np.diff(u[:, 1]) > 0)
        and np.all((u[:, 0] >= 0) & (u[:, 0] <= a[-1, 0] + 1e-6)),
        "invalid observations",
    )
    if supplement is not None:
        check(
            supplement.ndim == 2
            and supplement.shape[1] == 16
            and len(supplement) > 0
            and np.isfinite(supplement).all()
            and np.all(np.diff(supplement[:, 1]) > 0)
            and np.all(np.diff(supplement[:, 0]) > 0)
            and np.all((supplement[:, 0] >= 0) & (supplement[:, 0] <= a[-1, 0]))
            and np.all(np.isin(supplement[:, [6, 11]], [0, 1]))
            and np.all((supplement[:, [7, 12]] >= 0) & (supplement[:, [7, 12]] <= 1)),
            "invalid supplementary observations",
        )
        u = np.vstack([u, supplement])
    i = np.searchsorted(a[:, 0], u[:, 0]).clip(1, len(a) - 1)
    i -= abs(a[i - 1, 0] - u[:, 0]) < abs(a[i, 0] - u[:, 0])
    order = np.argsort(i, kind="stable")
    buf = io.BytesIO()
    np.savetxt(buf, np.c_[i, u[:, 6:16]][order], fmt=["%d"] + ["%.8f"] * 10)
    return buf.getvalue()


def track_bounds(a, e, center, limits):
    from scipy.ndimage import minimum_filter1d

    # Shrink the QP corridor to the intersection of the original bounds
    # and the reconstructed native road, allowing for uncertain pose.
    s = pix_score.project(a[:, 1:4], center)
    b = np.arange(len(center))
    theta = np.unwrap(np.arctan2(*np.gradient(center[:, :2], axis=0).T[::-1]))
    x, y = [np.interp(s, b, r) for r in center.T[:2]]
    h = np.interp(s, b, theta)
    lat = (a[:, 2] - y) * np.cos(h) - (a[:, 1] - x) * np.sin(h)
    edges = e.copy()
    edges[:, 7] = np.minimum(e[:, 7], 1.75 + lat)
    edges[:, 6] = np.minimum(e[:, 6], 5.25 - lat)
    corridor = None
    if limits is not None:
        left, right = [np.interp(s, b, w) for w in limits.T]
        corridor = minimum_filter1d(np.c_[left - lat, right + lat], 5, axis=0)
    return edges, corridor


def profiles(a, e, center, limits=None):
    raw = encode(envelope(a, racing_line(a, e), lateral=4.1))
    edges, corridor = track_bounds(a, e, center, limits)
    b = np.arange(len(center))
    xy = racing_line(a, edges, reserve=0.21)
    u = pix_score.project(np.c_[xy, a[:, 3]], center)
    z = np.interp(u, b, center[:, 2])
    references = dict(
        raw=raw,
        guard=encode(envelope(a, xy, lateral=4.1, elevation=z)),
        rain=encode(envelope(a, xy, lateral=3.7, elevation=z)),
    )
    if limits is not None:
        xy = racing_line(a, edges, reserve=0.21, corridor=corridor)
        u = pix_score.project(np.c_[xy, a[:, 3]], center)
        z = np.interp(u, b, center[:, 2])
        for key, budget in (("edge", 4.1), ("edge_rain", 3.7)):
            references[key] = encode(envelope(a, xy, lateral=budget, elevation=z))
    return references


def scenarios(variable=False):
    cases = []
    for variant, mode, label in CASES:
        for guard in [True, False] if mode < 7 else [True]:
            key = label + ("_protected" if guard else "_control")
            profile = ("rain" if variant in ("wet", "combined") else "guard") if guard else "raw"
            cases.append(dict(variant=variant, key=key, mode=mode, protected=guard, profile=profile))
    cases.append(dict(variant="combined", mode=6, key="replicate", protected=True, profile="rain"))
    if variable:
        for case in cases:
            # Both arms keep the same estimator, protection and weather assumptions.
            # The only intervention is the path and speed envelope.
            rain = case["variant"] in ("wet", "combined")
            case["candidate"] = case["protected"]
            case["protected"] = True
            case["profile"] = (
                ("edge_rain" if rain else "edge")
                if case["candidate"]
                else ("rain" if rain else "guard")
            )
    return cases


def campaign(assets, *, boundaries=None):
    from . import pix_scene
    from .pix_report import render

    a, e, stats, _, _ = references()
    variable = boundaries is not None
    geometry = boundaries if variable else assets
    out = Path(
        tempfile.mkdtemp(prefix="edges-series-" if variable else "robust-series-", dir=pix.ARCHIVE)
    )
    print(out, flush=True)
    raw = (geometry / ROAD).read_bytes()
    joint = gzip.compress(raw, compresslevel=5, mtime=0)
    (out / ROAD).write_bytes(raw)
    obs = packets(a, assets / "observations.csv")
    second = packets(a, assets / "replicate" / "observations.csv")
    check(obs != second, "missing independent perturbations")
    (out / "observations").write_bytes(obs)
    (out / "replicate").write_bytes(second)
    center, limits = (
        pix_score.read_surface(raw, variable=True) if variable else (pix_score.read_surface(raw), None)
    )
    refs = profiles(a, e, center, limits)
    for name, data in refs.items():
        (out / (name + ".csv")).write_bytes(data)
    cases = scenarios(variable)
    plan = dict(
        mode="robust",
        route_format=ROUTE_FORMAT,
        alignment=stats,
        cases=cases,
        goal_s=970.838,
        stress=[],
        limits=dict(
            clearance_m=0.20,
            heading_deg=8,
            peak_mps=15.5,
            steady_mps=1,
            unloaded_s=0,
            stop_after_s=52.0,
            deadline_s=0.32,
            still_s=1.0,
            stop_distance_m=40.0,
        ),
        model_variants={k: vars(v) for k, v in (car.VARIANTS | car.HOLDOUT).items()},
        methods={c["key"]: ["lqt", "native"] for c in cases},
        profiles={c["key"]: sha(refs[c["profile"]]) for c in cases},
        source={
            p.name: digest(p)
            for p in (*pix.HERE.iterdir(), pix.FILTER)
            if p.suffix in (".py", ".cpp", ".h", ".hpp", ".html")
        },
        assets={p.name: h for p, h in HASHES.items()},
        reconstruction=str(assets.relative_to(pix.ARCHIVE)),
        joint_sha256=sha(raw),
        payload_sha256=sha(joint),
        observations_sha256=sha(obs),
        replicate_sha256=sha(second),
        manifest_sha256=digest(assets / "manifest.json"),
        replay_sha256=digest(assets / "observations.csv"),
    )
    if variable:
        plan.update(
            variable=True,
            geometry=str(geometry.relative_to(pix.ARCHIVE)),
            edges_sha256=digest(geometry / "edges.npz"),
        )
        plan["limits"]["candidate_clearance_m"] = 0.40
        check_geometry(geometry, plan)
    save(out / "plan.json", plan)
    results = []
    for c in cases:
        print(c["key"], flush=True)
        run = pix.trial(
            c["variant"],
            refs[c["profile"]],
            plan["source"],
            True,
            controller="lqt",
            research=True,
            joint=joint,
            replay=(c["mode"], c["protected"], second if c["key"] == "replicate" else obs),
        )
        with (out / "runs.txt").open("a") as f:
            print(c["key"], run.name, file=f)
        data = score(a, e, center, plan, c, run, limits)
        print(
            data.get("checks"),
            data.get("full_s"),
            data.get("min_margin_m"),
            data.get("steady_error_mps"),
            flush=True,
        )
        results.append(data)
        summary = summarize(out, plan, results)
    if variable:
        check_trajectories(out, summary)
    viewer = pix_scene.replay(geometry, out, summary)
    render(out, summary)
    return dict(
        assets=str(assets),
        viewer=str(viewer),
        planned=len(cases),
        passed=summary["candidate_passed"],
        report=str(out / "report.html"),
        summary=str(out / "summary.json"),
    )


def write_trace(run, trace):
    """Keep in-progress reads of the previous trace intact during a review."""
    with tempfile.TemporaryDirectory(dir=run, prefix="metrics-") as tmp:
        temp = Path(tmp) / "metrics.csv"
        np.savetxt(
            temp,
            trace,
            fmt="%.6f",
            delimiter=",",
            comments="",
            header="time_s,road_s_m,speed,target,margin,lateral,heading_deg,unloaded_s",
        )
        temp.replace(run / temp.name)


def pose_errors(q, records, mode, spatial, *, receiver_loss=None):
    """Compare the estimate before control against the simulator, never the path."""
    x = np.asarray(records, dtype=float)
    check(
        x.shape == (len(q), 6)
        and np.isfinite(x).all()
        and np.array_equal(x[:, 0], np.arange(len(q)))
        and np.all(x[:, 5] == x[:, 5].astype(int))
        and np.all((x[:, 5] >= 0) & (x[:, 5] < 21305)),
        "missing or invalid pose trace",
    )
    phase = x[:, 5] % 2400 if spatial else (x[:, 0] * 0.02) % 113
    start, end = (1200, 1560) if spatial else (31, 39)
    loss = (phase >= start) & (phase < end) & (mode in (2, 6))
    if receiver_loss is not None:
        check(mode==2 and spatial,"unexpected receiver mode")
        loss=receiver_loss
    check(np.array_equal(loss, x[:, 4]), "inconsistent GNSS interruption")
    dx, dy = x[:, 1] - q[:, 1], x[:, 2] - q[:, 2]
    cross = abs(dy * np.cos(q[:, 4]) - dx * np.sin(q[:, 4]))
    yaw = abs(np.degrees(np.angle(np.exp(1j * (x[:, 3] - q[:, 4])))))
    return dict(
        pose_p95_m=float(np.percentile(cross, 95)),
        pose_peak_m=float(max(cross)),
        pose_yaw_p95_deg=float(np.percentile(yaw, 95)),
        outage_samples=int(loss.sum()),
        outage_peak_m=float(max(cross[loss])) if loss.any() else None,
        loss_intervals=np.flatnonzero(np.diff(np.r_[False, loss, False])).reshape(-1, 2).tolist(),
    )


def score(a, e, center, plan, c, run, limits=None, *, receiver_profiles=None):
    key = c["key"]
    variant = c["variant"]
    q = pix_score.load(run, variant, plan["profiles"][key], allow_abort=True)
    ref = decode(recorded_csv(run, plan, plan["profiles"][key]))
    audit = pix_score.audit_study(plan, run, variant, key, ref)
    data, trace = pix_score.evaluate(a, e, plan["alignment"]["gates_s_m"], ref, q)
    data.update(audit)
    data.update(c)
    margin = pix_score.physical_margin(q, center, limits, trace=True)
    data.update(
        run=run.name,
        trace_sha256=sha(q.tobytes()),
        min_sampled_load_n=float(q[:, 19:23].min()),
        physical_margin_m=float(margin.min()),
    )
    check((limits is not None) == bool(plan.get("variable")), "wrong road evaluation")
    if limits is not None:
        data["course_margin_m"] = data["min_margin_m"]
        trace[:, 4] = np.minimum(trace[:, 4], margin)
        data["min_margin_m"] = float(trace[:, 4].min())
        data["min_margin_at_m"] = float(trace[trace[:, 4].argmin(), 1])
        if c["candidate"] or plan.get("study") == "performance":
            data["checks"]["buffer"] = data["min_margin_m"] >= plan["limits"]["candidate_clearance_m"]
    write_trace(run, trace)
    checks = data["checks"]
    if c.get("tuning", {}).get("slow") is not None:
        weights = [
            line.split()
            for line in (run / "errors.txt").read_text().splitlines()
            if line.startswith("RESP ")
        ]
        check(
            weights and all(len(w) == 3 and 0 <= float(w[2]) <= 1 for w in weights),
            "missing response log",
        )
        data["slow_weight_p10_p50_p90"] = np.percentile(
            [float(w[2]) for w in weights], [10, 50, 90]
        ).tolist()
    checks["physical_margin"] = data["physical_margin_m"] >= 0.2
    checks["simulator"] = (run / "states.txt").read_bytes().endswith(b"DONE\n")
    if not checks["simulator"]:
        data.update(finished=False, full_s=None, gate_interval_s=None)
    fields = "tick dual single late reject coast max_age first_stop lost degraded jumps delays stop".split()
    logs = [
        list(map(int, s.split()[1:]))
        for s in (run / "errors.txt").read_text().splitlines()
        if s.startswith("OBS ")
    ]
    check(logs and all(len(row) == len(fields) for row in logs), "missing observation log")
    if c.get("tuning", {}).get("slow") is not None:
        check([int(w[1]) for w in weights] == [r[0] for r in logs], "response clock mismatch")
    obs = dict(zip(fields, logs[-1]))
    data["observer"] = obs
    mode = c["mode"]
    if c.get("tuning", {}).get("telemetry"):
        records = [
            s.split()[1:]
            for s in (run / "errors.txt").read_text().splitlines()
            if s.startswith("EST ")
        ]
        loss = None
        if c.get("receiver") is not None:
            from .pix_gnss import audit_receiver, config, scenario

            meta = c["receiver"]
            check(
                receiver_profiles is not None
                and digest(receiver_profiles) == plan["profiles_digest"],
                "missing or changed GNSS scenarios",
            )
            profile = scenario(
                a,
                json.loads(receiver_profiles.read_text()),
                meta["direction"],
                meta["seed"],
                meta["stress"],
            )
            check(sha(config(a, profile)) == meta["sha256"], "wrong GNSS scenario")
            data["receiver_stats"], loss = audit_receiver(q, records, a, profile, meta["screen"])
            records = [r[:6] for r in records]
        data.update(
            pose_errors(q, records, mode, c["tuning"].get("spatial", False), receiver_loss=loss)
        )
    expected = {
        1: (),
        2: ("lost",),
        3: ("degraded",),
        4: ("delays",),
        5: ("jumps",),
        6: ("lost", "degraded", "jumps", "delays"),
        7: ("lost",),
        8: ("delays", "late"),
    }[mode]
    checks["injected"] = (
        all(obs[k] > 0 for k in expected) and obs["dual"] > 0 and 0 <= len(q) - 1 - obs["tick"] < 51
    )
    if c.get("tuning", {}).get("displaced") is not None:
        checks["single_source_jump"] = mode == 7 and obs["jumps"] > 0 and obs["reject"] > 0
    if mode <= 6:
        if plan.get("study") == "performance":
            for metric in (
                "lateral_p95_m",
                "lateral_max_m",
                "steering_limit_fraction",
                "brake_limit_fraction",
            ):
                checks[metric] = data[metric] <= plan["limits"][metric]
        checks["continuous"] = obs["first_stop"] == -1
        checks["time"] = bool(
            data["finished"]
            and data["full_s"] < plan["goal_s"]
            and data["gate_interval_s"] is not None
            and data["gate_interval_s"] < plan["goal_s"]
        )
    else:
        # A forced stop is an independent test, never a completed racing lap.
        for k in ("steady", "stopped_at_end"):
            del checks[k]
        start = obs["first_stop"]
        dt = (start - 2600) * 0.02
        checks["deadline"] = bool(0 <= dt <= 0.32 and obs["stop"] and q[2600, 5] > 2.0)
        checks["latched"] = bool(
            start > 0
            and len(q) > start + 50
            and np.all(q[start:, 7] == 0)
            and np.all(q[start:, 8] > 0)
            and max(abs(q[-51:, 5])) < 0.05
            and not data["finished"]
        )
        data["brake_delay_s"] = dt
        data["stop_distance_m"] = float(np.linalg.norm(np.diff(q[2600:, 1:3], axis=0), axis=1).sum())
        data["fault_speed_mps"] = float(q[2600, 5])
        if "stop_distance_m" in plan["limits"]:
            checks["distance"] = data["stop_distance_m"] <= plan["limits"]["stop_distance_m"]
    data["passed"] = all(checks.values())
    save(run / "metrics.json", data)
    return data


def summarize(out, plan, results):
    laps = [r for r in results if r.get("candidate", r["protected"]) and r["mode"] <= 6]
    negatives = [r for r in results if r["mode"] > 6]
    repeats = [r["trace_sha256"] for r in laps if r["mode"] == 1]
    identical = len(repeats) == 2 and repeats[0] == repeats[1]
    summary = dict(
        diagnostic_only=True,
        recorded=len(results),
        results=results,
        identical_repeats=identical,
        protected_laps=sum(r["passed"] for r in laps),
        stops=sum(r["passed"] for r in negatives),
        candidate_passed=identical
        and len(results) == len(plan["cases"]) == len(scenarios())
        and plan["cases"] == scenarios(plan.get("variable", False))
        and all(r["passed"] for r in laps + negatives),
    )
    save(out / "summary.json", summary)
    return summary


def check_geometry(geometry, plan):
    meta = json.loads((geometry / "manifest.json").read_text())
    check(
        meta["source_manifest"] == plan["manifest_sha256"]
        and meta["products"][ROAD] == plan["joint_sha256"]
        and meta["products"]["edges.npz"] == plan["edges_sha256"]
        and all(digest(geometry / f) == h for f, h in meta["products"].items()),
        "changed road product",
    )


def held_bounds(geometry, limits):
    evidence = np.load(geometry / "checks.npz")
    check(np.array_equal(evidence["bounds"], limits), "different edge table")
    interior = np.minimum(evidence["held_up"], evidence["held_down"])
    # Only where the two independent observations agree within 30 cm,
    # move each side inward to the stricter of the two. Retain the deployed
    # edge everywhere else. This includes isolated, potentially false returns.
    observed = np.where(evidence["held_ok"], interior, np.inf)
    return np.minimum(limits, observed[np.arange(len(limits)) // 4])


def check_trajectories(out, summary):
    """Sensitivity only. Never feed the held-out estimates back to the QP."""
    plan = json.loads((out / "plan.json").read_text())
    geometry = out.parent / plan["geometry"]
    check_geometry(geometry, plan)
    raw = (out / ROAD).read_bytes()
    check(sha(raw) == plan["joint_sha256"], "wrong study road")
    center, limits = pix_score.read_surface(raw, variable=True)
    conservative = held_bounds(geometry, limits)
    checks = []
    for row in summary["results"]:
        run = out.parent / row["run"]
        q = pix_score.load(run, row["variant"], plan["profiles"][row["key"]], allow_abort=True)
        check(sha(q.tobytes()) == row["trace_sha256"], "changed study telemetry")
        m = pix_score.physical_margin(q, center, conservative, trace=True)
        trace = np.loadtxt(run / "metrics.csv", delimiter=",", skiprows=1)
        checks.append(
            dict(
                key=row["key"],
                candidate=row["candidate"],
                model_m=row["physical_margin_m"],
                stricter_m=float(m.min()),
                at_m=float(trace[m.argmin(), 1]),
                under_20cm_s=float(0.02 * (m < 0.20).sum()),
            )
        )
    save(out / "edge-holdout.json", dict(secondary_check=True, results=checks))
    return checks


def review(out):
    plan = json.loads((out / "plan.json").read_bytes())
    a, e, stats, *_ = references()
    assets = out.parent / plan["reconstruction"]
    variable = plan.get("variable", False)
    if variable:
        check(
            digest(out.parent / plan["geometry"] / "edges.npz") == plan["edges_sha256"]
            and plan["limits"]["candidate_clearance_m"] == 0.40,
            "changed edge study",
        )
    check(
        digest(out / ROAD) == plan["joint_sha256"]
        and plan["cases"] == scenarios(variable)
        and plan["goal_s"] == 970.838
        and plan["limits"]["stop_distance_m"] == 40.0
        and stats["gates_s_m"] == plan["alignment"]["gates_s_m"]
        and digest(assets / "manifest.json") == plan["manifest_sha256"]
        and digest(assets / "observations.csv") == plan["replay_sha256"]
        and packets(a, assets / "observations.csv") == (out / "observations").read_bytes()
        and packets(a, assets / "replicate" / "observations.csv") == (out / "replicate").read_bytes()
        and digest(out / "replicate") == plan["replicate_sha256"]
        and digest(out / "observations") == plan["observations_sha256"],
        "changed replay assets",
    )
    raw = (out / ROAD).read_bytes()
    center, limits = (
        pix_score.read_surface(raw, variable=True) if variable else (pix_score.read_surface(raw), None)
    )
    refs = profiles(a, e, center, limits)
    check(
        all(recorded_digest(plan, refs[c["profile"]]) == plan["profiles"][c["key"]] for c in plan["cases"]),
        "changed paired trajectory",
    )
    runs = [s.split() for s in (out / "runs.txt").read_text().splitlines()]
    check(
        len(runs) <= len(plan["cases"]) and len(set(x[1] for x in runs)) == len(runs),
        "unexpected trials",
    )
    results = []
    for (key, name), case in zip(runs, plan["cases"]):
        check(
            key == case["key"] and Path(name).name == name and name.startswith(case["variant"] + "-"),
            "trial order",
        )
        results.append(score(a, e, center, plan, case, out.parent / name, limits))
    summary = summarize(out, plan, results)
    if variable:
        check_trajectories(out, summary)
    return summary


def sensitivity(out):
    """Isolate observation handling from the line/speed change on the same plant."""
    plan = json.loads((out / "plan.json").read_text())
    results = json.loads((out / "summary.json").read_text())["results"]
    donors = {row["key"]: row for row in results}
    check(
        plan["cases"] == scenarios() and len(results) == len(scenarios()),
        "need complete paired results",
    )
    a, e, *_ = references()
    raw = (out / ROAD).read_bytes()
    center = pix_score.read_surface(raw)
    joint = gzip.compress(raw, compresslevel=5, mtime=0)
    obs = (out / "observations").read_bytes()
    check(
        sha(joint) == plan["payload_sha256"] and sha(obs) == plan["observations_sha256"],
        "changed inputs",
    )
    aux = Path(tempfile.mkdtemp(prefix="factor-", dir=out))
    print(aux, flush=True)
    tasks = []
    for donor in ("shadow_protected", "shadow_control", "mixed_protected"):
        d = donors[donor]
        key = "swap_" + donor
        c = dict(
            key=key,
            variant=d["variant"],
            protected=not d["protected"],
            mode=d["mode"],
            profile=d["profile"],
            donor=donor,
        )
        plan["profiles"][key] = plan["profiles"][donor]
        plan["methods"][key] = plan["methods"][donor]
        tasks.append(c)
    plan["cases"] = tasks
    plan["factor_source"] = digest(Path(__file__))
    save(aux / "plan.json", plan)
    swaps = []
    for c in tasks:
        reference = (out.parent / donors[c["donor"]]["run"] / "reference.csv").read_bytes()
        check(sha(reference) == plan["profiles"][c["key"]], "changed donor")
        run = pix.trial(
            c["variant"],
            reference,
            plan["source"],
            True,
            controller="lqt",
            research=True,
            joint=joint,
            replay=(c["mode"], c["protected"], obs),
        )
        with (aux / "runs.txt").open("a") as f:
            print(c["key"], run.name, file=f)
        row = score(a, e, center, plan, c, run)
        print(
            c["key"],
            row["passed"],
            row["full_s"],
            row["final_s_m"],
            row["observer"]["first_stop"],
            flush=True,
        )
        swaps.append(row)
        save(aux / "summary.json", dict(diagnostic_only=True, results=swaps))
    return aux
