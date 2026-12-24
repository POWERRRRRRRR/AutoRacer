"""Independent 3D road projection and screening of native CarMaker plant traces."""

import hashlib
import json
import re
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree

from . import pix_vehicle as car
from .pix_course import CAP, checked, clearance, decode, geometry, historical, recorded_csv, recorded_digest


def load(run, variant, reference=None, *, allow_abort=False):
    info = json.loads((run / "inputs.json").read_bytes())
    if variant != info["variant"]:
        raise ValueError("wrong variant")
    for name in ("Vehicle", "Tire", "spec.h"):
        checked(run / name, info["inputs"][name])
    packed = info["inputs"]
    if "pix_reference.h" in packed:
        if "reference" in packed or packed.get("reference.csv") != reference:
            raise ValueError("wrong reference")
        if reference is not None:
            checked(run / "reference.csv", reference)
    elif "reference.csv" in packed or packed.get("reference") != reference:
        raise ValueError("wrong reference")
    rows = (run / "states.txt").read_bytes().splitlines()
    if (
        not re.fullmatch(rb"PACKAGE autoracer-pix\.[a-z0-9_]{8}", rows[0])
        or not re.fullmatch(rb"TRIAL trial-[a-z0-9_]{8}", rows[1])
        or (rows[-1] != b"DONE" and not (allow_abort and rows[-1] == b"ABORT"))
        or any(not r.startswith(b"S ") for r in rows[2:-1])
    ):
        raise ValueError("incomplete simulator response")
    q = np.loadtxt([r[2:] for r in rows[2:-1]])
    if (
        q.ndim != 2
        or q.shape[1] != 26
        or not np.isfinite(q).all()
        or q[0, 0] != 0
        or not np.allclose(np.diff(q[:, 0]), 0.02, atol=1e-5)
        or np.any(np.diff(q[:, 23:], axis=0) < 0)
        or np.any(q[:, 23] + 1e-5 < abs(q[:, 5]))
    ):
        raise ValueError("invalid states, clock gap or speed peak")
    return q


def bench(q):
    t, v, wheels = q[:, 0], q[:, 5], q[:, 15:19]
    start = np.flatnonzero(q[:, 7] > 0)[0]
    reached = np.flatnonzero(v >= 30 / 3.6)
    elapsed = float(t[reached[0]] - t[start]) if len(reached) else None
    brake = np.flatnonzero(q[:, 8] > 0)[0]
    rest = np.flatnonzero((t > t[brake]) & (abs(v) < 0.05))
    angles = wheels[np.argmin(abs(t - 7))]
    response = np.flatnonzero(abs(wheels[:, 0]) > 0.001)
    load = float(q[0, 19:23].sum())
    checks = dict(
        weight=abs(load - 9.806 * 450) < 15,
        drive=bool(np.all(q[:, 11:15].max(0) > 50)),
        acceleration=elapsed is not None and abs(elapsed - 4.5) < 0.25,
        steering=bool(
            np.max(abs(wheels[t < 6])) < 0.001
            and np.min(angles[:2]) > 0.025
            and np.max(angles[2:]) < -0.01
            and np.max(abs(wheels[-1])) < 0.001
        ),
        stopped=bool(len(rest) and np.max(abs(v[-51:])) < 0.05),
    )
    return dict(
        checks=checks,
        passed=all(checks.values()),
        initial_load_n=load,
        zero_to_30_kmh_s=elapsed,
        torque_max_nm=q[:, 11:15].max(0).tolist(),
        wheel_angle_deg=np.degrees(angles).tolist(),
        steering_onset_s=float(t[response[0]] - t[np.flatnonzero(q[:, 9] > 0)[0]])
        if len(response)
        else None,
        brake_initial_mps=float(v[brake]),
        brake_distance_m=float(np.trapz(v[brake : rest[0] + 1], t[brake : rest[0] + 1]))
        if len(rest)
        else None,
    )


def project(points, road):
    # Use height to select the correct layer. Refine with the adjacent segments in XY.
    _, index = cKDTree(road).query(points)
    best = np.full(len(index), np.inf)
    station = np.zeros(len(index))
    for k in (-1, 0):
        i = np.clip(index + k, 0, len(road) - 2)
        seg = road[i + 1, :2] - road[i, :2]
        rel = points[:, :2] - road[i, :2]
        f = np.clip((seg * rel).sum(1) / (seg * seg).sum(1), 0.0, 1.0)
        d = np.linalg.norm(rel - f[:, None] * seg, axis=1)
        station = np.where(d < best, i + f, station)
        best = np.minimum(best, d)
    return station


def evaluate(a, e, gates, ref, q, *, peak_limit=CAP + 0.5):
    t, xyz, yaw, v = q[:, 0], q[:, 1:4], q[:, 4], q[:, 5]
    road = a[:, 1:4]
    idx = np.arange(len(a))
    u = project(xyz, road)

    def at(data, where=u):
        return np.interp(where, idx, data)

    s = at(a[:, 0])
    hd = at(np.unwrap(a[:, 4]))
    side = -(xyz[:, 0] - at(a[:, 1])) * np.sin(hd) + (xyz[:, 1] - at(a[:, 2])) * np.cos(hd)
    bounds = np.c_[np.zeros((len(t), 6)), at(e[:, 6]), at(e[:, 7])]
    margin = clearance(bounds, side, yaw - hd)
    dz = abs(xyz[:, 2] - at(a[:, 3]))
    # Check the actual corners against the corresponding original cross sections as well.
    cs, sn = np.cos(yaw), np.sin(yaw)
    for dx in (-car.LENGTH / 2, car.LENGTH / 2):
        for dy in (-car.WIDTH / 2, car.WIDTH / 2):
            corner = xyz + np.c_[dx * cs - dy * sn, dx * sn + dy * cs, np.zeros(len(t))]
            w = project(corner, road)
            if np.max(abs(w - u)) > 12:
                raise ValueError("corner layer mismatch")
            h = at(np.unwrap(a[:, 4]), w)
            lat = -(corner[:, 0] - at(a[:, 1], w)) * np.sin(h) + (
                corner[:, 1] - at(a[:, 2], w)
            ) * np.cos(h)
            margin = np.minimum(margin, np.minimum(at(e[:, 6], w) - lat, at(e[:, 7], w) + lat))
    length, h, k = geometry(ref[:, :2])
    j = project(xyz, np.c_[ref[:, :2], a[:, 3]])
    target = at(ref[:, 2], j)
    acc = at(np.gradient(ref[:, 2] ** 2 / 2, length), j)
    err = np.abs(v - target)
    moving = (target > 0.5) & (abs(acc) < 0.2) & (s < a[-1, 0] - 5)
    steady = moving & (t - np.maximum.accumulate(np.where(moving, 0, t)) >= 1.02)
    angle = at(h, j)
    heading = np.abs(np.degrees(np.angle(np.exp(1j * (yaw - angle)))))
    lateral = abs(
        (xyz[:, 1] - at(ref[:, 1], j)) * np.cos(angle)
        - (xyz[:, 0] - at(ref[:, 0], j)) * np.sin(angle)
    )
    ordered = bool(
        s[0] < 3
        and np.max(abs(np.diff(s))) < 1.5
        and max(dz) < 1.0
        and np.max(np.maximum.accumulate(s) - s) < 1.0
    )
    finished = bool(ordered and abs(s[-1] - a[-1, 0]) < 1.0 and np.max(abs(v[-51:])) < 0.05)
    timed = finished and s[0] < gates[0] < gates[1] < s[-1]
    gate_time = np.interp(gates, np.maximum.accumulate(s), t) if timed else None
    unloaded = q[-1, 24]
    checks = dict(
        progress=ordered,
        stopped_at_end=finished,
        margin=bool(margin.min() >= 0.2),
        speed=bool(q[-1, 23] <= peak_limit),
        heading=bool(heading.max() <= 8),
        steady=bool(steady.any() and err[steady].max() <= 1.0),
        contact=bool(unloaded == 0),
    )
    steering = q[:, 15:19]
    bend = np.mean(steering[:, :2],axis=1) - np.mean(steering[:, 2:],axis=1)
    stops = np.where(bend[:,None] * [1,-1,1,-1] > 0,30.,27.)
    data = dict(
        checks=checks,
        passed=all(checks.values()),
        finished=finished,
        final_s_m=float(s[-1]),
        full_s=float(t[-1] - t[0]) if finished else None,
        finish_line_s=float(np.interp(a[-1, 0] - 1.0, np.maximum.accumulate(s), t))
        if finished
        else None,
        gate_interval_s=float(np.diff(gate_time)[0]) if timed else None,
        peak_speed_mps=float(q[-1, 23]),
        min_margin_m=float(margin.min()),
        min_margin_at_m=float(s[margin.argmin()]),
        peak_heading_deg=float(heading.max()),
        heading_at_m=float(s[heading.argmax()]),
        lateral_p95_m=float(np.percentile(lateral, 95)),
        lateral_max_m=float(lateral.max()),
        steady_error_mps=float(err[steady].max()) if steady.any() else None,
        speed_mae_mps=float(np.mean(err)),
        unloaded_s=float(unloaded),
        longest_unloaded_s=float(q[-1, 25]),
        unload_stations_m=np.unique(np.rint(s[np.r_[False, np.diff(q[:, 24]) > 0]])).tolist(),
        steering_limit_fraction=float(
            np.mean(np.any(abs(steering) >= np.radians(stops) - 1.0e-5, axis=1))
        ),
        brake_limit_fraction=float(np.mean(q[:, 8] >= 0.85)),
    )
    return data, np.c_[t, s, v, target, margin, lateral, heading, q[:, 24]]


def audit_study(plan, run, variant, key, ref):
    """Check what was actually compiled, including the training/test boundary."""
    controller, surface = plan["methods"][key]
    inputs = json.loads((run / "inputs.json").read_bytes())["inputs"]
    for packed, src in (
        ("driver.cpp", "pix_driver.cpp"),
        ("plant.py", "pix_plant.py"),
        ("native.py", "native.py"),
        ("pix_vehicle.py", "pix_vehicle.py"),
    ):
        if inputs[packed] != plan["source"][src]:
            raise ValueError("mismatched experiment source")
    if not historical(plan) and inputs.get("pix_reference.h") != plan["source"]["pix_reference.h"]:
        raise ValueError("wrong route reader")
    data = recorded_csv(run, plan, plan["profiles"][key], learning=controller.endswith("ilc"))
    if not np.array_equal(ref, decode(data, learning=controller.endswith("ilc"))):
        raise ValueError("scored route differs from deployed reference")
    v = car.Variant(**plan["model_variants"][variant])
    flags = (run / "spec.h").read_text()
    expected = dict(
        long_preview=True,
        research=True,
        predictive=controller.startswith("lqt"),
        learning=controller.endswith("ilc"),
        error_cap=controller == "thu",
        use_map=controller == "map",
        observation_stress=variant in plan["stress"],
    )
    for name, value in expected.items():
        if f"constexpr bool {name}={str(value).lower()};" not in flags:
            raise ValueError("wrong controller setting: " + name)
    if controller == "map":
        line = "steering_map[20]={" + ",".join(str(float(x)) for x in plan["steering_map"]) + "};"
        if line not in flags:
            raise ValueError("wrong steering lookup")
    if ref.shape != (21305, 5 if expected["learning"] else 4) or not np.isfinite(ref).all():
        raise ValueError("unexpected profile")
    if surface not in ("native", "section"):
        raise ValueError("unexpected contact hypothesis")
    extra = "TireCPMod.Kind = PIXSection 1\n" if surface == "section" else ""
    if (
        (run / "Tire").read_text() != car.tire(v) + extra
        or (run / "Vehicle").read_text() != car.vehicle(v)
        or not flags.startswith(car.header(v))
    ):
        raise ValueError("wrong plant or tire contact")
    if plan.get("mode") == "rebuild":
        from .pix_surface import ROAD

        joint = key == "joint"
        label = ROAD if joint else car.ROAD
        road = plan["joint_sha256"] if joint else car.ROAD_HASH
        log = (run / "errors.txt").read_text().splitlines()
        if (
            key not in ("original", "joint")
            or plan["profiles"]["original"] != plan["profiles"]["joint"]
            or inputs.get("joint.gz") != (plan["payload_sha256"] if joint else None)
            or [line for line in log if line.startswith("ROAD ")] != [f"ROAD {label} {road}"]
        ):
            raise ValueError("wrong paired surface or reference")
    elif plan.get("mode") == "robust":
        from .pix_surface import ROAD

        (case,) = [x for x in plan["cases"] if x["key"] == key]
        flag = str(case["protected"]).lower()
        label = f"ROAD {ROAD} {plan['joint_sha256']}"
        log = (run / "errors.txt").read_text().splitlines()
        tuning = car.performance_header(**case.get("tuning", {}))
        receiver = case.get("receiver")
        if receiver is not None:
            if (case["mode"] != 2 or not case["protected"] or type(receiver["screen"]) is not bool
                    or inputs.get("gnss_config.h") != receiver["sha256"]
                    or inputs.get("pix_gnss.h") != plan["source"]["pix_gnss.h"]):
                raise ValueError("wrong GNSS receiver")
            tuning += f"#define PIX_RECEIVER {2 if receiver['screen'] else 1}\n"
        elif "pix_gnss.h" in inputs or "gnss_config.h" in inputs:
            raise ValueError("unexpected GNSS receiver")
        if flags.count("#define PIX_") != 1 + tuning.count("#define PIX_") or not flags.endswith(
            tuning
            + f"#define PIX_REPLAY 1\nconstexpr int scenario={case['mode']};\nconstexpr bool protected_mode={flag};\n"
        ):
            raise ValueError("wrong response or filter configuration")
        if (
            case["variant"] != variant
            or inputs.get("pose_filter.hpp") != plan["source"].get("pose_filter.hpp")
            or inputs.get("pix_selection.h")
            != (
                plan["source"]["pix_selection.h"]
                if case.get("tuning", {}).get("selection") is not None
                else None
            )
            or inputs.get("pix_observer.h") != plan["source"]["pix_observer.h"]
            or inputs.get("observations")
            != plan[
                "replicate_sha256"
                if key == "replicate" or case.get("second")
                else "observations_sha256"
            ]
            or inputs.get("joint.gz") != plan["payload_sha256"]
            or [x for x in log if x.startswith("ROAD ")] != [label]
        ):
            raise ValueError("wrong observation stream, filter or road")
    elif key != "no_line" and not np.array_equal(
        ref[:, :4], decode(recorded_csv(run.parent / plan["training"]["run"], plan, plan["profiles"]["predict"]))
    ):
        raise ValueError("mismatched paired reference")
    log = (run / "errors.txt").read_text()
    jumps = [
        abs(float(x) - float(y)) for x, y in re.findall(r"before=([-0-9.]+) after=([-0-9.]+)", log)
    ]
    patches = re.findall(r"^FOOTPRINT (\d+) (\d+) ([0-9.]+) ([0-9.]+)", log, re.M)
    if surface == "section" and (run / "states.txt").read_bytes().endswith(b"DONE\n"):
        if {int(r[0]) for r in patches if int(r[1]) > 0} != set(range(4)):
            raise ValueError("missing contact measurements")
    elif surface == "native" and patches:
        raise ValueError("unexpected contact measurements")
    return dict(
        controller=controller,
        surface=surface,
        observation_stress=expected["observation_stress"],
        contact_step_over_3mm_max_m=max(jumps, default=None),
        contact_model_max_delta_m=max((float(r[2]) for r in patches), default=None),
        diagnostics_sha256=hashlib.sha256((run / "errors.txt").read_bytes()).hexdigest(),
    )


def audit_training(out, plan, runs, a):
    from .pix_course import encode, learned_correction, steering_map

    training = plan["training"]
    if (
        not runs
        or not re.fullmatch(r"nominal-[a-z0-9_]{8}", training["run"])
        or runs[0].split() != ["nominal", "predict", training["run"]]
    ):
        raise ValueError("training must be the nominal reference run")
    run = out.parent / training["run"]
    checked(run / "states.txt", training["states_sha256"])
    q = load(run, "nominal", plan["profiles"]["predict"])
    ref = decode(recorded_csv(out, plan, plan["profiles"]["predict"], "predict"))
    digest = recorded_digest(plan, encode(learned_correction(a, ref, q)))
    if any(plan["profiles"][k] != digest for k in ("learn", "interp_learn")) or not np.allclose(
        steering_map(q), plan["steering_map"], rtol=0, atol=1e-12
    ):
        raise ValueError("learned settings not reproducible from nominal trace")


def read_surface(raw, *, variable=False):
    """Re-read the road actually deployed, without depending on the fitted numpy arrays."""
    lines = raw.decode().splitlines()

    def table(label):
        start = lines.index(label) + 1
        return np.loadtxt(lines[start : start + 42663])

    curve = table("Link.0.Seg.0.Curve.Points:")
    elevation = table("Link.0.ElevationProfile.Height.Points:")
    if variable:
        from .pix_edges import decode

        if not np.array_equal(curve[:, -1], elevation[:, 2]) or np.any(np.diff(curve[:, -1]) <= 0):
            raise ValueError("inconsistent road sections")
        return np.c_[curve[:, 2:4], elevation[:, 4]], decode(lines, curve[:, -1])
    for side in "LR":
        start = lines.index(f"Link.0.LaneSection.0.Lane{side}.0.Width.Points:") + 1
        if any(float(line.split()[4]) != 3.5 for line in lines[start : start + 2]):
            raise ValueError("unexpected lane width")
    if (
        not np.array_equal(curve[:, -1], elevation[:, 2])
        or np.any(np.diff(curve[:, -1]) <= 0)
        or "Link.0.LateralCenterLineOffset.Points:\n\t42673 0 0 0 1.75 0 0 0 4\n\t42674 0 0 1 1.75 0 0 0 4"
        not in raw.decode()
    ):
        raise ValueError("inconsistent road sections")
    return np.c_[curve[:, 2:4], elevation[:, 4]]


def physical_margin(q, center, limits=None, *, trace=False):
    """Test all four body corners against both edges of the deployed road."""
    xyz, yaw = q[:, 1:4], q[:, 4]
    sn, cs = np.sin(yaw), np.cos(yaw)
    dx, dy = np.gradient(center[:, :2], axis=0).T
    theta = np.unwrap(np.arctan2(dy, dx))
    idx = np.arange(len(center))
    margin = np.full(len(q), np.inf)
    for x in (-car.LENGTH / 2, car.LENGTH / 2):
        for y in (-car.WIDTH / 2, car.WIDTH / 2):
            p = xyz + np.c_[x * cs - y * sn, x * sn + y * cs, np.zeros(len(q))]
            s = project(p, center)
            rot = np.interp(s, idx, theta)
            lat = (p[:, 1] - np.interp(s, idx, center[:, 1])) * np.cos(rot) - (
                p[:, 0] - np.interp(s, idx, center[:, 0])
            ) * np.sin(rot)
            left, right = (
                (5.25, 1.75) if limits is None else (np.interp(s, idx, col) for col in limits.T)
            )
            margin = np.minimum(margin, np.minimum(left - lat, lat + right))
    return margin if trace else float(np.min(margin))


def review(out):
    from .pix_course import inputs

    plan = json.loads((out / "plan.json").read_bytes())
    if plan["mode"] != "bench":
        if plan["road"] != car.ROAD_HASH:
            raise ValueError("unexpected road")
        a, e, _ = inputs()
    runs = (out / "runs.txt").read_text().splitlines()
    if len(runs) > len(plan["cases"]):
        raise ValueError("extra runs")
    rebuild = plan["mode"] == "rebuild"
    study = plan["mode"] in ("methods", "holdout", "rebuild")
    if rebuild:
        from .pix_surface import ROAD

        expected = [
            [v, k]
            for v in ("nominal", "combined", *car.HOLDOUT, "nominal")
            for k in ("original", "joint")
        ]
        if (
            plan["cases"] != expected
            or plan["methods"] != {k: ["lqt", "native"] for k in ("original", "joint")}
            or plan["stress"] != ["drift"]
            or plan["goal_s"] != 970.838
        ):
            raise ValueError("changed reconstruction controls")
        center = read_surface(checked(out / ROAD, plan["joint_sha256"]))
    elif study:
        audit_training(out, plan, runs, a)
    results = []
    for case, row in zip(plan["cases"], runs):
        variant, key, name = row.split()
        if [variant, key] != case or not re.fullmatch(re.escape(variant) + r"-[a-z0-9_]{8}", name):
            raise ValueError("unexpected trial")
        run = out.parent / name
        digest = plan["profiles"].get(key)
        q = load(run, variant, digest, allow_abort=True)
        success = (run / "states.txt").read_bytes().endswith(b"DONE\n")
        if key == "pad":
            data = bench(q)
        else:
            learning = plan.get("methods", {}).get(key, [""])[0].endswith("ilc")
            ref = decode(recorded_csv(out, plan, digest, key, learning=learning), learning=learning)
            data, trace = evaluate(a, e, plan["alignment"]["gates_s_m"], ref, q)
            np.savetxt(
                run / "metrics.csv",
                trace,
                fmt="%.6f",
                delimiter=",",
                comments="",
                header="time_s,road_s_m,speed,target,margin,lateral,heading_deg,unloaded_s",
            )
        data["checks"]["simulator"] = success
        if rebuild:
            data["min_sampled_load_n"] = float(q[:, 19:23].min())
            data["trace_sha256"] = hashlib.sha256(q.tobytes()).hexdigest()
            if key == "joint":
                data["physical_margin_m"] = physical_margin(q, center)
                data["checks"]["physical_margin"] = data["physical_margin_m"] >= 0.20
                data["passed"] = data["passed"] and data["checks"]["physical_margin"]
        if not success:
            data.update(
                passed=False, finished=False, gate_interval_s=None, full_s=None, finish_line_s=None
            )
        if study:
            data.update(audit_study(plan, run, variant, key, ref))
            data["time_goal"] = bool(
                data["finished"]
                and data["gate_interval_s"] is not None
                and data["full_s"] < plan["goal_s"]
                and data["gate_interval_s"] < plan["goal_s"]
            )
            data["native_goal"] = (
                data["surface"] == "native" and data["passed"] and data["time_goal"]
            )
            data["training"] = not rebuild and name == plan["training"]["run"]
        data.update(
            variant=variant,
            profile=key,
            run=name,
            states_sha256=hashlib.sha256((run / "states.txt").read_bytes()).hexdigest(),
        )
        (run / "metrics.json").write_text(json.dumps(data, indent=2))
        results.append(data)
    summary = dict(
        diagnostic_only=True,
        planned=len(plan["cases"]),
        recorded=len(results),
        completed=sum(r.get("finished", r["passed"]) for r in results),
        results=results,
        passed=len(results) == len(plan["cases"])
        and bool(results)
        and all(r["passed"] for r in results),
    )
    if rebuild:
        summary["by_road"] = {}
        for key in ("original", "joint"):
            rows = [r for r in results if r["profile"] == key]
            summary["by_road"][key] = dict(
                recorded=len(rows),
                completed=sum(r["finished"] for r in rows),
                passed=sum(r["native_goal"] for r in rows),
                contact=sum(r["checks"]["contact"] for r in rows),
            )
            repeats = [r["trace_sha256"] for r in rows if r["variant"] == "nominal"]
            summary["by_road"][key]["identical_repeats"] = (
                len(repeats) == 2 and len(set(repeats)) == 1
            )
        summary["passed"] = summary["passed"] and all(r["time_goal"] for r in results)
        candidate = summary["by_road"]["joint"]
        summary["candidate_passed"] = (
            candidate["passed"] == 6
            and candidate["identical_repeats"]
            and len(results) == len(plan["cases"]) == 12
        )
    elif study:
        from .pix_registration import evaluate_registration

        summary["passed"] = summary["passed"] and all(r["time_goal"] for r in results)
        summary["by_surface"] = {}
        for surface in ("native", "section"):
            subset = [
                r
                for r in results
                if r["surface"] == surface and not (plan["mode"] == "holdout" and r["training"])
            ]
            summary["by_surface"][surface] = dict(
                recorded=len(subset),
                completed=sum(r["finished"] for r in subset),
                screened=sum(r["passed"] for r in subset),
                screened_and_timed=sum(r["passed"] and r["time_goal"] for r in subset),
            )
        sample = next(
            (
                r
                for r in results
                if r["variant"] == ("drift" if plan["mode"] == "holdout" else "nominal")
                and r["profile"] == "predict"
                and r["finished"]
            ),
            None,
        )
        if sample:
            q = load(out.parent / sample["run"], sample["variant"], plan["profiles"]["predict"])
            summary["registration"] = dict(
                evaluate_registration(a, e, q, 20261219 if plan["mode"] == "methods" else 20261220),
                run=sample["run"],
            )
        summary["scorer"] = {
            p: hashlib.sha256(Path(__file__).with_name(p).read_bytes()).hexdigest()
            for p in ("pix_score.py", "pix_registration.py", "pix_report.py")
        }
    (out / "summary.json").write_text(json.dumps(summary, indent=2))
    from .pix_report import render

    render(out, summary)
    return summary


def receiver_reference(out, w):
    """Held back from all workers. Same PP7 as /fix, so this measures agreement only."""
    import struct

    from .pix_cloud import check, database, msg_string
    from .pix_sensors import WARMUP, enu

    ts = np.load(out / f"clock{w}.npy")[WARMUP * 5 :]
    samples = []
    tr = enu()
    with database("downhill") as db:
        (topic,) = db.execute("select id from topics where name='/pp7/inspvax'").fetchone()
        for (d,) in db.execute(
            "select data from messages where timestamp between ? and ? and topic_id=? order by timestamp,id",
            (int((ts[0] - 1) * 1e9), int((ts[-1] + 1) * 1e9), topic),
        ):
            sec, ns = struct.unpack_from("<iI", d, 4)
            check(d[24:32] == b"INSPVAX\0", "unexpected reference type")
            _, j = msg_string(d, 32)
            _, j = msg_string(d, j + 8)
            _, j = msg_string(d, 4 + ((j + 7) // 8) * 8 + 8 + 32)
            quality, j = msg_string(d, j)
            pos = 4 + ((j - 4 + 7) // 8) * 8
            lat, lon, h = struct.unpack_from("<ddd", d, pos)
            (az,) = struct.unpack_from("<d", d, pos + 72)
            x, y, _ = tr.transform(lon, lat, h)
            # PP7 heading is along the reverse of travel in this recording.
            samples.append([sec + ns * 1e-9, x, y, np.deg2rad(270 - az), quality == "INS_RTKFIXED"])
    t, x, y, a, fixed = np.array(samples).T
    check(
        t[0] <= ts[0] and ts[-1] <= t[-1] and np.diff(t).min() > 0 and np.diff(t).max() < 0.1,
        "invalid held-out receiver timing",
    )
    ref = np.column_stack([np.interp(ts, t, b) for b in (x, y, np.unwrap(a))])
    return ref, float(np.mean(fixed))


def pose_trial(case, ref, prediction, limits):
    from .pix_localization import evaluate

    batch = np.zeros((1100, 11))
    batch[:, :3] = ref
    if case["outage"]:
        lo, hi = case["outage"]
        batch[lo : hi + 1, 10] = 1
    r = evaluate(batch, prediction, limits)
    # An EKF without a safety output can never satisfy a stop requirement.
    stop_times = np.flatnonzero(prediction[:, 3]) if prediction.shape[1] == 4 else []
    stop = int(stop_times[0]) if len(stop_times) else None
    r["request_tick"] = stop
    if case["expected"] == "stop":
        r["passed"] = stop is not None and 300 <= stop <= 316
        r["outcome"] = (
            "no_stop_output"
            if prediction.shape[1] == 3
            else "missed"
            if stop is None
            else "premature"
            if stop < 300
            else "late"
            if stop > 316
            else "requested"
        )
    else:
        r["outcome"] = (
            "unexpected_stop" if stop is not None else "within" if r["passed"] else "outside"
        )
    return r


def check_scan_receipts(out):
    """Older runs could process the cloud before the matching prior arrived."""
    from . import pix_sensors as sensors
    from .pix_cloud import check

    for mode in ("ndt", "coarse", "sparse"):
        with (out / (mode + ".jsonl")).open() as stream:
            rows = [json.loads(line) for line in stream]
        check(
            len(rows) == len(sensors.OFFSETS) * sensors.SCANS
            and all(
                row.get("prior_confirmed") is True
                and (row["window"], row["frame"]) == divmod(i, sensors.SCANS)
                for i, row in enumerate(rows)
            ),
            "missing NDT prior confirmation or out-of-order frame in " + mode,
        )


def sensor_report(out):
    from . import pix_localization as pl
    from . import pix_sensors as sensors
    from .pix_cloud import check, digest, save

    frozen = json.loads((out / "inputs.json").read_text())
    check(all(digest(out / k) == v for k, v in frozen.items()), "input changed after freeze")
    check_scan_receipts(out)
    schedule = json.loads((out / "schedule.json").read_text())
    cases = schedule["cases"]
    planned = [r for r in cases if r["paired"]]
    all_data = sensors.packets(out)
    data = np.load(out / "paired.npy")
    check(
        len(cases) == len(sensors.OFFSETS) * len(sensors.CASES)
        and np.array_equal(data, all_data[[c["batch"] for c in planned if c["batch"] is not None]]),
        "unpaired input",
    )
    predictions = {name: np.load(out / (name + ".npy"), mmap_mode="r") for name in pl.CPP}
    for mode in pl.ROS_MODES:
        predictions.update(pl.ros_results(out, mode, data))
    check(len(predictions) == 54, "missing estimator configuration")
    held = [receiver_reference(out, w) for w in range(len(sensors.OFFSETS))]
    refs = np.stack([r[0] for r in held])
    np.save(out / "receiver.npy", refs)

    def tally(rows):
        run = [r for r in rows if r["expected"] == "continue"]
        exits = [r for r in rows if r["expected"] == "stop"]
        return dict(
            planned=len(rows),
            completed=sum(r["outcome"] != "not_initialized" for r in rows),
            within=sum(r["passed"] for r in run),
            continue_cases=len(run),
            unexpected_stops=sum(r["outcome"] == "unexpected_stop" for r in run),
            in_time=sum(r["passed"] for r in exits),
            exit_cases=len(exits),
            no_stop_output=sum(r["outcome"] == "no_stop_output" for r in exits),
            worst_cross_p95_m=max(
                (r["cross_p95_m"] for r in run if "cross_p95_m" in r), default=None
            ),
            passed=all(r["passed"] for r in rows),
        )

    methods = {}
    with (out / "scores.jsonl").open("w") as dest:
        for k, pred in predictions.items():
            rr = []
            i = 0
            for c in cases if k in pl.CPP else planned:
                if c["batch"] is None:
                    result = dict(outcome="not_initialized", passed=False)
                else:
                    result = pose_trial(c, refs[c["window"]], pred[i], pl.LIMITS)
                    i += 1
                row = dict(config=k, **c, **result)
                rr.append(row)
                dest.write(json.dumps(row, allow_nan=False) + "\n")
            check(i == len(pred), "prediction count mismatch")
            methods[k] = dict(
                all=tally(rr),
                paired=tally([r for r in rr if r["paired"]]),
                basic=tally([r for r in rr if r["name"] in sensors.CASES[:5]]),
            )
    # Raw matching accuracy and availability are separate. Missing poses stay missing.
    matching = []
    for mode, stats in schedule["scans"].items():
        streams, _ = sensors.load_scans(out, mode)
        for w, x in enumerate(streams):
            valid = x[:, 7] > 0
            ref = refs[w][valid]
            dx, dy, da = (x[valid, 2:5] - ref).T
            cross = abs(dy * np.cos(ref[:, 2]) - dx * np.sin(ref[:, 2]))
            matching.append(
                dict(
                    mode=mode,
                    **stats[w],
                    expected=220,
                    cross_p95_m=float(np.percentile(cross, 95)) if len(cross) else None,
                    heading_p95_deg=float(
                        np.percentile(abs(np.rad2deg(np.arctan2(np.sin(da), np.cos(da)))), 95)
                    )
                    if len(da)
                    else None,
                )
            )
    isolation = json.loads((out / "isolation.json").read_text())
    rematch = json.loads((out / "repeat_matching.json").read_text())
    isolated = (
        isolation["passed"]
        and rematch["passed"]
        and rematch["group"] == isolation["repeat"]
        and set(rematch["results"]) == {"ndt", "coarse", "sparse"}
        and all(
            row["scans"] == sensors.SCANS and row["changed_frames"] == 0
            for row in rematch["results"].values()
        )
    )
    controls = json.loads((out / "commands/summary.json").read_text())["methods"]
    check(
        all(
            digest(out / "commands" / (key + ".npy")) == row["sha256"]
            for key, row in controls.items()
        ),
        "command output changed",
    )
    available = [k for k in pl.CPP if methods[k]["all"]["passed"]]
    report = dict(
        scope="Receiver consistency and offline command checks only. No independent truth or vehicle response.",
        verified_for_driving=False,
        isolation_passed=isolated,
        eligible_for_closed_loop_research=available if isolated else [],
        passed=bool(
            isolated
            and "hybrid" in available
            and len(controls) == 15
            and all(not q["missing_brake"] and not q["route_lost"] for q in controls.values())
        ),
        reference_fixed=[r[1] for r in held],
        matching=matching,
        duplicates_without_commands=bool(
            np.array_equal(predictions["corrected"], predictions["sensor_only"])
        ),
        methods=methods,
        scores_sha256=digest(out / "scores.jsonl"),
        receiver_sha256=digest(out / "receiver.npy"),
    )
    save(out / "summary.json", report)
    return report
