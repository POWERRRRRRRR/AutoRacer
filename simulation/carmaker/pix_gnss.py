"""TM99 receiver simulation. PP7 supplies spatial quality and timing, never a driving pose."""

import hashlib
import json
import struct
import tempfile
from collections import Counter
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree

from . import pix, pix_course, pix_fusion, pix_score
from .pix_cloud import BAGS, check, database, digest, msg_string, save

GEOMETRY = {
    "uphill-poses.npz": "61cd69fdbf542722e3e071df0771b2c8fde56f8705d022b9813347f1889d3e46",
    "downhill-poses.npz": "849edfcb3e30675c17edbcf9a75ee88684d1318c846fffebb10480f4d4679f53",
    "alignment.npz": "74450a10db80343079a84395d4ce258855e8dbd92ebca351afdbcaec7593aceb",
}


def quality(d):
    """Read solution quality from the same CDR layout as pix_cloud.navigation."""
    _, j = msg_string(d, 32)
    _, j = msg_string(d, j + 8)
    _, j = msg_string(d, 4 + ((j + 7) // 8) * 8 + 8 + 32)
    return msg_string(d, j)


def read_receiver(key):
    db = database(key)
    sources = {
        "/pp7/inspvax": "starneto_gps_msgs/msg/Inspvax",
        "/pp7/fix": "sensor_msgs/msg/NavSatFix",
        "/pp7/bestpos": "starneto_gps_msgs/msg/NovatelPosition",
    }
    ins, fixes, best = [], [], {}
    sha = hashlib.sha256()
    try:
        topics = {n: (i, t) for i, n, t in db.execute("select id,name,type from topics")}
        check(all(topics[n][1] == t for n, t in sources.items()), "PP7 topic mismatch")
        imu, nav, pos = [topics[n][0] for n in sources]
        for topic, arrival, d in db.execute(
            "select topic_id,timestamp,data from messages not indexed where topic_id in (?,?,?)",
            (imu, nav, pos),
        ):
            check(d[:2] == b"\x00\x01" and d[16:20] == b"imu\0", "PP7 header")
            sec, ns = struct.unpack_from("<iI", d, 4)
            stamp = sec * 10**9 + ns
            sha.update(struct.pack("<iqI", topic, arrival, len(d)))
            sha.update(d)
            if topic == imu:
                check(d[24:32] == b"INSPVAX\0", "INS identity")
                ins.append((stamp, quality(d)[0]))
            elif topic == nav:
                check(len(d) == 128, "NavSatFix length")
                fixes.append(
                    (
                        stamp,
                        (arrival - stamp) * 1e-9,
                        struct.unpack_from("<b", d, 20)[0],
                        struct.unpack_from("<d", d, 52)[0],
                        struct.unpack_from("<d", d, 84)[0],
                    )
                )
            else:
                check(d[24:32] == b"BESTPOS\0", "BESTPOS identity")
                name, j = quality(d)
                datum, j = msg_string(d, 4 + ((j - 4 + 7) // 8) * 8 + 28)
                check(datum == "WGS84", "BESTPOS datum")
                _, j = msg_string(d, j + 12)
                tracked, used = struct.unpack_from("<BB", d, j + 8)
                best.setdefault(stamp, []).append((name, tracked, used))
    finally:
        db.close()
    check(len(ins) == BAGS[key][2] and len(fixes) > 1000 and len(best) > 1000, "truncated PP7")
    return ins, fixes, best, sha.hexdigest()


PP7 = {
    "uphill": "4c953ce85c8a94805134b0b0d42ca3e782fcafa2d30f2c0a7186013af5698f65",
    "downhill": "23b77720d76b78069912feafb6ac28df3b78174e89c82987f546be91c26a0db4",
}
# Code order expresses the conservative tie-break at a shared map cell.
STATES = ("fixed", "float", "differential", "single", "propagated", "invalid", "recovering")
QUALITY = {"INS_RTKFIXED": 0, "INS_RTKFLOAT": 1, "INS_PSRDIFF": 2, "PROPOGATED": 4}
ARCHIVED = "localization-series-karhzrpt"
PLAN_HASH = "c6aa8ddf592b054ae02310dbf7b4704c5137c12a425e567718be5e5c4fdc4044"
SEEDS = (452, 1823, 7091)
# Frozen engineering assumptions. A covariance field is not a measurement of actual error.
SIGMA = (0.032, 0.14, 0.28, 0.60, 0.45, 0.0, 0.18)
RECOVERY = 50
MAX_AGE = 8


def timing(fixes):
    # Keep the earliest arriving report per receiver epoch. Negative clock offsets
    # are recorded but never used to make a reading available before acquisition.
    unique = {}
    for stamp, age, status, e, n in fixes:
        check(np.isfinite([age, e, n]).all() and min(e, n) >= 0 and status in (-1, 0), "bad fix")
        if stamp not in unique or age < unique[stamp][0]:
            unique[stamp] = (age, status)
    stamps = sorted(unique)
    check(len(stamps) > 1, "missing receiver epochs")
    dt = np.diff(stamps)
    check(np.all(dt % 20000000 == 0) and dt.min() > 0, "off-grid receiver intervals")
    age = np.array([unique[t][0] for t in stamps])
    delay = np.ceil(np.maximum(0, age) / 0.02).astype(int)
    # Integer delay in ticks. A quantized zero is allowed only at/after capture.
    check(max(delay) < 32, "receiver delay outside supported history")
    return (
        np.c_[dt // 20000000, delay[:-1]].astype(int).tolist(),
        dict(
            messages=len(fixes),
            epochs=len(stamps),
            negative_offsets=int((age < 0).sum()),
            delay_ms_p50_p95=(np.percentile(age, [50, 95]) * 1000).tolist(),
            gaps_ticks=dict(Counter(map(int, dt // 20000000))),
        ),
    )


def project_quality(key, folder, axis, reference):
    ins, fixes, best, sha = read_receiver(key)
    check(sha == PP7[key], "unrecognized PP7 recording")
    stamps = np.array([x[0] for x in ins], dtype=np.int64)
    poses = np.load(folder / (key + "-poses.npz"))
    check(
        np.max(abs(poses["time"] - stamps * 1e-9)) < 1e-5 and np.all(np.diff(stamps) >= 0),
        "INS epoch mismatch",
    )
    p = poses["pos"]
    alignment = np.load(folder / "alignment.npz")
    indices = cKDTree(reference).query(p)[1]
    offset = np.stack(
        [
            np.interp(indices, alignment["anchors"], d)
            for d in alignment["offset"][list(BAGS).index(key)].T
        ],
        axis=1,
    )
    u = pix_score.project(p + offset, axis[:, 1:4])
    station = np.interp(u, np.arange(len(axis)), axis[:, 0])
    quality_code = np.array([QUALITY[x[1]] for x in ins])
    check(
        np.array_equal(quality_code == 0, poses["fixed"].astype(bool)), "solution status mismatch"
    )
    periods, stats = timing(fixes)
    check(set(best) == {r[0] for r in fixes}, "missing BESTPOS epoch")
    # INS is continuous at ~100 Hz. Preserve zero-satellite reports even when
    # NavSatFix status looks healthy, and explicitly label absent solutions.
    raw = np.zeros(len(axis), dtype=int)
    np.maximum.at(raw, np.rint(u).astype(int), quality_code)
    missing = set(t for t, _, status, _, _ in fixes if status < 0)
    good = set(t for t, _, status, _, _ in fixes if status >= 0)
    only_invalid = missing - good
    used_zero = 0
    for stamp, values in sorted(best.items()):
        if stamp in only_invalid:
            code = 5
        elif all(n == 0 for _, _, n in values):
            code = 4
            used_zero += 1
        elif all(label == "SINGLE" for label, _, _ in values):
            code = 3
        else:
            continue
        # The observation is held at most one sampling period.
        i, j = stamps.searchsorted([stamp, stamp + 200000000])
        np.maximum.at(raw, np.rint(u[i:j]).astype(int), code)
    spans = {}
    for label, mask in (("propagated", quality_code == 4), ("nonfixed", quality_code != 0)):
        runs = np.flatnonzero(np.diff(np.r_[False, mask, False])).reshape(-1, 2)
        spans[label] = sorted(
            [
                dict(
                    seconds=round((int(stamps[j - 1]) - int(stamps[i])) / 1e9, 3),
                    start_m=float(station[i:j].min()),
                    end_m=float(station[i:j].max()),
                )
                for i, j in runs
            ],
            key=lambda r: -r["seconds"],
        )
    return dict(
        quality=raw.tolist(),
        timing=periods,
        stats=stats,
        sha256=sha,
        states=dict(Counter(n for _, n in ins)),
        intervals=spans,
        zero_used_epochs=sum(all(n == 0 for _, _, n in rows) for rows in best.values()),
        zero_used_with_fix=used_zero,
    )


def profiles(out):
    folder = out.parent / "robust-20261220"
    check(
        all(digest(folder / name) == sha for name, sha in GEOMETRY.items()), "changed PP7 alignment"
    )
    axis = pix_course.inputs()[0]
    reference, _ = pix_fusion.reference()
    data = {k: project_quality(k, folder, axis, reference) for k in BAGS}
    save(out / "profiles.json", data)
    return axis, data


def scenario(axis, profiles, direction, seed, stress, timing_mode="recorded"):
    check(type(seed) is int and 0 < seed < 2**32 and type(stress) is bool, "bad GNSS scenario")
    profile = profiles[direction]
    flags = np.array(profile["quality"], dtype=int)
    n = len(axis)
    check(flags.shape == (n,) and ((flags >= 0) & (flags <= 5)).all(), "quality shape")
    cadence = np.array(profile["timing"], dtype=int)
    check(
        cadence.ndim == 2
        and cadence.shape[1] == 2
        and len(cadence) > 0
        and np.all((cadence[:, 0] >= 10) & (cadence[:, 0] <= 60))
        and np.all((cadence[:, 1] >= 0) & (cadence[:, 1] < 32)),
        "receiver cadence",
    )
    # A random circular start retains bursts and the measured joint distribution.
    rng = np.random.default_rng(seed)
    cadence = np.roll(cadence, int(rng.integers(len(cadence))), axis=0)
    check(timing_mode in ("recorded", "uniform", "delay_only", "gaps_only"), "unknown timing study")
    if timing_mode in ("uniform", "delay_only"):
        cadence[:, 0] = 10
    if timing_mode in ("uniform", "gaps_only"):
        cadence[:, 1] = 0
    fault = {}
    bias = np.zeros(n)
    if stress:
        delta = int(rng.integers(60, 340)) * int(rng.choice([-1, 1]))
        flags = np.interp(np.arange(n) - delta, np.arange(n), flags, left=0, right=0).astype(int)
        start = int(rng.integers(n // 5, 3 * n // 5))
        width = int(rng.integers(150, 360))
        flags[start : start + width] = 5
        # Unreported multipath bias in a separate section, with a discontinuity on return.
        b = int(rng.integers(3 * n // 4, 9 * n // 10))
        amp = float(rng.choice([-1, 1]) * rng.uniform(0.24, 0.48))
        bias[b : b + 240] = amp * np.sin(np.linspace(0, np.pi, 240))
        bias[start + width : start + width + 32] = -amp
        cadence[::113, 1] = 24  # Expired and potentially out-of-order observations.
        fault = dict(shift_cells=delta, loss_cells=[start, start + width], bias_cell=b, bias_m=amp)
    # No recorded coordinates enter the receiver. Axis comes from the static course.
    return dict(
        seed=seed,
        direction=direction,
        stress=stress,
        fault=fault,
        quality=flags,
        cadence=cadence,
        bias=bias,
    )


def config(axis, s):
    def values(row):
        return ",".join(format(float(x), ".12g") for x in row)

    pts = ",".join("{" + values(x) + "}" for x in np.c_[axis[:, 1:3], s["quality"]])
    times = ",".join("{%d,%d}" % tuple(x) for x in s["cadence"])
    return f"""#pragma once
namespace receiver_config {{
constexpr int count={len(axis)}, epochs={len(s["cadence"])}, recovery={RECOVERY}, max_age={MAX_AGE};
constexpr unsigned seed={s["seed"]}u;
constexpr double correlation_s=1.6, sigma[]={{{values(SIGMA)}}};
struct Cell {{double x,y;int mode;}};
struct Timing {{int period,lag;}};
constexpr Cell axis[]={{{pts}}};
constexpr double bias[]={{{values(s["bias"])}}};
constexpr Timing cadence[]={{{times}}};
}}
""".encode()


def expected_stream(cells, s):
    # Independent time-domain audit of capture, delivery, order and quality.
    states = s["quality"][cells].copy()
    tick = np.arange(len(cells))
    last_bad = np.maximum.accumulate(np.where(states != 0, tick, -RECOVERY - 1))
    states[(states == 0) & (tick - last_bad <= RECOVERY)] = 6
    sent = np.full(len(tick), -1)
    received = sent.copy()
    t = 0
    for j in range(len(tick)):
        if t >= len(tick):
            break
        period, delay = s["cadence"][j % len(s["cadence"])]
        sent[t] = t
        if t + delay < len(tick):
            received[t + delay] = t
        t += period
    quality = np.where(received >= 0, states[received], -1)
    fresh = (
        (received >= 0)
        & (received > np.r_[-1, np.maximum.accumulate(received)[:-1]])
        & (tick - received <= MAX_AGE)
    )
    return states, sent, received, quality, fresh


def audit_receiver(q, records, axis, s, screen):
    x = np.asarray(records, dtype=float)
    check(
        x.shape == (len(q), 14) and np.isfinite(x).all() and len(x) > 0,
        "receiver telemetry incomplete",
    )
    check(
        np.array_equal(x[:, 0], np.arange(len(q)))
        and np.array_equal(x[:, 6:12], x[:, 6:12].astype(int)),
        "invalid receiver ticks",
    )
    cells = x[:, 6].astype(int)
    check(
        np.all((cells >= 0) & (cells < len(axis)))
        and abs(cells[0]) <= 6
        and np.all(abs(np.diff(cells)) <= 6),
        "station jumps",
    )
    d = np.linalg.norm(axis[cells, 1:3] - q[:, 1:3], axis=1)
    check(np.max(d) < 10, "off course")
    # A claimed position several metres down the road cannot move an outage.
    for k in (-1, 1):
        adj = axis[np.clip(cells + k, 0, len(axis) - 1), 1:3]
        check(
            np.all(d <= np.linalg.norm(adj - q[:, 1:3], axis=1) + 0.0001), "wrong receiver station"
        )
    states, sent, received, quality, fresh = expected_stream(cells, s)
    check(
        np.array_equal(x[:, 7:11], np.c_[states, sent, received, quality]),
        "receiver timing or quality mismatch",
    )
    lost = (states == 4) | (states == 5)
    check(np.array_equal(x[:, 4], lost), "wrong loss flag")
    used = x[:, 11].astype(bool)
    check(
        np.isin(x[:, 11], [0, 1]).all() and np.all(x[(received < 0) | (quality == 5), 12:] == 0),
        "invalid GNSS payload",
    )
    eligible = fresh & (quality == 0 if screen else quality != 5)
    # Initial scan is required to seed heading. It must not come from the GNSS.
    check(not used[0] and not np.any(used & ~eligible), "invalid, stale or unqualified update")
    check(np.array_equal(used[1:], eligible[1:]), "missing receiver update")
    samples = (received >= 0) & (quality != 5)
    errors = np.linalg.norm(x[samples, 12:] - q[received[samples], 1:3], axis=1)

    def error95(mask):
        values = errors[mask[samples]]
        return float(np.percentile(values, 95)) if len(values) else None

    return dict(
        states={label: int((states == i).sum()) for i, label in enumerate(STATES)},
        captured=int((sent >= 0).sum()),
        delivered=int((received >= 0).sum()),
        used=int(used.sum()),
        rejected_by_time=int(((received >= 0) & ~fresh).sum()),
        used_propagated=int((used & (quality == 4)).sum()),
        used_degraded=int((used & (quality > 0)).sum()),
        fix_xy_p95_m=error95(quality == 0),
        propagated_xy_p95_m=error95(quality == 4),
        input_sha256=hashlib.sha256(x[:, [6, 7, 8, 9, 10, 12, 13]].copy().tobytes()).hexdigest(),
    ), lost


def coverage(axis, s, profile):
    check(not s["stress"], "reference coverage only")
    fractions = []
    for group, n in (("propagated", 2), ("nonfixed", 1)):
        for event in profile["intervals"][group][:n]:
            mask = (axis[:, 0] >= event["start_m"]) & (axis[:, 0] <= event["end_m"])
            covered = s["quality"][mask] >= (4 if group == "propagated" else 1)
            check(len(covered) > 0, "empty interval")
            fractions.append(dict(event, kind=group, fraction=float(covered.mean())))
    check(
        len(fractions) == 3 and min(r["fraction"] for r in fractions) >= 0.99,
        "PP7 spatial coverage below 99%",
    )
    return fractions


def cases(axis, data, base, closed):
    rows = [dict(base, key="regular", label="规则断星对照")]
    for direction, seed, stress in [
        ("downhill", SEEDS[0], False),
        ("uphill", SEEDS[0], False),
        *(("downhill", k, True) for k in SEEDS),
    ]:
        cfg = scenario(axis, data, direction, seed, stress)
        name = f"stress_{seed}" if stress else direction
        for screen in (False, True):
            meta = dict(
                direction=direction,
                seed=seed,
                stress=stress,
                screen=screen,
                fault=cfg["fault"],
                sha256=hashlib.sha256(config(axis, cfg)).hexdigest(),
            )
            key = name + ("_screen" if screen else "_raw")
            rows.append(dict(base, key=key, label=key, receiver=meta))
    rows.append(dict(rows[2], key="repeat", label="重复下坡质量筛选"))
    if not closed:
        for timing_mode in ("uniform", "delay_only", "gaps_only"):
            cfg = scenario(axis, data, "downhill", SEEDS[0], False, timing_mode)
            meta = dict(
                rows[2]["receiver"],
                timing_mode=timing_mode,
                sha256=hashlib.sha256(config(axis, cfg)).hexdigest(),
            )
            rows.append(dict(rows[2], key=timing_mode, label=timing_mode, receiver=meta))
    return rows


def frozen_route(source, plan, name):
    """The immutable 16-run archive predates CSV. Bind each import to its original hash."""
    key = {"race": "clean_control", "race_rain": "shadow_control",
           "buffer": "clean_protected", "buffer_rain": "shadow_protected"}[name]
    return pix_course.archived_csv(source / (name + ".txt"), plan["profiles"][key])


def archive(out):
    from .pix_localization import road_inputs

    source = out.parent / ARCHIVED
    check(
        digest(source / "plan.json") == PLAN_HASH
        and digest(source / "summary.json")
        == "b5e759b20fda012768e598ac2019479688e73db77e826f14ede2121b7d1eaa9c",
        "GNSS study needs the frozen Hooke 16-run archive",
    )
    plan = json.loads((source / "plan.json").read_text())
    for name in (
        "ndt.jsonl",
        "inputs.json",
        "TM99_joint.rd5",
        "models.json",
    ):
        (out / name).write_bytes((source / name).read_bytes())
    for name in ("race", "race_rain", "buffer", "buffer_rain"):
        (out / (name + ".csv")).write_bytes(frozen_route(source, plan, name))
    rebuilt, obs, joint, geometry = road_inputs(out)
    for case in rebuilt["cases"]:
        data = (out / (case["profile"] + ".csv")).read_bytes()
        check(pix_course.recorded_digest(plan, data) == plan["profiles"][case["key"]],
              "changed archived route")
    check(
        all(
            plan[k] == rebuilt[k]
            for k in (
                "ndt_sha256",
                "cases",
                "observations_sha256",
                "training",
                "limits",
                "payload_sha256",
            )
        ),
        "frozen observation or plant drift",
    )
    row = next(
        x
        for x in json.loads((source / "summary.json").read_text())["results"]
        if x["key"] == "shadow_protected"
    )
    return rebuilt, obs, joint, geometry, dict(row, archived_reference=plan["profiles"][row["key"]])


def motion_input(out, plan, row):
    import io

    run = out.parent / row["run"]
    q = pix_score.load(run, row["variant"], row["archived_reference"])
    check(
        hashlib.sha256(q.tobytes()).hexdigest() == row["trace_sha256"]
        and digest(run / "errors.txt") == row["diagnostics_sha256"],
        "archived motion mismatch",
    )
    # Only use the recorded path cursor to reproduce the old NDT residual
    # stream. The receiver locates itself on the separate physical axis.
    baseline = np.loadtxt(
        [l[4:] for l in (run / "errors.txt").read_text().splitlines() if l.startswith("EST ")]
    )
    cursor = baseline[:, 5]
    packets = np.c_[cursor, q[:, 1:3], q[:, 4:7], np.r_[0.0, q[:-1, 9]]]
    buf = io.BytesIO()
    np.savetxt(buf, packets, fmt=["%d"] + ["%.12g"] * 6)
    return q, buf.getvalue(), baseline


def replay(out, case, prepared, axis, scenario_data, q, motion):
    import subprocess

    from . import pix_resilience as rs

    meta = case.get("receiver")
    body = pix.car.performance_header(**case["tuning"])
    if meta:
        body += f"#define PIX_RECEIVER {2 if meta['screen'] else 1}\n"
    body += "#define PIX_REPLAY 1\nconstexpr int scenario=2;\nconstexpr bool protected_mode=true;\n"
    with tempfile.TemporaryDirectory(dir=out) as folder:
        src = Path(folder)
        (src / "spec.h").write_text(body)
        if meta:
            (src / "gnss_config.h").write_bytes(prepared)
        exe = src / "probe"
        subprocess.run(
            [
                "g++",
                "-O2",
                "-Wall",
                "-Wextra",
                "-Werror",
                "-std=c++17",
                "-I",
                str(src),
                "-I",
                str(pix.HERE),
                "-I",
                str(pix.FILTER.parent),
                str(pix.HERE.parents[1] / "tests/tm99_gnss.cpp"),
                "-o",
                str(exe),
            ],
            check=True,
        )
        result = subprocess.check_output(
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
                str(exe),
                "/probe",
                "--ro-bind",
                str(out / "observations"),
                "/observations",
                "--chdir",
                "/",
                "/probe",
            ],
            input=motion,
            timeout=120,
        )
    lines = result.splitlines()
    end, n, stop = lines[-1].split()
    stop = int(stop)
    check(end == b"END" and int(n) == len(q) and -1 <= stop < len(q), "truncated receiver replay")
    records = np.loadtxt([line[4:] for line in lines if line.startswith(b"EST ")])
    check(len(records) == len(q), "missing receiver telemetry")
    np.save(out / (case["key"] + ".npy"), records)
    loss = stats = None
    if meta:
        stats, loss = audit_receiver(q, records, axis, scenario_data, meta["screen"])
        before = records[: stop + 1] if stop >= 0 else records
        stats["propagated_before_stop"] = int(((before[:, 10] == 4) & (before[:, 11] == 1)).sum())
    # Intervals unsupported by the frozen NDT observations are kept even if
    # the estimator would otherwise be able to finish with the new receiver.
    # Continue generating and auditing sensor inputs after a latched stop,
    # but never score a fictitious finish on the rest of the fixed motion.
    limit = len(q) if stop < 0 else stop + 1
    errors = rs.pose_errors(
        q[:limit],
        records[:limit, :6],
        2,
        True,
        receiver_loss=None if loss is None else loss[:limit],
    )
    scan = np.loadtxt(out / "observations")
    _, idx = cKDTree(scan[:, 0:1]).query(records[:, 5:6])
    valid = (
        (scan[idx, 1] == 1) & (scan[idx, 2] >= 0.60) & (np.abs(scan[idx, 0] - records[:, 5]) <= 32)
    )
    runs = np.flatnonzero(np.diff(np.r_[False, ~valid, False])).reshape(-1, 2)
    gaps = [
        dict(
            start_tick=int(i),
            end_tick=int(j),
            seconds=(int(j) - int(i)) * 0.02,
            start_m=float(axis[int(records[i, 5]), 0]),
            end_m=float(axis[int(records[j - 1, 5]), 0]),
        )
        for i, j in runs
        if j - i >= 16
    ]
    stop_detail = None
    if stop >= 0 and meta:
        delivered = np.flatnonzero(records[:, 11])
        past = delivered[delivered <= stop]
        after = delivered[delivered > stop]
        stop_detail = dict(
            ndt_supported=bool(valid[stop]),
            last_forwarded=int(past[-1]) if len(past) else None,
            next_eligible=int(after[0]) if len(after) else None,
        )
    return dict(
        key=case["key"],
        pose_samples=limit,
        stop_tick=stop,
        ndt_gaps=gaps,
        stop_detail=stop_detail,
        stop_station_m=None if stop < 0 else float(axis[int(records[stop, 5]), 0]),
        telemetry_sha256=hashlib.sha256(result).hexdigest(),
        receiver_stats=stats,
        **errors,
    )


def eligible(row, limits):
    return all(row[k] <= limits[k] for k in ("pose_p95_m", "pose_peak_m", "pose_yaw_p95_deg"))


def study(*, closed=False):
    from autoracer.common import require

    from . import pix_performance
    from . import pix_resilience as rs

    if closed:
        require(pix.SOCKET.is_socket(), pix.MESSAGE)
    out = Path(tempfile.mkdtemp(dir=pix.ARCHIVE, prefix="gnss-series-"))
    print(out, flush=True)
    axis, data = profiles(out)
    plan, obs, joint, geometry, record = archive(out)
    base = next(c for c in plan["cases"] if c["key"] == "shadow_protected")
    tasks = cases(axis, data, base, closed)
    limits = plan["limits"]
    coverage_result = {
        k: coverage(axis, scenario(axis, data, k, SEEDS[0], False), d) for k, d in data.items()
    }
    plan.update(
        cases=tasks,
        study="receiver",
        motion_trace=record["trace_sha256"],
        closed=closed,
        profiles_digest=digest(out / "profiles.json"),
        coverage=coverage_result,
        source_plan=PLAN_HASH,
        probe=digest(pix.HERE.parents[1] / "tests/tm99_gnss.cpp"),
        states=STATES,
        noise_sigma_m=SIGMA,
        screen_age_ticks=MAX_AGE,
        recovery_ticks=RECOVERY,
        scope="Spatial quality replay with synthetic errors. Neither raw satellite RF nor independent validation.",
        methods={c["key"]: plan["methods"][base["key"]] for c in tasks},
        profiles={c["key"]: plan["profiles"][base["key"]] for c in tasks},
    )
    save(out / "plan.json", plan)
    if not closed:
        q, motion, baseline = motion_input(out, plan, dict(record, key="regular"))
    rows = []
    for case in tasks:
        meta = case.get("receiver")
        prepared = cfg = None
        if meta:
            cfg = scenario(
                axis,
                data,
                meta["direction"],
                meta["seed"],
                meta["stress"],
                meta.get("timing_mode", "recorded"),
            )
            prepared = config(axis, cfg)
            check(rs.sha(prepared) == meta["sha256"], "scenario changed")
        if closed:
            row = pix_performance.execute(
                case,
                plan,
                (out / (case["profile"] + ".csv")).read_bytes(),
                obs,
                joint,
                out,
                geometry,
                receiver=prepared,
            )
        else:
            row = replay(out, case, prepared, axis, cfg, q, motion)
            print(case["key"], row["pose_peak_m"], row["stop_tick"], flush=True)
        rows.append(row)
        save(out / "partial.json", dict(results=rows))
    baseline_delta = None
    if closed:
        held = {r["key"]: r["stricter_m"] for r in rs.check_trajectories(out, dict(results=rows))}
        for row in rows:
            first = row["observer"]["first_stop"]
            row["stop_station_m"] = (
                None
                if first < 0
                else float(
                    np.loadtxt(
                        out.parent / row["run"] / "metrics.csv",
                        delimiter=",",
                        skiprows=1,
                        usecols=(1,),
                    )[first]
                )
            )
            row["qualified"] = bool(
                row["passed"]
                and eligible(row, limits)
                and row["lateral_max_m"] <= 0.40
                and held[row["key"]] >= limits["held_min_m"]
                and rows[0]["passed"]
                and rows[0]["full_s"] is not None
                and row["full_s"] <= rows[0]["full_s"] * (1 + limits["max_time_increase"])
            )
        repeat = (
            rows[2]["trace_sha256"] == rows[-1]["trace_sha256"]
            and rows[2]["receiver_stats"] == rows[-1]["receiver_stats"]
        )
    else:
        for row in rows:
            row["qualified"] = bool(row["stop_tick"] < 0 and eligible(row, limits))
        repeat = rows[2]["telemetry_sha256"] == rows[11]["telemetry_sha256"]
        # Archived vehicle motion is printed at 6 decimals. Compare every
        # position (m) and angle (rad) at that precision, not just percentiles.
        baseline_delta = np.max(np.abs(np.load(out / "regular.npy") - baseline), axis=0).tolist()
        check(
            rows[0]["stop_tick"] == -1
            and max(baseline_delta[1:4]) <= 1e-6
            and baseline_delta[0] == baseline_delta[4] == baseline_delta[5] == 0,
            "original paired baseline changed",
        )
        for raw, screen in zip(rows[1:11:2], rows[2:11:2], strict=True):
            check(
                raw["receiver_stats"]["input_sha256"] == screen["receiver_stats"]["input_sha256"],
                "unpaired receiver inputs",
            )
    check(repeat, "nonrepeatable receiver test")
    screened = [r for r in rows if r["key"].endswith("_screen")]
    candidate_passed = all(r["qualified"] for r in screened)
    report = dict(
        scope="CarMaker closed loop" if closed else "fixed archived motion only",
        repeat=repeat,
        baseline_max_abs=baseline_delta,
        coverage=coverage_result,
        results=rows,
        receiver_checks_passed=True,
        qualified=sum(r["qualified"] for r in screened),
        total=len(screened),
        candidate_passed=candidate_passed,
    )
    save(out / "summary.json", report)
    from .pix_report import receiver_view

    viewer = receiver_view(out, report, axis, data)
    return dict(
        summary=str(out / "summary.json"),
        viewer=str(viewer),
        passed=candidate_passed,
        **{k: v for k, v in report.items() if k not in ("results", "coverage")},
    )
