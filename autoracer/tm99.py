"""Read an isolated Plan 5 report. Do not follow paths embedded in producer data."""

import csv
import io
import math
import statistics
from pathlib import Path
import re

from .common import canonical, digest, file_hash, local, number, parse, require

TEST = "AutoracerRace_TM99_Downhill_Full_Hooke2Pandar40_V1"
PROBE = "4387f7de4c99c15c416ae78ae96c4ce752f83c7c7169b559a3ccd90d1ed01f48"
EVALUATOR = "3927251ce79dc65d1d0af940541dde82fdc9362f4fd9f36a50e9937738f27e76"
THRESHOLDS = "c9f669903e88c4cc0f04239ebbc030f3b9ca6829ef722b1b378c15cb5af4036f"
MODIFIERS = {
    "3282d0e00ca200f1b75c995fc6ad3113fe15a132db3a508dc9e6e03202da7ff1": "fusion",
    "469a0cf546851f7dbd414c339f2d66aaf65cfbaf803a6c8443512367ecd40ab2": "ndt-control",
}
CHECKS = set(
    """course_length_bound runtime_finished runtime_stop_confirmed route_arrived
route_progress_complete no_runtime_fault manual_handover_after_stop park_after_stop
autoware_control_disabled_after_stop physical_road_margin course_tracking_cross_track_p95
heading_error_p95 course_tracking_heading_error_max speed_bounded steady_speed_error_samples_present
steady_speed_error_p95 steady_speed_error_max control_apply_samples_present control_apply_age_p95
control_apply_age_max localization_xy_max localization_xy_p95 localization_xy_p99 localization_yaw_p95
localization_matched_ratio localization_first_output_delay localization_max_output_gap raw_control_rate
final_control_rate trajectory_rate localization_rate vehicle_status_rate raw_control_gap final_control_gap
trajectory_gap ground_truth_continuous sim_to_wall_ratio""".split()
)


# Plan 5 split. The comparison requires both the complete historical file set
# and the actual digests of the two updated entries. Never omit a file from
# the identity. Unchanged legacy manifests retain their original digest.
PRE_SPLIT_FILES = {
    "fixed_course.py": "1cdadfaa62b6ed783d15bdb5b7d63ece219e5e3db36a4ebaa2b3a7f47440dffc",
    "derive_tm99_race_safety_course.py": "c6685f06595f982f74b6d9af8f24afafa39c3b8c9a28b4f494f58f12d8d4fd43"
}


def fixed_identity(fixed):
    base = dict(fixed)
    changes = {}
    for suffix, original in PRE_SPLIT_FILES.items():
        names = [name for name in fixed if name.endswith("/" + suffix)]
        require(len(names) <= 1, "ambiguous contract member")
        if names and fixed[names[0]] != original:
            changes[suffix] = fixed[names[0]]
            base[names[0]] = original
    baseline = digest(canonical(base))
    if not changes:
        return baseline
    return digest(canonical(dict(schema=2, baseline=baseline, changed=changes)))


def fingerprints(raw):
    assets = {}
    for line in raw.decode().splitlines():
        sha, name = line.split("  ", 1)
        require(
            re.fullmatch("[a-f0-9]{64}", sha)
            and name.startswith("/")
            and assets.setdefault(name, sha) == sha,
            "invalid fingerprint",
        )

    def single(suffix):
        values = [value for name, value in assets.items() if name.endswith("/" + suffix)]
        require(len(values) == 1, "missing or ambiguous project asset")
        return values[0]

    variants = [
        MODIFIERS[v]
        for k, v in assets.items()
        if "/tm99_pose_covariance_modifier_" in k and v in MODIFIERS
    ]
    require(
        len(variants) == 1 and single("evaluate_tm99_race_contract.py") == EVALUATOR,
        "unrecognized TM99 variant or evaluator",
    )
    fixed = {
        k: v
        for k, v in assets.items()
        if not ("/tm99_pose_covariance_modifier_" in k and v in MODIFIERS)
    }
    return dict(
        variant=variants[0],
        files=len(assets),
        fingerprint_sha256=digest(raw),
        fixed_assets_sha256=fixed_identity(fixed),
        fixed_manifest_sha256=digest(canonical(fixed)),
        probe_sha256=single("race_runtime_probe.py"),
        test_sha256=single(TEST),
        entry_sha256=single("run_tm99_plan5.sh"),
        course_manifest_sha256=single("manifest.json"),
        road_extents_sha256=single("road_extents.csv"),
    )


def locations(doc):
    result = {}
    for k in ("min_physical_road_margin", "max_localization_xy_error", "max_abs_heading_error"):
        event = doc.get("extrema", {}).get(k) or {}
        distance = event.get("progress_s_m")
        require(distance is None or number(distance), "invalid extrema")
        result[k] = distance
    return result


def clearance(event, raw):
    """Replay the v6 evaluator footprint at the reported minimum, not the rendering mesh."""
    i, t = event["course_segment_index"], event["course_segment_ratio"]
    require(type(i) is int and i >= 0 and number(t) and 0 <= t <= 1, "segment index or ratio")
    cross, angle = event["cross_track_m"], event["heading_error_deg"]
    require(number(cross) and number(angle), "cross-track or heading")
    rows = list(csv.DictReader(io.StringIO(raw.decode())))
    require(i + 1 < len(rows) and all(int(rows[k]["index"]) == k for k in (i, i + 1)), "road index")

    def interpolate(key):
        x, y = float(rows[i][key]), float(rows[i + 1][key])
        require(number(x) and number(y), "invalid road sample")
        return x + t * (y - x)

    left, right = interpolate("left_road_extent"), interpolate("right_road_extent")
    require(abs(interpolate("s") - event["progress_s_m"]) < 1e-5, "road position mismatch")
    # These constants belong to the pinned race_runtime_probe.py, not to an RC or Hooke profile.
    half_width = 1.801 / 2
    sweep = 4.381 / 2 * abs(math.sin(math.radians(angle)))
    is_left = left - cross <= right + cross
    edge = left if is_left else right
    offset = cross if is_left else -cross
    margin = edge - half_width - sweep - offset
    require(abs(margin - event["physical_road_margin_m"]) < 1e-6, "clearance calculation mismatch")
    return dict(
        side="left" if is_left else "right",
        extent_m=edge,
        half_width_m=half_width,
        heading_sweep_m=sweep,
        toward_edge_m=offset,
        margin_m=margin,
    )


def summarize(folder, road=None):
    root = Path(folder)
    raw = local(root, "run_contract_sha256.txt").read_bytes()
    result = fingerprints(raw)
    report_path = local(root, "race_runtime_report.json")
    body = report_path.read_bytes()
    doc = parse(body)
    require(
        doc["schema_version"] == 6 and doc["result"] in ("PASS", "FAIL", "RUNNING", "INCOMPLETE"),
        "report schema",
    )
    length, progress = doc["course_length_m"], doc["progress_s_m"]
    require(
        number(length)
        and abs(length - 10638.878804273) < 1e-6
        and number(progress)
        and 0 <= progress <= length + 1,
        "invalid course or progress",
    )
    runtime = doc.get("runtime_manager") or {}
    state = runtime.get("state")
    stopped = state == "FINISHED" and runtime.get("reason") == "STOP_CONFIRMED"
    tracking = doc["course_tracking"]
    xy = doc["localization"]["xy_error_m"]
    measures = dict(
        speed_peak_mps=doc["max_speed_mps"],
        physical_margin_m=doc["min_physical_road_margin_m"],
        heading_p95_deg=doc.get("p95_abs_heading_error_deg"),
        tracking_heading_max_deg=tracking.get("heading_error_abs_max_deg"),
        steady_speed_max_mps=doc.get("steady_speed_error_mps", {}).get("max"),
        tracking_p95_m=tracking["cross_track_abs_p95_m"],
        tracking_max_m=tracking["cross_track_abs_max_m"],
        localization_p95_m=xy["p95"],
        localization_max_m=xy["max"],
        apply_age_p95_s=doc["final_control_apply_age_sec"]["p95"],
        sim_wall=doc["sim_to_wall_ratio"],
    )
    require(all(v is None or number(v) for v in measures.values()), "invalid measurement")
    require(isinstance(doc["fault_reasons"], list), "missing fault record")
    result.update(
        runtime=doc["result"],
        report_sha256=digest(body),
        course_m=length,
        progress_m=progress,
        stopped=stopped,
        faults=len(doc["fault_reasons"]),
        metrics=measures,
        extrema_m=locations(doc),
        contract="absent",
        failed_checks=[],
        checked=0,
        execution_authorized=False,
        robustness_verified=False,
    )
    if road is not None and measures["physical_margin_m"] is not None:
        road = Path(road)
        buf = local(road.parent, road.name).read_bytes()
        require(
            digest(buf) == result["road_extents_sha256"] and result["probe_sha256"] == PROBE,
            "road or footprint version mismatch",
        )
        result["clearance"] = clearance(doc["extrema"]["min_physical_road_margin"], buf)
        require(
            abs(result["clearance"]["margin_m"] - measures["physical_margin_m"]) < 1e-6,
            "reported minimum mismatch",
        )
    if (root / "race_contract_report.json").exists():
        data = local(root, "race_contract_report.json").read_bytes()
        contract = parse(data)
        source = contract["source"]
        require(
            contract["schema_version"] == 1
            and contract["contract"] == "tm99_low_speed_closed_loop_v4"
            and contract["route_scope"] == "full_tm99_downhill"
            and digest(canonical(contract["thresholds"])) == THRESHOLDS,
            "unsupported TM99 contract",
        )
        require(
            source["race_report_sha256"] == digest(body)
            and source["evaluator_sha256"] == EVALUATOR
            and all(source[k] == result[k] for k in ("course_manifest_sha256", "road_extents_sha256")),
            "reports from different runs or assets",
        )
        checks = contract["checks"]
        require(
            set(checks) == CHECKS and all(type(v) is bool for v in checks.values()), "incomplete checks"
        )
        for check, metric, limit, minimum in (
            ("physical_road_margin", "physical_margin_m", "minimum_physical_road_margin_m", True),
            ("heading_error_p95", "heading_p95_deg", "heading_error_p95_deg", False),
            (
                "course_tracking_heading_error_max",
                "tracking_heading_max_deg",
                "course_tracking_heading_error_max_deg",
                False,
            ),
            ("steady_speed_error_max", "steady_speed_max_mps", "steady_speed_error_max_mps", False),
        ):
            value, threshold = measures[metric], contract["thresholds"][limit]
            require(
                number(value)
                and number(threshold)
                and checks[check] == (value >= threshold if minimum else value <= threshold),
                "reported threshold disagrees with telemetry",
            )
        failed = sorted(k for k in checks if not checks[k])
        require(
            contract["status"] == ("FAIL" if failed else "PASS")
            and contract["observed"]["progress_s_m"] == progress
            and contract["configured_speed_limit_mps"] == doc["configured_speed_limit_mps"],
            "inconsistent contract",
        )
        if not failed:
            require(
                doc["result"] == "PASS"
                and stopped
                and not result["faults"]
                and progress >= length - 5
                and doc["route_state"] == 6
                and doc["gear"] == 22
                and doc["control_mode"] == 4
                and doc["operation_mode"]["control_enabled"] is False
                and all(number(v) for v in measures.values()),
                "incomplete finish",
            )
        result.update(
            contract=contract["status"],
            contract_sha256=digest(data),
            checked=len(checks),
            failed_checks=failed,
        )
    require(
        file_hash(report_path) == digest(body)
        and file_hash(local(root, "run_contract_sha256.txt")) == digest(raw),
        "report changed while reading",
    )
    return result


def history(root):
    """Only paired archived v4 reports. The archive is not a sample of planned attempts."""
    records = {}
    root = Path(root).resolve(strict=True)
    for p in sorted(root.rglob("race_contract_report.json")):
        data = local(root, p.relative_to(root)).read_bytes()
        contract = parse(data)
        require(
            contract["contract"] == "tm99_low_speed_closed_loop_v4"
            and contract["route_scope"] in ("full_tm99_downhill", "prototype_segment"),
            "historical contract",
        )
        checks = contract["checks"]
        require(
            all(type(v) is bool for v in checks.values())
            and checks
            and contract["status"] == ("PASS" if all(checks.values()) else "FAIL"),
            "invalid historical result",
        )
        source = contract["source"]
        raw = local(root, p.with_name("race_runtime_report.json").relative_to(root)).read_bytes()
        key = digest(raw)
        require(
            key == source["race_report_sha256"] and key not in records, "duplicate or unpaired history"
        )
        report = parse(raw)
        failed = sorted(name for name in checks if not checks[name])
        require(all(re.fullmatch("[a-z0-9_]{1,68}", v) for v in failed), "unknown check")
        require(
            all(
                re.fullmatch("[0-9a-f]{64}", source[k])
                for k in ("course_manifest_sha256", "evaluator_sha256")
            ),
            "historical fingerprint",
        )
        metric = [report["progress_s_m"], report["min_physical_road_margin_m"]]
        require(all(v is None or number(v) for v in metric), "historical metric")
        records[key] = dict(
            contract_sha256=digest(data),
            scope=contract["route_scope"],
            course=source["course_manifest_sha256"],
            evaluator=source["evaluator_sha256"],
            status=contract["status"],
            progress_m=metric[0],
            margin_m=metric[1],
            failed=failed,
            extrema_m=locations(report),
        )
    require(records, "no paired reports")
    counts = {}
    for scope in ("full_tm99_downhill", "prototype_segment"):
        counts[scope] = {
            k: sum(1 for r in records.values() if (r["scope"], r["status"]) == (scope, k))
            for k in ("PASS", "FAIL")
        }
    return dict(
        records=records,
        counts=counts,
        summary_sha256=digest(canonical(records)),
        robustness_verified=False,
        execution_authorized=False,
    )


PROGRESS = re.compile(
    rb"Vehicle progress: sim_time=([0-9.]+) road_s=[^ ]+ lateral_t=[^ ]+ "
    rb"distance=([0-9.]+) speed=([0-9.-]+) on_road=([01]) roadeval_ok=([01])"
)


def trace(path):
    """One sample per simulator log line. Exclude idle and internal default runs."""
    started = False
    samples = []
    ended = None
    with path.open("rb") as log:
        for line in log:
            if line.startswith(b"SIM_START"):
                require(not started and TEST.encode() in line, "unexpected TestRun")
                started = True
            if not started or ended:
                continue
            if line.startswith((b"SIM_END", b"SIM_ABORT")):
                ended = line.split()[0].decode()
            match = PROGRESS.search(line)
            if not match:
                continue
            t, d, v = map(float, match.groups()[:3])
            require(
                all(number(x) for x in (t, d, v)) and (not samples or t > samples[-1][0]),
                "invalid simulation clock",
            )
            samples.append([t, d, v, int(match[4]), int(match[5])])
    require(started, "no TM99 simulation")
    return dict(samples=samples, ended=ended)


def stale_witness(path):
    """Observe the first NDT timeout. Do not copy message bodies, environment or node arguments."""
    marker = b"stale-input witness: reason=NDT_POSE_STALE "
    keys = (
        "now_sec",
        "receipt_age_sec",
        "receipt_timeout_sec",
        "source_age_sec",
        "source_timeout_sec",
        "timer_overrun_count",
        "rejected_future",
        "rejected_out_of_order",
    )
    with path.open("rb") as stream:
        for line in stream:
            if marker not in line:
                continue
            raw = parse(line.split(marker, 1)[1])
            require(all(number(raw[k]) and raw[k] >= 0 for k in keys), "invalid stale witness")
            require(
                raw["source_age_sec"] > raw["source_timeout_sec"]
                or raw["receipt_age_sec"] > raw["receipt_timeout_sec"],
                "timeout evidence mismatch",
            )
            return {k: raw[k] for k in keys}
    return None


def ndt_trace(path):
    """Timing diagnostics for the sampled observer. No inference about unrecorded frames."""
    previous = None
    peak = None
    count = observed = 0
    longest_interval = 0.0
    centers = (986, 1455, 2265, 6100, 8230)
    windows = {}
    gaps = []
    gap = None
    with path.open("rb") as stream:
        for line in stream:
            item = parse(line)
            t = item["sim_stamp"]
            require(
                item["schema_version"] == 7 and number(t) and (previous is None or t > previous),
                "trace schema or order",
            )
            if previous is not None:
                longest_interval = max(longest_interval, t - previous)
                if t - previous > 0.15:
                    gap = None
            previous = t
            count += 1
            pose = item["raw_ndt"]
            distance = item["progress_s_m"]
            require(number(distance), "invalid trace distance")
            runtime = item["ndt_quality"].get("execution_time_ms")
            for key in ["all"] + [str(c) for c in centers if abs(distance - c) <= 25]:
                window = windows.setdefault(key, dict(samples=0, missing=0, compute=[]))
                window["samples"] += 1
                window["missing"] += int(pose is None)
                if runtime and number(runtime["stamp"]) and 0 <= t - runtime["stamp"] <= 0.15:
                    require(number(runtime["value"]) and runtime["value"] >= 0, "invalid compute time")
                    window["compute"].append(runtime["value"])
            if pose is None:
                # v7 emits null both when there is no estimate and outside its 150 ms window.
                if gap is None:
                    gap = dict(
                        start_s=t,
                        start_m=distance,
                        count=0,
                        quality_samples=0,
                        max_iterations=0,
                        max_compute_ms=0,
                    )
                    gaps.append(gap)
                gap.update(end_s=t, end_m=distance, count=gap["count"] + 1)
                q = item["ndt_quality"]
                pairs = [q.get(k) for k in ("iteration_num", "execution_time_ms")]
                if all(
                    v and number(v["stamp"]) and number(v["value"]) and 0 <= t - v["stamp"] <= 0.15
                    for v in pairs
                ):
                    gap["quality_samples"] += 1
                    gap["max_iterations"] = max(gap["max_iterations"], pairs[0]["value"])
                    gap["max_compute_ms"] = max(gap["max_compute_ms"], pairs[1]["value"])
                continue
            gap = None
            age = pose["age_sec"]
            require(
                number(age)
                and number(distance)
                and number(pose["stamp"])
                and abs(t - pose["stamp"] - age) < 1e-6,
                "trace pose timing",
            )
            observed += 1
            if peak is None or age > peak["age_s"]:
                peak = dict(age_s=age, progress_m=distance, stamp_s=t)
                for name in (
                    "iteration_num",
                    "execution_time_ms",
                    "nearest_voxel_transformation_likelihood",
                ):
                    q = item["ndt_quality"].get(name)
                    if q and number(q["value"]) and number(q["stamp"]):
                        peak[name] = dict(value=q["value"], age_s=t - q["stamp"])
    for window in windows.values():
        values = window.pop("compute")
        window.update(
            fresh_compute_samples=len(values), median_ms=statistics.median(values) if values else None
        )
    return dict(
        sample_count=count,
        with_raw_pose=observed,
        largest_observer_gap_s=longest_interval,
        peak=peak,
        missing_samples=count - observed,
        gap_count=len(gaps),
        longest_missing=max(gaps, key=lambda g: g["count"], default=None),
        gaps_near_8230=[g for g in gaps if g["start_m"] <= 8255 and g["end_m"] >= 8205],
        windows_25m=windows,
    )


def capture(root, road=None):
    """Snapshot from a single isolated server session. No raw logs, path names or commands."""
    root = Path(root).resolve(strict=True)
    require(re.fullmatch(r"session-\d{8}T\d{12}Z", root.name), "unknown session layout")
    runs = [
        p
        for p in (root / "results").iterdir()
        if re.fullmatch(r"\d{8}_\d{6}", p.name) and p.is_dir() and not p.is_symlink()
    ]
    logs = list((root / "SimOutput").glob("*/Log/*.log"))
    require(len(runs) == len(logs) == 1 and not (root / "results").is_symlink(), "ambiguous session")
    report = summarize(runs[0], road)
    report.update(trace(local(root, logs[0].relative_to(root))))
    if report["runtime"] == "FAIL" and (runs[0] / "autoracer_launch.log").exists():
        report["stale_witness"] = stale_witness(local(runs[0], "autoracer_launch.log"))
    report["instrumented"] = (runs[0] / "race_diagnostic_trace.jsonl").is_file()
    if report["instrumented"] and report["runtime"] in ("PASS", "FAIL"):
        data = local(runs[0], "race_diagnostic_trace.jsonl")
        sha = file_hash(data)
        report["ndt_trace"] = ndt_trace(data)
        require(file_hash(data) == sha, "changing diagnostic trace")
        report["ndt_trace_sha256"] = sha
    proxy = root / "OuterSkin.obj"
    report["proxy_sha256"] = file_hash(local(root, proxy.name)) if proxy.exists() else None
    report["session"] = root.name
    report["diagnostic_only"] = True
    report["snapshot_sha256"] = digest(canonical(report))
    return report


def dashboard(folder):
    """Project only the fields used by the local UI. No client-selected directories."""
    folder = Path(folder)
    runs = []
    for p in sorted(folder.glob("session-*.json"), reverse=True):
        r = parse(local(folder, p.name).read_bytes())
        sha = r.pop("snapshot_sha256")
        require(
            sha == digest(canonical(r))
            and p.stem == r["session"]
            and re.fullmatch(r"session-\d{8}T\d{12}Z", p.stem),
            "changed simulation snapshot",
        )
        require(
            r["variant"] in MODIFIERS.values()
            and r["contract"] in ("absent", "PASS", "FAIL")
            and r["runtime"] in ("INCOMPLETE", "RUNNING", "PASS", "FAIL")
            and r["ended"] in (None, "SIM_ABORT", "SIM_END")
            and r["diagnostic_only"] is True
            and r["execution_authorized"] is False
            and r["robustness_verified"] is False,
            "unsupported snapshot",
        )
        require(
            len(r["samples"]) <= 5000
            and all(len(x) == 5 and all(map(number, x)) for x in r["samples"])
            and number(r["course_m"])
            and r["course_m"] > 0
            and number(r["progress_m"])
            and type(r["faults"]) is int
            and type(r["stopped"]) is bool
            and all(x in CHECKS for x in r["failed_checks"]),
            "invalid simulation samples",
        )
        stats = {
            k: r["metrics"].get(k)
            for k in (
                "speed_peak_mps",
                "physical_margin_m",
                "tracking_p95_m",
                "localization_p95_m",
                "apply_age_p95_s",
                "sim_wall",
                "heading_p95_deg",
                "tracking_heading_max_deg",
                "steady_speed_max_mps",
            )
        }
        require(all(v is None or number(v) for v in stats.values()), "invalid simulation metrics")
        out = {
            k: r[k]
            for k in (
                "session",
                "variant",
                "contract",
                "runtime",
                "progress_m",
                "course_m",
                "stopped",
                "faults",
                "failed_checks",
                "samples",
                "ended",
            )
        }
        managed = r.pop("managed", None)
        if managed is not None:
            from .plan5 import LIMITS, valid, TICKET

            config = managed["config"]
            require(valid(config) and TICKET.fullmatch(managed["ticket"])
                    and managed["producer"] == digest(canonical(r))
                    and managed["limit_mps"] == LIMITS[config["profile"]]
                    and r["variant"] == ("fusion" if config["localization"] == "fusion" else "ndt-control"),
                    "invalid managed snapshot")
            out["managed"] = managed
        positions = {
            k: (r.get("extrema_m") or {}).get(k)
            for k in ("min_physical_road_margin", "max_localization_xy_error")
        }
        require(all(v is None or number(v) for v in positions.values()), "invalid extrema")
        out.update(
            metrics=stats,
            proxy=bool(r["proxy_sha256"]),
            sha256=sha,
            extrema_m=positions,
            course=r["course_manifest_sha256"],
        )
        out["instrumented"] = r.get("instrumented") is True
        witness = r.get("stale_witness")
        if witness:
            keys = ("receipt_age_sec", "receipt_timeout_sec", "source_age_sec", "source_timeout_sec")
            require(all(number(witness[k]) for k in keys), "invalid timeout")
            out["ndt_timeout"] = {k: witness[k] for k in keys}
        diagnostic = r.get("ndt_trace") or {}
        windows = diagnostic.get("windows_25m", {})
        if "8230" in windows and "all" in windows:
            item = windows["8230"]
            values = [
                item["samples"],
                item["missing"],
                item["fresh_compute_samples"],
                item["median_ms"],
                windows["all"]["median_ms"],
            ]
            if all(map(number, values)):
                out["ndt_window"] = values
        if diagnostic.get("peak"):
            peak = diagnostic["peak"]
            require(number(peak["age_s"]) and number(peak["progress_m"]), "invalid diagnostic peak")
            out["ndt_peak"] = [peak["age_s"], peak["progress_m"]]
        gap = diagnostic.get("longest_missing")
        if gap:
            missing = [
                diagnostic["missing_samples"],
                diagnostic["sample_count"],
                gap["count"],
                gap["start_m"],
                gap["end_m"],
                gap["quality_samples"],
            ]
            require(all(number(x) for x in missing), "invalid NDT gaps")
            out["ndt_gap"] = missing
        if "clearance" in r:
            c = r["clearance"]
            require(
                c["side"] in ("left", "right")
                and all(
                    number(c[k])
                    for k in ("extent_m", "half_width_m", "heading_sweep_m", "toward_edge_m", "margin_m")
                ),
                "invalid road clearance",
            )
            out["clearance"] = {
                k: c[k]
                for k in (
                    "side",
                    "extent_m",
                    "half_width_m",
                    "heading_sweep_m",
                    "toward_edge_m",
                    "margin_m",
                )
            }
        if (
            (not managed or config["scope"] == "full")
            and r.get("fixed_assets_sha256")
            and r["proxy_sha256"]
            and r["checked"] == len(CHECKS)
            and r["stopped"]
            and r["contract"] != "absent"
            and r["progress_m"] >= r["course_m"] - 5
        ):
            out["pair_key"] = digest(
                canonical([r["fixed_assets_sha256"], r["proxy_sha256"], out["instrumented"],
                           [managed["launcher"], config["profile"]] if managed else None])
            )
        runs.append(out)
    counts = {}
    if (folder / "history.json").exists():
        data = parse(local(folder, "history.json").read_bytes())
        require(digest(canonical(data["records"])) == data["summary_sha256"], "changed history")
        for scope in ("full_tm99_downhill", "prototype_segment"):
            counts[scope] = {
                k: sum(1 for r in data["records"].values() if (r["scope"], r["status"]) == (scope, k))
                for k in ("PASS", "FAIL")
            }
        require(counts == data["counts"], "invalid historical counts")
        for run in runs:
            peers = [
                v
                for v in data["records"].values()
                if v["course"] == run["course"] and v["scope"] == "full_tm99_downhill"
            ]
            run["peer_count"] = len(peers)
            run["peer_pass"] = sum(v["status"] == "PASS" for v in peers)
            run["nearby"] = {}
            for k, pos in run["extrema_m"].items():
                previous = [p.get("extrema_m", {}).get(k) for p in peers]
                previous = [x for x in previous if number(x)]
                if pos is not None and previous:
                    run["nearby"][k] = [sum(abs(x - pos) <= 10 for x in previous), len(previous)]
    for run in runs:
        run.pop("course")
    for run in runs:
        if "pair_key" in run:
            peers = [
                other
                for other in runs
                if other.get("pair_key") == run["pair_key"] and other["variant"] != run["variant"]
            ]
            if len(peers) == 1:
                run["paired_session"] = peers[0]["session"]
    for run in runs:
        run.pop("pair_key", None)
    return dict(runs=runs, history=counts)
