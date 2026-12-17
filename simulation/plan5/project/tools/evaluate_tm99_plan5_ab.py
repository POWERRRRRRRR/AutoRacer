#!/usr/bin/env python3
"""Evaluate a frozen same-input TM99 Plan5 NDT-only/fusion A/B pair."""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import os
import re
from pathlib import Path
from typing import Any


def sha256_file(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(32 << 20), b""):
            digest.update(block)
    return digest.hexdigest()


def file_record(path: Path) -> dict[str, Any]:
    return {
        "path": str(path.resolve()),
        "size_bytes": path.stat().st_size,
        "sha256": sha256_file(path),
    }


def write_json_atomic(path: Path, value: Any) -> None:
    payload = (
        json.dumps(
            value,
            indent=2,
            ensure_ascii=False,
            sort_keys=True,
            allow_nan=False,
        )
        + "\n"
    ).encode()
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_suffix(path.suffix + ".tmp")
    with temporary.open("wb") as stream:
        stream.write(payload)
        stream.flush()
        os.fsync(stream.fileno())
    os.replace(temporary, path)


def percentile(values: list[float], fraction: float) -> float | None:
    if not values:
        return None
    ordered = sorted(values)
    position = fraction * (len(ordered) - 1)
    lower = int(math.floor(position))
    upper = int(math.ceil(position))
    if lower == upper:
        return ordered[lower]
    weight = position - lower
    return ordered[lower] * (1.0 - weight) + ordered[upper] * weight


def summarize(values: list[float]) -> dict[str, float | int | None]:
    return {
        "count": len(values),
        "mean": sum(values) / len(values) if values else None,
        "p50": percentile(values, 0.50),
        "p95": percentile(values, 0.95),
        "p99": percentile(values, 0.99),
        "max": max(values) if values else None,
    }


def normalize_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def profile_bin_index(profile: dict[str, Any], progress_m: float) -> int:
    """Resolve both the historical 10 m ledger and empirical 1 m profile."""
    bins = profile["bins"]
    route = profile.get("route", {})
    bin_size_m = float(route.get("bin_size_m", 10.0))
    if not math.isfinite(bin_size_m) or bin_size_m <= 0.0:
        raise ValueError("profile bin size must be finite and positive")
    return min(len(bins) - 1, max(0, int(math.floor(progress_m / bin_size_m))))


def profile_route_class(profile_bin: dict[str, Any]) -> str:
    """Classify without inventing a missing opposite-traversal observation."""
    if "uphill_status" in profile_bin and "downhill_status" in profile_bin:
        uphill = str(profile_bin["uphill_status"])
        downhill = str(profile_bin["downhill_status"])
        if uphill == "FIX" and downhill == "FIX":
            return "BIDIRECTIONAL_FIX"
        if uphill == "FIX" or downhill == "FIX":
            return "SINGLE_TRAVERSAL_FIX"
        return "BIDIRECTIONAL_WEAK"
    status = str(
        profile_bin.get("measured_status", profile_bin["conservative_status"])
    )
    return "SINGLE_TRAVERSAL_FIX" if status == "FIX" else "BIDIRECTIONAL_WEAK"


def _manifest_rows(path: Path) -> set[tuple[str, str]]:
    rows = set()
    for raw in path.read_text(encoding="utf-8", errors="replace").splitlines():
        stripped = raw.strip()
        if not stripped:
            continue
        digest, asset = stripped.split(maxsplit=1)
        rows.add((digest, asset.strip()))
    return rows


def same_run_contract_except_gnss_admission(a_path: Path, b_path: Path) -> bool:
    """Accept the one intended A/B delta: the modifier parameter file."""
    a_rows = _manifest_rows(a_path)
    b_rows = _manifest_rows(b_path)
    if a_rows == b_rows:
        return True
    only_a = a_rows - b_rows
    only_b = b_rows - a_rows
    if len(only_a) != 1 or len(only_b) != 1:
        return False
    _, a_asset = next(iter(only_a))
    _, b_asset = next(iter(only_b))
    a_config = Path(a_asset)
    b_config = Path(b_asset)
    if not (
        a_config.name.startswith("tm99_pose_covariance_modifier_")
        and a_config.name.endswith("_ndt_control.param.yaml")
        and b_config.name == a_config.name.replace("_ndt_control.param.yaml", ".param.yaml")
    ):
        return False

    def parameters(path: Path) -> dict[str, str]:
        result = {}
        for raw in path.read_text(encoding="utf-8").splitlines():
            line = raw.split("#", 1)[0].strip()
            if not line or line in {"/**:", "ros__parameters:"} or ":" not in line:
                continue
            key, value = line.split(":", 1)
            result[key.strip()] = value.strip()
        return result

    a_parameters = parameters(Path(a_asset))
    b_parameters = parameters(Path(b_asset))
    if a_parameters.keys() != b_parameters.keys():
        return False
    differences = {
        key: (a_parameters[key], b_parameters[key])
        for key in a_parameters
        if a_parameters[key] != b_parameters[key]
    }
    return differences == {"gnss_position_updates_enabled": ("false", "true")}


def observed_stamp_rate(stream: dict[str, Any], elapsed_sec: float) -> float:
    """Measure a sensor's active stamped population, excluding startup idle time.

    NDT starts only after initialization. Dividing its messages by total
    simulation time incorrectly labels a healthy 10 Hz stream as <9 Hz when
    initialization takes several seconds. Prefer the probe's source-stamp
    rate; retain the historical fallback for old fixtures without timing.
    """
    timing = stream.get("timing", {})
    stamped_rate = timing.get("rate_hz_stamp")
    if isinstance(stamped_rate, (int, float)) and math.isfinite(stamped_rate):
        return float(stamped_rate)
    return int(stream["message_count"]) / elapsed_sec


def load_trace(
    path: Path, profile: dict[str, Any], progress_offset_m: float
) -> dict[str, Any]:
    by_status: dict[str, list[float]] = {}
    by_status_yaw: dict[str, list[float]] = {}
    by_route_class: dict[str, list[float]] = {}
    by_ndt_condition: dict[str, list[float]] = {}
    transition_errors: list[float] = []
    overall: list[float] = []
    yaw_overall: list[float] = []
    normalized_xy: list[float] = []
    sample_count = 0
    with path.open(encoding="utf-8") as stream:
        for line in stream:
            sample = json.loads(line)
            localization = sample.get("localization")
            ground_truth = sample.get("ground_truth")
            if localization is None or ground_truth is None:
                continue
            error = float(localization["xy_error_to_gt_m"])
            yaw_error = abs(
                math.degrees(
                    normalize_angle(
                        float(localization["yaw_rad"])
                        - float(ground_truth["yaw_rad"])
                    )
                )
            )
            progress = float(sample["progress_s_m"]) + progress_offset_m
            bin_index = profile_bin_index(profile, progress)
            profile_bin = profile["bins"][bin_index]
            status = str(profile_bin["conservative_status"])
            route_class = profile_route_class(profile_bin)
            overall.append(error)
            yaw_overall.append(yaw_error)
            by_status.setdefault(status, []).append(error)
            by_status_yaw.setdefault(status, []).append(yaw_error)
            by_route_class.setdefault(route_class, []).append(error)
            neighboring_statuses = {
                str(profile["bins"][neighbor]["conservative_status"])
                for neighbor in range(
                    max(0, bin_index - 1),
                    min(len(profile["bins"]), bin_index + 2),
                )
            }
            if len(neighboring_statuses) > 1:
                transition_errors.append(error)
            raw_ndt = sample.get("raw_ndt")
            if raw_ndt is not None:
                raw_ndt_error = raw_ndt.get("xy_error_to_gt_m")
                if raw_ndt_error is not None:
                    condition = (
                        "DEGRADED"
                        if float(raw_ndt_error) >= 0.50
                        else "NORMAL"
                    )
                    by_ndt_condition.setdefault(condition, []).append(error)
            covariance = localization["covariance_xy_yaw"]
            radial_sigma = math.sqrt(
                max(1.0e-12, float(covariance[0]) + float(covariance[3]))
            )
            normalized_xy.append(error / radial_sigma)
            sample_count += 1
    return {
        "sample_count": sample_count,
        "xy_error_m": summarize(overall),
        "yaw_error_deg": summarize(yaw_overall),
        "by_gnss_status": {
            status: {
                "xy_error_m": summarize(values),
                "yaw_error_deg": summarize(by_status_yaw[status]),
            }
            for status, values in sorted(by_status.items())
        },
        "by_route_class": {
            route_class: {"xy_error_m": summarize(values)}
            for route_class, values in sorted(by_route_class.items())
        },
        "status_transition_neighborhood": {
            "definition": (
                "current 10 m profile bin or either adjacent bin has a "
                "different conservative GNSS state"
            ),
            "xy_error_m": summarize(transition_errors),
        },
        "by_ndt_condition": {
            condition: {
                "definition": (
                    "DEGRADED iff raw NDT XY error to offline CarMaker truth "
                    "is >= 0.50 m"
                ),
                "xy_error_m": summarize(values),
            }
            for condition, values in sorted(by_ndt_condition.items())
        },
        "posterior_consistency": {
            "normalized_xy_error": summarize(normalized_xy),
            "within_1sigma_fraction": (
                sum(value <= 1.0 for value in normalized_xy) / len(normalized_xy)
                if normalized_xy
                else None
            ),
            "within_2sigma_fraction": (
                sum(value <= 2.0 for value in normalized_xy) / len(normalized_xy)
                if normalized_xy
                else None
            ),
            "within_3sigma_fraction": (
                sum(value <= 3.0 for value in normalized_xy) / len(normalized_xy)
                if normalized_xy
                else None
            ),
        },
    }


def latest_run(root: Path) -> Path:
    candidates = sorted((root / "gui_runs").glob("20*"))
    if len(candidates) != 1:
        raise RuntimeError(f"expected one run under {root}, got {candidates}")
    return candidates[0]


def require_value(value: Any, name: str) -> float:
    if value is None:
        raise RuntimeError(f"missing metric: {name}")
    return float(value)


def count_log_pattern(text: str, pattern: str) -> int:
    return len(re.findall(pattern, text))


def load_runtime_probe(root: Path) -> tuple[Path, dict[str, Any]]:
    path = root / "localization_runtime_probe.json"
    if not path.is_file():
        raise RuntimeError(f"missing localization runtime probe: {path}")
    return path, json.loads(path.read_text(encoding="utf-8"))


def evaluate(
    a_root: Path,
    b_root: Path,
    profile_path: Path,
    output: Path,
    scope: str,
    progress_offset_m: float,
    expected_seed: int = 20260606,
    gnss_generator_profile_path: Path | None = None,
) -> dict[str, Any]:
    profile = json.loads(profile_path.read_text(encoding="utf-8"))
    generator_profile_path = gnss_generator_profile_path or profile_path
    generator_profile = json.loads(
        generator_profile_path.read_text(encoding="utf-8")
    )
    a_run = latest_run(a_root)
    b_run = latest_run(b_root)
    a_runtime_path = a_run / "race_runtime_report.json"
    b_runtime_path = b_run / "race_runtime_report.json"
    a_trace_path = a_run / "race_diagnostic_trace.jsonl"
    b_trace_path = b_run / "race_diagnostic_trace.jsonl"
    a_runtime = json.loads(a_runtime_path.read_text(encoding="utf-8"))
    b_runtime = json.loads(b_runtime_path.read_text(encoding="utf-8"))
    a_trace = load_trace(a_trace_path, profile, progress_offset_m)
    b_trace = load_trace(b_trace_path, profile, progress_offset_m)
    a_log_path = a_run / "launcher.log"
    b_log_path = b_run / "launcher.log"
    a_log = a_log_path.read_text(encoding="utf-8", errors="replace")
    b_log = b_log_path.read_text(encoding="utf-8", errors="replace")
    a_ros_log_path = a_run / "autoracer_launch.log"
    b_ros_log_path = b_run / "autoracer_launch.log"
    a_ros_log = a_ros_log_path.read_text(encoding="utf-8", errors="replace")
    b_ros_log = b_ros_log_path.read_text(encoding="utf-8", errors="replace")
    a_probe_path, a_probe = load_runtime_probe(a_root)
    b_probe_path, b_probe = load_runtime_probe(b_root)
    a_fusion = a_probe["plan5_measurement_fusion"]
    b_fusion = b_probe["plan5_measurement_fusion"]
    a_stable_forwarding = a_fusion["stable_forwarding"]
    b_forwarding = b_fusion["forwarding"]
    b_stable_forwarding = b_fusion["stable_forwarding"]
    b_graph = b_fusion["graph"]
    a_sim_elapsed = require_value(a_probe["sim_elapsed_sec"], "A sim elapsed")
    b_sim_elapsed = require_value(b_probe["sim_elapsed_sec"], "B sim elapsed")
    # The compact product probe deliberately disables the expensive raw
    # point-cloud subscription.  The NDT measurement input is the relevant
    # localization population and remains fully counted by the modifier probe.
    a_ndt_rate = observed_stamp_rate(a_fusion["raw_ndt"], a_sim_elapsed)
    b_ndt_rate = observed_stamp_rate(b_fusion["raw_ndt"], b_sim_elapsed)
    a_gnss_rate = observed_stamp_rate(a_fusion["gnss"], a_sim_elapsed)
    b_gnss_rate = observed_stamp_rate(b_fusion["gnss"], b_sim_elapsed)
    position_publish_period_sec = generator_profile.get("calibration", {}).get(
        "position_publish_period_sec"
    )
    if position_publish_period_sec is None:
        # Historical fixtures used one file for both roles.  Current product
        # validation passes the empirical sensor-generator profile explicitly
        # and therefore never relies on this compatibility default.
        position_publish_period_sec = 0.1
    position_publish_period_sec = float(position_publish_period_sec)
    if (
        not math.isfinite(position_publish_period_sec)
        or position_publish_period_sec <= 0.0
    ):
        raise ValueError(
            "GNSS generator position_publish_period_sec must be finite and positive"
        )
    expected_gnss_rate = 1.0 / position_publish_period_sec
    b_quality = b_fusion.get("receiver_quality_forwarding")
    b_reject_no_fresh_ndt_count = count_log_pattern(
        b_ros_log, r"no fresh valid NDT pose exists"
    )
    b_reject_not_timestamp_close_count = count_log_pattern(
        b_ros_log, r"NDT is not timestamp-close"
    )
    b_reject_timeout_count = count_log_pattern(
        b_ros_log, r"GNSS pose has timed out"
    )
    b_reject_covariance_count = count_log_pattern(
        b_ros_log, r"GNSS covariance"
    )

    a_p95 = require_value(a_trace["xy_error_m"]["p95"], "A xy p95")
    b_p95 = require_value(b_trace["xy_error_m"]["p95"], "B xy p95")
    a_max = require_value(a_trace["xy_error_m"]["max"], "A xy max")
    b_max = require_value(b_trace["xy_error_m"]["max"], "B xy max")
    checks = {
        "variant_a_is_ndt_only": (
            "localization_gnss_fusion=false" in a_log
            or (
                "localization_gnss_fusion=true" in a_log
                and a_stable_forwarding.get(
                    "active_gnss_position_total_forward_count", 0
                ) == 0
            )
        ),
        "variant_b_is_fusion": (
            "localization_gnss_fusion=true" in b_log
            and b_stable_forwarding.get(
                "active_gnss_position_total_forward_count",
                b_stable_forwarding.get(
                    "output_matching_gnss_position_measurement", 0
                ),
            ) > 0
        ),
        "same_frozen_seed": (
            f"fixposition_noise_seed={expected_seed}" in a_log
            and f"fixposition_noise_seed={expected_seed}" in b_log
        ),
        "same_run_contract_except_frozen_gnss_admission": (
            same_run_contract_except_gnss_admission(
                a_run / "run_contract_sha256.txt",
                b_run / "run_contract_sha256.txt",
            )
        ),
        "both_runtime_healthy": (
            (
                str(a_runtime["result"]).startswith("PASS")
                and str(b_runtime["result"]).startswith("PASS")
            )
            if scope == "full"
            else (
                not a_runtime.get("fault_reasons")
                and not b_runtime.get("fault_reasons")
                and str(a_runtime["result"]) in {"RUNNING", "INCOMPLETE", "PASS"}
                and str(b_runtime["result"]) in {"RUNNING", "INCOMPLETE", "PASS"}
            )
        ),
        "progress_gate": (
            float(a_runtime["progress_s_m"])
            >= 300.0
            and float(b_runtime["progress_s_m"])
            >= 300.0
        )
        if scope in {"short_fix", "short_weak"}
        else (
            float(a_runtime["progress_s_m"]) >= 10630.0
            and float(b_runtime["progress_s_m"]) >= 10630.0
        ),
        "fusion_overall_p95_not_degraded": b_p95 <= a_p95 + 0.02,
        "fusion_overall_max_not_degraded": b_max <= a_max + 0.20,
        "fusion_physical_margin_safe": (
            require_value(
                b_runtime["min_physical_road_margin_m"], "B physical margin"
            )
            >= 0.30
        ),
        "same_sensor_stream_population": (
            a_sim_elapsed >= 120.0
            and b_sim_elapsed >= 120.0
            # These are independent closed-loop runs: once localization
            # changes, wall time and the exact driven trajectory may differ.
            # Equality is established by the frozen generator contract and
            # seed above.  Here we independently require healthy observed
            # rates rather than pretending the subscriber samples are the
            # same byte stream.
            and 9.0 <= a_ndt_rate <= 10.5
            and 9.0 <= b_ndt_rate <= 10.5
            and 0.98 * expected_gnss_rate <= a_gnss_rate
            <= 1.02 * expected_gnss_rate
            and 0.98 * expected_gnss_rate <= b_gnss_rate
            <= 1.02 * expected_gnss_rate
            and b_ndt_rate >= 0.98 * a_ndt_rate
        ),
        "control_forwards_all_observed_ndt_unchanged": (
            a_stable_forwarding["raw_ndt_exact_forward_fraction"] == 1.0
            and a_stable_forwarding["ndt_pose_and_covariance_unchanged"] is True
        ),
        "fusion_forwards_all_observed_ndt_unchanged": (
            b_forwarding["raw_ndt_exact_forward_fraction"] == 1.0
            and b_forwarding["ndt_pose_and_covariance_unchanged"] is True
        ),
        "fusion_outputs_only_original_measurements": (
            b_forwarding["unmatched_output_count"] == 0
        ),
        "fusion_forwards_all_trusted_gnss_in_common_window": (
            (
                b_quality["matched_pose_count"]
                == sum(b_quality["input_by_quality"].values())
                == sum(b_quality["forwarded_xy_by_quality"].values())
                + sum(b_quality["rejected_xy_by_quality"].values())
                and b_quality["unmatched_pose_count"] == 0
                and b_quality["unattributed_forwarded_xy_count"] == 0
            )
            if b_quality is not None
            else (
                b_forwarding["output_matching_gnss_position_measurement"]
                + b_reject_no_fresh_ndt_count
                + b_reject_not_timestamp_close_count
                == b_fusion["gnss"]["message_count"]
            )
        ),
        "fusion_never_gnss_only": (
            b_forwarding[
                "gnss_position_forwarded_before_first_ndt_count"
            ]
            == 0
            and b_forwarding[
                "gnss_position_forwarded_during_ndt_source_outage"
            ]["count"]
            == 0
        ),
        "single_modifier_and_single_ekf": (
            len(b_graph["modifier_output_publishers"]) == 1
            and len(b_graph["ekf_output_publishers"]) == 1
        ),
        "queue_not_overflowed": (
            "Pose queue size" not in a_ros_log
            and "Pose queue size" not in b_ros_log
        ),
        "combined_measurement_rate_below_ekf_rate": (
            require_value(
                b_fusion["modifier_output"]["timing"]["rate_hz_stamp"],
                "B modifier output rate",
            )
            < 30.0
        ),
    }
    if scope == "short_fix":
        checks["fix_p95_material_improvement"] = a_p95 - b_p95 >= 0.03
    if scope in {"short_weak", "full"}:
        a_weak = [
            value
            for status, result in a_trace["by_gnss_status"].items()
            if status != "FIX"
            for value in [result["xy_error_m"]["p95"]]
            if value is not None
        ]
        b_weak = [
            value
            for status, result in b_trace["by_gnss_status"].items()
            if status != "FIX"
            for value in [result["xy_error_m"]["p95"]]
            if value is not None
        ]
        checks["weak_population_present"] = bool(a_weak and b_weak)
        checks["weak_p95_not_degraded"] = (
            bool(a_weak and b_weak)
            and max(b_weak) <= max(a_weak) + 0.05
        )
    if scope == "full":
        a_fix = a_trace["by_gnss_status"].get("FIX", {}) \
            .get("xy_error_m", {}).get("p95")
        b_fix = b_trace["by_gnss_status"].get("FIX", {}) \
            .get("xy_error_m", {}).get("p95")
        checks["fix_population_present"] = a_fix is not None and b_fix is not None
        checks["fix_p95_material_improvement"] = (
            a_fix is not None and b_fix is not None and a_fix - b_fix >= 0.03
        )
        required_route_classes = {
            "BIDIRECTIONAL_FIX",
            "SINGLE_TRAVERSAL_FIX",
            "BIDIRECTIONAL_WEAK",
        }
        checks["all_route_quality_classes_present"] = all(
            a_trace["by_route_class"]
            .get(route_class, {})
            .get("xy_error_m", {})
            .get("count", 0)
            > 0
            and b_trace["by_route_class"]
            .get(route_class, {})
            .get("xy_error_m", {})
            .get("count", 0)
            > 0
            for route_class in required_route_classes
        )
        checks["status_transition_population_present"] = (
            a_trace["status_transition_neighborhood"]["xy_error_m"][
                "count"
            ]
            > 0
            and b_trace["status_transition_neighborhood"]["xy_error_m"][
                "count"
            ]
            > 0
        )
        checks["natural_ndt_normal_and_degraded_populations_present"] = all(
            a_trace["by_ndt_condition"]
            .get(condition, {})
            .get("xy_error_m", {})
            .get("count", 0)
            > 0
            and b_trace["by_ndt_condition"]
            .get(condition, {})
            .get("xy_error_m", {})
            .get("count", 0)
            > 0
            for condition in ("NORMAL", "DEGRADED")
        )
        simulated_state = b_fusion.get("simulated_gnss_state", {})
        observed_states = set(simulated_state.get("status_counts", {}))
        checks["dynamic_route_quality_switches_observed"] = (
            "FIX" in observed_states
            and "PSRDIFF" in observed_states
            and (
                "NO_FIX" in observed_states
                or "PROPOGATED" in observed_states
            )
            and int(simulated_state.get("transition_count", 0)) > 0
        )

    status = (
        f"PASS_PLAN5_{scope.upper()}_AB"
        if all(checks.values())
        else f"REJECT_PLAN5_{scope.upper()}_AB"
    )
    report = {
        "format_version": 1,
        "contract": "TM99_PLAN5_FROZEN_SAME_INPUT_AB_V1",
        "scope": scope,
        "status": status,
        "checks": checks,
        "delta_b_minus_a": {
            "xy_error_p95_m": b_p95 - a_p95,
            "xy_error_max_m": b_max - a_max,
        },
        "a_ndt_only": {
            "trace": a_trace,
            "runtime": a_runtime,
        },
        "b_fusion": {
            "trace": b_trace,
            "runtime": b_runtime,
        },
        "inputs": {
            "profile": file_record(profile_path),
            "gnss_generator_profile": file_record(generator_profile_path),
            "a_runtime": file_record(a_runtime_path),
            "b_runtime": file_record(b_runtime_path),
            "a_trace": file_record(a_trace_path),
            "b_trace": file_record(b_trace_path),
            "a_launcher_log": file_record(a_log_path),
            "b_launcher_log": file_record(b_log_path),
            "a_autoware_log": file_record(a_ros_log_path),
            "b_autoware_log": file_record(b_ros_log_path),
            "a_localization_probe": file_record(a_probe_path),
            "b_localization_probe": file_record(b_probe_path),
            "a_run_contract": file_record(a_run / "run_contract_sha256.txt"),
            "b_run_contract": file_record(b_run / "run_contract_sha256.txt"),
        },
        "measurement_accounting": {
            "a_ndt_only": {
                "raw_ndt_input_count": a_fusion["raw_ndt"]["message_count"],
                "gnss_sensor_pose_count": a_fusion["gnss"]["message_count"],
                "ndt_measurement_rate_hz_sim": a_ndt_rate,
                "gnss_rate_hz_sim": a_gnss_rate,
                "expected_gnss_rate_hz_from_profile": expected_gnss_rate,
                "ekf_pose_measurement_input_count": a_fusion[
                    "modifier_output"
                ]["message_count"],
                "queue_peak_observation": (
                    "no overflow warning; unchanged max_pose_queue_size=5 "
                    "therefore observed peak is bounded by 5"
                ),
                "ekf_mahalanobis_rejection_log_count": count_log_pattern(
                    a_ros_log, r"Mahalanobis distance .* is over the limit"
                ),
            },
            "b_fusion": {
                "raw_ndt_input_count": b_fusion["raw_ndt"]["message_count"],
                "gnss_sensor_pose_count": b_fusion["gnss"]["message_count"],
                "ndt_measurement_rate_hz_sim": b_ndt_rate,
                "gnss_rate_hz_sim": b_gnss_rate,
                "expected_gnss_rate_hz_from_profile": expected_gnss_rate,
                "receiver_quality_accounting": b_quality,
                "stable_forwarding": b_stable_forwarding,
                "modifier_output_count": b_fusion["modifier_output"][
                    "message_count"
                ],
                "ndt_exact_forward_count": b_forwarding[
                    "output_exactly_matching_raw_ndt"
                ],
                "gnss_exact_forward_count": b_forwarding[
                    "output_exactly_matching_gnss"
                ],
                "gnss_position_measurement_forward_count": b_forwarding[
                    "output_matching_gnss_position_measurement"
                ],
                "unmatched_output_count": b_forwarding[
                    "unmatched_output_count"
                ],
                "modifier_reject_no_fresh_ndt_count": (
                    b_reject_no_fresh_ndt_count
                ),
                "modifier_reject_not_timestamp_close_count": (
                    b_reject_not_timestamp_close_count
                ),
                "modifier_reject_timeout_count": b_reject_timeout_count,
                "modifier_reject_covariance_count": b_reject_covariance_count,
                "trusted_gnss_accounting_identity": (
                    "forwarded_position_measurement + "
                    "rejected_no_fresh_ndt + rejected_not_timestamp_close "
                    "== modifier_gnss_input"
                ),
                "ekf_mahalanobis_rejection_log_count": count_log_pattern(
                    b_ros_log, r"Mahalanobis distance .* is over the limit"
                ),
                "queue_peak_observation": (
                    "no overflow warning; unchanged max_pose_queue_size=5 "
                    "therefore observed peak is bounded by 5"
                ),
                "simulated_gnss_state": b_fusion.get(
                    "simulated_gnss_state", {}
                ),
            },
        },
        "frozen_gates": {
            "fix_p95_material_improvement_m": 0.03,
            "weak_p95_max_degradation_m": 0.05,
            "overall_p95_max_degradation_m": 0.02,
            "overall_max_max_degradation_m": 0.20,
            "minimum_physical_road_margin_m": 0.30,
        },
        "progress_offset_m": progress_offset_m,
    }
    write_json_atomic(output, report)
    return report


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--a-root", type=Path, required=True)
    parser.add_argument("--b-root", type=Path, required=True)
    parser.add_argument("--profile", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument(
        "--scope", choices=("short_fix", "short_weak", "full"), required=True
    )
    parser.add_argument("--progress-offset-m", type=float, default=0.0)
    parser.add_argument("--expected-seed", type=int, default=20260606)
    parser.add_argument("--gnss-generator-profile", type=Path)
    args = parser.parse_args()
    result = evaluate(
        args.a_root,
        args.b_root,
        args.profile,
        args.output,
        args.scope,
        args.progress_offset_m,
        args.expected_seed,
        args.gnss_generator_profile,
    )
    print(json.dumps({"status": result["status"], "checks": result["checks"]}, indent=2))
    if not result["status"].startswith("PASS"):
        raise SystemExit(1)


if __name__ == "__main__":
    main()
