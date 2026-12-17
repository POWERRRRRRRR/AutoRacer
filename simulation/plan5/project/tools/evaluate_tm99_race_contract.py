#!/usr/bin/env python3

import argparse
import hashlib
import json
import math
from pathlib import Path


CONTRACT_VERSION = "tm99_low_speed_closed_loop_v4"
COURSE_MATCH_METHOD = (
    "continuous_3d_segment_projection_with_segment_tangent_v2"
)

CLOSED_LOOP_THRESHOLDS = {
    "route_end_tolerance_m": 5.0,
    "minimum_physical_road_margin_m": 0.20,
    "course_tracking_cross_track_p95_m": 0.50,
    "heading_error_p95_deg": 3.0,
    "course_tracking_heading_error_max_deg": 8.0,
    "speed_overshoot_allowance_mps": 0.50,
    "steady_speed_error_p95_mps": 0.50,
    "steady_speed_error_max_mps": 1.00,
    "control_apply_age_p95_sec": 0.05,
    "control_apply_age_max_sec": 0.10,
    "localization_xy_max_m": 2.0,
    "localization_xy_p95_m": 1.0,
    "localization_xy_p99_m": 1.5,
    "localization_yaw_p95_deg": 1.5,
    "localization_matched_ratio": 0.995,
    "localization_first_output_delay_sec": 25.0,
    "localization_max_output_gap_sec": 0.50,
    "raw_control_rate_hz": 30.0,
    "final_control_rate_hz": 30.0,
    "trajectory_rate_hz": 9.0,
    "localization_rate_hz": 45.0,
    "vehicle_status_rate_hz": 18.0,
    "raw_control_max_gap_sec": 0.20,
    "final_control_max_gap_sec": 0.20,
    "trajectory_max_gap_sec": 0.35,
    "sim_to_wall_ratio_min": 0.90,
    "sim_to_wall_ratio_max": 1.10,
}

ACCURACY_THRESHOLDS = {
    "urban_strict_reference": {
        "xy_mean_m": 0.30,
        "xy_p95_m": 0.50,
        "xy_p99_m": 0.80,
        "xy_max_m": 1.50,
        "yaw_p95_deg": 0.50,
        "longest_over_1m_sec": 1.0,
    },
    "phase4_engineering_reference": {
        "xy_p95_m": 1.50,
        "xy_max_m": 2.0,
        "yaw_p95_deg": 2.0,
    },
    "operator_stated_tolerance": {
        "xy_p95_m": 2.0,
        "xy_max_m": 2.0,
        "yaw_p95_deg": 2.0,
    },
}


def _sha256(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def _accuracy_classification(localization):
    xy = localization["xy_error_m"]
    observed = {
        "xy_mean_m": xy["mean"],
        "xy_p95_m": xy["p95"],
        "xy_p99_m": xy["p99"],
        "xy_max_m": xy["max"],
        "yaw_p95_deg": localization["yaw_error_p95_deg"],
        "longest_over_1m_sec": localization["longest_over_1m_sec"],
    }
    result = {}
    for name, thresholds in ACCURACY_THRESHOLDS.items():
        checks = {
            metric: math.isfinite(float(observed[metric]))
            and float(observed[metric]) <= limit
            for metric, limit in thresholds.items()
        }
        result[name] = {
            "status": "PASS" if all(checks.values()) else "FAIL",
            "thresholds": thresholds,
            "checks": checks,
        }
    return observed, result


def evaluate(report_path, course_path, speed_limit_mps):
    evaluator_path = Path(__file__).resolve()
    report = json.loads(report_path.read_text(encoding="utf-8"))
    if report.get("schema_version", 0) < 6:
        raise ValueError(
            "race report lacks continuous course-segment tracking metrics"
        )
    course_tracking = report.get("course_tracking") or {}
    if course_tracking.get("course_match") != COURSE_MATCH_METHOD:
        raise ValueError("race report course-matching contract mismatch")
    manifest_path = course_path / "manifest.json"
    manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
    if manifest.get("validation", {}).get("status") != "PASS":
        raise ValueError("course manifest validation did not pass")
    for name, contract in manifest.get("assets", {}).items():
        path = course_path / name
        if not path.is_file() or _sha256(path) != contract.get("sha256"):
            raise ValueError(f"course asset contract mismatch: {name}")

    thresholds = CLOSED_LOOP_THRESHOLDS
    rates = report["rates"]
    localization = report["localization"]
    xy = localization["xy_error_m"]
    runtime = report.get("runtime_manager") or {}
    operation = report.get("operation_mode") or {}
    speed = report["steady_speed_error_mps"]
    apply_age = report["final_control_apply_age_sec"]
    checks = {
        "course_length_bound": math.isclose(
            report["course_length_m"],
            manifest["geometry"]["course_length_m"],
            rel_tol=0.0,
            abs_tol=1.0e-6,
        ),
        "runtime_finished": runtime.get("state") == "FINISHED",
        "runtime_stop_confirmed": runtime.get("reason") == "STOP_CONFIRMED",
        "route_arrived": report.get("route_state") == 6,
        "route_progress_complete": report["progress_s_m"]
        >= report["course_length_m"] - thresholds["route_end_tolerance_m"],
        "no_runtime_fault": not report.get("fault_reasons"),
        "manual_handover_after_stop": report.get("control_mode") == 4,
        "park_after_stop": report.get("gear") == 22,
        "autoware_control_disabled_after_stop": operation.get("control_enabled") is False,
        "physical_road_margin": report["min_physical_road_margin_m"]
        >= thresholds["minimum_physical_road_margin_m"],
        "course_tracking_cross_track_p95": course_tracking[
            "cross_track_abs_p95_m"
        ]
        <= thresholds["course_tracking_cross_track_p95_m"],
        "heading_error_p95": report["p95_abs_heading_error_deg"]
        <= thresholds["heading_error_p95_deg"],
        "course_tracking_heading_error_max": course_tracking[
            "heading_error_abs_max_deg"
        ]
        <= thresholds["course_tracking_heading_error_max_deg"],
        "speed_bounded": report["max_speed_mps"]
        <= speed_limit_mps + thresholds["speed_overshoot_allowance_mps"],
        "steady_speed_error_samples_present": speed["count"] > 0,
        "steady_speed_error_p95": speed["p95"]
        <= thresholds["steady_speed_error_p95_mps"],
        "steady_speed_error_max": speed["max"]
        <= thresholds["steady_speed_error_max_mps"],
        "control_apply_samples_present": apply_age["count"] > 0,
        "control_apply_age_p95": apply_age["p95"]
        <= thresholds["control_apply_age_p95_sec"],
        "control_apply_age_max": apply_age["max"]
        <= thresholds["control_apply_age_max_sec"],
        "localization_xy_max": xy["max"]
        <= thresholds["localization_xy_max_m"],
        "localization_xy_p95": xy["p95"]
        <= thresholds["localization_xy_p95_m"],
        "localization_xy_p99": xy["p99"]
        <= thresholds["localization_xy_p99_m"],
        "localization_yaw_p95": localization["yaw_error_p95_deg"]
        <= thresholds["localization_yaw_p95_deg"],
        "localization_matched_ratio": localization["matched_ratio"]
        >= thresholds["localization_matched_ratio"],
        "localization_first_output_delay": localization["first_output_delay_sec"]
        <= thresholds["localization_first_output_delay_sec"],
        "localization_max_output_gap": localization["max_output_gap_sec"]
        <= thresholds["localization_max_output_gap_sec"],
        "raw_control_rate": rates["raw_control"]["rate_hz"]
        >= thresholds["raw_control_rate_hz"],
        "final_control_rate": rates["final_control"]["rate_hz"]
        >= thresholds["final_control_rate_hz"],
        "trajectory_rate": rates["trajectory"]["rate_hz"]
        >= thresholds["trajectory_rate_hz"],
        "localization_rate": rates["localization"]["rate_hz"]
        >= thresholds["localization_rate_hz"],
        "vehicle_status_rate": rates["vehicle_status"]["rate_hz"]
        >= thresholds["vehicle_status_rate_hz"],
        "raw_control_gap": rates["raw_control"]["max_gap_sec"]
        <= thresholds["raw_control_max_gap_sec"],
        "final_control_gap": rates["final_control"]["max_gap_sec"]
        <= thresholds["final_control_max_gap_sec"],
        "trajectory_gap": rates["trajectory"]["max_gap_sec"]
        <= thresholds["trajectory_max_gap_sec"],
        "ground_truth_continuous": report["ground_truth_discontinuities"] == 0,
        "sim_to_wall_ratio": thresholds["sim_to_wall_ratio_min"]
        <= report["sim_to_wall_ratio"]
        <= thresholds["sim_to_wall_ratio_max"],
    }
    accuracy_observed, accuracy = _accuracy_classification(localization)
    full_route = report["course_length_m"] >= 10_000.0
    route_scope = "full_tm99_downhill" if full_route else "prototype_segment"
    limitations = [
        "CarMaker ground truth and RoadEval are validation-only and are not controller inputs.",
        "The official uphill PCD remains a cross-source map; accuracy classes are reported separately from physical closed-loop safety.",
    ]
    if full_route:
        limitations.insert(
            0,
            "This contract proves the configured full digital-twin route; it does not replace real-vehicle proving-ground validation.",
        )
    else:
        limitations.insert(
            0,
            "This contract proves only the configured prototype segment and does not prove the full 10.643 km route.",
        )

    return {
        "schema_version": 1,
        "contract": CONTRACT_VERSION,
        "route_scope": route_scope,
        "status": "PASS" if all(checks.values()) else "FAIL",
        "selected_contract_scope": (
        "Low-speed closed-loop drivability in the measured TM99 RD5. "
        "Physical RoadEval clearance is normative; the deliberately capped "
        "1.5 m functional corridor and ground-truth-to-course CTE are reported "
        "but advisory. Controller tracking is measured from the localization "
        "pose it actually consumes; localization accuracy and physical safety "
        "remain independent hard gates. Maximum heading is therefore a "
        "controller-tracking gate, while physical ground-truth heading p95 "
        "and RoadEval clearance remain physical-fidelity gates."
        ),
        "source": {
            "evaluator": str(evaluator_path),
            "evaluator_sha256": _sha256(evaluator_path),
            "race_report": str(report_path),
            "race_report_sha256": _sha256(report_path),
            "course": str(course_path),
            "course_manifest_sha256": _sha256(manifest_path),
            "road_extents_sha256": _sha256(course_path / "road_extents.csv"),
        },
        "configured_speed_limit_mps": speed_limit_mps,
        "thresholds": thresholds,
        "checks": checks,
        "observed": {
            "course_length_m": report["course_length_m"],
            "progress_s_m": report["progress_s_m"],
            "ground_truth_distance_m": report["ground_truth_distance_m"],
            "max_speed_mps": report["max_speed_mps"],
            "cross_track_abs_p95_m": report["p95_abs_cross_track_m"],
            "cross_track_abs_max_m": report["max_abs_cross_track_m"],
            "course_tracking_cross_track_abs_p95_m": course_tracking[
                "cross_track_abs_p95_m"
            ],
            "course_tracking_cross_track_abs_max_m": course_tracking[
                "cross_track_abs_max_m"
            ],
            "course_tracking_heading_error_abs_p95_deg": course_tracking[
                "heading_error_abs_p95_deg"
            ],
            "course_tracking_heading_error_abs_max_deg": course_tracking[
                "heading_error_abs_max_deg"
            ],
            "heading_error_abs_p95_deg": report["p95_abs_heading_error_deg"],
            "heading_error_abs_max_deg": report["max_abs_heading_error_deg"],
            "functional_corridor_margin_min_m": report["min_boundary_margin_m"],
            "physical_road_margin_min_m": report["min_physical_road_margin_m"],
        },
        "accuracy_observed": accuracy_observed,
        "accuracy_classification": accuracy,
        "limitations": limitations,
    }


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--report", type=Path, required=True)
    parser.add_argument("--course", type=Path, required=True)
    parser.add_argument("--speed-limit-mps", type=float, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    if not math.isfinite(args.speed_limit_mps) or args.speed_limit_mps <= 0.0:
        raise ValueError("speed limit must be positive and finite")
    result = evaluate(args.report, args.course, args.speed_limit_mps)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(
        json.dumps(result, indent=2, sort_keys=True) + "\n", encoding="utf-8"
    )
    print(json.dumps(result, indent=2, sort_keys=True))
    raise SystemExit(0 if result["status"] == "PASS" else 1)


if __name__ == "__main__":
    main()
