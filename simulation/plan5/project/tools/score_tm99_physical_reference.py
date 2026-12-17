#!/usr/bin/env python3
"""Score a TM99 CarMaker physical-reference run from authoritative RoadEval data."""

from __future__ import annotations

import argparse
import csv
import hashlib
import json
import math
import re
from pathlib import Path


STRICT_REFERENCE_THRESHOLDS = {
    "lateral_abs_p95_m_max": 0.30,
    "lateral_abs_max_m_max": 0.60,
}

PHYSICAL_THRESHOLDS = {
    "minimum_vehicle_boundary_margin_m": 0.0,
    "maximum_backward_road_jump_m": 1.0,
    "maximum_road_step_residual_m": 2.0,
}

REQUIRED_COLUMNS = {
    "sim_time",
    "road_s",
    "lateral_t",
    "speed",
    "on_road",
    "roadeval_ok",
}

FAILURE_LOG_PATTERN = re.compile(
    r"vehicle leaves road|simulation abort(?:ed)?|collision detected|vehicle collision",
    re.IGNORECASE,
)


def _sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def _percentile(values: list[float], percentile: float) -> float:
    ordered = sorted(values)
    position = (len(ordered) - 1) * percentile / 100.0
    lower = math.floor(position)
    upper = math.ceil(position)
    if lower == upper:
        return ordered[lower]
    fraction = position - lower
    return ordered[lower] * (1.0 - fraction) + ordered[upper] * fraction


def _summary(values: list[float]) -> dict[str, float | int]:
    return {
        "count": len(values),
        "mean": sum(values) / len(values),
        "p50": _percentile(values, 50.0),
        "p95": _percentile(values, 95.0),
        "p99": _percentile(values, 99.0),
        "max": max(values),
    }


def _read_progress(path: Path) -> list[dict[str, float]]:
    with path.open(encoding="utf-8", newline="") as stream:
        reader = csv.DictReader(stream)
        missing = REQUIRED_COLUMNS - set(reader.fieldnames or ())
        if missing:
            raise ValueError(f"{path}: missing columns {sorted(missing)}")
        rows = []
        for ordinal, source in enumerate(reader, start=2):
            row = {name: float(source[name]) for name in REQUIRED_COLUMNS}
            if not all(math.isfinite(value) for value in row.values()):
                raise ValueError(f"{path}:{ordinal}: non-finite value")
            rows.append(row)
    if len(rows) < 2:
        raise ValueError(f"{path}: at least two RoadEval rows are required")
    if any(
        current["sim_time"] <= previous["sim_time"]
        for previous, current in zip(rows, rows[1:])
    ):
        raise ValueError(f"{path}: sim_time must be strictly increasing")
    return rows


def _boundary_margin(
    lateral_t: float,
    *,
    road_left_width_m: float,
    road_right_width_m: float,
    vehicle_half_width_m: float,
) -> float:
    road_extent = road_left_width_m if lateral_t >= 0.0 else road_right_width_m
    return road_extent - abs(lateral_t) - vehicle_half_width_m


def evaluate(
    run_dir: Path,
    *,
    minimum_route_progress_m: float,
    speed_limit_mps: float,
    road_left_width_m: float,
    road_right_width_m: float,
    vehicle_half_width_m: float,
) -> dict[str, object]:
    numeric_inputs = {
        "minimum_route_progress_m": minimum_route_progress_m,
        "speed_limit_mps": speed_limit_mps,
        "road_left_width_m": road_left_width_m,
        "road_right_width_m": road_right_width_m,
        "vehicle_half_width_m": vehicle_half_width_m,
    }
    if not all(math.isfinite(value) and value > 0.0 for value in numeric_inputs.values()):
        raise ValueError("all numeric contract inputs must be positive and finite")
    if vehicle_half_width_m >= min(road_left_width_m, road_right_width_m):
        raise ValueError("vehicle half-width must be smaller than both road extents")

    progress_path = run_dir / "route_progress.csv"
    vehicle_state_path = run_dir / "vehicle_state.csv"
    runtime_path = run_dir / "runtime_summary.json"
    log_path = run_dir / "carmaker.log"
    for path in (progress_path, vehicle_state_path, runtime_path, log_path):
        if not path.is_file():
            raise FileNotFoundError(path)

    rows = _read_progress(progress_path)
    runtime = json.loads(runtime_path.read_text(encoding="utf-8"))
    log_text = log_path.read_text(encoding="utf-8", errors="replace")
    failure_log_matches = [
        line.strip()
        for line in log_text.splitlines()
        if FAILURE_LOG_PATTERN.search(line)
    ]

    road_s = [row["road_s"] for row in rows]
    lateral_abs = [abs(row["lateral_t"]) for row in rows]
    speeds = [row["speed"] for row in rows]
    margins = [
        _boundary_margin(
            row["lateral_t"],
            road_left_width_m=road_left_width_m,
            road_right_width_m=road_right_width_m,
            vehicle_half_width_m=vehicle_half_width_m,
        )
        for row in rows
    ]

    backward_jumps = []
    road_step_residuals = []
    for previous, current in zip(rows, rows[1:]):
        delta_t = current["sim_time"] - previous["sim_time"]
        delta_s = current["road_s"] - previous["road_s"]
        speed_bound = max(previous["speed"], current["speed"]) * delta_t
        backward_jumps.append(max(0.0, -delta_s))
        road_step_residuals.append(max(0.0, abs(delta_s) - speed_bound))

    runtime_checks = runtime.get("checks") or {}
    required_runtime_checks = {
        name: runtime_checks.get(name) is True
        for name in (
            "carmaker_exit_zero",
            "no_load_errors",
            "no_sim_abort",
            "no_vehicle_leaves_road",
        )
    }
    max_road_s = max(road_s)
    physical_checks = {
        "runtime_status_pass": runtime.get("status") == "PASS",
        **required_runtime_checks,
        "minimum_route_progress": max_road_s >= minimum_route_progress_m,
        "roadeval_valid_all_samples": all(row["roadeval_ok"] == 1.0 for row in rows),
        "vehicle_on_road_all_samples": all(row["on_road"] == 1.0 for row in rows),
        "vehicle_boundary_margin_nonnegative": min(margins)
        >= PHYSICAL_THRESHOLDS["minimum_vehicle_boundary_margin_m"],
        "speed_bounded": max(speeds) <= speed_limit_mps,
        "no_backward_road_layer_jump": max(backward_jumps)
        <= PHYSICAL_THRESHOLDS["maximum_backward_road_jump_m"],
        "road_progress_step_continuous": max(road_step_residuals)
        <= PHYSICAL_THRESHOLDS["maximum_road_step_residual_m"],
        "no_failure_event_in_carmaker_log": not failure_log_matches,
    }
    strict_checks = {
        "lateral_abs_p95": _percentile(lateral_abs, 95.0)
        <= STRICT_REFERENCE_THRESHOLDS["lateral_abs_p95_m_max"],
        "lateral_abs_max": max(lateral_abs)
        <= STRICT_REFERENCE_THRESHOLDS["lateral_abs_max_m_max"],
    }
    physical_status = "PASS" if all(physical_checks.values()) else "FAIL"
    strict_status = "PASS" if all(strict_checks.values()) else "FAIL"

    return {
        "schema_version": 1,
        "contract": "tm99_phase3_physical_reference_v1",
        "status": "PASS" if physical_status == strict_status == "PASS" else "FAIL",
        "physical_drivability_status": physical_status,
        "strict_reference_tracking_status": strict_status,
        "interpretation": (
            "The top-level Phase-3 status preserves every predeclared gate. "
            "Physical drivability and strict centreline tracking are also reported "
            "separately so an IPGDriver tracking miss cannot be mistaken for an "
            "RD5 road-safety failure."
        ),
        "thresholds_frozen_before_scoring": {
            "physical": {
                **PHYSICAL_THRESHOLDS,
                "minimum_route_progress_m": minimum_route_progress_m,
                "speed_limit_mps": speed_limit_mps,
                "road_left_width_m": road_left_width_m,
                "road_right_width_m": road_right_width_m,
                "vehicle_half_width_m": vehicle_half_width_m,
            },
            "strict_reference_tracking": STRICT_REFERENCE_THRESHOLDS,
        },
        "inputs": {
            "run_dir": str(run_dir.resolve()),
            "route_progress_csv_sha256": _sha256(progress_path),
            "vehicle_state_csv_sha256": _sha256(vehicle_state_path),
            "runtime_summary_json_sha256": _sha256(runtime_path),
            "carmaker_log_sha256": _sha256(log_path),
        },
        "coverage": {
            "samples": len(rows),
            "start_road_s_m": road_s[0],
            "end_road_s_m": road_s[-1],
            "maximum_road_s_m": max_road_s,
            "route_length_m": runtime.get("route_length_m"),
            "end_fraction": (
                max_road_s / float(runtime["route_length_m"])
                if float(runtime.get("route_length_m") or 0.0) > 0.0
                else None
            ),
        },
        "metrics": {
            "absolute_lateral_t_m": _summary(lateral_abs),
            "speed_mps": _summary(speeds),
            "vehicle_boundary_margin_m": {
                **_summary(margins),
                "min": min(margins),
            },
            "maximum_backward_road_jump_m": max(backward_jumps),
            "maximum_road_step_residual_m": max(road_step_residuals),
            "on_road_ratio": sum(row["on_road"] == 1.0 for row in rows) / len(rows),
            "roadeval_valid_ratio": sum(
                row["roadeval_ok"] == 1.0 for row in rows
            )
            / len(rows),
        },
        "physical_checks": physical_checks,
        "strict_reference_tracking_checks": strict_checks,
        "failure_log_matches": failure_log_matches,
        "proof_boundary": [
            "RoadEval road_s/lateral_t is authoritative for the CarMaker physical road.",
            "Boundary margin uses the configured road extents and vehicle half-width; it is not a collision-volume proof.",
            "This report does not use localization output and therefore cannot prove localization or autonomous control.",
        ],
    }


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--run-dir", required=True, type=Path)
    parser.add_argument("--minimum-route-progress-m", required=True, type=float)
    parser.add_argument("--speed-limit-mps", required=True, type=float)
    parser.add_argument("--road-left-width-m", required=True, type=float)
    parser.add_argument("--road-right-width-m", required=True, type=float)
    parser.add_argument("--vehicle-half-width-m", required=True, type=float)
    parser.add_argument("--output", required=True, type=Path)
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    report = evaluate(
        args.run_dir,
        minimum_route_progress_m=args.minimum_route_progress_m,
        speed_limit_mps=args.speed_limit_mps,
        road_left_width_m=args.road_left_width_m,
        road_right_width_m=args.road_right_width_m,
        vehicle_half_width_m=args.vehicle_half_width_m,
    )
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(report, indent=2))
    return 0 if report["status"] == "PASS" else 1


if __name__ == "__main__":
    raise SystemExit(main())
