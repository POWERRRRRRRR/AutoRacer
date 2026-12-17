#!/usr/bin/env python3

"""Derive a conservative ACTIVE-to-FINISHED sim-time interval from frozen logs."""

from __future__ import annotations

import argparse
import json
import math
import re
from pathlib import Path


ACTIVE_RE = re.compile(
    r"\[([0-9]+(?:\.[0-9]+)?)\].*race runtime ARMING -> ACTIVE"
)
GT_RE = re.compile(
    r"\[([0-9]+(?:\.[0-9]+)?)\].*Ground-truth stamp="
    r"([0-9]+(?:\.[0-9]+)?) sim_time=([0-9]+(?:\.[0-9]+)?)"
)


def derive_elapsed_interval(
    active_wall_sec: float,
    anchors: list[tuple[float, float]],
    finished_sim_sec: float,
) -> dict:
    values = (active_wall_sec, finished_sim_sec)
    if not all(math.isfinite(value) for value in values):
        raise ValueError("transition stamps must be finite")
    ordered = sorted(anchors)
    if len(ordered) < 2 or any(
        not math.isfinite(value) for pair in ordered for value in pair
    ):
        raise ValueError("at least two finite wall/sim anchors are required")
    lower = max((item for item in ordered if item[0] <= active_wall_sec), default=None)
    upper = min((item for item in ordered if item[0] >= active_wall_sec), default=None)
    if lower is None or upper is None or upper[0] <= lower[0]:
        raise ValueError("ACTIVE wall stamp is not bracketed by distinct anchors")
    ratio = (active_wall_sec - lower[0]) / (upper[0] - lower[0])
    interpolated_active = lower[1] + ratio * (upper[1] - lower[1])
    minimum_elapsed = finished_sim_sec - upper[1]
    maximum_elapsed = finished_sim_sec - lower[1]
    interpolated_elapsed = finished_sim_sec - interpolated_active
    if minimum_elapsed < 0.0 or maximum_elapsed < minimum_elapsed:
        raise ValueError("invalid elapsed-time interval")
    return {
        "active_wall_sec": active_wall_sec,
        "lower_anchor": {"wall_sec": lower[0], "sim_sec": lower[1]},
        "upper_anchor": {"wall_sec": upper[0], "sim_sec": upper[1]},
        "interpolated_active_sim_sec": interpolated_active,
        "finished_sim_sec": finished_sim_sec,
        "elapsed_sim_sec": {
            "minimum": minimum_elapsed,
            "interpolated": interpolated_elapsed,
            "maximum": maximum_elapsed,
        },
    }


def _single_active_wall(log: Path) -> float:
    values = [
        float(match.group(1))
        for line in log.open(encoding="utf-8", errors="replace")
        if (match := ACTIVE_RE.search(line))
    ]
    if len(values) != 1:
        raise ValueError(f"expected one ARMING -> ACTIVE event, found {len(values)}")
    return values[0]


def _anchors(log: Path) -> list[tuple[float, float]]:
    result = []
    for line in log.open(encoding="utf-8", errors="replace"):
        match = GT_RE.search(line)
        if match:
            wall, _stamp, sim = map(float, match.groups())
            result.append((wall, sim))
    return result


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--autoracer-log", type=Path, required=True)
    parser.add_argument("--launcher-log", type=Path, required=True)
    parser.add_argument("--race-report", type=Path, required=True)
    parser.add_argument("--maximum-elapsed-sec", type=float, default=900.0)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()

    report = json.loads(args.race_report.read_text(encoding="utf-8"))
    manager = report.get("runtime_manager", {})
    if manager.get("state") != "FINISHED" or manager.get("reason") != "STOP_CONFIRMED":
        raise ValueError("race report does not contain FINISHED/STOP_CONFIRMED")
    result = derive_elapsed_interval(
        _single_active_wall(args.autoracer_log),
        _anchors(args.launcher_log),
        float(manager["stamp"]),
    )
    maximum = result["elapsed_sim_sec"]["maximum"]
    status = "PASS" if maximum <= args.maximum_elapsed_sec else "FAIL"
    payload = {
        "schema_version": 1,
        "witness": "TM99_ACTIVE_TO_FINISHED_CONSERVATIVE_LOG_BRACKET_V1",
        "status": status,
        "maximum_elapsed_sec": args.maximum_elapsed_sec,
        "derivation": result,
        "semantics": "The decision uses the worst-case bracket maximum; interpolation is diagnostic only.",
    }
    args.output.parent.mkdir(parents=True, exist_ok=True)
    temporary = args.output.with_suffix(args.output.suffix + ".tmp")
    temporary.write_text(json.dumps(payload, indent=2) + "\n", encoding="utf-8")
    temporary.replace(args.output)
    raise SystemExit(0 if status == "PASS" else 1)


if __name__ == "__main__":
    main()
