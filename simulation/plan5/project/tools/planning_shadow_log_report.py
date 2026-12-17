#!/usr/bin/env python3

import argparse
import csv
import json
import math
from pathlib import Path
import re


PLANNING_RE = re.compile(
    r"Planning shadow: progress_index=(\d+) points=(\d+) .* cycle_ms=([0-9.]+)"
)
FIXPOSITION_RE = re.compile(
    r"Fixposition sim mode=.* stamp=([0-9.]+).* "
    r"enu=\(([-0-9.]+), ([-0-9.]+), ([-0-9.]+)\).* "
    r"yaw=([-0-9.]+).* speed=([-0-9.]+)"
)
SIM_STOP_RE = re.compile(r"Simulation stopped at ([0-9.]+)")
ERROR_RE = re.compile(
    r"\[ERROR\]|Traceback|SIM_ABORT|Planning visualization rejected|OUT_OF_ORDER"
)


def percentile(values, fraction):
    ordered = sorted(values)
    position = fraction * (len(ordered) - 1)
    lower = int(math.floor(position))
    upper = int(math.ceil(position))
    ratio = position - lower
    return ordered[lower] + (ordered[upper] - ordered[lower]) * ratio


def load_course(course_dir):
    manifest_path = course_dir / "manifest.json"
    manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
    samples = []
    with (course_dir / "course.csv").open(encoding="ascii", newline="") as stream:
        for row in csv.DictReader(stream):
            samples.append((float(row["s"]), float(row["x"]), float(row["y"])))
    return manifest, samples


def load_key_values(path):
    values = {}
    if not path.is_file():
        return values
    for line in path.read_text(encoding="utf-8").splitlines():
        if "=" in line:
            key, value = line.split("=", 1)
            values[key.strip()] = value.strip()
    return values


def load_run_contract(path, workspace):
    hashes = {}
    for line in path.read_text(encoding="ascii").splitlines():
        digest, filename = line.split(maxsplit=1)
        file_path = Path(filename)
        try:
            key = str(file_path.relative_to(workspace))
        except ValueError:
            key = str(file_path)
        hashes[key] = digest
    return hashes


def build_report(run_dir, course_dir, workspace):
    planner_log = (run_dir / "autoracer_launch.log").read_text(
        encoding="utf-8", errors="replace"
    )
    launcher_log = (run_dir / "launcher.log").read_text(
        encoding="utf-8", errors="replace"
    )
    diagnostics = [
        (int(index), int(points), float(cycle_ms))
        for index, points, cycle_ms in PLANNING_RE.findall(planner_log)
    ]
    if not diagnostics:
        raise ValueError("no planning diagnostics found")
    manifest, course = load_course(course_dir)
    indexes = [sample[0] for sample in diagnostics]
    cycle_times = [sample[2] for sample in diagnostics]
    last_index = indexes[-1]
    if last_index >= len(course):
        raise ValueError("planning progress index exceeds course size")

    fixposition = FIXPOSITION_RE.findall(launcher_log)
    if not fixposition:
        raise ValueError("no Fixposition samples found")
    stamp, sensor_x, sensor_y, _, yaw, speed = map(float, fixposition[-1])
    base_x = sensor_x - 1.9 * math.cos(yaw)
    base_y = sensor_y - 1.9 * math.sin(yaw)
    endpoint_error = math.hypot(base_x - course[-1][1], base_y - course[-1][2])
    route_state_text = (run_dir / "final_route_state.yaml").read_text(
        encoding="utf-8", errors="replace"
    )
    route_state_match = re.search(r"^state:\s*(\d+)\s*$", route_state_text, re.MULTILINE)
    route_state = int(route_state_match.group(1)) if route_state_match else -1
    stopped = SIM_STOP_RE.findall(launcher_log)
    runtime = load_key_values(run_dir / "runtime_status.txt")
    error_count = len(ERROR_RE.findall(planner_log + "\n" + launcher_log))

    progress_fraction = course[last_index][0] / course[-1][0]
    rollbacks = sum(current < previous for previous, current in zip(indexes, indexes[1:]))
    maximum_jump = max(
        (current - previous for previous, current in zip(indexes, indexes[1:])),
        default=0,
    )
    checks = {
        "runtime_topics_online": all(
            runtime.get(name) == "online"
            for name in ("lidar", "localization", "planning")
        ),
        "full_progress": progress_fraction >= 0.995,
        "progress_never_rolls_back": rollbacks == 0,
        "diagnostic_forward_jump_bounded": maximum_jump <= 12,
        "planner_cycle_p95": percentile(cycle_times, 0.95) <= 20.0,
        "planner_cycle_max": max(cycle_times) <= 50.0,
        "terminal_arrived": route_state == 6,
        "terminal_speed": speed < 0.1,
        "terminal_endpoint_distance": endpoint_error <= 2.0,
        "simulation_finished": bool(stopped),
        "runtime_errors": error_count == 0,
    }
    return {
        "status": "PASS" if all(checks.values()) else "FAIL",
        "checks": checks,
        "metrics": {
            "diagnostic_sample_count": len(diagnostics),
            "planner_cycle_mean_ms": sum(cycle_times) / len(cycle_times),
            "planner_cycle_p95_ms": percentile(cycle_times, 0.95),
            "planner_cycle_max_ms": max(cycle_times),
            "progress_index_first": indexes[0],
            "progress_index_last": last_index,
            "progress_fraction": progress_fraction,
            "progress_rollback_count": rollbacks,
            "diagnostic_maximum_index_jump": maximum_jump,
            "route_state": route_state,
            "final_fixposition_stamp_sec": stamp,
            "final_speed_mps": speed,
            "estimated_base_endpoint_error_m": endpoint_error,
            "simulation_stop_time_sec": float(stopped[-1]) if stopped else None,
            "runtime_error_count": error_count,
        },
        "assets": {
            "course_sha256": manifest["assets"]["course.csv"]["sha256"],
            "road_extents_sha256": manifest["assets"]["road_extents.csv"]["sha256"],
            "run_contract_sha256": load_run_contract(
                run_dir / "run_contract_sha256.txt", workspace
            ),
        },
        "limitations": [
            "Planner cycle timing comes from the node's one-second diagnostic samples.",
            "The final base pose is reconstructed from the Fixposition sensor pose and the configured 1.9 m longitudinal extrinsic.",
        ],
    }


def main():
    parser = argparse.ArgumentParser(description="Report a completed Planning Shadow run")
    parser.add_argument("--run-dir", type=Path, required=True)
    parser.add_argument("--course-dir", type=Path, required=True)
    parser.add_argument(
        "--workspace",
        type=Path,
        default=Path("/opt/ipg/carmaker/linux64-15.1"),
    )
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    report = build_report(args.run_dir, args.course_dir, args.workspace)
    args.output.write_text(
        json.dumps(report, indent=2, sort_keys=True) + "\n", encoding="utf-8"
    )
    print(json.dumps(report, indent=2, sort_keys=True))
    raise SystemExit(0 if report["status"] == "PASS" else 1)


if __name__ == "__main__":
    main()
