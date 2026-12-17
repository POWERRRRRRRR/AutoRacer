#!/usr/bin/env python3
"""Classify localization runtime faults without changing scientific metrics."""

from __future__ import annotations

import re
from typing import Any


PROCESS_DIED = re.compile(
    r"process has died \[pid (?P<pid>\d+), exit code (?P<exit_code>-?\d+),"
)
POSE_QUEUE_EXCEEDED = re.compile(
    r"Pose queue size \(\d+\) is exceeding max_queue_size"
)
TWIST_QUEUE_EXCEEDED = re.compile(
    r"Twist queue size \(\d+\) is exceeding max_queue_size"
)
SLOW_EKF = re.compile(
    r"EKF period may be too slow.*\((?P<seconds>[0-9.]+) sec\)"
)
LOG_WALL_TIME = re.compile(r"\[(?P<seconds>[0-9]+\.[0-9]+)\]")


def analyze_localization_log(
    text: str,
    queue_gate_start_marker: str | None = None,
    queue_warmup_wall_sec: float = 0.0,
) -> dict[str, Any]:
    """Return machine-auditable counts for faults previously missed by V28."""
    lines = text.splitlines()
    marker_line: int | None = None
    marker_wall_time_sec: float | None = None
    if queue_gate_start_marker:
        for line_number, line in enumerate(lines, start=1):
            if queue_gate_start_marker not in line:
                continue
            marker_line = line_number
            match = LOG_WALL_TIME.search(line)
            marker_wall_time_sec = (
                float(match.group("seconds")) if match else None
            )
            break

    deaths: list[dict[str, Any]] = []
    pose_queue_events: list[dict[str, Any]] = []
    twist_queue_events: list[dict[str, Any]] = []
    slow_periods_sec: list[float] = []
    for line_number, line in enumerate(lines, start=1):
        time_match = LOG_WALL_TIME.search(line)
        event = {
            "line": line_number,
            "wall_time_sec": (
                float(time_match.group("seconds")) if time_match else None
            ),
        }
        match = PROCESS_DIED.search(line)
        if match:
            deaths.append(
                {
                    "line": line_number,
                    "pid": int(match.group("pid")),
                    "exit_code": int(match.group("exit_code")),
                    "text": line,
                }
            )
        if POSE_QUEUE_EXCEEDED.search(line):
            pose_queue_events.append(event)
        if TWIST_QUEUE_EXCEEDED.search(line):
            twist_queue_events.append(event)
        match = SLOW_EKF.search(line)
        if match:
            slow_periods_sec.append(float(match.group("seconds")))

    def after_queue_gate(event: dict[str, Any]) -> bool:
        if not queue_gate_start_marker:
            return True
        if marker_line is None or event["line"] <= marker_line:
            return False
        if (
            marker_wall_time_sec is not None
            and event["wall_time_sec"] is not None
            and event["wall_time_sec"]
            < marker_wall_time_sec + float(queue_warmup_wall_sec)
        ):
            return False
        return True

    gated_pose_events = [
        event for event in pose_queue_events if after_queue_gate(event)
    ]
    gated_twist_events = [
        event for event in twist_queue_events if after_queue_gate(event)
    ]
    return {
        "process_deaths": deaths,
        "process_death_count": len(deaths),
        "pose_queue_exceeded_count": len(pose_queue_events),
        "pose_queue_exceeded_lines": [
            event["line"] for event in pose_queue_events
        ],
        "twist_queue_exceeded_count": len(twist_queue_events),
        "twist_queue_exceeded_lines": [
            event["line"] for event in twist_queue_events
        ],
        "queue_gate": {
            "start_marker": queue_gate_start_marker,
            "marker_observed": (
                marker_line is not None if queue_gate_start_marker else True
            ),
            "marker_line": marker_line,
            "marker_wall_time_sec": marker_wall_time_sec,
            "warmup_wall_sec": float(queue_warmup_wall_sec),
            "pose_exceeded_count": len(gated_pose_events),
            "pose_exceeded_lines": [
                event["line"] for event in gated_pose_events
            ],
            "twist_exceeded_count": len(gated_twist_events),
            "twist_exceeded_lines": [
                event["line"] for event in gated_twist_events
            ],
            "excluded_pose_count": (
                len(pose_queue_events) - len(gated_pose_events)
            ),
            "excluded_twist_count": (
                len(twist_queue_events) - len(gated_twist_events)
            ),
        },
        "slow_ekf_warning_count": len(slow_periods_sec),
        "slow_ekf_period_sec_max": (
            max(slow_periods_sec) if slow_periods_sec else None
        ),
    }


def process_thread_stats(
    audit: dict[str, Any], process_name: str
) -> dict[str, Any]:
    values = [
        int(process["threads"])
        for sample in audit.get("resources", {}).get("samples", [])
        for process in sample.get("processes", [])
        if process.get("name") == process_name
    ]
    return {
        "count": len(values),
        "minimum": min(values) if values else None,
        "maximum": max(values) if values else None,
    }


def process_thread_stats_for_names(
    audit: dict[str, Any], process_names: tuple[str, ...]
) -> dict[str, Any]:
    """Aggregate only the explicitly authorized executable identities."""
    values = [
        int(process["threads"])
        for sample in audit.get("resources", {}).get("samples", [])
        for process in sample.get("processes", [])
        if process.get("name") in process_names
    ]
    return {
        "count": len(values),
        "minimum": min(values) if values else None,
        "maximum": max(values) if values else None,
        "process_names": list(process_names),
    }


def evaluate_runtime_integrity(
    log_text: str,
    audit: dict[str, Any],
    gates: dict[str, Any],
) -> dict[str, Any]:
    log = analyze_localization_log(
        log_text,
        gates.get("queue_gate_start_marker"),
        float(gates.get("queue_warmup_wall_sec", 0.0)),
    )
    ndt_threads = process_thread_stats_for_names(
        audit,
        (
            "autoware_ndt_scan_matcher_node",
            "autoware_ndt_scan_matcher_node_bounded",
        ),
    )
    pointcloud_container_threads = process_thread_stats_for_names(
        audit, ("component_container", "component_container_mt")
    )
    replay_threads = process_thread_stats(audit, "python3")
    checks = {
        "no_process_death": log["process_death_count"] == 0,
        "queue_gate_start_observed": bool(
            log["queue_gate"]["marker_observed"]
        ),
        "no_pose_queue_exceeded": (
            log["queue_gate"]["pose_exceeded_count"] == 0
        ),
        "no_twist_queue_exceeded": (
            log["queue_gate"]["twist_exceeded_count"] == 0
        ),
        "slow_ekf_bounded": log["slow_ekf_warning_count"]
        <= int(gates["slow_ekf_warning_count_max"]),
        "ndt_thread_population_observed": int(ndt_threads["count"]) > 0,
        "ndt_threads_bounded": (
            ndt_threads["maximum"] is not None
            and int(ndt_threads["maximum"])
            <= int(gates["ndt_threads_max"])
        ),
        "replay_threads_bounded": (
            replay_threads["maximum"] is not None
            and int(replay_threads["maximum"])
            <= int(gates["replay_threads_max"])
        ),
    }
    if "pointcloud_container_threads_max" in gates:
        checks["pointcloud_container_population_observed"] = (
            int(pointcloud_container_threads["count"]) > 0
        )
        checks["pointcloud_container_threads_bounded"] = (
            pointcloud_container_threads["maximum"] is not None
            and int(pointcloud_container_threads["maximum"])
            <= int(gates["pointcloud_container_threads_max"])
        )
    return {
        "status": "PASS" if all(checks.values()) else "FAIL",
        "checks": checks,
        "log": log,
        "ndt_threads": ndt_threads,
        "pointcloud_container_threads": pointcloud_container_threads,
        "replay_threads": replay_threads,
    }
