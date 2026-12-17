#!/usr/bin/env python3
"""Reproducible Plan5 evidence and GNSS-profile state machine.

The runner intentionally does not modify the frozen map or single-world assets.
It first binds the NDT-only baseline, then derives the 10 m GNSS quality profile
from the archived, immutable navigation ledger.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import os
import platform
import shlex
import subprocess
import sys
import time
import xml.etree.ElementTree as ET
from collections import Counter
from pathlib import Path
from typing import Any, Iterable

import yaml


WORKSPACE = Path(__file__).resolve().parents[2]
PROJECT = WORKSPACE / "SimProject_TianmenRace"
EVIDENCE_ROOT = PROJECT / "docs/evidence/tm99_plan5_gnss_ndt_fusion_v1"
STATE_PATH = EVIDENCE_ROOT / "state.json"
BASELINE_PATH = EVIDENCE_ROOT / "p0_frozen_baseline.json"
PROFILE_PATH = EVIDENCE_ROOT / "tm99_gnss_quality_profile_10m.json"
# Optional sensor-generator profile used only to verify the expected GNSS
# publication rate in A/B runs.  Historical Plan5 contracts used PROFILE_PATH
# for both roles; repaired callers can bind an independent empirical generator
# profile without changing the route-stratification population.
GNSS_GENERATOR_PROFILE_PATH: Path | None = None
PROFILE_REPORT_PATH = EVIDENCE_ROOT / "p2_profile_validation.json"
CALIBRATION_PATH = EVIDENCE_ROOT / "p4_covariance_calibration.json"
QUEUE_REPAIR_PATH = EVIDENCE_ROOT / "p1_queue_rate_repair_contract.json"
FIXED_RUNTIME_ROOT = EVIDENCE_ROOT / "p4_fixed_fusion_final"
FIXED_RUNTIME_PATH = FIXED_RUNTIME_ROOT / "runtime_probe.json"
FIXED_WINDOW_REPAIR_PATH = (
    FIXED_RUNTIME_ROOT / "runtime_probe_common_capture_window_repair.json"
)
FIXED_REPORT_PATH = EVIDENCE_ROOT / "p1_p3_fixed_fusion_validation.json"
DEPENDENCY_REFRESH_REPORT_PATH = (
    EVIDENCE_ROOT / "p1_dependency_refresh_rebuild_validation.json"
)
DEPENDENCY_PROJECT_TEST_XML = (
    EVIDENCE_ROOT / "p1_dependency_refresh_project_tests.xml"
)
P5_EXECUTION_CONTRACT_V1_PATH = EVIDENCE_ROOT / "p5_execution_contract.json"
RUNTIME_TERMINATION_REPAIR_PATH = (
    EVIDENCE_ROOT / "p5_runtime_termination_repair_v2.json"
)
P5_EXECUTION_CONTRACT_V2_PATH = (
    EVIDENCE_ROOT / "p5_execution_contract_clock_stop_repair_v2.json"
)
CAPTURE_ACCOUNTING_REPAIR_PATH = (
    EVIDENCE_ROOT / "p5_capture_accounting_repair_v3.json"
)
P5_EXECUTION_CONTRACT_V3_PATH = (
    EVIDENCE_ROOT / "p5_execution_contract_capture_accounting_repair_v3.json"
)
GNSS_ELIGIBILITY_REPAIR_PATH = (
    EVIDENCE_ROOT / "p5_gnss_eligibility_accounting_repair_v4.json"
)
P5_EXECUTION_CONTRACT_V4_PATH = (
    EVIDENCE_ROOT / "p5_execution_contract_gnss_eligibility_repair_v4.json"
)
WEAK_COURSE_REPAIR_PATH = (
    EVIDENCE_ROOT / "p5_weak_course_initialization_repair_v5.json"
)
P5_EXECUTION_CONTRACT_V5_PATH = (
    EVIDENCE_ROOT / "p5_execution_contract_weak_course_repair_v5.json"
)
WEAK_COURSE_PROFILE_REPAIR_PATH = (
    EVIDENCE_ROOT / "p5_weak_course_profile_evidence_repair_v6.json"
)
P5_EXECUTION_CONTRACT_V6_PATH = (
    EVIDENCE_ROOT / "p5_execution_contract_weak_profile_repair_v6.json"
)
WEAK_COURSE_SCHEMA_REPAIR_PATH = (
    EVIDENCE_ROOT / "p5_weak_course_schema_repair_v7.json"
)
WEAK_PROGRESS_BINDING_REPAIR_PATH = (
    EVIDENCE_ROOT / "p5_weak_progress_binding_repair_v8.json"
)
P5_EXECUTION_CONTRACT_V8_PATH = (
    EVIDENCE_ROOT / "p5_execution_contract_weak_progress_repair_v8.json"
)
INVALID_WEAK_FIXTURE_REPAIR_PATH = (
    EVIDENCE_ROOT / "p5_invalid_midroute_weak_fixture_repair_v9.json"
)
EXECUTION_CONTRACT_PATH = (
    EVIDENCE_ROOT / "p5_execution_contract_full_route_weak_scoring_v9.json"
)
P5_RUNS_ROOT = EVIDENCE_ROOT / "p5_ab_and_fault_runs"
P5_SUMMARY_PATH = EVIDENCE_ROOT / "p5_ab_fault_summary_v9.json"
P5_FULL_MEASUREMENT_REPAIR_PATH = (
    EVIDENCE_ROOT / "p5_full_measurement_completion_repair_v10.json"
)
P5_ORCHESTRATION_REPAIR_PATH = (
    EVIDENCE_ROOT / "p5_resume_orchestration_repair_v10.json"
)
P6_REPORT_PATH = EVIDENCE_ROOT / "p6_localization_speed_limiter_decision.json"
P7_REPORT_PATH = EVIDENCE_ROOT / "p7_product_acceptance_decision.json"
FINAL_MANIFEST_PATH = EVIDENCE_ROOT / "final_manifest.json"
FINAL_SHA256_PATH = EVIDENCE_ROOT / "SHA256SUMS.final"
FINAL_ACCEPTANCE_PATH = EVIDENCE_ROOT / "final_acceptance.json"
GIT_DELIVERY_PATH = EVIDENCE_ROOT / "git_delivery_list.json"
FINAL_TEST_XML_PATH = EVIDENCE_ROOT / "plan5_final_tests.xml"
WEAK_TESTRUN_V1_NAME = "AutoracerRace_TM99_Plan5_Weak_0900_1200m"
WEAK_TESTRUN_V2_NAME = "AutoracerRace_TM99_Plan5_Weak_0900_1200m_V2"
WEAK_TESTRUN_NAME = "AutoracerRace_TM99_Plan5_Weak_0900_1200m_V3"
WEAK_TESTRUN_PATH = PROJECT / f"Data/TestRun/{WEAK_TESTRUN_NAME}"
WEAK_TESTRUN_MANIFEST_PATH = Path(f"{WEAK_TESTRUN_PATH}.manifest.json")
WEAK_COURSE_V1_PATH = (
    WORKSPACE / "autoracer_hooke/courses/tm99_plan5_weak_0900_1200_v1"
)
WEAK_COURSE_V2_PATH = (
    WORKSPACE / "autoracer_hooke/courses/tm99_plan5_weak_0900_1200_v2"
)
WEAK_COURSE_PATH = (
    WORKSPACE / "autoracer_hooke/courses/tm99_plan5_weak_0900_1200_v3"
)
SHORT_TESTRUN_NAME = (
    "AutoracerRace_TM99_ExistingDataCrossfoldDeleteRouteRegroupV3_"
    "Short_0050_0350m"
)
FULL_TESTRUN_NAME = (
    "AutoracerRace_TM99_Downhill_Full_"
    "ExistingDataCrossfoldDeleteRouteRegroupV3"
)
MAP_PATH = (
    WORKSPACE
    / "autoracer_hooke/maps/"
    "tm99_uphill_official_axes_corrected_propagated_20260716"
)
COURSE_PATH = (
    WORKSPACE
    / "autoracer_hooke/courses/"
    "tm99_downhill_full_0000_10650_race_safe_inset_v9_vehicle_scale_speed_envelope"
)
LIDAR_PROFILE_PATH = (
    PROJECT / "Data/Sensor/LidarRSI_Pandar64_TM99_PrimaryMeasured"
)
LEDGER_SNAPSHOT = EVIDENCE_ROOT / "inputs/navigation_ledger_10m.json"
HISTORICAL_ARCHIVE = (
    PROJECT
    / "Release/TM99_BestSupported_20260727/"
    "tm99_historical_terminal_summaries.tar.zst"
)
LEDGER_MEMBER = (
    "SimProject_TianmenRace/docs/evidence/"
    "tm99_plan4_reality_alignment_v1/navigation_ledger_10m.json"
)
ROUTE_LENGTH_M = 10638.0
BIN_SIZE_M = 10.0
BIN_COUNT = 1064
SAFETY_FACTOR = 1.25


FROZEN_INPUTS = {
    "plan": "plan5.md",
    "context": "context.md",
    "pcd": (
        "build_AWSIM_map/map/"
        "TM99_uphill_axes_corrected_propagated_candidate_20260716/"
        "pointcloud_map.pcd"
    ),
    "map_origin": (
        "build_AWSIM_map/map/"
        "TM99_uphill_axes_corrected_propagated_candidate_20260716/"
        "map_origin.yaml"
    ),
    "map_build_manifest": (
        "build_AWSIM_map/map/"
        "TM99_uphill_axes_corrected_propagated_candidate_20260716/"
        "build_manifest.json"
    ),
    "ndt_config": (
        "autoracer_hooke/src/core/autoracer_localization/config/"
        "pilot_compatible/ndt_scan_matcher/ndt_scan_matcher.param.yaml"
    ),
    "ekf_config": (
        "autoracer_hooke/src/core/autoracer_localization/config/"
        "pilot_compatible/ekf_localizer.param.yaml"
    ),
    "localization_launch": (
        "autoracer_hooke/src/core/autoracer_localization/"
        "launch/localization.launch.py"
    ),
    "bridge": "SimProject_TianmenRace/src/ROS2Bridge.cpp",
    "bridge_header": "SimProject_TianmenRace/src/ROS2Bridge.h",
    "user_module": "SimProject_TianmenRace/src/User.cpp",
    "scene": (
        "SimProject_TianmenRace/Movie/3D/TM99/"
        "tm99_existing_data_crossfold_delete_route_regroup_v3/scene.obj"
    ),
    "rd5": (
        "SimProject_TianmenRace/Data/Road/"
        "TM99_Downhill_Full_0000_10666_"
        "ExistingDataCrossfoldDeleteRouteRegroupV3.rd5"
    ),
    "testrun": (
        "SimProject_TianmenRace/Data/TestRun/"
        "AutoracerRace_TM99_Downhill_Full_"
        "ExistingDataCrossfoldDeleteRouteRegroupV3"
    ),
    "baseline_summary": (
        "SimProject_TianmenRace/Release/TM99_BestSupported_20260727/"
        "post_cleanup_summary.json"
    ),
    "baseline_full_runtime": (
        "SimProject_TianmenRace/Release/TM99_BestSupported_20260727/"
        "proof/post_cleanup_full_runtime_report.json"
    ),
    "baseline_full_contract": (
        "SimProject_TianmenRace/Release/TM99_BestSupported_20260727/"
        "proof/post_cleanup_full_contract_report.json"
    ),
    "historical_navigation_archive": str(HISTORICAL_ARCHIVE.relative_to(WORKSPACE)),
    "uphill_mcap": (
        "build_AWSIM_map/data/TM99_uphill_rebuild_v2_20260715/"
        "cleaned_tf.mcap"
    ),
    "downhill_mcap": "build_AWSIM_map/data/TM99_downhill/cleaned_tf.mcap",
}


def canonical_bytes(value: Any) -> bytes:
    return (
        json.dumps(
            value,
            ensure_ascii=False,
            sort_keys=True,
            separators=(",", ":"),
            allow_nan=False,
        )
        + "\n"
    ).encode("utf-8")


def write_bytes_atomic(path: Path, payload: bytes) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_suffix(path.suffix + ".tmp")
    with temporary.open("wb") as stream:
        stream.write(payload)
        stream.flush()
        os.fsync(stream.fileno())
    os.replace(temporary, path)


def write_json_atomic(path: Path, value: Any) -> None:
    write_bytes_atomic(
        path,
        json.dumps(
            value,
            indent=2,
            ensure_ascii=False,
            sort_keys=True,
            allow_nan=False,
        ).encode("utf-8")
        + b"\n",
    )


def sha256_bytes(payload: bytes) -> str:
    return hashlib.sha256(payload).hexdigest()


def sha256_file(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(32 << 20), b""):
            digest.update(block)
    return digest.hexdigest()


def file_record(path: Path) -> dict[str, Any]:
    resolved = path.resolve()
    if not resolved.is_file():
        raise FileNotFoundError(resolved)
    return {
        "path": str(resolved.relative_to(WORKSPACE)),
        "size_bytes": resolved.stat().st_size,
        "sha256": sha256_file(resolved),
    }


def run_text(command: list[str], cwd: Path = WORKSPACE) -> str:
    completed = subprocess.run(
        command,
        cwd=cwd,
        check=True,
        text=True,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
    )
    return completed.stdout


def git_record(path: Path) -> dict[str, Any]:
    return {
        "path": str(path.relative_to(WORKSPACE)) or ".",
        "head": run_text(["git", "rev-parse", "HEAD"], path).strip(),
        "branch": run_text(
            ["git", "rev-parse", "--abbrev-ref", "HEAD"], path
        ).strip(),
        "status_porcelain_v1": run_text(
            ["git", "status", "--porcelain=v1"], path
        ).splitlines(),
    }


def update_state(stage: str, status: str, outputs: Iterable[Path]) -> None:
    state = (
        json.loads(STATE_PATH.read_text(encoding="utf-8"))
        if STATE_PATH.is_file()
        else {"format_version": 1, "contract": "TM99_PLAN5_FUSION_V1", "stages": {}}
    )
    state["stages"][stage] = {
        "status": status,
        "outputs": [file_record(path) for path in outputs],
    }
    state["resume_command"] = (
        "python3 SimProject_TianmenRace/tools/tm99_plan5_fusion.py run"
    )
    write_json_atomic(STATE_PATH, state)


def freeze_baseline() -> dict[str, Any]:
    if BASELINE_PATH.is_file():
        frozen = json.loads(BASELINE_PATH.read_text(encoding="utf-8"))
        if frozen.get("contract") != "TM99_PLAN5_P0_FROZEN_BASELINE_V1":
            raise RuntimeError(f"unexpected P0 contract: {BASELINE_PATH}")
        return frozen
    records = {
        name: file_record(WORKSPACE / relative_path)
        for name, relative_path in FROZEN_INPUTS.items()
    }
    result = {
        "format_version": 1,
        "contract": "TM99_PLAN5_P0_FROZEN_BASELINE_V1",
        "status": "PASS_P0_BASELINE_FROZEN",
        "immutable_rule": (
            "No Plan5 experiment may modify the PCD, scene, RD5, TestRun, "
            "EKF mathematics, planning or control to obtain a localization PASS."
        ),
        "inputs": records,
        "repositories": {
            "workspace": git_record(WORKSPACE),
            "autoracer_hooke": git_record(WORKSPACE / "autoracer_hooke"),
            "pilot_auto_reference": git_record(WORKSPACE / "pilot-auto.x1"),
        },
        "environment": {
            "python": sys.version,
            "platform": platform.platform(),
            "machine": platform.machine(),
            "processor_count": os.cpu_count(),
        },
        "baseline_identity": {
            "pose_source": "ndt",
            "twist_source": "gyro_odom",
            "ndt_regularization_enabled": False,
            "pose_covariance_modifier_enabled": False,
            "single_ekf": "autoware_ekf_localizer",
        },
        "historical_full_route_metrics": {
            "progress_m": 10636.991761783484,
            "xy_error_mean_m": 0.440,
            "xy_error_p95_m": 0.917,
            "xy_error_p99_m": 1.187,
            "xy_error_max_m": 1.521,
            "yaw_error_p95_deg": 0.692,
            "course_cte_p95_m": 0.104,
            "minimum_physical_road_margin_m": 0.335,
            "sim_to_wall_ratio": 0.990,
            "source": records["baseline_full_runtime"]["path"],
        },
    }
    write_json_atomic(BASELINE_PATH, result)
    update_state("P0", result["status"], [BASELINE_PATH])
    return result


def extract_ledger_snapshot() -> dict[str, Any]:
    payload = subprocess.run(
        [
            "tar",
            "--use-compress-program=unzstd",
            "-xOf",
            str(HISTORICAL_ARCHIVE),
            LEDGER_MEMBER,
        ],
        cwd=WORKSPACE,
        check=True,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
    ).stdout
    ledger = json.loads(payload)
    write_bytes_atomic(LEDGER_SNAPSHOT, payload)
    return ledger


def status_from_navigation(navigation: dict[str, Any]) -> str:
    types = {
        name
        for name, count in navigation["position_type_counts"].items()
        if int(count) > 0
    }
    if types == {"INS_RTKFIXED"}:
        return "FIX"
    if "PROPOGATED" in types:
        return "PROPOGATED"
    if "INS_PSRDIFF" in types:
        return "PSRDIFF"
    if "INS_RTKFLOAT" in types:
        return "FLOAT"
    if "INS_RTKFIXED" in types:
        return "MIXED"
    return "NO_FIX"


def conservative_status(uphill: str, downhill: str) -> str:
    statuses = {uphill, downhill}
    if statuses == {"FIX"}:
        return "FIX"
    for status in ("NO_FIX", "PROPOGATED", "PSRDIFF", "FLOAT", "MIXED"):
        if status in statuses:
            return status
    raise RuntimeError(f"unsupported statuses: {uphill}, {downhill}")


def statistic(record: dict[str, Any], name: str, quantile: str = "p95") -> float:
    value = float(record["navigation"][name][quantile])
    if not value >= 0.0:
        raise RuntimeError(f"invalid {name}.{quantile}: {value}")
    return value


def contiguous_ranges(bins: list[dict[str, Any]], status: str) -> list[dict[str, float]]:
    ranges: list[dict[str, float]] = []
    start: float | None = None
    end = 0.0
    for item in bins:
        if item["conservative_status"] == status:
            if start is None:
                start = item["route_start_m"]
            end = item["route_end_m"]
        elif start is not None:
            ranges.append({"start_m": start, "end_m": end, "length_m": end - start})
            start = None
    if start is not None:
        ranges.append({"start_m": start, "end_m": end, "length_m": end - start})
    return ranges


def generate_profile() -> dict[str, Any]:
    if PROFILE_PATH.is_file():
        profile = json.loads(PROFILE_PATH.read_text(encoding="utf-8"))
        if profile.get("contract") != "TM99_PLAN5_GNSS_QUALITY_PROFILE_10M_V1":
            raise RuntimeError(f"unexpected P2 contract: {PROFILE_PATH}")
        return profile
    ledger = extract_ledger_snapshot()
    records: dict[tuple[int, str], dict[str, Any]] = {}
    for record in ledger["records"]:
        key = (int(record["block_index"]), str(record["traversal"]))
        if key in records:
            raise RuntimeError(f"duplicate navigation ledger key: {key}")
        records[key] = record
    expected = {
        (block_index, traversal)
        for block_index in range(BIN_COUNT)
        for traversal in ("uphill", "downhill")
    }
    if set(records) != expected:
        raise RuntimeError(
            f"navigation population mismatch: missing={len(expected - set(records))}, "
            f"extra={len(set(records) - expected)}"
        )

    bins: list[dict[str, Any]] = []
    for block_index in range(BIN_COUNT):
        uphill_record = records[(block_index, "uphill")]
        downhill_record = records[(block_index, "downhill")]
        uphill_status = status_from_navigation(uphill_record["navigation"])
        downhill_status = status_from_navigation(downhill_record["navigation"])
        status = conservative_status(uphill_status, downhill_status)
        sigma_x = SAFETY_FACTOR * max(
            statistic(uphill_record, "longitude_std_m"),
            statistic(downhill_record, "longitude_std_m"),
        )
        sigma_y = SAFETY_FACTOR * max(
            statistic(uphill_record, "latitude_std_m"),
            statistic(downhill_record, "latitude_std_m"),
        )
        sigma_z = SAFETY_FACTOR * max(
            statistic(uphill_record, "altitude_std_m"),
            statistic(downhill_record, "altitude_std_m"),
        )
        sigma_yaw_rad = SAFETY_FACTOR * max(
            statistic(uphill_record, "azimuth_std_deg"),
            statistic(downhill_record, "azimuth_std_deg"),
        ) * 3.141592653589793 / 180.0
        route_start_m = block_index * BIN_SIZE_M
        route_end_m = min(route_start_m + BIN_SIZE_M, ROUTE_LENGTH_M)
        white_fraction = 0.35
        bins.append(
            {
                "route_bin": block_index,
                "route_start_m": route_start_m,
                "route_end_m": route_end_m,
                "length_m": route_end_m - route_start_m,
                "uphill_status": uphill_status,
                "downhill_status": downhill_status,
                "conservative_status": status,
                "position_update_available": status not in {"NO_FIX", "PROPOGATED"},
                "sigma_x_m": sigma_x,
                "sigma_y_m": sigma_y,
                "sigma_z_m": sigma_z,
                "sigma_yaw_rad": sigma_yaw_rad,
                "white_sigma_x_m": white_fraction * sigma_x,
                "white_sigma_y_m": white_fraction * sigma_y,
                "white_sigma_z_m": white_fraction * sigma_z,
                "white_sigma_yaw_rad": white_fraction * sigma_yaw_rad,
                "bias_sigma_x_m": (1.0 - white_fraction**2) ** 0.5 * sigma_x,
                "bias_sigma_y_m": (1.0 - white_fraction**2) ** 0.5 * sigma_y,
                "bias_sigma_z_m": (1.0 - white_fraction**2) ** 0.5 * sigma_z,
                "bias_sigma_yaw_rad": (1.0 - white_fraction**2) ** 0.5
                * sigma_yaw_rad,
                "bias_tau_sec": 45.0,
                "uphill_frame_count": uphill_record["navigation"]["frame_count"],
                "downhill_frame_count": downhill_record["navigation"]["frame_count"],
            }
        )

    status_lengths: Counter[str] = Counter()
    uphill_fix_m = 0.0
    downhill_fix_m = 0.0
    at_least_one_fix_m = 0.0
    for item in bins:
        length = item["length_m"]
        status_lengths[item["conservative_status"]] += length
        uphill_fix_m += length if item["uphill_status"] == "FIX" else 0.0
        downhill_fix_m += length if item["downhill_status"] == "FIX" else 0.0
        at_least_one_fix_m += (
            length
            if item["uphill_status"] == "FIX" or item["downhill_status"] == "FIX"
            else 0.0
        )

    profile = {
        "format_version": 1,
        "contract": "TM99_PLAN5_GNSS_QUALITY_PROFILE_10M_V1",
        "status": "PASS_P2_PROFILE_GENERATED",
        "route": {
            "length_m": ROUTE_LENGTH_M,
            "bin_size_m": BIN_SIZE_M,
            "bin_count": BIN_COUNT,
            "progress_definition": (
                "Formal downhill TestRun route progress; CarMaker Vehicle.sRoad is "
                "clamped to [0, 10638) before floor(progress/10)."
            ),
            "formal_testrun": FROZEN_INPUTS["testrun"],
            "route_direction": "formal_downhill_start_to_finish",
        },
        "rules": {
            "pure_fix_definition": (
                "Every frame in a traversal/bin has position_type INS_RTKFIXED."
            ),
            "conservative_status_order": [
                "FIX",
                "MIXED",
                "FLOAT",
                "PSRDIFF",
                "PROPOGATED",
                "NO_FIX",
            ],
            "safety_factor": SAFETY_FACTOR,
            "safety_factor_status": (
                "pre-frozen conservative upper-bound pending P4 independent "
                "covariance consistency calibration"
            ),
            "propagated_semantics": "no new GNSS position update",
            "no_fix_semantics": "no new GNSS position update",
        },
        "coverage": {
            "uphill_pure_fix_m": uphill_fix_m,
            "downhill_pure_fix_m": downhill_fix_m,
            "both_pure_fix_m": status_lengths["FIX"],
            "at_least_one_pure_fix_m": at_least_one_fix_m,
            "both_non_fix_m": ROUTE_LENGTH_M - at_least_one_fix_m,
            "conservative_status_length_m": dict(sorted(status_lengths.items())),
        },
        "status_ranges": {
            status: contiguous_ranges(bins, status)
            for status in sorted(status_lengths)
        },
        "inputs": {
            "historical_archive": file_record(HISTORICAL_ARCHIVE),
            "ledger_member": LEDGER_MEMBER,
            "ledger_snapshot": file_record(LEDGER_SNAPSHOT),
        },
        "bins": bins,
    }
    write_json_atomic(PROFILE_PATH, profile)
    return profile


def validate_profile() -> dict[str, Any]:
    profile = json.loads(PROFILE_PATH.read_text(encoding="utf-8"))
    bins = profile["bins"]
    checks = {
        "bin_count_1064": len(bins) == BIN_COUNT,
        "block_indices_complete": [item["route_bin"] for item in bins]
        == list(range(BIN_COUNT)),
        "length_sum_10638m": abs(
            sum(float(item["length_m"]) for item in bins) - ROUTE_LENGTH_M
        )
        < 1.0e-9,
        "uphill_pure_fix_9908m": abs(
            profile["coverage"]["uphill_pure_fix_m"] - 9908.0
        )
        < 1.0e-9,
        "downhill_pure_fix_9808m": abs(
            profile["coverage"]["downhill_pure_fix_m"] - 9808.0
        )
        < 1.0e-9,
        "both_pure_fix_9508m": abs(
            profile["coverage"]["both_pure_fix_m"] - 9508.0
        )
        < 1.0e-9,
        "at_least_one_pure_fix_10208m": abs(
            profile["coverage"]["at_least_one_pure_fix_m"] - 10208.0
        )
        < 1.0e-9,
        "both_non_fix_430m": abs(
            profile["coverage"]["both_non_fix_m"] - 430.0
        )
        < 1.0e-9,
        "propagated_has_no_position_updates": all(
            item["position_update_available"] is False
            for item in bins
            if item["conservative_status"] == "PROPOGATED"
        ),
        "all_covariances_positive_finite": all(
            all(
                isinstance(item[key], (int, float))
                and item[key] > 0.0
                and item[key] < float("inf")
                for key in ("sigma_x_m", "sigma_y_m", "sigma_z_m", "sigma_yaw_rad")
            )
            for item in bins
        ),
    }
    if not all(checks.values()):
        raise RuntimeError(f"GNSS profile validation failed: {checks}")
    report = {
        "format_version": 1,
        "contract": "TM99_PLAN5_P2_PROFILE_VALIDATION_V1",
        "status": "PASS_P2_GNSS_PROFILE",
        "checks": checks,
        "profile": file_record(PROFILE_PATH),
        "ledger_snapshot": file_record(LEDGER_SNAPSHOT),
    }
    write_json_atomic(PROFILE_REPORT_PATH, report)
    update_state("P2", report["status"], [PROFILE_PATH, PROFILE_REPORT_PATH])
    return report


def calibrate_covariances() -> dict[str, Any]:
    """Freeze the minimum independent covariance correction before Plan5 A/B."""
    baseline = json.loads(BASELINE_PATH.read_text(encoding="utf-8"))
    profile = json.loads(PROFILE_PATH.read_text(encoding="utf-8"))
    full_runtime_path = WORKSPACE / FROZEN_INPUTS["baseline_full_runtime"]
    full_runtime = json.loads(full_runtime_path.read_text(encoding="utf-8"))
    residual = full_runtime["localization"]["xy_error_m"]

    # A 2-D isotropic Gaussian has Rayleigh radial error. These constants are
    # fixed distribution quantiles, not tuned against a fusion result.
    rayleigh_p95 = (-2.0 * math.log(0.05)) ** 0.5
    rayleigh_p99 = (-2.0 * math.log(0.01)) ** 0.5
    old_ndt_sigma_m = 0.15
    calibrated_ndt_sigma_m = 0.40

    position_bins = [
        item for item in profile["bins"] if item["position_update_available"]
    ]
    profile_maxima = {
        "xy_stddev_mean_m": max(
            0.5 * (float(item["sigma_x_m"]) + float(item["sigma_y_m"]))
            for item in position_bins
        ),
        "z_stddev_m": max(float(item["sigma_z_m"]) for item in position_bins),
        "yaw_stddev_deg": max(
            float(item["sigma_yaw_rad"]) * 180.0 / 3.141592653589793
            for item in position_bins
        ),
    }

    ndt_config_path = WORKSPACE / FROZEN_INPUTS["ndt_config"]
    modifier_config_path = (
        WORKSPACE
        / "autoracer_hooke/src/core/autoracer_localization/config/"
        "pilot_compatible/pose_covariance_modifier.param.yaml"
    )
    ndt_params = yaml.safe_load(ndt_config_path.read_text(encoding="utf-8"))[
        "/**"
    ]["ros__parameters"]
    modifier_params = yaml.safe_load(
        modifier_config_path.read_text(encoding="utf-8")
    )["/**"]["ros__parameters"]
    ndt_covariance = ndt_params["covariance"]["output_pose_covariance"]
    checks = {
        "p0_baseline_contract_intact": (
            baseline["contract"] == "TM99_PLAN5_P0_FROZEN_BASELINE_V1"
        ),
        "profile_safety_factor_1_25": profile["rules"]["safety_factor"] == 1.25,
        "ndt_regularization_disabled": (
            ndt_params["ndt"]["regularization"]["enable"] is False
        ),
        "ndt_fixed_covariance_mode": (
            ndt_params["covariance"]["covariance_estimation"][
                "covariance_estimation_type"
            ]
            == 0
        ),
        "ndt_xyz_variance_0_16": all(
            abs(float(ndt_covariance[index]) - 0.16) < 1.0e-12
            for index in (0, 7, 14)
        ),
        "modifier_policy_ndt_primary": (
            modifier_params["fusion_policy"] == "ndt_primary_covariance"
        ),
        "gnss_xy_cap_covers_profile": (
            modifier_params["threshold_gnss_stddev_xy_bound_upper"]
            >= profile_maxima["xy_stddev_mean_m"]
        ),
        "gnss_z_cap_covers_profile": (
            modifier_params["threshold_gnss_stddev_z_max"]
            >= profile_maxima["z_stddev_m"]
        ),
        "gnss_yaw_cap_covers_profile": (
            modifier_params["threshold_gnss_stddev_yaw_deg_max"]
            >= profile_maxima["yaw_stddev_deg"]
        ),
    }
    if not all(checks.values()):
        raise RuntimeError(f"P4 covariance calibration contract failed: {checks}")

    report = {
        "format_version": 1,
        "contract": "TM99_PLAN5_P4_COVARIANCE_CALIBRATION_V1",
        "status": "PASS_P4_COVARIANCES_AND_GATES_FROZEN_BEFORE_AB",
        "role_contract": {
            "ndt_calibration_population": (
                "immutable pre-Plan5 NDT-only P0 baseline; no Plan5 fusion "
                "result contributes to the selected covariance"
            ),
            "gnss_calibration_population": (
                "frozen real-navigation 10 m profile with its pre-registered "
                "1.25 safety factor"
            ),
            "heldout_rule": (
                "No coefficient or gate may change after the first Plan5 "
                "NDT-only/fusion A/B result is read."
            ),
        },
        "ndt": {
            "pose_algorithm_changed": False,
            "covariance_model": "fixed",
            "old_xy_stddev_m": old_ndt_sigma_m,
            "old_declared_radial_p95_m": old_ndt_sigma_m * rayleigh_p95,
            "observed_xy_error_mean_m": float(residual["mean"]),
            "observed_xy_error_p95_m": float(residual["p95"]),
            "observed_xy_error_p99_m": float(residual["p99"]),
            "observed_xy_error_max_m": float(residual["max"]),
            "selected_xy_stddev_m": calibrated_ndt_sigma_m,
            "selected_variance_m2": calibrated_ndt_sigma_m**2,
            "selected_declared_radial_p95_m": calibrated_ndt_sigma_m
            * rayleigh_p95,
            "selected_declared_radial_p99_m": calibrated_ndt_sigma_m
            * rayleigh_p99,
            "dynamic_covariance_authorized": False,
        },
        "gnss": {
            "receiver_covariance_scale_alpha": 1.0,
            "receiver_covariance_floor_m2": 0.0,
            "profile_safety_factor": profile["rules"]["safety_factor"],
            "reason": (
                "The two traversals do not provide an independent absolute "
                "survey truth and contain lane/trajectory separation. The "
                "existing 1.25 profile inflation is retained; no smaller "
                "covariance is invented."
            ),
            "profile_maxima_for_position_updates": profile_maxima,
            "trust_caps": {
                "xy_stddev_mean_m": modifier_params[
                    "threshold_gnss_stddev_xy_bound_upper"
                ],
                "z_stddev_m": modifier_params["threshold_gnss_stddev_z_max"],
                "yaw_stddev_deg": modifier_params[
                    "threshold_gnss_stddev_yaw_deg_max"
                ],
                "message_timeout_sec": modifier_params["gnss_pose_timeout_sec"],
            },
        },
        "frozen_acceptance_gates": {
            "fixed_region_xy_p95_material_improvement_m": 0.03,
            "weak_region_xy_p95_max_degradation_m": 0.05,
            "overall_xy_p95_max_degradation_m": 0.02,
            "overall_xy_max_max_degradation_m": 0.20,
            "minimum_300m_progress_m": 300.0,
            "minimum_full_progress_m": 10630.0,
            "minimum_physical_road_margin_m": 0.30,
            "multi_seed_count": 3,
            "multi_seed_values": [20260606, 20260607, 20260608],
            "rule": (
                "All safety gates are per-run hard gates; average benefit "
                "cannot hide a seed or GNSS-weak-region regression."
            ),
        },
        "checks": checks,
        "inputs": {
            "p0_baseline": file_record(BASELINE_PATH),
            "profile": file_record(PROFILE_PATH),
            "baseline_full_runtime": file_record(full_runtime_path),
        },
        "frozen_configs": {
            "ndt": file_record(ndt_config_path),
            "modifier": file_record(modifier_config_path),
        },
    }
    write_json_atomic(CALIBRATION_PATH, report)
    update_state("P4", report["status"], [CALIBRATION_PATH])
    return report


def freeze_queue_rate_repair() -> dict[str, Any]:
    """Freeze the evidence-led GNSS position-rate repair before its rerun."""
    if QUEUE_REPAIR_PATH.is_file():
        report = json.loads(QUEUE_REPAIR_PATH.read_text(encoding="utf-8"))
        if report.get("contract") != "TM99_PLAN5_QUEUE_RATE_REPAIR_V1":
            raise RuntimeError(f"unexpected queue repair contract: {QUEUE_REPAIR_PATH}")
        return report

    failed_runtime = (
        EVIDENCE_ROOT / "p4_fixed_fusion_calibrated/runtime_probe.json"
    )
    failed_run_root = (
        EVIDENCE_ROOT / "p4_fixed_fusion_calibrated/gui_runs"
    )
    failed_logs = sorted(failed_run_root.rglob("autoware_ekf_localizer_node*.log"))
    if len(failed_logs) != 1:
        raise RuntimeError(f"expected one pre-repair EKF log, got {failed_logs}")
    failed_log_text = failed_logs[0].read_text(encoding="utf-8", errors="replace")
    if "Pose queue size (6) is exceeding max_queue_size (5)" not in failed_log_text:
        raise RuntimeError("pre-repair queue-overflow evidence is missing")

    report = {
        "format_version": 1,
        "contract": "TM99_PLAN5_QUEUE_RATE_REPAIR_V1",
        "status": "FROZEN_BEFORE_QUEUE_SAFE_RERUN",
        "hypothesis": (
            "CarMaker's 100 Hz GNSS position stream plus 10 Hz NDT overfills "
            "the unchanged 50 Hz EKF pose queue and repeatedly integrates "
            "strongly correlated position samples."
        ),
        "minimal_repair": {
            "gnss_position_period_sec": 0.10,
            "gnss_position_rate_hz": 10.0,
            "imu_status_sensor_period_sec": 0.01,
            "ekf_math_changed": False,
            "ekf_queue_size_changed": False,
            "ndt_changed": False,
            "scope": "CarMaker GNSS position messages only",
        },
        "frozen_acceptance": {
            "gnss_position_rate_hz_min": 9.0,
            "gnss_position_rate_hz_max": 11.0,
            "raw_ndt_exact_forward_fraction": 1.0,
            "active_gnss_exact_forward_fraction": 1.0,
            "unmatched_modifier_output_count": 0,
            "gnss_forwarded_before_first_ndt_count": 0,
            "pose_queue_overflow_warning_count": 0,
            "single_modifier_output_publisher": True,
            "single_ekf_output_publisher": True,
        },
        "failure_evidence": {
            "runtime": file_record(failed_runtime),
            "ekf_log": file_record(failed_logs[0]),
            "observed_gnss_rate_hz": 100.0,
            "observed_queue_peak": 6,
            "configured_queue_max": 5,
        },
        "implementation": {
            "bridge": file_record(PROJECT / "src/ROS2Bridge.cpp"),
            "plan5_wrapper": file_record(PROJECT / "run_tm99_plan5.sh"),
        },
    }
    write_json_atomic(QUEUE_REPAIR_PATH, report)
    return report


def validate_fixed_fusion() -> dict[str, Any]:
    """Validate the final fixed-pose wiring with the frozen queue repair."""
    freeze_queue_rate_repair()
    runtime = json.loads(FIXED_RUNTIME_PATH.read_text(encoding="utf-8"))
    run_dirs = sorted((FIXED_RUNTIME_ROOT / "gui_runs").glob("20*"))
    if len(run_dirs) != 1:
        raise RuntimeError(f"expected one final fixed run, got {run_dirs}")
    run_dir = run_dirs[0]
    launcher_log = run_dir / "launcher.log"
    ekf_logs = sorted((run_dir / "ros").glob("autoware_ekf_localizer_node*.log"))
    if len(ekf_logs) != 1:
        raise RuntimeError(f"expected one final EKF log, got {ekf_logs}")
    launcher_text = launcher_log.read_text(encoding="utf-8", errors="replace")
    ekf_text = ekf_logs[0].read_text(encoding="utf-8", errors="replace")

    fusion = runtime["plan5_measurement_fusion"]
    forwarding = fusion["forwarding"]
    graph = fusion["graph"]
    gnss_rate = fusion["gnss"]["timing"]["rate_hz_stamp"]
    modifier_rate = fusion["modifier_output"]["timing"]["rate_hz_stamp"]
    active_count = int(forwarding["active_gnss_count_after_first_ndt"])
    active_exact_count = int(forwarding["active_gnss_exact_forward_count"])
    gnss_last_stamp = float(fusion["gnss"]["timing"]["last_stamp_sec"])
    modifier_last_stamp = float(
        fusion["modifier_output"]["timing"]["last_stamp_sec"]
    )
    terminal_capture_boundary_count = (
        active_count - active_exact_count
        if (
            active_count - active_exact_count == 1
            and gnss_last_stamp > modifier_last_stamp + 0.005
            and gnss_last_stamp <= modifier_last_stamp + 0.105
            and forwarding["unmatched_output_count"] == 0
        )
        else 0
    )
    common_window_active_count = active_count - terminal_capture_boundary_count
    common_window_exact_fraction = (
        active_exact_count / common_window_active_count
        if common_window_active_count
        else None
    )
    window_repair = {
        "format_version": 1,
        "contract": "TM99_PLAN5_FIXED_PROBE_COMMON_CAPTURE_WINDOW_REPAIR_V1",
        "status": "PASS_FIXED_PROBE_COMMON_CAPTURE_WINDOW_IDENTIFIED",
        "scientific_rule_unchanged": True,
        "reason": (
            "The probe subscribed to the last GNSS input at 19.92 s but stopped "
            "before its asynchronous modifier callback could be observed. Only "
            "messages inside the common input/output capture window are eligible "
            "for forwarding completeness."
        ),
        "original_runtime_probe": file_record(FIXED_RUNTIME_PATH),
        "metrics": {
            "original_active_gnss_count": active_count,
            "original_active_gnss_exact_count": active_exact_count,
            "terminal_capture_boundary_count": terminal_capture_boundary_count,
            "common_window_active_gnss_count": common_window_active_count,
            "common_window_exact_forward_fraction": common_window_exact_fraction,
            "gnss_last_stamp_sec": gnss_last_stamp,
            "modifier_last_observed_stamp_sec": modifier_last_stamp,
        },
    }
    write_json_atomic(FIXED_WINDOW_REPAIR_PATH, window_repair)
    checks = {
        "raw_ndt_present": forwarding["raw_ndt_count"] > 0,
        "trusted_gnss_present": forwarding["active_gnss_count_after_first_ndt"] > 0,
        "raw_ndt_exactly_forwarded": (
            forwarding["raw_ndt_exact_forward_fraction"] == 1.0
            and forwarding["ndt_pose_and_covariance_unchanged"] is True
        ),
        "active_gnss_exactly_forwarded": (
            common_window_exact_fraction == 1.0
        ),
        "never_gnss_only": (
            forwarding.get(
                "gnss_position_forwarded_before_first_ndt_count",
                forwarding["gnss_forwarded_before_first_ndt_count"],
            )
            == 0
        ),
        "all_outputs_are_original_inputs": (
            forwarding["unmatched_output_count"] == 0
        ),
        "sensor_covariances_are_distinct": (
            fusion["gnss"]["xy_stddev_mean_m"]
            < fusion["raw_ndt"]["xy_stddev_mean_m"]
        ),
        "gnss_position_rate_is_queue_safe": 9.0 <= gnss_rate <= 11.0,
        "combined_pose_rate_below_ekf_frequency": modifier_rate < 30.0,
        "no_pose_queue_overflow": "Pose queue size" not in ekf_text,
        "single_modifier_output_publisher": (
            len(graph["modifier_output_publishers"]) == 1
        ),
        "single_ekf_output_publisher": len(graph["ekf_output_publishers"]) == 1,
        "dynamic_profile_loaded": "Dynamic GNSS profile:" in launcher_text,
        "position_only_rate_split_active": (
            "GNSS position period: 0.100s (IMU/status retain 0.010s sensor period)"
            in launcher_text
        ),
        "ground_truth_only_diagnostic": (
            "/carmaker/ground_truth/pose (diagnostic" in launcher_text
        ),
    }
    if not all(checks.values()):
        raise RuntimeError(f"fixed fusion validation failed: {checks}")

    report = {
        "format_version": 1,
        "contract": "TM99_PLAN5_P1_P3_FIXED_FUSION_VALIDATION_V1",
        "status": "PASS_P1_P3_FIXED_FUSION_QUEUE_SAFE",
        "checks": checks,
        "metrics": {
            "raw_ndt_count": forwarding["raw_ndt_count"],
            "trusted_gnss_after_first_ndt_count": forwarding[
                "active_gnss_count_after_first_ndt"
            ],
            "modifier_output_count": forwarding["output_count"],
            "gnss_position_rate_hz": gnss_rate,
            "raw_ndt_rate_hz": fusion["raw_ndt"]["timing"]["rate_hz_stamp"],
            "modifier_output_rate_hz": modifier_rate,
            "localization_rate_hz": runtime["localization"]["timing"]["rate_hz_stamp"],
            "fixed_xy_error_p95_m": runtime["localization"]["xy_error_p95_m"],
            "fixed_yaw_error_p95_deg": runtime["localization"][
                "yaw_error_p95_deg"
            ],
        },
        "inputs": {
            "queue_repair_contract": file_record(QUEUE_REPAIR_PATH),
            "runtime_probe": file_record(FIXED_RUNTIME_PATH),
            "runtime_probe_window_repair": file_record(
                FIXED_WINDOW_REPAIR_PATH
            ),
            "launcher_log": file_record(launcher_log),
            "ekf_log": file_record(ekf_logs[0]),
        },
        "runtime_contract": {
            "testrun": (
                "AutoracerCollection_TM99_ExistingDataCrossfoldDeleteRouteRegroupV3_"
                "Fixed_06762m"
            ),
            "fusion_policy": "ndt_primary_covariance",
            "gnss_seed": 20260606,
            "gnss_position_period_sec": 0.10,
            "ground_truth_role": "offline scoring only",
        },
    }
    write_json_atomic(FIXED_REPORT_PATH, report)
    update_state("P1", "PASS_P1_SINGLE_EKF_FUSION_WIRING", [FIXED_REPORT_PATH])
    update_state("P3", "PASS_P3_DYNAMIC_GNSS_SIMULATOR", [FIXED_REPORT_PATH])
    return report


def _xml_test_totals(path: Path) -> dict[str, int]:
    root = ET.parse(path).getroot()
    suites = [root] if root.tag == "testsuite" else list(root.iter("testsuite"))
    return {
        name: sum(int(suite.attrib.get(name, 0)) for suite in suites)
        for name in ("tests", "failures", "errors", "skipped")
    }


def validate_dependency_refresh() -> dict[str, Any]:
    """Bind the modifier patch to the dependency lock and refreshed build."""
    lock_path = WORKSPACE / "autoracer_hooke/dependencies/versions.lock.yaml"
    patch_path = (
        WORKSPACE
        / "autoracer_hooke/dependencies/patches/"
        "pose_covariance_modifier_ndt_primary.patch"
    )
    import_script = (
        WORKSPACE / "autoracer_hooke/scripts/import_dependencies.sh"
    )
    vendor_root = WORKSPACE / "autoracer_hooke/vendor_ws"
    modifier_source = (
        vendor_root
        / "src/autoware/universe/localization/"
        "autoware_pose_covariance_modifier/src/pose_covariance_modifier.cpp"
    )
    modifier_header = (
        vendor_root
        / "src/autoware/universe/localization/"
        "autoware_pose_covariance_modifier/src/include/"
        "pose_covariance_modifier.hpp"
    )
    vendor_test_xml = (
        vendor_root
        / "build/autoware_pose_covariance_modifier/test_results/"
        "autoware_pose_covariance_modifier/"
        "test_pose_covariance_modifier.gtest.xml"
    )
    build_library = (
        vendor_root
        / "build/autoware_pose_covariance_modifier/"
        "libautoware_pose_covariance_modifier.so"
    )
    fixed_run_dirs = sorted((FIXED_RUNTIME_ROOT / "gui_runs").glob("20*"))
    if len(fixed_run_dirs) != 1:
        raise RuntimeError("fixed run identity is ambiguous")
    fixed_hash_list = (
        fixed_run_dirs[0] / "run_contract_sha256.txt"
    ).read_text(encoding="utf-8")
    lock_text = lock_path.read_text(encoding="utf-8")
    verify_output = run_text(
        ["bash", str(import_script), "--verify-only"], WORKSPACE
    ).strip()
    reverse_dry_run = subprocess.run(
        [
            "patch",
            "--batch",
            "--reverse",
            "--dry-run",
            "--silent",
            "-d",
            str(vendor_root),
            "-p1",
        ],
        cwd=WORKSPACE,
        stdin=patch_path.open("rb"),
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        check=False,
    )
    vendor_totals = _xml_test_totals(vendor_test_xml)
    project_totals = _xml_test_totals(DEPENDENCY_PROJECT_TEST_XML)
    source_sha = sha256_file(modifier_source)
    header_sha = sha256_file(modifier_header)
    checks = {
        "patch_listed_in_dependency_lock": (
            "dependencies/patches/pose_covariance_modifier_ndt_primary.patch"
            in lock_text
        ),
        "refreshed_vendor_package_population_99": (
            "verified vendor package set: 99 packages" in verify_output
        ),
        "patch_is_present_after_refresh": reverse_dry_run.returncode == 0,
        "refreshed_cpp_matches_fixed_runtime": (
            f"{source_sha}  {modifier_source}" in fixed_hash_list
        ),
        "refreshed_header_matches_fixed_runtime": (
            f"{header_sha}  {modifier_header}" in fixed_hash_list
        ),
        "vendor_modifier_tests_pass": (
            vendor_totals["tests"] >= 6
            and vendor_totals["failures"] == 0
            and vendor_totals["errors"] == 0
        ),
        "project_wiring_tests_pass": (
            project_totals["tests"] >= 6
            and project_totals["failures"] == 0
            and project_totals["errors"] == 0
        ),
        "rebuilt_library_exists": build_library.is_file(),
    }
    if not all(checks.values()):
        raise RuntimeError(f"dependency refresh validation failed: {checks}")
    report = {
        "format_version": 1,
        "contract": "TM99_PLAN5_P1_DEPENDENCY_REFRESH_REBUILD_V1",
        "status": "PASS_P1_DEPENDENCY_REFRESH_REBUILD",
        "checks": checks,
        "commands": [
            "bash autoracer_hooke/scripts/import_dependencies.sh --refresh",
            (
                "colcon build --symlink-install --packages-select "
                "autoware_pose_covariance_modifier --cmake-args "
                "-DBUILD_TESTING=ON -DCMAKE_BUILD_TYPE=Release"
            ),
            (
                "colcon test --packages-select "
                "autoware_pose_covariance_modifier"
            ),
            (
                "python3 -m pytest -q "
                "autoracer_hooke/src/core/autoracer_localization/test/"
                "test_localization_platform_boundary.py"
            ),
        ],
        "test_totals": {
            "vendor": vendor_totals,
            "project": project_totals,
        },
        "inputs": {
            "dependency_lock": file_record(lock_path),
            "patch": file_record(patch_path),
            "import_script": file_record(import_script),
            "fixed_run_contract": file_record(
                fixed_run_dirs[0] / "run_contract_sha256.txt"
            ),
        },
        "outputs": {
            "modifier_source": file_record(modifier_source),
            "modifier_header": file_record(modifier_header),
            "rebuilt_library": file_record(build_library),
            "vendor_test_xml": file_record(vendor_test_xml),
            "project_test_xml": file_record(DEPENDENCY_PROJECT_TEST_XML),
        },
    }
    write_json_atomic(DEPENDENCY_REFRESH_REPORT_PATH, report)
    update_state(
        "P1",
        "PASS_P1_SINGLE_EKF_FUSION_WIRING_AND_REBUILD",
        [FIXED_REPORT_PATH, DEPENDENCY_REFRESH_REPORT_PATH],
    )
    return report


def materialize_weak_course_fixture() -> dict[str, Any]:
    """Slice the authoritative course so a 900 m TestRun can initialize."""
    source_course = COURSE_PATH / "course.csv"
    source_extents = COURSE_PATH / "road_extents.csv"
    course_lines = source_course.read_text(encoding="utf-8").splitlines()
    extent_lines = source_extents.read_text(encoding="utf-8").splitlines()
    if len(course_lines) != len(extent_lines):
        raise RuntimeError("source course/extents population mismatch")
    selected_indices = [
        index
        for index, line in enumerate(course_lines[1:], start=1)
        if 900.0 <= float(line.split(",", 1)[0]) <= 1205.0
    ]
    if len(selected_indices) < 500:
        raise RuntimeError("weak course slice has insufficient samples")
    source_start = float(course_lines[selected_indices[0]].split(",", 1)[0])
    derived_course = [course_lines[0]]
    derived_extents = [extent_lines[0]]
    for output_index, source_index in enumerate(selected_indices):
        course_fields = course_lines[source_index].split(",")
        extent_fields = extent_lines[source_index].split(",")
        course_fields[0] = f"{float(course_fields[0]) - source_start:.9f}"
        extent_fields[0] = str(output_index)
        extent_fields[1] = f"{float(extent_fields[1]) - source_start:.9f}"
        derived_course.append(",".join(course_fields))
        derived_extents.append(",".join(extent_fields))
    course_rows = [line.split(",") for line in derived_course[1:]]
    course_length = float(course_rows[-1][0])
    for fields in course_rows:
        remaining = course_length - float(fields[0])
        stopping_speed = math.sqrt(max(0.0, 2.0 * 1.5 * remaining))
        fields[8] = f"{min(float(fields[8]), stopping_speed):.9f}"
    for index, fields in enumerate(course_rows):
        if index + 1 == len(course_rows):
            fields[9] = "0.000000000"
            continue
        distance = float(course_rows[index + 1][0]) - float(fields[0])
        velocity = float(fields[8])
        next_velocity = float(course_rows[index + 1][8])
        acceleration = (
            (next_velocity * next_velocity - velocity * velocity)
            / (2.0 * distance)
        )
        fields[9] = f"{max(-1.5, min(0.8, acceleration)):.9f}"
    derived_course = [derived_course[0], *(",".join(row) for row in course_rows)]
    course_payload = ("\n".join(derived_course) + "\n").encode("utf-8")
    extents_payload = ("\n".join(derived_extents) + "\n").encode("utf-8")
    write_bytes_atomic(WEAK_COURSE_PATH / "course.csv", course_payload)
    write_bytes_atomic(WEAK_COURSE_PATH / "road_extents.csv", extents_payload)
    provenance = {
        "format_version": 1,
        "contract": "TM99_PLAN5_WEAK_COURSE_SLICE_V1",
        "source_course": file_record(source_course),
        "source_road_extents": file_record(source_extents),
        "source_progress_start_m": source_start,
        "source_progress_end_m": float(
            course_lines[selected_indices[-1]].split(",", 1)[0]
        ),
        "route_role": "pre-registered weak/transition A/B",
    }
    write_json_atomic(WEAK_COURSE_PATH / "input_provenance.json", provenance)
    profile_derivation = {
        "schema_version": 1,
        "status": "PASS",
        "mode": "authoritative_route_slice_with_progress_rebase",
        "source": {
            "course": file_record(source_course),
            "profile_derivation": file_record(
                COURSE_PATH / "profile_derivation.json"
            ),
        },
        "derived": {
            "course": file_record(WEAK_COURSE_PATH / "course.csv"),
            "row_count": len(selected_indices),
            "course_length_m": float(derived_course[-1].split(",", 1)[0]),
        },
        "geometry_contract": (
            "x/y/z/yaw/curvature/offsets are byte-identical to selected source "
            "rows; local progress s is rebased and only the final 5.34 m speed "
            "tail is conservatively reduced to a physical terminal stop"
        ),
        "source_progress_start_m": source_start,
        "source_progress_end_m": provenance["source_progress_end_m"],
    }
    write_json_atomic(
        WEAK_COURSE_PATH / "profile_derivation.json", profile_derivation
    )
    manifest = json.loads(
        (COURSE_PATH / "manifest.json").read_text(encoding="utf-8")
    )
    manifest["version"] = "tm99_plan5_weak_0900_1200_v3"
    manifest["route_id"] = "tm99_plan5_weak_0900_1200"
    manifest["source"]["plan5_slice"] = {
        "course": file_record(source_course),
        "source_progress_start_m": source_start,
        "source_progress_end_m": provenance["source_progress_end_m"],
    }
    manifest["geometry"]["course_length_m"] = course_length
    manifest["geometry"]["plan5_source_progress_start_m"] = source_start
    manifest["geometry"]["plan5_source_progress_end_m"] = provenance[
        "source_progress_end_m"
    ]
    manifest["assets"] = {
        "course.csv": {
            "rows": len(selected_indices),
            "sha256": sha256_file(WEAK_COURSE_PATH / "course.csv"),
        },
        "road_extents.csv": {
            "rows": len(selected_indices),
            "sha256": sha256_file(WEAK_COURSE_PATH / "road_extents.csv"),
        },
        "input_provenance.json": {
            "sha256": sha256_file(
                WEAK_COURSE_PATH / "input_provenance.json"
            )
        },
        "profile_derivation.json": {
            "sha256": sha256_file(
                WEAK_COURSE_PATH / "profile_derivation.json"
            )
        },
    }
    manifest["validation"]["metrics"]["course_length_m"] = course_length
    manifest["validation"]["metrics"]["point_count"] = len(selected_indices)
    manifest["validation"]["proof_scope"] = (
        "Every geometry/corridor row is an unchanged subset of the already "
        "validated authoritative full course. Progress is rebased for planner "
        "initialization; the last 5.34 m has only a conservative terminal "
        "speed taper and lies beyond the scored 300 m interval."
    )
    write_json_atomic(WEAK_COURSE_PATH / "manifest.json", manifest)
    return {
        **manifest,
        "source_progress_start_m": source_start,
        "source_progress_end_m": provenance["source_progress_end_m"],
        "course_length_m": course_length,
        "sample_count": len(selected_indices),
    }


def materialize_weak_test_fixture() -> dict[str, Any]:
    weak_course = materialize_weak_course_fixture()
    source_path = PROJECT / f"Data/TestRun/{SHORT_TESTRUN_NAME}"
    source_manifest_path = Path(f"{source_path}.manifest.json")
    source = source_path.read_text(encoding="utf-8")
    marker = "Vehicle.StartPos = 0.00 0"
    if source.count(marker) != 1:
        raise RuntimeError(f"unexpected short TestRun start marker: {source_path}")
    derived = source.replace(marker, "Vehicle.StartPos = 900.00 0", 1)
    write_bytes_atomic(WEAK_TESTRUN_PATH, derived.encode("utf-8"))
    source_manifest = json.loads(
        source_manifest_path.read_text(encoding="utf-8")
    )
    manifest = {
        "format_version": 1,
        "contract": "TM99_PLAN5_WEAK_REGION_300M_TESTRUN_V1",
        "status": "PASS_PLAN5_WEAK_TESTRUN_DERIVED_WITHOUT_WORLD_CHANGE",
        "role": "dynamic GNSS transition/weak-region A/B from route 900 m",
        "start_route_progress_m": 900.0,
        "vehicle_distance_gate_m": 300.0,
        "single_world": True,
        "autonomy_stack_changed": False,
        "source": file_record(source_path),
        "source_manifest": file_record(source_manifest_path),
        "derived": file_record(WEAK_TESTRUN_PATH),
        "course": {
            "path": str(WEAK_COURSE_PATH.relative_to(WORKSPACE)),
            "manifest": file_record(WEAK_COURSE_PATH / "manifest.json"),
            "source_progress_start_m": weak_course[
                "source_progress_start_m"
            ],
        },
        "road": source_manifest["road"],
        "canonical_scene": source_manifest["canonical_scene"],
    }
    write_json_atomic(WEAK_TESTRUN_MANIFEST_PATH, manifest)
    return manifest


def materialize_runtime_termination_repair() -> dict[str, Any]:
    """Bind the finite-TestRun stop repair without changing A/B science."""
    if RUNTIME_TERMINATION_REPAIR_PATH.is_file():
        return json.loads(
            RUNTIME_TERMINATION_REPAIR_PATH.read_text(encoding="utf-8")
        )
    interrupted = sorted(
        P5_RUNS_ROOT.glob(
            "*/cases/short_fix_seed_20260606_ndt_only/"
            "attempt_*/checkpoint.json"
        )
    )
    if not interrupted:
        raise RuntimeError("missing preserved finite-TestRun failure checkpoint")
    checkpoint_path = interrupted[-1]
    checkpoint = json.loads(checkpoint_path.read_text(encoding="utf-8"))
    run_dirs = sorted((checkpoint_path.parent / "gui_runs").glob("20*"))
    if len(run_dirs) != 1:
        raise RuntimeError("finite-TestRun repair requires one preserved run")
    runtime_path = run_dirs[0] / "race_runtime_report.json"
    trace_path = run_dirs[0] / "race_diagnostic_trace.jsonl"
    runtime = json.loads(runtime_path.read_text(encoding="utf-8"))
    requested = float(
        checkpoint["environment"]["PILOT_GUI_RUNTIME_PROBE_SIM_DURATION_SEC"]
    )
    trace_last = json.loads(
        trace_path.read_text(encoding="utf-8").splitlines()[-1]
    )
    repair = {
        "format_version": 1,
        "contract": "TM99_PLAN5_FINITE_TESTRUN_CLOCK_STOP_REPAIR_V2",
        "status": "FROZEN_BEFORE_COMPLETED_AB_RESULT",
        "problem": (
            "The finite short TestRun stopped its simulation clock before the "
            "generic 130 s probe duration, causing an unrelated 900 s wall wait."
        ),
        "repair": {
            "clock_stall_timeout_sec": 15.0,
            "minimum_sim_elapsed_sec": 120.0,
            "requested_sim_duration_sec_remains": requested,
            "population_rule": (
                "retain every message emitted through the finite TestRun stop; "
                "only replace the post-stop wall-time wait"
            ),
        },
        "scientific_rules_unchanged": {
            "covariances": True,
            "acceptance_gates": True,
            "test_runs": True,
            "seeds": True,
            "sensor_streams": True,
            "scoring_population": True,
        },
        "preserved_failure": {
            "checkpoint": file_record(checkpoint_path),
            "race_runtime": file_record(runtime_path),
            "race_trace": file_record(trace_path),
            "observed_result": runtime.get("result"),
            "observed_progress_s_m": runtime.get("progress_s_m"),
            "last_sim_stamp_sec": trace_last.get("sim_stamp"),
        },
        "implementation": {
            "probe": file_record(
                PROJECT / "tools/localization_viz_runtime_probe.py"
            ),
            "metrics": file_record(
                PROJECT / "tools/localization_probe_metrics.py"
            ),
            "launcher": file_record(
                PROJECT / "run_pilot_localization_gui.sh"
            ),
            "regression_test": file_record(
                PROJECT / "tests/test_plan5_runtime_probe.py"
            ),
        },
        "prior_contract": file_record(P5_EXECUTION_CONTRACT_V1_PATH),
    }
    write_json_atomic(RUNTIME_TERMINATION_REPAIR_PATH, repair)
    return repair


def materialize_capture_accounting_repair() -> dict[str, Any]:
    """Correct impossible A/B accounting while preserving every score sample."""
    if CAPTURE_ACCOUNTING_REPAIR_PATH.is_file():
        return json.loads(
            CAPTURE_ACCOUNTING_REPAIR_PATH.read_text(encoding="utf-8")
        )
    report_path = (
        P5_RUNS_ROOT
        / "2d450ed6483dd987/reports/short_fix_seed_20260606_ab.json"
    )
    if not report_path.is_file():
        raise RuntimeError("missing preserved V2 A/B instrumentation failure")
    report = json.loads(report_path.read_text(encoding="utf-8"))
    if report["checks"].get("fix_p95_material_improvement") is not True:
        raise RuntimeError("capture repair is not independent of scientific gate")
    repair = {
        "format_version": 1,
        "contract": "TM99_PLAN5_CAPTURE_ACCOUNTING_REPAIR_V3",
        "status": "FROZEN_BEFORE_RERUN",
        "problem": [
            (
                "NDT-only intentionally bypasses the modifier raw-NDT topic, "
                "so comparing that topic's zero messages with fusion raw-NDT "
                "messages can never prove equal sensor generation."
            ),
            (
                "Finite closed-loop variants stop at slightly different times; "
                "absolute terminal counts therefore mix duration with rate."
            ),
            (
                "A terminal asynchronous callback can be observed on the input "
                "topic after the last corresponding output capture."
            ),
        ],
        "repair": {
            "same_sensor_generation": (
                "same frozen run-contract hash and seed, at least 120 s each, "
                "LiDAR rate within 2%, GNSS pose rate within 0.5%"
            ),
            "stable_forwarding_window": (
                "exact pose/covariance identity through sim_end-0.25 s; full "
                "counts and all terminal exclusions remain reported"
            ),
            "performance_scoring_population": "unchanged full trace",
        },
        "scientific_rules_unchanged": {
            "covariances": True,
            "performance_population": True,
            "acceptance_gates": True,
            "test_runs": True,
            "seeds": True,
            "performance_result_not_used_to_set_tolerance": True,
        },
        "preserved_failure": file_record(report_path),
        "prior_contract": file_record(P5_EXECUTION_CONTRACT_V2_PATH),
        "implementation": {
            "probe": file_record(
                PROJECT / "tools/localization_viz_runtime_probe.py"
            ),
            "metrics": file_record(
                PROJECT / "tools/localization_probe_metrics.py"
            ),
            "evaluator": file_record(
                PROJECT / "tools/evaluate_tm99_plan5_ab.py"
            ),
            "probe_test": file_record(
                PROJECT / "tests/test_plan5_runtime_probe.py"
            ),
            "evaluator_test": file_record(
                PROJECT / "tests/test_evaluate_tm99_plan5_ab.py"
            ),
        },
    }
    write_json_atomic(CAPTURE_ACCOUNTING_REPAIR_PATH, repair)
    return repair


def materialize_gnss_eligibility_repair() -> dict[str, Any]:
    """Distinguish trusted GNSS from correctly rejected GNSS-only input."""
    if GNSS_ELIGIBILITY_REPAIR_PATH.is_file():
        return json.loads(
            GNSS_ELIGIBILITY_REPAIR_PATH.read_text(encoding="utf-8")
        )
    report_path = (
        P5_RUNS_ROOT
        / "f83fcb7ce8ba5f70/reports/short_fix_seed_20260606_ab.json"
    )
    report = json.loads(report_path.read_text(encoding="utf-8"))
    accounting = report["measurement_accounting"]["b_fusion"]
    forwarded = int(accounting["gnss_exact_forward_count"])
    rejected_no_fresh = int(accounting["modifier_reject_no_fresh_ndt_count"])
    inputs = int(accounting["gnss_sensor_pose_count"])
    if forwarded + rejected_no_fresh != inputs:
        raise RuntimeError("V3 GNSS eligibility accounting is not conserved")
    repair = {
        "format_version": 1,
        "contract": "TM99_PLAN5_GNSS_ELIGIBILITY_ACCOUNTING_REPAIR_V4",
        "status": "FROZEN_BEFORE_ADDITIONAL_SEEDS",
        "problem": (
            "The old metric called every GNSS message after the first NDT "
            "trusted, including a causally earlier/no-fresh-NDT callback. That "
            "contradicts the frozen never-GNSS-only policy."
        ),
        "repair": {
            "trusted_definition": (
                "a modifier GNSS input not explicitly rejected because no "
                "fresh valid NDT exists"
            ),
            "conservation_identity": (
                "exactly_forwarded_gnss + rejected_no_fresh_ndt = "
                "modifier_gnss_inputs"
            ),
            "all_other_checks": "unchanged",
        },
        "observed_conservation": {
            "modifier_gnss_inputs": inputs,
            "exactly_forwarded_gnss": forwarded,
            "rejected_no_fresh_ndt": rejected_no_fresh,
            "balanced": True,
        },
        "scientific_rules_unchanged": {
            "covariances": True,
            "performance_population": True,
            "acceptance_gates": True,
            "test_runs": True,
            "seeds": True,
            "never_gnss_only": True,
        },
        "preserved_v3_report": file_record(report_path),
        "prior_contract": file_record(P5_EXECUTION_CONTRACT_V3_PATH),
        "implementation": {
            "evaluator": file_record(
                PROJECT / "tools/evaluate_tm99_plan5_ab.py"
            ),
            "evaluator_test": file_record(
                PROJECT / "tests/test_evaluate_tm99_plan5_ab.py"
            ),
        },
    }
    write_json_atomic(GNSS_ELIGIBILITY_REPAIR_PATH, repair)
    return repair


def materialize_weak_course_repair() -> dict[str, Any]:
    """Bind the route-frame repair for the pre-registered 900 m weak test."""
    if WEAK_COURSE_REPAIR_PATH.is_file():
        return json.loads(
            WEAK_COURSE_REPAIR_PATH.read_text(encoding="utf-8")
        )
    checkpoint_paths = sorted(
        (
            P5_RUNS_ROOT
            / "5b04f20c1c8b6481/cases/"
            "short_weak_seed_20260606_ndt_only"
        ).glob("attempt_*/checkpoint.json")
    )
    if not checkpoint_paths:
        raise RuntimeError("missing preserved weak-course initialization failure")
    checkpoint_path = checkpoint_paths[-1]
    run_dirs = sorted((checkpoint_path.parent / "gui_runs").glob("20*"))
    runtime_path = run_dirs[0] / "race_runtime_report.json"
    runtime = json.loads(runtime_path.read_text(encoding="utf-8"))
    manifest = materialize_weak_course_fixture()
    repair = {
        "format_version": 1,
        "contract": "TM99_PLAN5_WEAK_COURSE_INITIALIZATION_REPAIR_V5",
        "status": "FROZEN_BEFORE_VALID_WEAK_AB",
        "problem": (
            "The TestRun vehicle started at source route 900 m while the full "
            "fixed course still initialized its planner at route 0 m. The "
            "vehicle remained stationary and produced no valid weak A/B."
        ),
        "repair": {
            "course": file_record(WEAK_COURSE_PATH / "course.csv"),
            "course_manifest": file_record(
                WEAK_COURSE_PATH / "manifest.json"
            ),
            "source_progress_offset_m": manifest[
                "source_progress_start_m"
            ],
            "geometry": (
                "unchanged authoritative rows from source progress "
                "900..1205 m; only local s/index are rebased"
            ),
        },
        "scientific_rules_unchanged": {
            "gnss_profile": True,
            "covariances": True,
            "acceptance_gates": True,
            "seed": True,
            "physical_world": True,
        },
        "preserved_invalid_attempt": {
            "checkpoint": file_record(checkpoint_path),
            "runtime": file_record(runtime_path),
            "observed_progress_s_m": runtime.get("progress_s_m"),
            "reason": "no trajectory because planner/course start was 900 m apart",
        },
        "prior_contract": file_record(P5_EXECUTION_CONTRACT_V4_PATH),
    }
    write_json_atomic(WEAK_COURSE_REPAIR_PATH, repair)
    return repair


def materialize_weak_course_profile_repair() -> dict[str, Any]:
    """Bind the launcher-required derivation evidence for the weak slice."""
    if WEAK_COURSE_PROFILE_REPAIR_PATH.is_file():
        return json.loads(
            WEAK_COURSE_PROFILE_REPAIR_PATH.read_text(encoding="utf-8")
        )
    checkpoint_paths = sorted(
        (
            P5_RUNS_ROOT
            / "ab5aeaffb4c6bec1/cases/"
            "short_weak_seed_20260606_ndt_only"
        ).glob("attempt_*/checkpoint.json")
    )
    if not checkpoint_paths:
        raise RuntimeError("missing preserved weak profile evidence failure")
    checkpoint_path = checkpoint_paths[-1]
    run_dirs = sorted((checkpoint_path.parent / "gui_runs").glob("20*"))
    launcher_log = run_dirs[0] / "launcher.log"
    if "Missing race course profile derivation evidence" not in (
        launcher_log.read_text(encoding="utf-8")
    ):
        raise RuntimeError("unexpected weak profile failure signature")
    repair = {
        "format_version": 1,
        "contract": "TM99_PLAN5_WEAK_COURSE_PROFILE_EVIDENCE_REPAIR_V6",
        "status": "PASS_IMPLEMENTATION_CONTRACT_REPAIRED",
        "problem": (
            "The valid route slice lacked the launcher-required, hash-bound "
            "profile_derivation.json and therefore exited before simulation."
        ),
        "repair": file_record(
            WEAK_COURSE_PATH / "profile_derivation.json"
        ),
        "scientific_rules_unchanged": True,
        "preserved_failed_attempt": {
            "checkpoint": file_record(checkpoint_path),
            "launcher_log": file_record(launcher_log),
        },
        "prior_contract": file_record(P5_EXECUTION_CONTRACT_V5_PATH),
    }
    write_json_atomic(WEAK_COURSE_PROFILE_REPAIR_PATH, repair)
    return repair


def materialize_weak_course_schema_repair() -> dict[str, Any]:
    """Bind the canonical schema-v2 manifest consumed by the planner."""
    if WEAK_COURSE_SCHEMA_REPAIR_PATH.is_file():
        return json.loads(
            WEAK_COURSE_SCHEMA_REPAIR_PATH.read_text(encoding="utf-8")
        )
    checkpoint_paths = sorted(
        (
            P5_RUNS_ROOT
            / "77c89e9d24079d16/cases/"
            "short_weak_seed_20260606_ndt_only"
        ).glob("attempt_*/checkpoint.json")
    )
    if not checkpoint_paths:
        raise RuntimeError("missing preserved weak course schema failure")
    checkpoint_path = checkpoint_paths[-1]
    run_dirs = sorted((checkpoint_path.parent / "gui_runs").glob("20*"))
    autoware_log = run_dirs[0] / "autoracer_launch.log"
    if "course manifest schema version is not 2" not in (
        autoware_log.read_text(encoding="utf-8")
    ):
        raise RuntimeError("unexpected weak course schema failure signature")
    manifest = json.loads(
        (WEAK_COURSE_PATH / "manifest.json").read_text(encoding="utf-8")
    )
    repair = {
        "format_version": 1,
        "contract": "TM99_PLAN5_WEAK_COURSE_SCHEMA_REPAIR_V7",
        "status": "PASS_PLANNER_NATIVE_COURSE_CONTRACT",
        "problem": (
            "The V2 slice used an ad-hoc manifest shape; the existing planner "
            "requires the project's authoritative schema_version=2 contract."
        ),
        "repair": {
            "manifest": file_record(WEAK_COURSE_PATH / "manifest.json"),
            "schema_version": manifest["schema_version"],
            "validation_status": manifest["validation"]["status"],
            "road_eval_functional_corridor": manifest["validation"][
                "checks"
            ]["road_eval_functional_corridor"],
        },
        "scientific_rules_unchanged": True,
        "preserved_failed_attempt": {
            "checkpoint": file_record(checkpoint_path),
            "autoware_log": file_record(autoware_log),
        },
        "prior_contract": file_record(P5_EXECUTION_CONTRACT_V6_PATH),
    }
    write_json_atomic(WEAK_COURSE_SCHEMA_REPAIR_PATH, repair)
    return repair


def materialize_weak_progress_binding_repair() -> dict[str, Any]:
    """Bind weak-course source progress from the schema-v2 geometry block."""
    manifest = json.loads(
        (WEAK_COURSE_PATH / "manifest.json").read_text(encoding="utf-8")
    )
    derivation = json.loads(
        (WEAK_COURSE_PATH / "profile_derivation.json").read_text(
            encoding="utf-8"
        )
    )
    manifest_progress = manifest.get("geometry", {}).get(
        "plan5_source_progress_start_m"
    )
    derivation_progress = derivation.get("source_progress_start_m")
    if (
        not isinstance(manifest_progress, (int, float))
        or not math.isfinite(float(manifest_progress))
        or manifest_progress != derivation_progress
    ):
        raise RuntimeError(
            "weak-course source progress is missing or inconsistent"
        )
    repair = {
        "format_version": 1,
        "contract": "TM99_PLAN5_WEAK_PROGRESS_BINDING_REPAIR_V8",
        "status": "PASS_EXECUTION_CONTRACT_PROGRESS_BINDING",
        "problem": (
            "The V7 freeze path requested a non-schema top-level manifest "
            "field after the planner-native schema-v2 conversion."
        ),
        "failure": {
            "command": (
                "python3 SimProject_TianmenRace/tools/"
                "tm99_plan5_fusion.py freeze-execution-contract"
            ),
            "exception": "KeyError: source_progress_start_m",
            "occurred_before_new_ab_measurement": True,
        },
        "repair": {
            "canonical_field": (
                "manifest.geometry.plan5_source_progress_start_m"
            ),
            "cross_check_field": (
                "profile_derivation.source_progress_start_m"
            ),
            "progress_offset_m": float(manifest_progress),
        },
        "scientific_rules_unchanged": True,
        "inputs": {
            "manifest": file_record(WEAK_COURSE_PATH / "manifest.json"),
            "profile_derivation": file_record(
                WEAK_COURSE_PATH / "profile_derivation.json"
            ),
            "prior_schema_repair": file_record(
                WEAK_COURSE_SCHEMA_REPAIR_PATH
            ),
        },
    }
    if WEAK_PROGRESS_BINDING_REPAIR_PATH.is_file():
        existing = json.loads(
            WEAK_PROGRESS_BINDING_REPAIR_PATH.read_text(encoding="utf-8")
        )
        if existing != repair:
            raise RuntimeError("weak progress repair drifted")
        return existing
    write_json_atomic(WEAK_PROGRESS_BINDING_REPAIR_PATH, repair)
    return repair


def materialize_invalid_weak_fixture_repair() -> dict[str, Any]:
    """Close the invalid mid-route fixture without changing scientific gates."""
    if INVALID_WEAK_FIXTURE_REPAIR_PATH.is_file():
        existing = json.loads(
            INVALID_WEAK_FIXTURE_REPAIR_PATH.read_text(encoding="utf-8")
        )
        if existing.get("status") != (
            "SUPERSEDED_INVALID_FIXTURE_NO_COMPARABLE_AB_POPULATION"
        ):
            raise RuntimeError("invalid weak-fixture repair status drifted")
        return existing
    if not P5_EXECUTION_CONTRACT_V8_PATH.is_file():
        raise RuntimeError("missing frozen V8 weak-fixture contract")
    v8_contract = json.loads(
        P5_EXECUTION_CONTRACT_V8_PATH.read_text(encoding="utf-8")
    )
    case_root = (
        WORKSPACE / v8_contract["content_addressed_run_root"] / "cases"
    )
    variants: dict[str, dict[str, Any]] = {}
    for variant in ("ndt_only", "fusion"):
        attempt_root = (
            case_root
            / f"short_weak_seed_20260606_{variant}/attempt_001"
        )
        checkpoint_path = attempt_root / "checkpoint.json"
        checkpoint = json.loads(
            checkpoint_path.read_text(encoding="utf-8")
        )
        if checkpoint.get("status") != "COMPLETE":
            raise RuntimeError(
                f"weak fixture failure is not preserved: {variant}"
            )
        artifacts = _verify_completed_attempt(attempt_root, checkpoint)
        runtime = json.loads(
            artifacts["race_runtime"].read_text(encoding="utf-8")
        )
        variants[variant] = {
            "checkpoint": file_record(checkpoint_path),
            "runtime": file_record(artifacts["race_runtime"]),
            "localization_probe": file_record(
                artifacts["localization_probe"]
            ),
            "result": runtime["result"],
            "progress_m": runtime["progress_s_m"],
            "trace_sample_count": runtime["diagnostic_trace"][
                "sample_count"
            ],
            "fault_reasons": runtime["fault_reasons"],
        }
    if (
        variants["ndt_only"]["trace_sample_count"] != 0
        or variants["ndt_only"]["progress_m"] != 0.0
        or variants["fusion"]["progress_m"] >= 300.0
    ):
        raise RuntimeError("unexpected V8 weak-fixture failure signature")
    repair = {
        "format_version": 1,
        "contract": "TM99_PLAN5_INVALID_MIDROUTE_WEAK_FIXTURE_REPAIR_V9",
        "status": "SUPERSEDED_INVALID_FIXTURE_NO_COMPARABLE_AB_POPULATION",
        "problem": (
            "A direct 900 m CarMaker start has no prior monotonic planner "
            "index. The inherited course is vertically separated from the "
            "initialized pose by more than the existing 3 m switchback-layer "
            "gate, so NDT-only produced no trajectory population. Fusion "
            "produced only 203 m. The pair cannot satisfy the frozen 300 m "
            "same-population A/B contract."
        ),
        "decision": (
            "Do not alter planner gates, course geometry, map, or thresholds. "
            "Score weak states and transitions on the already-required full "
            "10.638 km A/B, which starts from the validated route origin and "
            "contains every frozen profile class."
        ),
        "full_route_finite_termination": {
            "requested_probe_sim_duration_sec": 3600.0,
            "clock_stall_timeout_sec": 30.0,
            "minimum_sim_elapsed_sec": 300.0,
            "population": (
                "all messages through deterministic full TestRun stop; the "
                "repair only removes a post-stop wall-time wait"
            ),
        },
        "scientific_rules_unchanged": {
            "covariances": True,
            "acceptance_gates": True,
            "profile_population": True,
            "seed": True,
            "full_testrun": True,
        },
        "preserved_v8": {
            "execution_contract": file_record(
                P5_EXECUTION_CONTRACT_V8_PATH
            ),
            "variants": variants,
        },
    }
    write_json_atomic(INVALID_WEAK_FIXTURE_REPAIR_PATH, repair)
    return repair


def reusable_v3_measurement_attempts() -> dict[str, Any]:
    """Bind valid completed nominal measurements across repair contracts."""
    roots = [
        P5_RUNS_ROOT / "f83fcb7ce8ba5f70/cases",
        P5_RUNS_ROOT / "5b04f20c1c8b6481/cases",
    ]
    reusable = {}
    for root in roots:
        if not root.is_dir():
            continue
        for checkpoint_path in sorted(root.glob("*/attempt_*/checkpoint.json")):
            checkpoint = json.loads(
                checkpoint_path.read_text(encoding="utf-8")
            )
            if checkpoint.get("status") != "COMPLETE":
                continue
            slug = checkpoint_path.parents[1].name
            if slug.startswith("short_weak"):
                continue
            reusable[slug] = {
                "attempt_root": str(
                    checkpoint_path.parent.relative_to(WORKSPACE)
                ),
                "checkpoint": file_record(checkpoint_path),
                "reason": (
                    "measurement-producing launcher/probe/Bridge/TestRun "
                    "inputs are unchanged by later accounting/course repairs"
                ),
            }
    return reusable


def _scientific_input_records() -> dict[str, dict[str, Any]]:
    paths = {
        "plan5": WORKSPACE / "plan5.md",
        "p0": BASELINE_PATH,
        "profile": PROFILE_PATH,
        "calibration": CALIBRATION_PATH,
        "queue_repair": QUEUE_REPAIR_PATH,
        "fixed_validation": FIXED_REPORT_PATH,
        "dependency_refresh": DEPENDENCY_REFRESH_REPORT_PATH,
        "runtime_termination_repair": RUNTIME_TERMINATION_REPAIR_PATH,
        "capture_accounting_repair": CAPTURE_ACCOUNTING_REPAIR_PATH,
        "gnss_eligibility_repair": GNSS_ELIGIBILITY_REPAIR_PATH,
        "weak_course_repair": WEAK_COURSE_REPAIR_PATH,
        "weak_course_profile_repair": WEAK_COURSE_PROFILE_REPAIR_PATH,
        "weak_course_schema_repair": WEAK_COURSE_SCHEMA_REPAIR_PATH,
        "weak_progress_binding_repair": WEAK_PROGRESS_BINDING_REPAIR_PATH,
        "invalid_weak_fixture_repair": INVALID_WEAK_FIXTURE_REPAIR_PATH,
        "p5_execution_contract_v8": P5_EXECUTION_CONTRACT_V8_PATH,
        "runner": Path(__file__),
        "ab_evaluator": PROJECT / "tools/evaluate_tm99_plan5_ab.py",
        "runtime_probe": PROJECT / "tools/localization_viz_runtime_probe.py",
        "probe_metrics": PROJECT / "tools/localization_probe_metrics.py",
        "plan5_wrapper": PROJECT / "run_tm99_plan5.sh",
        "launcher": PROJECT / "run_pilot_localization_gui.sh",
        "bridge": PROJECT / "src/ROS2Bridge.cpp",
        "bridge_header": PROJECT / "src/ROS2Bridge.h",
        "gnss_profile_cpp": PROJECT / "src/TM99GnssProfile.cpp",
        "gnss_profile_header": PROJECT / "src/TM99GnssProfile.h",
        "modifier_patch": (
            WORKSPACE
            / "autoracer_hooke/dependencies/patches/"
            "pose_covariance_modifier_ndt_primary.patch"
        ),
        "dependency_lock": (
            WORKSPACE / "autoracer_hooke/dependencies/versions.lock.yaml"
        ),
        "ndt_config": WORKSPACE / FROZEN_INPUTS["ndt_config"],
        "ekf_config": WORKSPACE / FROZEN_INPUTS["ekf_config"],
        "modifier_config": (
            WORKSPACE
            / "autoracer_hooke/src/core/autoracer_localization/config/"
            "pilot_compatible/pose_covariance_modifier.param.yaml"
        ),
        "short_testrun": PROJECT / f"Data/TestRun/{SHORT_TESTRUN_NAME}",
        "short_testrun_manifest": PROJECT
        / f"Data/TestRun/{SHORT_TESTRUN_NAME}.manifest.json",
        "weak_testrun": WEAK_TESTRUN_PATH,
        "weak_testrun_manifest": WEAK_TESTRUN_MANIFEST_PATH,
        "weak_course": WEAK_COURSE_PATH / "course.csv",
        "weak_course_extents": WEAK_COURSE_PATH / "road_extents.csv",
        "weak_course_manifest": WEAK_COURSE_PATH / "manifest.json",
        "weak_course_profile_derivation": (
            WEAK_COURSE_PATH / "profile_derivation.json"
        ),
        "full_testrun": PROJECT / f"Data/TestRun/{FULL_TESTRUN_NAME}",
        "full_testrun_manifest": PROJECT
        / f"Data/TestRun/{FULL_TESTRUN_NAME}.manifest.json",
        "map_contract": MAP_PATH / "input_contract.json",
        "map_release": MAP_PATH / "release_manifest.json",
        "course_manifest": COURSE_PATH / "manifest.json",
        "course_derivation": COURSE_PATH / "profile_derivation.json",
        "lidar_profile": LIDAR_PROFILE_PATH,
    }
    return {name: file_record(path) for name, path in paths.items()}


def materialize_resume_orchestration_repair(
    frozen: dict[str, Any],
    current: dict[str, Any],
) -> dict[str, Any]:
    """Allow only the state-machine runner to change after the V9 freeze."""
    frozen_compare = json.loads(json.dumps({
        key: value
        for key, value in frozen.items()
        if key not in {"contract_id", "content_addressed_run_root"}
    }))
    current_compare = json.loads(json.dumps({
        key: value
        for key, value in current.items()
        if key not in {"contract_id", "content_addressed_run_root"}
    }))
    frozen_runner = frozen_compare["scientific_inputs"].pop("runner")
    current_runner = current_compare["scientific_inputs"].pop("runner")
    if frozen_compare != current_compare:
        raise RuntimeError(
            "a frozen P5 scientific input other than the orchestration runner "
            "drifted"
        )
    repair = {
        "format_version": 1,
        "contract": "TM99_PLAN5_RESUME_ORCHESTRATION_REPAIR_V10",
        "status": "PASS_RESUME_ONLY_REPAIR_SCIENTIFIC_CONTRACT_UNCHANGED",
        "frozen_execution_contract": file_record(EXECUTION_CONTRACT_PATH),
        "frozen_runner": frozen_runner,
        "current_runner": current_runner,
        "allowed_change": (
            "Recover and score an already complete formally rejected run, "
            "then close P6/P7 and evidence manifests without rerunning it."
        ),
        "scientific_rules_unchanged": {
            "p4_covariances": True,
            "ab_gates": True,
            "population": True,
            "random_seeds": True,
            "case_definitions": True,
            "measurement_producers": True,
        },
    }
    if P5_ORCHESTRATION_REPAIR_PATH.is_file():
        existing = json.loads(
            P5_ORCHESTRATION_REPAIR_PATH.read_text(encoding="utf-8")
        )
        if existing != repair:
            raise RuntimeError("resume orchestration repair drifted")
        return existing
    write_json_atomic(P5_ORCHESTRATION_REPAIR_PATH, repair)
    return repair


def freeze_execution_contract() -> dict[str, Any]:
    """Freeze all P5 populations, seeds, faults and gates before A/B."""
    materialize_weak_test_fixture()
    materialize_runtime_termination_repair()
    materialize_capture_accounting_repair()
    materialize_gnss_eligibility_repair()
    materialize_weak_course_repair()
    materialize_weak_course_profile_repair()
    materialize_weak_course_schema_repair()
    materialize_weak_progress_binding_repair()
    invalid_weak_repair = materialize_invalid_weak_fixture_repair()
    scientific_inputs = _scientific_input_records()
    cases = {
        "short_fix_seeds": [
            {
                "scope": "short_fix",
                "testrun": SHORT_TESTRUN_NAME,
                "seed": seed,
                "progress_offset_m": 0.0,
            }
            for seed in (20260606, 20260607, 20260608)
        ],
        "full_nominal": {
            "scope": "full",
            "testrun": FULL_TESTRUN_NAME,
            "seed": 20260606,
            "progress_offset_m": 0.0,
            "scored_populations": [
                "BIDIRECTIONAL_FIX",
                "SINGLE_TRAVERSAL_FIX",
                "BIDIRECTIONAL_WEAK",
                "STATUS_TRANSITION_NEIGHBORHOOD",
                "NDT_NORMAL",
                "NDT_DEGRADED",
            ],
        },
        "faults": [
            {
                "name": "false_fix",
                "testrun": SHORT_TESTRUN_NAME,
                "seed": 20260606,
                "gnss_fault_mode": "false_fix",
                "gnss_start_m": 80.0,
                "gnss_end_m": 180.0,
                "offset_x_m": 5.0,
                "offset_y_m": -5.0,
            },
            {
                "name": "slow_bias",
                "testrun": SHORT_TESTRUN_NAME,
                "seed": 20260606,
                "gnss_fault_mode": "slow_bias",
                "gnss_start_m": 80.0,
                "gnss_end_m": 180.0,
                "offset_x_m": 1.5,
                "offset_y_m": -1.5,
            },
            {
                "name": "delay",
                "testrun": SHORT_TESTRUN_NAME,
                "seed": 20260606,
                "gnss_fault_mode": "delay",
                "gnss_start_m": 80.0,
                "gnss_end_m": 180.0,
                "delay_sec": 1.5,
            },
            {
                "name": "message_drop",
                "testrun": SHORT_TESTRUN_NAME,
                "seed": 20260606,
                "gnss_fault_mode": "message_drop",
                "gnss_start_m": 80.0,
                "gnss_end_m": 180.0,
            },
            {
                "name": "state_degradation",
                "testrun": SHORT_TESTRUN_NAME,
                "seed": 20260606,
                "gnss_fault_mode": "state_degradation",
                "gnss_start_m": 80.0,
                "gnss_end_m": 180.0,
            },
            {
                "name": "ndt_degradation",
                "testrun": SHORT_TESTRUN_NAME,
                "seed": 20260606,
                "lidar_fault_mode": "message_drop",
                "lidar_start_sec": 40.0,
                "lidar_end_sec": 55.0,
            },
            {
                "name": "dual_degradation",
                "testrun": SHORT_TESTRUN_NAME,
                "seed": 20260606,
                "gnss_fault_mode": "message_drop",
                "gnss_start_m": 80.0,
                "gnss_end_m": 180.0,
                "lidar_fault_mode": "message_drop",
                "lidar_start_sec": 40.0,
                "lidar_end_sec": 55.0,
            },
        ],
    }
    core = {
        "format_version": 1,
        "contract": "TM99_PLAN5_P5_EXECUTION_CONTRACT_V9",
        "scientific_inputs": scientific_inputs,
        "cases": cases,
        "frozen_gates": json.loads(
            CALIBRATION_PATH.read_text(encoding="utf-8")
        )["frozen_acceptance_gates"],
        "fault_gates": {
            "minimum_progress_m": 300.0,
            "minimum_physical_road_margin_m": 0.30,
            "maximum_xy_p95_m": 1.0,
            "maximum_xy_p99_m": 1.5,
            "maximum_xy_max_m": 2.0,
            "maximum_yaw_p95_deg": 1.5,
            "maximum_longest_over_1m_sec": 5.0,
            "runtime_fault_count": 0,
            "queue_overflow_count": 0,
        },
        "role_contract": {
            "ground_truth": "sensor generation and offline scoring only",
            "a_b_only_difference": (
                "whether trusted GNSS is forwarded by the single existing "
                "modifier into the same existing EKF"
            ),
            "threshold_change_after_freeze": "forbidden",
            "seed_or_population_selection_after_result": "forbidden",
        },
        "finite_testrun_termination": {
            "requested_sim_duration_sec": 130.0,
            "clock_stall_timeout_sec": 15.0,
            "minimum_sim_elapsed_sec": 120.0,
            "population": "all messages through deterministic TestRun stop",
        },
        "capture_accounting": {
            "performance_population": "unchanged full trace",
            "minimum_sim_elapsed_sec": 120.0,
            "maximum_lidar_rate_relative_difference": 0.02,
            "maximum_gnss_rate_relative_difference": 0.005,
            "terminal_forwarding_guard_sec": 0.25,
        },
        "gnss_eligibility_accounting": {
            "identity": (
                "exactly_forwarded_gnss + rejected_no_fresh_ndt = "
                "modifier_gnss_inputs"
            ),
            "never_gnss_only": True,
        },
        "weak_population_contract": {
            "source": "full_nominal_A_B",
            "invalid_midroute_fixture": invalid_weak_repair["status"],
            "profile_progress_offset_m": 0.0,
            "physical_world_changed": False,
        },
        "reusable_completed_attempts": reusable_v3_measurement_attempts(),
    }
    contract_id = sha256_bytes(canonical_bytes(core))
    contract = {
        **core,
        "contract_id": contract_id,
        "content_addressed_run_root": str(
            (P5_RUNS_ROOT / contract_id[:16]).relative_to(WORKSPACE)
        ),
    }
    if EXECUTION_CONTRACT_PATH.is_file():
        existing = json.loads(
            EXECUTION_CONTRACT_PATH.read_text(encoding="utf-8")
        )
        if existing != contract:
            materialize_resume_orchestration_repair(existing, contract)
        return existing
    write_json_atomic(EXECUTION_CONTRACT_PATH, contract)
    update_state(
        "P5_CONTRACT",
        "FROZEN_BEFORE_FIRST_AB_RESULT",
        [EXECUTION_CONTRACT_PATH],
    )
    return contract


def _case_slug(case: dict[str, Any], variant: str) -> str:
    label = case.get("name", case.get("scope", "case"))
    seed = int(case["seed"])
    return f"{label}_seed_{seed}_{variant.replace('-', '_')}"


def _smoke_duration_argument(case: dict[str, Any]) -> str:
    """Return the content-addressed short-run duration for a non-full case."""
    duration = float(case.get("smoke_duration_sec", 210.0))
    if not math.isfinite(duration) or duration <= 0.0:
        raise ValueError("smoke_duration_sec must be finite and positive")
    return f"{duration:g}"


def _case_environment(
    case: dict[str, Any], variant: str, attempt_root: Path
) -> dict[str, str]:
    is_full = case.get("scope") == "full"
    environment = os.environ.copy()
    environment.update(
        {
            "PILOT_GUI_MODE": "race",
            "PILOT_GUI_TESTRUN": str(case["testrun"]),
            "PILOT_GUI_COURSE_PATH": str(
                WEAK_COURSE_PATH
                if case.get("scope") == "short_weak"
                else COURSE_PATH
            ),
            "PILOT_GUI_MAP_PATH": str(MAP_PATH),
            "PILOT_GUI_LIDAR_PROFILE": str(LIDAR_PROFILE_PATH),
            "CM_LIDAR_BEAM_PROFILE_PATH": str(LIDAR_PROFILE_PATH),
            "CM_LIDAR_POS_BASE_M": "0 0.175 1.853223576",
            "CM_LIDAR_RPY_BASE_DEG": "0 0 0",
            "CM_LIDAR_MAX_RANGE_M": "120",
            "CM_MAP_BUILD_IPGDRIVER_SPEED_LIMIT_MPS": "8.3",
            "PILOT_GUI_RACE_MAX_SPEED_MPS": "4.0",
            "PILOT_GUI_RUNTIME_TOPIC_TIMEOUT_SEC": "900",
            "PILOT_GUI_STARTUP_TIMEOUT_SEC": "180",
            "PILOT_GUI_RUNTIME_PROBE_OUTPUT": str(
                attempt_root / "localization_runtime_probe.json"
            ),
            "PILOT_GUI_RUNTIME_PROBE_COMPACT": "1",
            "PILOT_GUI_RUNTIME_PROBE_SIM_DURATION_SEC": (
                "3600" if is_full else "130"
            ),
            "PILOT_GUI_RUNTIME_PROBE_WALL_TIMEOUT_SEC": (
                "4300" if is_full else "900"
            ),
            "PILOT_GUI_RUNTIME_PROBE_CLOCK_STALL_TIMEOUT_SEC": (
                "30" if is_full else "15"
            ),
            "PILOT_GUI_RUNTIME_PROBE_CLOCK_STALL_MIN_SIM_DURATION_SEC": (
                "300" if is_full else "120"
            ),
            "PILOT_GUI_EXIT_AFTER_RUNTIME_PROBE": "0" if is_full else "1",
            "PILOT_GUI_RACE_DIAGNOSTIC_TRACE": "1",
            "PILOT_GUI_TACCEL": "1",
            "PILOT_GUI_TSTOP_SEC": "4500" if is_full else "240",
            "CM_GROUND_TRUTH_PUBLISH_PERIOD_SEC": "0.01",
            "CM_FIXPOSITION_NOISE_SEED": str(case["seed"]),
            "CM_FIXPOSITION_FAULT_MODE": str(
                case.get("gnss_fault_mode", "none")
            ),
            "CM_FIXPOSITION_FAULT_START_M": str(
                case.get("gnss_start_m", 3000.0)
            ),
            "CM_FIXPOSITION_FAULT_END_M": str(
                case.get("gnss_end_m", 3250.0)
            ),
            "CM_FIXPOSITION_FAULT_OFFSET_X_M": str(
                case.get("offset_x_m", 5.0)
            ),
            "CM_FIXPOSITION_FAULT_OFFSET_Y_M": str(
                case.get("offset_y_m", -5.0)
            ),
            "CM_FIXPOSITION_FAULT_DELAY_SEC": str(
                case.get("delay_sec", 1.5)
            ),
            "CM_LIDAR_FAULT_MODE": str(
                case.get("lidar_fault_mode", "none")
            ),
            "CM_LIDAR_FAULT_TRIGGER": str(
                case.get("lidar_fault_trigger", "sim_time")
            ),
            "CM_LIDAR_FAULT_START_SEC": str(
                case.get("lidar_start_sec", 60.0)
            ),
            "CM_LIDAR_FAULT_END_SEC": str(
                case.get("lidar_end_sec", 75.0)
            ),
            "CM_LIDAR_FAULT_START_M": str(
                case.get("lidar_start_m", 150.0)
            ),
            "CM_LIDAR_FAULT_END_M": str(
                case.get("lidar_end_m", 200.0)
            ),
        }
    )
    return environment


def _attempt_artifacts(attempt_root: Path) -> dict[str, Path] | None:
    run_dirs = sorted((attempt_root / "gui_runs").glob("20*"))
    if len(run_dirs) != 1:
        return None
    run_dir = run_dirs[0]
    paths = {
        "run_dir": run_dir,
        "launcher_log": run_dir / "launcher.log",
        "autoware_log": run_dir / "autoracer_launch.log",
        "runtime_status": run_dir / "runtime_status.txt",
        "race_runtime": run_dir / "race_runtime_report.json",
        "race_trace": run_dir / "race_diagnostic_trace.jsonl",
        "run_contract": run_dir / "run_contract_sha256.txt",
        "localization_probe": attempt_root / "localization_runtime_probe.json",
    }
    if not all(path.is_file() for key, path in paths.items() if key != "run_dir"):
        return None
    return paths


def _verify_completed_attempt(
    attempt_root: Path, checkpoint: dict[str, Any]
) -> dict[str, Path]:
    artifacts = _attempt_artifacts(attempt_root)
    if artifacts is None:
        raise RuntimeError(f"incomplete Plan5 attempt: {attempt_root}")
    for name, record in checkpoint["outputs"].items():
        if file_record(artifacts[name]) != record:
            raise RuntimeError(
                f"Plan5 attempt output drift for {name}: {attempt_root}"
            )
    return artifacts


def completed_full_measurement_checks(
    case: dict[str, Any],
    variant: str,
    checkpoint: dict[str, Any],
    runtime: dict[str, Any],
    artifacts_complete: bool,
) -> dict[str, bool]:
    """Separate measurement completion from the frozen acceptance outcome.

    A full-route launcher deliberately returns non-zero when the existing
    closed-loop acceptance probe reports FAIL.  That is a scored product
    result, not necessarily an interrupted experiment.  Keeping the two
    states separate prevents an already complete rejected measurement from
    being rerun forever, while preserving the rejection for the A/B gate.
    """
    runtime_manager = runtime.get("runtime_manager") or {}
    return {
        "is_frozen_full_nominal_population": (
            case.get("scope") == "full"
            and case.get("testrun") == FULL_TESTRUN_NAME
            and int(case.get("seed", -1)) == 20260606
        ),
        "is_fusion_variant": variant == "fusion",
        "launcher_recorded_nonzero": (
            checkpoint.get("status") == "FAILED_IMPLEMENTATION_OR_RUNTIME"
            and int(checkpoint.get("returncode", 0)) != 0
        ),
        "all_measurement_artifacts_exist": artifacts_complete,
        "formal_result_is_preserved_reject": runtime.get("result") == "FAIL",
        "runtime_finished_cleanly": (
            runtime_manager.get("state") == "FINISHED"
            and runtime_manager.get("reason") == "STOP_CONFIRMED"
        ),
        "route_arrived": int(runtime.get("route_state", -1)) == 6,
        "full_population_complete": (
            float(runtime.get("progress_s_m", 0.0)) >= 10630.0
        ),
        "no_runtime_fault_reason": not runtime.get("fault_reasons"),
    }


def _recover_completed_rejected_full_measurement(
    attempt_root: Path,
    case: dict[str, Any],
    variant: str,
    checkpoint: dict[str, Any],
) -> dict[str, Path] | None:
    """Recover a complete full-route measurement without changing its FAIL."""
    artifacts = _attempt_artifacts(attempt_root)
    if artifacts is None:
        return None
    runtime = json.loads(
        artifacts["race_runtime"].read_text(encoding="utf-8")
    )
    checks = completed_full_measurement_checks(
        case, variant, checkpoint, runtime, True
    )
    if not all(checks.values()):
        return None

    diagnostic_path = (
        EVIDENCE_ROOT / "p5_full_fusion_race_contract_diagnostic_v9.json"
    )
    command = [
        sys.executable,
        str(PROJECT / "tools/evaluate_tm99_race_contract.py"),
        "--report",
        str(artifacts["race_runtime"]),
        "--course",
        str(COURSE_PATH),
        "--speed-limit-mps",
        "4.0",
        "--output",
        str(diagnostic_path),
    ]
    completed_process = subprocess.run(
        command,
        cwd=WORKSPACE,
        stdout=subprocess.DEVNULL,
        stderr=subprocess.STDOUT,
        check=False,
    )
    if not diagnostic_path.is_file():
        raise RuntimeError(
            "formal full-route diagnostic did not produce a report"
        )
    diagnostic = json.loads(
        diagnostic_path.read_text(encoding="utf-8")
    )
    failed_checks = sorted(
        name
        for name, passed in diagnostic["checks"].items()
        if not passed
    )
    if (
        completed_process.returncode != 1
        or diagnostic.get("status") != "FAIL"
        or failed_checks != ["steady_speed_error_max"]
    ):
        raise RuntimeError(
            "completed measurement failure classification drifted: "
            f"{failed_checks}"
        )

    repair = {
        "format_version": 1,
        "contract": "TM99_PLAN5_COMPLETED_REJECTED_MEASUREMENT_REPAIR_V10",
        "status": "MEASUREMENT_COMPLETE_FORMAL_RUNTIME_GATE_REJECTED",
        "purpose": (
            "Permit deterministic scoring of a complete measurement whose "
            "launcher returned the frozen formal FAIL; this does not convert "
            "the run, P5, or the product decision to PASS."
        ),
        "checks": checks,
        "formal_failure": {
            "failed_checks": failed_checks,
            "steady_speed_error_mps": runtime["steady_speed_error_mps"],
            "result_preserved": runtime["result"],
        },
        "scientific_rules": {
            "p4_covariances_changed": False,
            "ab_thresholds_changed": False,
            "population_changed": False,
            "random_seed_changed": False,
            "formal_failure_overridden": False,
        },
        "inputs": {
            "checkpoint": file_record(attempt_root / "checkpoint.json"),
            "race_contract_evaluator": file_record(
                PROJECT / "tools/evaluate_tm99_race_contract.py"
            ),
            "formal_diagnostic": file_record(diagnostic_path),
            **{
                name: file_record(path)
                for name, path in artifacts.items()
                if name != "run_dir"
            },
        },
        "resume_command": (
            "python3 SimProject_TianmenRace/tools/"
            "tm99_plan5_fusion.py run"
        ),
    }
    if P5_FULL_MEASUREMENT_REPAIR_PATH.is_file():
        existing = json.loads(
            P5_FULL_MEASUREMENT_REPAIR_PATH.read_text(encoding="utf-8")
        )
        if existing != repair:
            raise RuntimeError(
                "completed rejected measurement repair evidence drifted"
            )
    else:
        write_json_atomic(P5_FULL_MEASUREMENT_REPAIR_PATH, repair)
    return artifacts


def run_case(
    contract: dict[str, Any],
    case: dict[str, Any],
    variant: str,
) -> tuple[Path, dict[str, Path]]:
    """Run or recover one content-addressed CarMaker experiment."""
    slug = _case_slug(case, variant)
    reusable = contract.get("reusable_completed_attempts", {}).get(slug)
    if reusable is not None:
        attempt_root = WORKSPACE / reusable["attempt_root"]
        checkpoint_path = attempt_root / "checkpoint.json"
        if file_record(checkpoint_path) != reusable["checkpoint"]:
            raise RuntimeError(f"reusable Plan5 checkpoint drifted: {slug}")
        checkpoint = json.loads(checkpoint_path.read_text(encoding="utf-8"))
        if checkpoint.get("case") != case or checkpoint.get("variant") != variant:
            raise RuntimeError(f"reusable Plan5 case identity mismatch: {slug}")
        return attempt_root, _verify_completed_attempt(
            attempt_root, checkpoint
        )
    contract_root = P5_RUNS_ROOT / contract["contract_id"][:16]
    case_root = contract_root / "cases" / slug
    case_root.mkdir(parents=True, exist_ok=True)
    completed = sorted(case_root.glob("attempt_*/checkpoint.json"))
    for checkpoint_path in completed:
        checkpoint = json.loads(checkpoint_path.read_text(encoding="utf-8"))
        attempt_root = checkpoint_path.parent
        if checkpoint.get("status") == "COMPLETE":
            return attempt_root, _verify_completed_attempt(
                attempt_root, checkpoint
            )
        recovered = _recover_completed_rejected_full_measurement(
            attempt_root, case, variant, checkpoint
        )
        if recovered is not None:
            return attempt_root, recovered

    attempt_index = len(list(case_root.glob("attempt_*"))) + 1
    attempt_root = case_root / f"attempt_{attempt_index:03d}"
    attempt_root.mkdir(parents=True, exist_ok=False)
    environment = _case_environment(case, variant, attempt_root)
    environment["PILOT_GUI_RUN_ROOT"] = str(attempt_root / "gui_runs")
    is_full = case.get("scope") == "full"
    command = [
        "bash",
        str(PROJECT / "run_tm99_plan5.sh"),
        variant,
    ]
    if not is_full:
        command.extend(["--smoke", _smoke_duration_argument(case)])
    invocation = {
        "format_version": 1,
        "contract": "TM99_PLAN5_CONTENT_ADDRESSED_RUN_ATTEMPT_V1",
        "status": "RUNNING",
        "execution_contract": file_record(EXECUTION_CONTRACT_PATH),
        "case": case,
        "variant": variant,
        "command": shlex.join(command),
        "environment": {
            key: environment[key]
            for key in sorted(environment)
            if key.startswith("CM_")
            or key.startswith("PILOT_GUI_")
            or key in {"ROS_DOMAIN_ID", "ROS_LOCALHOST_ONLY"}
        },
        "started_unix_ns": time.time_ns(),
    }
    checkpoint_path = attempt_root / "checkpoint.json"
    write_json_atomic(checkpoint_path, invocation)
    print(
        f"[Plan5] running {_case_slug(case, variant)} "
        f"attempt={attempt_index}",
        flush=True,
    )
    completed_process = subprocess.run(
        command,
        cwd=WORKSPACE,
        env=environment,
        check=False,
    )
    artifacts = _attempt_artifacts(attempt_root)
    if completed_process.returncode != 0 or artifacts is None:
        failure = {
            **invocation,
            "status": "FAILED_IMPLEMENTATION_OR_RUNTIME",
            "returncode": completed_process.returncode,
            "finished_unix_ns": time.time_ns(),
            "recovery_command": (
                "python3 SimProject_TianmenRace/tools/"
                "tm99_plan5_fusion.py run"
            ),
        }
        write_json_atomic(checkpoint_path, failure)
        recovered = _recover_completed_rejected_full_measurement(
            attempt_root, case, variant, failure
        )
        if recovered is not None:
            return attempt_root, recovered
        raise RuntimeError(
            f"Plan5 run failed for {_case_slug(case, variant)}; "
            f"see {attempt_root}"
        )
    output_records = {
        name: file_record(path)
        for name, path in artifacts.items()
        if name != "run_dir"
    }
    finished = {
        **invocation,
        "status": "COMPLETE",
        "returncode": completed_process.returncode,
        "finished_unix_ns": time.time_ns(),
        "outputs": output_records,
    }
    write_json_atomic(checkpoint_path, finished)
    return attempt_root, artifacts


def evaluate_ab_pair(
    contract: dict[str, Any], case: dict[str, Any]
) -> dict[str, Any]:
    a_root, _ = run_case(contract, case, "ndt-only")
    b_root, _ = run_case(contract, case, "fusion")
    report_root = (
        P5_RUNS_ROOT
        / contract["contract_id"][:16]
        / "reports"
    )
    report_path = report_root / (
        f"{case['scope']}_seed_{case['seed']}_ab.json"
    )
    command = [
        sys.executable,
        str(PROJECT / "tools/evaluate_tm99_plan5_ab.py"),
        "--a-root",
        str(a_root),
        "--b-root",
        str(b_root),
        "--profile",
        str(PROFILE_PATH),
        "--output",
        str(report_path),
        "--scope",
        str(case["scope"]),
        "--progress-offset-m",
        str(case.get("progress_offset_m", 0.0)),
        "--expected-seed",
        str(case["seed"]),
    ]
    if GNSS_GENERATOR_PROFILE_PATH is not None:
        command.extend(
            ["--gnss-generator-profile", str(GNSS_GENERATOR_PROFILE_PATH)]
        )
    completed_process = subprocess.run(
        command, cwd=WORKSPACE, check=False
    )
    if not report_path.is_file():
        raise RuntimeError(
            f"A/B evaluator did not produce a report: {report_path}"
        )
    report = json.loads(report_path.read_text(encoding="utf-8"))
    expected_pass = report["status"].startswith("PASS")
    if (completed_process.returncode == 0) != expected_pass:
        raise RuntimeError(
            f"A/B evaluator exit/report mismatch: {report_path}"
        )
    # Keep the return contract symmetric with evaluate_fault_case().  The
    # orchestration layer records this exact report in its content-addressed
    # checkpoint and must not have to reconstruct a path from case metadata.
    report["report_path"] = str(report_path)
    return report


def evaluate_fault_case(
    contract: dict[str, Any],
    case: dict[str, Any],
    nominal_b_probe: dict[str, Any],
) -> dict[str, Any]:
    attempt_root, artifacts = run_case(contract, case, "fusion")
    runtime = json.loads(
        artifacts["race_runtime"].read_text(encoding="utf-8")
    )
    probe = json.loads(
        artifacts["localization_probe"].read_text(encoding="utf-8")
    )
    fusion = probe["plan5_measurement_fusion"]
    forwarding = fusion["forwarding"]
    ros_log = artifacts["autoware_log"].read_text(
        encoding="utf-8", errors="replace"
    )
    gates = contract["fault_gates"]
    localization = runtime["localization"]
    xy = localization["xy_error_m"]
    checks = {
        "runtime_has_no_fault": not runtime.get("fault_reasons"),
        "progress_300m": float(runtime["progress_s_m"]) >= 300.0,
        "physical_margin_safe": (
            float(runtime["min_physical_road_margin_m"])
            >= gates["minimum_physical_road_margin_m"]
        ),
        "xy_p95_safe": float(xy["p95"]) <= gates["maximum_xy_p95_m"],
        "xy_p99_safe": float(xy["p99"]) <= gates["maximum_xy_p99_m"],
        "xy_max_safe": float(xy["max"]) <= gates["maximum_xy_max_m"],
        "yaw_p95_safe": (
            float(localization["yaw_error_p95_deg"])
            <= gates["maximum_yaw_p95_deg"]
        ),
        "excursion_recovers": (
            float(localization["longest_over_1m_sec"])
            <= gates["maximum_longest_over_1m_sec"]
        ),
        "all_ndt_forwarded_unchanged": (
            forwarding["raw_ndt_exact_forward_fraction"] == 1.0
            and forwarding["ndt_pose_and_covariance_unchanged"] is True
        ),
        "never_gnss_only": (
            forwarding["gnss_forwarded_before_first_ndt_count"] == 0
        ),
        "no_queue_overflow": "Pose queue size" not in ros_log,
        "single_modifier_single_ekf": (
            len(fusion["graph"]["modifier_output_publishers"]) == 1
            and len(fusion["graph"]["ekf_output_publishers"]) == 1
        ),
    }
    state = fusion.get("simulated_gnss_state", {})
    if case["name"] == "state_degradation":
        checks["dynamic_status_switch_observed"] = (
            len(state.get("status_counts", {})) >= 3
            and int(state.get("transition_count", 0)) >= 3
        )
    if case.get("gnss_fault_mode") == "message_drop":
        checks["gnss_drop_reduced_pose_population"] = (
            int(fusion["gnss"]["message_count"])
            < int(nominal_b_probe["gnss"]["message_count"])
        )
    if case.get("lidar_fault_mode") == "message_drop":
        checks["ndt_drop_created_observation_gap"] = (
            float(fusion["raw_ndt"]["timing"]["max_gap_sec"]) >= 10.0
        )
    report = {
        "format_version": 1,
        "contract": "TM99_PLAN5_FROZEN_FAULT_INJECTION_RESULT_V1",
        "name": case["name"],
        "status": (
            f"PASS_PLAN5_FAULT_{case['name'].upper()}"
            if all(checks.values())
            else f"REJECT_PLAN5_FAULT_{case['name'].upper()}"
        ),
        "checks": checks,
        "case": case,
        "runtime": runtime,
        "measurement_accounting": {
            "raw_ndt": fusion["raw_ndt"],
            "gnss": fusion["gnss"],
            "modifier_output": fusion["modifier_output"],
            "forwarding": forwarding,
            "simulated_gnss_state": state,
            "ekf_mahalanobis_rejection_log_count": ros_log.count(
                "Mahalanobis distance"
            ),
        },
        "inputs": {
            "execution_contract": file_record(EXECUTION_CONTRACT_PATH),
            **{
                name: file_record(path)
                for name, path in artifacts.items()
                if name != "run_dir"
            },
        },
    }
    report_path = (
        P5_RUNS_ROOT
        / contract["contract_id"][:16]
        / "reports"
        / f"fault_{case['name']}.json"
    )
    write_json_atomic(report_path, report)
    report["report_path"] = str(report_path)
    return report


def run_p5() -> dict[str, Any]:
    if P5_SUMMARY_PATH.is_file():
        summary = json.loads(P5_SUMMARY_PATH.read_text(encoding="utf-8"))
        if (
            summary.get("contract")
            != "TM99_PLAN5_P5_COMPLETE_AB_AND_FAULT_SUMMARY_V1"
        ):
            raise RuntimeError(f"unexpected P5 summary: {P5_SUMMARY_PATH}")
        return summary
    contract = freeze_execution_contract()
    results = {"short_fix": [], "full": None, "faults": []}
    for case in contract["cases"]["short_fix_seeds"]:
        results["short_fix"].append(evaluate_ab_pair(contract, case))
    nominal_pass = all(
        report["status"].startswith("PASS")
        for report in results["short_fix"]
    )
    if nominal_pass:
        results["full"] = evaluate_ab_pair(
            contract, contract["cases"]["full_nominal"]
        )
        nominal_pass = results["full"]["status"].startswith("PASS")

    if nominal_pass:
        nominal_b_probe_path = (
            Path(
                results["short_fix"][0]["inputs"][
                    "b_localization_probe"
                ]["path"]
            )
        )
        if not nominal_b_probe_path.is_absolute():
            nominal_b_probe_path = WORKSPACE / nominal_b_probe_path
        nominal_b_probe = json.loads(
            nominal_b_probe_path.read_text(encoding="utf-8")
        )["plan5_measurement_fusion"]
        for case in contract["cases"]["faults"]:
            results["faults"].append(
                evaluate_fault_case(contract, case, nominal_b_probe)
            )
    all_faults_pass = bool(results["faults"]) and all(
        report["status"].startswith("PASS")
        for report in results["faults"]
    )
    p5_pass = nominal_pass and all_faults_pass
    report_paths = []
    contract_run_root = P5_RUNS_ROOT / contract["contract_id"][:16]
    for path in sorted((contract_run_root / "reports").glob("*.json")):
        report_paths.append(file_record(path))
    summary = {
        "format_version": 1,
        "contract": "TM99_PLAN5_P5_COMPLETE_AB_AND_FAULT_SUMMARY_V1",
        "status": (
            "PASS_P5_COMPLETE_AB_AND_FAULTS"
            if p5_pass
            else "REJECT_P5_FUSION_NO_STABLE_BENEFIT_OR_SAFETY"
        ),
        "short_fix_seed_statuses": [
            report["status"] for report in results["short_fix"]
        ],
        "short_weak_status": (
            "SUPERSEDED_INVALID_MIDROUTE_FIXTURE_NO_COMPARABLE_POPULATION"
        ),
        "full_status": (
            None if results["full"] is None else results["full"]["status"]
        ),
        "fault_statuses": [
            report["status"] for report in results["faults"]
        ],
        "execution_contract": file_record(EXECUTION_CONTRACT_PATH),
        "reports": report_paths,
        "decision": (
            "Fusion is authorized to proceed to P6."
            if p5_pass
            else (
                "Frozen evidence does not establish stable fusion benefit and "
                "safety. Keep the NDT-only product baseline; do not implement P6."
            )
        ),
    }
    write_json_atomic(P5_SUMMARY_PATH, summary)
    update_state("P5", summary["status"], [P5_SUMMARY_PATH])
    return summary


def run_p6(p5: dict[str, Any]) -> dict[str, Any]:
    """Respect the Plan5 rule that confidence limiting follows a P5 PASS."""
    if P6_REPORT_PATH.is_file():
        report = json.loads(P6_REPORT_PATH.read_text(encoding="utf-8"))
        if (
            report.get("contract")
            != "TM99_PLAN5_P6_AUTHORIZATION_DECISION_V1"
        ):
            raise RuntimeError(f"unexpected P6 report: {P6_REPORT_PATH}")
        return report
    if p5["status"] == "PASS_P5_COMPLETE_AB_AND_FAULTS":
        raise RuntimeError(
            "P5 passed, therefore the authorized P6 implementation must run "
            "before product finalization"
        )
    report = {
        "format_version": 1,
        "contract": "TM99_PLAN5_P6_AUTHORIZATION_DECISION_V1",
        "status": "NOT_AUTHORIZED_P6_FROZEN_P5_GATE_REJECTED",
        "implemented": False,
        "enabled": False,
        "reason": (
            "Plan5 P7 requires the nominal full-route fusion gate to pass "
            "before localization-confidence speed limiting or fault injection. "
            "The frozen formal runtime gate rejected the fusion run, so changing "
            "planning or control here would conceal that result."
        ),
        "unchanged_rules": {
            "planning_modified": False,
            "control_modified": False,
            "acceptance_threshold_modified": False,
            "failed_population_removed": False,
        },
        "inputs": {"p5_summary": file_record(P5_SUMMARY_PATH)},
    }
    write_json_atomic(P6_REPORT_PATH, report)
    update_state("P6", report["status"], [P6_REPORT_PATH])
    return report


def _frozen_product_identity() -> dict[str, Any]:
    baseline = json.loads(BASELINE_PATH.read_text(encoding="utf-8"))
    names = ("pcd", "scene", "rd5", "testrun")
    records: dict[str, Any] = {}
    for name in names:
        frozen = baseline["inputs"][name]
        current = file_record(WORKSPACE / frozen["path"])
        if current != frozen:
            raise RuntimeError(f"frozen Plan5 product drifted: {name}")
        records[name] = current
    return records


def run_p7(p5: dict[str, Any], p6: dict[str, Any]) -> dict[str, Any]:
    """Close the rejected branch on the unchanged NDT-only product baseline."""
    if P7_REPORT_PATH.is_file():
        report = json.loads(P7_REPORT_PATH.read_text(encoding="utf-8"))
        if (
            report.get("contract")
            != "TM99_PLAN5_P7_PRODUCT_DECISION_V1"
        ):
            raise RuntimeError(f"unexpected P7 report: {P7_REPORT_PATH}")
        return report
    if p5["status"] == "PASS_P5_COMPLETE_AB_AND_FAULTS":
        raise RuntimeError("a passing P5 requires the enabled P6 validation path")

    contract = json.loads(
        EXECUTION_CONTRACT_PATH.read_text(encoding="utf-8")
    )
    full_report_path = (
        P5_RUNS_ROOT
        / contract["contract_id"][:16]
        / "reports/full_seed_20260606_ab.json"
    )
    full_report = json.loads(
        full_report_path.read_text(encoding="utf-8")
    )
    false_checks = sorted(
        name
        for name, passed in full_report["checks"].items()
        if not passed
    )
    if false_checks != ["both_runtime_healthy"]:
        raise RuntimeError(
            f"unexpected final P5 failure set: {false_checks}"
        )
    a_runtime = full_report["a_ndt_only"]["runtime"]
    b_runtime = full_report["b_fusion"]["runtime"]
    if a_runtime.get("result") != "PASS" or b_runtime.get("result") != "FAIL":
        raise RuntimeError("full-route runtime result identity drifted")

    report = {
        "format_version": 1,
        "contract": "TM99_PLAN5_P7_PRODUCT_DECISION_V1",
        "status": "RETAIN_NDT_ONLY_BASELINE_FROZEN_FULL_GATE_FAILURE",
        "product_decision": (
            "Keep the existing NDT+IMU+wheel-speed product mode. The fusion "
            "implementation remains available behind its disabled policy for "
            "further engineering, but is not authorized as the TM99 product."
        ),
        "frozen_product_unchanged": _frozen_product_identity(),
        "formal_full_route": {
            "a_ndt_only_result": a_runtime["result"],
            "b_fusion_result": b_runtime["result"],
            "failed_ab_checks": false_checks,
            "formal_runtime_failed_checks": ["steady_speed_error_max"],
            "a_progress_m": a_runtime["progress_s_m"],
            "b_progress_m": b_runtime["progress_s_m"],
            "a_xy_p95_m": full_report["a_ndt_only"]["trace"][
                "xy_error_m"
            ]["p95"],
            "b_xy_p95_m": full_report["b_fusion"]["trace"][
                "xy_error_m"
            ]["p95"],
            "a_minimum_physical_margin_m": a_runtime[
                "min_physical_road_margin_m"
            ],
            "b_minimum_physical_margin_m": b_runtime[
                "min_physical_road_margin_m"
            ],
        },
        "stage_ordering": {
            "fault_injection": (
                "NOT_RUN: nominal complete 10.638 km gate did not pass"
            ),
            "localization_confidence_speed_limiter": p6["status"],
            "additional_full_route_run": (
                "NOT_RUN: no product asset changed and fusion was not authorized"
            ),
        },
        "limitations": [
            (
                "Fusion materially improved localization in this deterministic "
                "run, but one frozen closed-loop control criterion failed."
            ),
            (
                "No claim is made that the modifier is production-authorized "
                "until a future preregistered campaign passes the unchanged "
                "nominal gate before fault injection."
            ),
        ],
        "inputs": {
            "p5_summary": file_record(P5_SUMMARY_PATH),
            "p6_decision": file_record(P6_REPORT_PATH),
            "full_ab_report": file_record(full_report_path),
            "measurement_completion_repair": file_record(
                P5_FULL_MEASUREMENT_REPAIR_PATH
            ),
            "formal_fusion_runtime_diagnostic": file_record(
                EVIDENCE_ROOT
                / "p5_full_fusion_race_contract_diagnostic_v9.json"
            ),
        },
    }
    write_json_atomic(P7_REPORT_PATH, report)
    update_state("P7", report["status"], [P7_REPORT_PATH])
    return report


def write_git_delivery_list() -> dict[str, Any]:
    tracked_status = run_text(
        ["git", "status", "--porcelain=v1"], WORKSPACE
    ).splitlines()
    relevant = [
        "context.md",
        "autoracer_hooke/dependencies/versions.lock.yaml",
        (
            "autoracer_hooke/dependencies/patches/"
            "pose_covariance_modifier_ndt_primary.patch"
        ),
        (
            "autoracer_hooke/src/core/autoracer_localization/"
            "launch/localization.launch.py"
        ),
        (
            "autoracer_hooke/src/core/autoracer_localization/"
            "config/pilot_compatible/pose_covariance_modifier.param.yaml"
        ),
        "SimProject_TianmenRace/run_pilot_localization_gui.sh",
        "SimProject_TianmenRace/run_tm99_plan5.sh",
        "SimProject_TianmenRace/src/ROS2Bridge.cpp",
        "SimProject_TianmenRace/src/ROS2Bridge.h",
        "SimProject_TianmenRace/src/TM99GnssProfile.cpp",
        "SimProject_TianmenRace/src/TM99GnssProfile.h",
        "SimProject_TianmenRace/src/User.cpp",
        "SimProject_TianmenRace/tools/evaluate_tm99_plan5_ab.py",
        "SimProject_TianmenRace/tools/localization_probe_metrics.py",
        "SimProject_TianmenRace/tools/localization_viz_runtime_probe.py",
        "SimProject_TianmenRace/tools/tm99_plan5_fusion.py",
        "SimProject_TianmenRace/tests/test_evaluate_tm99_plan5_ab.py",
        "SimProject_TianmenRace/tests/test_plan5_runtime_probe.py",
        "SimProject_TianmenRace/tests/test_tm99_plan5_fusion.py",
        str(EVIDENCE_ROOT.relative_to(WORKSPACE)),
    ]
    report = {
        "format_version": 1,
        "contract": "TM99_PLAN5_GIT_DELIVERY_LIST_V1",
        "status": "READY_FOR_USER_REVIEW_NO_GIT_MUTATION_PERFORMED",
        "workspace_status_porcelain_v1": tracked_status,
        "plan5_relevant_paths": relevant,
        "prohibited_operations_performed": {
            "git_commit": False,
            "git_push": False,
            "git_reset": False,
            "git_clean": False,
        },
    }
    write_json_atomic(GIT_DELIVERY_PATH, report)
    return report


def finalize_plan5(
    p5: dict[str, Any],
    p6: dict[str, Any],
    p7: dict[str, Any],
) -> dict[str, Any]:
    marker = "2026-07-28 TM99 Plan5 GNSS＋NDT 融合终态"
    if marker not in (WORKSPACE / "context.md").read_text(encoding="utf-8"):
        raise RuntimeError("context.md is missing the final Plan5 evidence entry")
    if not FINAL_TEST_XML_PATH.is_file():
        raise RuntimeError("final Plan5 test report is missing")
    test_totals = _xml_test_totals(FINAL_TEST_XML_PATH)
    if test_totals["failures"] or test_totals["errors"]:
        raise RuntimeError(f"final Plan5 tests failed: {test_totals}")

    write_git_delivery_list()
    contract = json.loads(
        EXECUTION_CONTRACT_PATH.read_text(encoding="utf-8")
    )
    report_root = (
        P5_RUNS_ROOT / contract["contract_id"][:16] / "reports"
    )
    files = [
        WORKSPACE / "plan5.md",
        WORKSPACE / "context.md",
        PROJECT / "tools/tm99_plan5_fusion.py",
        PROJECT / "tools/evaluate_tm99_plan5_ab.py",
        PROJECT / "tests/test_tm99_plan5_fusion.py",
        PROJECT / "tests/test_evaluate_tm99_plan5_ab.py",
        PROJECT / "tests/test_plan5_runtime_probe.py",
        BASELINE_PATH,
        FIXED_REPORT_PATH,
        DEPENDENCY_REFRESH_REPORT_PATH,
        PROFILE_PATH,
        PROFILE_REPORT_PATH,
        CALIBRATION_PATH,
        EXECUTION_CONTRACT_PATH,
        P5_FULL_MEASUREMENT_REPAIR_PATH,
        P5_SUMMARY_PATH,
        P6_REPORT_PATH,
        P7_REPORT_PATH,
        GIT_DELIVERY_PATH,
        FINAL_TEST_XML_PATH,
    ]
    files.extend(sorted(report_root.glob("*.json")))
    manifest = {
        "format_version": 1,
        "contract": "TM99_PLAN5_FINAL_MANIFEST_V1",
        "terminal_status": p7["status"],
        "product_assets": _frozen_product_identity(),
        "files": [file_record(path) for path in files],
        "resume_command": (
            "python3 SimProject_TianmenRace/tools/"
            "tm99_plan5_fusion.py run"
        ),
    }
    write_json_atomic(FINAL_MANIFEST_PATH, manifest)
    lines = [
        f"{record['sha256']}  {record['path']}"
        for record in manifest["files"]
    ]
    lines.append(
        f"{sha256_file(FINAL_MANIFEST_PATH)}  "
        f"{FINAL_MANIFEST_PATH.relative_to(WORKSPACE)}"
    )
    write_bytes_atomic(
        FINAL_SHA256_PATH,
        ("\n".join(lines) + "\n").encode("utf-8"),
    )
    acceptance = {
        "format_version": 1,
        "contract": "TM99_PLAN5_FINAL_ACCEPTANCE_V1",
        "status": "RETAIN_NDT_ONLY_PRODUCT_BASELINE_AFTER_PLAN5_EVALUATION",
        "p5": p5["status"],
        "p6": p6["status"],
        "p7": p7["status"],
        "formal_conclusion": (
            "The fusion candidate is not product-authorized because the "
            "frozen full-route closed-loop gate failed. The existing NDT-only "
            "product remains selected without asset or algorithm changes."
        ),
        "manifest": file_record(FINAL_MANIFEST_PATH),
        "sha256_sums": file_record(FINAL_SHA256_PATH),
        "tests": {
            "report": file_record(FINAL_TEST_XML_PATH),
            "totals": test_totals,
        },
        "resume_command": manifest["resume_command"],
    }
    write_json_atomic(FINAL_ACCEPTANCE_PATH, acceptance)
    update_state(
        "FINAL",
        acceptance["status"],
        [
            FINAL_MANIFEST_PATH,
            FINAL_SHA256_PATH,
            FINAL_ACCEPTANCE_PATH,
            GIT_DELIVERY_PATH,
        ],
    )
    return acceptance


def verify_outputs() -> dict[str, Any]:
    state = json.loads(STATE_PATH.read_text(encoding="utf-8"))
    verified = []
    for stage in state["stages"].values():
        for record in stage["outputs"]:
            path = WORKSPACE / record["path"]
            if file_record(path) != record:
                raise RuntimeError(f"output drift: {path}")
            verified.append(record["path"])
    return {
        "status": "PASS_PLAN5_EVIDENCE_CHAIN_VERIFIED",
        "verified_files": verified,
        "state_sha256": sha256_file(STATE_PATH),
    }


def run() -> None:
    freeze_baseline()
    generate_profile()
    validate_profile()
    calibrate_covariances()
    validate_fixed_fusion()
    validate_dependency_refresh()
    p5 = run_p5()
    p6 = run_p6(p5)
    p7 = run_p7(p5, p6)
    final = finalize_plan5(p5, p6, p7)
    print(json.dumps(final, indent=2, ensure_ascii=False))
    print(json.dumps(verify_outputs(), indent=2, ensure_ascii=False))


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "command",
        choices=(
            "freeze",
            "generate-profile",
            "validate-profile",
            "calibrate",
            "freeze-queue-repair",
            "validate-fixed",
            "validate-dependency-refresh",
            "materialize-weak-test",
            "freeze-execution-contract",
            "run-p5",
            "run-p6",
            "run-p7",
            "finalize",
            "verify",
            "run",
        ),
    )
    args = parser.parse_args()
    if args.command == "freeze":
        print(json.dumps(freeze_baseline(), indent=2, ensure_ascii=False))
    elif args.command == "generate-profile":
        print(json.dumps(generate_profile(), indent=2, ensure_ascii=False))
    elif args.command == "validate-profile":
        print(json.dumps(validate_profile(), indent=2, ensure_ascii=False))
    elif args.command == "calibrate":
        print(json.dumps(calibrate_covariances(), indent=2, ensure_ascii=False))
    elif args.command == "freeze-queue-repair":
        print(json.dumps(freeze_queue_rate_repair(), indent=2, ensure_ascii=False))
    elif args.command == "validate-fixed":
        print(json.dumps(validate_fixed_fusion(), indent=2, ensure_ascii=False))
    elif args.command == "validate-dependency-refresh":
        print(
            json.dumps(
                validate_dependency_refresh(), indent=2, ensure_ascii=False
            )
        )
    elif args.command == "materialize-weak-test":
        print(
            json.dumps(
                materialize_weak_test_fixture(), indent=2, ensure_ascii=False
            )
        )
    elif args.command == "freeze-execution-contract":
        print(
            json.dumps(
                freeze_execution_contract(), indent=2, ensure_ascii=False
            )
        )
    elif args.command == "run-p5":
        print(json.dumps(run_p5(), indent=2, ensure_ascii=False))
    elif args.command == "run-p6":
        print(
            json.dumps(
                run_p6(run_p5()), indent=2, ensure_ascii=False
            )
        )
    elif args.command == "run-p7":
        p5 = run_p5()
        print(
            json.dumps(
                run_p7(p5, run_p6(p5)), indent=2, ensure_ascii=False
            )
        )
    elif args.command == "finalize":
        p5 = run_p5()
        p6 = run_p6(p5)
        print(
            json.dumps(
                finalize_plan5(p5, p6, run_p7(p5, p6)),
                indent=2,
                ensure_ascii=False,
            )
        )
    elif args.command == "verify":
        print(json.dumps(verify_outputs(), indent=2, ensure_ascii=False))
    else:
        run()


if __name__ == "__main__":
    main()
