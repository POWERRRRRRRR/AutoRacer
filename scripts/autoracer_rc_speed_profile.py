"""Materialize one approved RC dynamics profile for a fixed-route session."""

from __future__ import annotations

if __name__ == "__main__":
    raise SystemExit("请在 ./AutoRacer 中选择已发布的性能配置")

import csv
from copy import deepcopy
from dataclasses import dataclass, replace
import hashlib
from io import StringIO
import json
import math
import os
from pathlib import Path
import re
import shutil
import sys
import tempfile
from typing import Sequence

import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT), str(ROOT / "src/core/autoracer_planning")]
from autoracer.common import parse
from autoracer.routes import check_published_limit, published_policy, requested_speed
from autoracer_planning.measured_dynamics import MeasuredDynamics


COURSE_COLUMNS = (
    "s",
    "x",
    "y",
    "z",
    "yaw",
    "curvature",
    "left_offset",
    "right_offset",
    "target_velocity",
    "target_acceleration",
)
IMMUTABLE_COURSE_COLUMNS = COURSE_COLUMNS[:8]
SIGNED_16_MILLI_MAX_MPS = 32.767
EXPECTED_FIRMWARE_BASELINE = "d31c6046234caa785f5ed5aa391b7fe0b16fb9c9"
EXPECTED_FIRMWARE_REPOSITORY = "https://github.com/XM-LEES/RCCar-Firmware.git"
EXPECTED_FIRMWARE_BRANCH = "feature/symmetric-speed-control"


@dataclass(frozen=True)
class RuntimeSpeedPolicy:
    profile_id: str
    display_name: str
    surface: str
    firmware_repository: str
    firmware_branch: str
    firmware_commit: str
    firmware_minimum_speed_mps: float
    firmware_maximum_forward_speed_mps: float
    firmware_maximum_reverse_speed_mps: float
    firmware_longitudinal_command_envelope_mps2: float
    firmware_steering_target_slew_radps: float
    firmware_protocol_steering_full_scale_rad: float
    wheel_base_m: float
    max_steering_tire_angle_rad: float
    demonstrated_speed_mps: float
    demonstrated_longitudinal_accel_mps2: float
    demonstrated_braking_decel_mps2: float
    demonstrated_lateral_accel_mps2: float
    dynamic_positive_left_equivalent_steering_rad: float
    dynamic_negative_right_equivalent_steering_rad: float
    dynamic_steering_method: str
    maximum_speed_mps: float
    departure_speed_mps: float
    max_lateral_accel_mps2: float
    max_course_yaw_rate_radps: float
    max_accel_mps2: float
    max_decel_mps2: float
    command_latency_sec: float
    stopping_margin_m: float
    obstacle_stop_reserve_m: float
    controller_mpc_acceleration_limit_mps2: float
    controller_steering_input_delay_sec: float
    controller_steering_time_constant_sec: float
    controller_maximum_steering_rate_radps: float
    controller_longitudinal_max_accel_mps2: float
    controller_longitudinal_min_accel_mps2: float
    controller_longitudinal_max_jerk_mps3: float
    controller_longitudinal_min_jerk_mps3: float
    controller_maximum_acceleration_command_rate_mps3: float
    controller_longitudinal_delay_compensation_sec: float
    gate_maximum_steering_rate_radps: float
    gate_maximum_longitudinal_accel_mps2: float
    gate_maximum_longitudinal_jerk_mps3: float
    gate_maximum_lateral_accel_mps2: float
    gate_maximum_lateral_jerk_mps3: float
    gate_maximum_lateral_jerk_for_steering_rate_mps3: float
    evidence_firmware_commit: str
    evidence_firmware_identity_basis: str
    evidence_episode_ids: tuple[str, ...]


def sha256_file(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def _mapping(parent: dict, key: str, context: str) -> dict:
    value = parent.get(key)
    if not isinstance(value, dict):
        raise ValueError(f"{context}.{key} must be a mapping")
    return value


def _finite_number(context: str, values: dict, key: str) -> float:
    raw = values.get(key)
    if isinstance(raw, bool):
        raise ValueError(f"{context}.{key} must be numeric")
    try:
        value = float(raw)
    except (TypeError, ValueError) as error:
        raise ValueError(f"{context}.{key} must be numeric") from error
    if not math.isfinite(value):
        raise ValueError(f"{context}.{key} must be finite")
    return value


def _text(context: str, values: dict, key: str) -> str:
    value = values.get(key)
    if not isinstance(value, str) or not value.strip():
        raise ValueError(f"{context}.{key} must be non-empty text")
    if "\t" in value or "\n" in value or "\r" in value:
        raise ValueError(f"{context}.{key} contains a control character")
    return value.strip()


def load_speed_policy(
    config_path: Path, profile_id: str | None = None
) -> RuntimeSpeedPolicy:
    document = yaml.safe_load(config_path.read_text(encoding="utf-8"))
    if not isinstance(document, dict) or document.get("schema_version") != 4:
        raise ValueError("driving profile schema_version must be 4")
    active_profile_id = document.get("active_profile_id")
    if not isinstance(active_profile_id, str) or not re.fullmatch(
        r"[a-z0-9][a-z0-9_-]*", active_profile_id
    ):
        raise ValueError("active_profile_id is invalid")
    if profile_id is not None and profile_id != active_profile_id:
        raise ValueError(
            "formal runtime accepts only active_profile_id from driving_profiles.yaml"
        )
    profile_id = active_profile_id
    profiles = document.get("profiles")
    if not isinstance(profiles, dict):
        raise ValueError("driving profile document must contain a profiles mapping")
    profile = profiles.get(profile_id)
    if not isinstance(profile, dict) or profile.get("approved") is not True:
        raise ValueError(f"profile {profile_id!r} is missing or not approved")
    if not re.fullmatch(r"[a-z0-9][a-z0-9_-]*", profile_id):
        raise ValueError(f"profile ID is invalid: {profile_id!r}")
    firmware = _mapping(document, "firmware_contract", "document")
    calibration = _mapping(document, "vehicle_calibration", "document")
    evidence = _mapping(profile, "evidence", f"profile {profile_id}")
    dynamic_steering = _mapping(
        evidence, "dynamic_steering_evidence", f"profile {profile_id}.evidence"
    )
    if _text(
        f"profile {profile_id}.evidence.dynamic_steering_evidence",
        dynamic_steering,
        "permitted_use",
    ) != "diagnostic evidence only":
        raise ValueError(
            "dynamic steering evidence must be diagnostic-only and isolated from "
            "runtime limits and the steering command scale"
        )
    operating = _mapping(profile, "operating", f"profile {profile_id}")
    if "curvature_speed_caps" in operating:
        raise ValueError(
            "course-specific curvature speed caps are not allowed; runtime speed "
            "must derive only from the approved vehicle performance envelope"
        )
    controller = _mapping(profile, "controller", f"profile {profile_id}")
    gate = _mapping(profile, "command_gate", f"profile {profile_id}")
    episode_ids = evidence.get("episode_ids")
    if not isinstance(episode_ids, list) or not episode_ids or not all(
        isinstance(value, str) and re.fullmatch(r"[A-Za-z0-9+_.-]+", value)
        for value in episode_ids
    ):
        raise ValueError(
            f"profile {profile_id}.evidence.episode_ids must contain safe non-empty IDs"
        )

    policy = RuntimeSpeedPolicy(
        profile_id=profile_id,
        display_name=_text(f"profile {profile_id}", profile, "display_name"),
        surface=_text(f"profile {profile_id}", profile, "surface"),
        firmware_repository=_text("firmware_contract", firmware, "repository"),
        firmware_branch=_text("firmware_contract", firmware, "branch"),
        firmware_commit=_text("firmware_contract", firmware, "commit"),
        firmware_minimum_speed_mps=_finite_number(
            "firmware_contract", firmware, "minimum_nonzero_speed_mps"
        ),
        firmware_maximum_forward_speed_mps=_finite_number(
            "firmware_contract", firmware, "maximum_forward_speed_mps"
        ),
        firmware_maximum_reverse_speed_mps=_finite_number(
            "firmware_contract", firmware, "maximum_reverse_speed_mps"
        ),
        firmware_longitudinal_command_envelope_mps2=_finite_number(
            "firmware_contract", firmware, "longitudinal_command_envelope_mps2"
        ),
        firmware_steering_target_slew_radps=_finite_number(
            "firmware_contract", firmware, "steering_target_slew_radps"
        ),
        firmware_protocol_steering_full_scale_rad=_finite_number(
            "firmware_contract", firmware, "protocol_steering_full_scale_rad"
        ),
        wheel_base_m=_finite_number(
            "vehicle_calibration", calibration, "wheel_base_m"
        ),
        max_steering_tire_angle_rad=_finite_number(
            "vehicle_calibration", calibration, "max_steering_tire_angle_rad"
        ),
        demonstrated_speed_mps=_finite_number(
            f"profile {profile_id}.evidence", evidence, "demonstrated_speed_mps"
        ),
        demonstrated_longitudinal_accel_mps2=_finite_number(
            f"profile {profile_id}.evidence",
            evidence,
            "demonstrated_longitudinal_accel_mps2",
        ),
        demonstrated_braking_decel_mps2=_finite_number(
            f"profile {profile_id}.evidence",
            evidence,
            "demonstrated_braking_decel_mps2",
        ),
        demonstrated_lateral_accel_mps2=_finite_number(
            f"profile {profile_id}.evidence",
            evidence,
            "demonstrated_lateral_accel_mps2",
        ),
        dynamic_positive_left_equivalent_steering_rad=_finite_number(
            f"profile {profile_id}.evidence.dynamic_steering_evidence",
            dynamic_steering,
            "positive_left_equivalent_steering_rad",
        ),
        dynamic_negative_right_equivalent_steering_rad=_finite_number(
            f"profile {profile_id}.evidence.dynamic_steering_evidence",
            dynamic_steering,
            "negative_right_equivalent_steering_rad",
        ),
        dynamic_steering_method=_text(
            f"profile {profile_id}.evidence.dynamic_steering_evidence",
            dynamic_steering,
            "method",
        ),
        maximum_speed_mps=_finite_number(
            f"profile {profile_id}.operating", operating, "maximum_speed_mps"
        ),
        departure_speed_mps=_finite_number(
            f"profile {profile_id}.operating", operating, "departure_speed_mps"
        ),
        max_lateral_accel_mps2=_finite_number(
            f"profile {profile_id}.operating", operating, "max_lateral_accel_mps2"
        ),
        max_course_yaw_rate_radps=_finite_number(
            f"profile {profile_id}.operating", operating, "max_course_yaw_rate_radps"
        ),
        max_accel_mps2=_finite_number(
            f"profile {profile_id}.operating", operating, "max_accel_mps2"
        ),
        max_decel_mps2=_finite_number(
            f"profile {profile_id}.operating", operating, "max_decel_mps2"
        ),
        command_latency_sec=_finite_number(
            f"profile {profile_id}.operating", operating, "command_latency_sec"
        ),
        stopping_margin_m=_finite_number(
            f"profile {profile_id}.operating", operating, "stopping_margin_m"
        ),
        obstacle_stop_reserve_m=_finite_number(
            f"profile {profile_id}.operating", operating, "obstacle_stop_reserve_m"
        ),
        controller_mpc_acceleration_limit_mps2=_finite_number(
            f"profile {profile_id}.controller",
            controller,
            "mpc_acceleration_limit_mps2",
        ),
        controller_steering_input_delay_sec=_finite_number(
            f"profile {profile_id}.controller",
            controller,
            "steering_input_delay_sec",
        ),
        controller_steering_time_constant_sec=_finite_number(
            f"profile {profile_id}.controller",
            controller,
            "steering_time_constant_sec",
        ),
        controller_maximum_steering_rate_radps=_finite_number(
            f"profile {profile_id}.controller",
            controller,
            "maximum_steering_rate_radps",
        ),
        controller_longitudinal_max_accel_mps2=_finite_number(
            f"profile {profile_id}.controller",
            controller,
            "longitudinal_max_accel_mps2",
        ),
        controller_longitudinal_min_accel_mps2=_finite_number(
            f"profile {profile_id}.controller",
            controller,
            "longitudinal_min_accel_mps2",
        ),
        controller_longitudinal_max_jerk_mps3=_finite_number(
            f"profile {profile_id}.controller",
            controller,
            "longitudinal_max_jerk_mps3",
        ),
        controller_longitudinal_min_jerk_mps3=_finite_number(
            f"profile {profile_id}.controller",
            controller,
            "longitudinal_min_jerk_mps3",
        ),
        controller_maximum_acceleration_command_rate_mps3=_finite_number(
            f"profile {profile_id}.controller",
            controller,
            "maximum_acceleration_command_rate_mps3",
        ),
        controller_longitudinal_delay_compensation_sec=_finite_number(
            f"profile {profile_id}.controller",
            controller,
            "longitudinal_delay_compensation_sec",
        ),
        gate_maximum_steering_rate_radps=_finite_number(
            f"profile {profile_id}.command_gate",
            gate,
            "maximum_steering_rate_radps",
        ),
        gate_maximum_longitudinal_accel_mps2=_finite_number(
            f"profile {profile_id}.command_gate",
            gate,
            "maximum_longitudinal_accel_mps2",
        ),
        gate_maximum_longitudinal_jerk_mps3=_finite_number(
            f"profile {profile_id}.command_gate",
            gate,
            "maximum_longitudinal_jerk_mps3",
        ),
        gate_maximum_lateral_accel_mps2=_finite_number(
            f"profile {profile_id}.command_gate",
            gate,
            "maximum_lateral_accel_mps2",
        ),
        gate_maximum_lateral_jerk_mps3=_finite_number(
            f"profile {profile_id}.command_gate",
            gate,
            "maximum_lateral_jerk_mps3",
        ),
        gate_maximum_lateral_jerk_for_steering_rate_mps3=_finite_number(
            f"profile {profile_id}.command_gate",
            gate,
            "maximum_lateral_jerk_for_steering_rate_mps3",
        ),
        evidence_firmware_commit=_text(
            f"profile {profile_id}.evidence", evidence, "firmware_commit"
        ),
        evidence_firmware_identity_basis=_text(
            f"profile {profile_id}.evidence",
            evidence,
            "firmware_identity_basis",
        ),
        evidence_episode_ids=tuple(episode_ids),
    )
    positive_values = (
        policy.firmware_minimum_speed_mps,
        policy.firmware_maximum_forward_speed_mps,
        policy.firmware_maximum_reverse_speed_mps,
        policy.firmware_longitudinal_command_envelope_mps2,
        policy.firmware_steering_target_slew_radps,
        policy.firmware_protocol_steering_full_scale_rad,
        policy.wheel_base_m,
        policy.max_steering_tire_angle_rad,
        policy.demonstrated_speed_mps,
        policy.demonstrated_longitudinal_accel_mps2,
        policy.demonstrated_braking_decel_mps2,
        policy.demonstrated_lateral_accel_mps2,
        policy.dynamic_positive_left_equivalent_steering_rad,
        policy.dynamic_negative_right_equivalent_steering_rad,
        policy.maximum_speed_mps,
        policy.departure_speed_mps,
        policy.max_lateral_accel_mps2,
        policy.max_accel_mps2,
        policy.controller_mpc_acceleration_limit_mps2,
        policy.controller_steering_time_constant_sec,
        policy.controller_maximum_steering_rate_radps,
        policy.controller_longitudinal_max_accel_mps2,
        policy.controller_longitudinal_max_jerk_mps3,
        policy.controller_maximum_acceleration_command_rate_mps3,
        policy.gate_maximum_steering_rate_radps,
        policy.gate_maximum_longitudinal_accel_mps2,
        policy.gate_maximum_longitudinal_jerk_mps3,
        policy.gate_maximum_lateral_accel_mps2,
        policy.gate_maximum_lateral_jerk_mps3,
        policy.gate_maximum_lateral_jerk_for_steering_rate_mps3,
    )
    if any(value <= 0.0 for value in positive_values):
        raise ValueError("all non-optional dynamics magnitudes must be positive")
    if (
        policy.firmware_repository != EXPECTED_FIRMWARE_REPOSITORY
        or policy.firmware_branch != EXPECTED_FIRMWARE_BRANCH
        or policy.firmware_commit != EXPECTED_FIRMWARE_BASELINE
        or not re.fullmatch(r"[0-9a-f]{40}", policy.firmware_commit)
    ):
        raise ValueError(
            "firmware_contract.commit does not match the locked RC baseline"
        )
    # Existing human-approved physical measurements retain their original SHA.
    # They are historical evidence, not validation of the new ESC PID controller.
    if policy.evidence_firmware_commit not in (
        policy.firmware_commit, "b4ee2191b6722500a94b4a65ce5e85bbfc94b607"
    ):
        raise ValueError("profile evidence firmware does not match firmware contract")
    tolerance = 1.0e-9
    if not math.isclose(
        policy.max_steering_tire_angle_rad,
        policy.firmware_protocol_steering_full_scale_rad,
        rel_tol=0.0,
        abs_tol=tolerance,
    ):
        raise ValueError(
            "nominal tire-angle limit must equal the locked firmware steering scale"
        )
    if (
        policy.max_course_yaw_rate_radps < 0.0
        or policy.max_decel_mps2 >= 0.0
        or policy.controller_longitudinal_min_accel_mps2 >= 0.0
        or policy.controller_longitudinal_min_jerk_mps3 >= 0.0
        or policy.command_latency_sec < 0.0
        or policy.stopping_margin_m < 0.0
        or policy.obstacle_stop_reserve_m < 0.0
        or policy.controller_steering_input_delay_sec < 0.0
        or policy.controller_longitudinal_delay_compensation_sec < 0.0
    ):
        raise ValueError("signed or non-negative dynamics fields are invalid")
    if not (
        policy.firmware_minimum_speed_mps
        <= policy.maximum_speed_mps
        <= min(
            policy.demonstrated_speed_mps,
            policy.firmware_maximum_forward_speed_mps,
            SIGNED_16_MILLI_MAX_MPS,
        )
        + tolerance
    ):
        raise ValueError("operating speed is outside demonstrated/firmware bounds")
    if not (
        policy.firmware_minimum_speed_mps
        <= policy.departure_speed_mps
        <= policy.maximum_speed_mps
    ):
        raise ValueError(
            "departure speed must be within firmware minimum and operating maximum"
        )
    if policy.max_lateral_accel_mps2 > policy.demonstrated_lateral_accel_mps2:
        raise ValueError("operating lateral acceleration exceeds demonstrated capability")
    if policy.max_accel_mps2 > policy.demonstrated_longitudinal_accel_mps2:
        raise ValueError("operating acceleration exceeds demonstrated capability")
    if abs(policy.max_decel_mps2) > policy.demonstrated_braking_decel_mps2:
        raise ValueError("operating deceleration exceeds demonstrated capability")
    if not (
        policy.controller_longitudinal_max_accel_mps2 + tolerance
        >= policy.max_accel_mps2
        and abs(policy.controller_longitudinal_min_accel_mps2) + tolerance
        >= abs(policy.max_decel_mps2)
        and policy.controller_mpc_acceleration_limit_mps2 + tolerance
        >= max(policy.max_accel_mps2, abs(policy.max_decel_mps2))
    ):
        raise ValueError("Controller would be tighter than the Planning envelope")
    if (
        policy.controller_longitudinal_max_accel_mps2
        > policy.demonstrated_longitudinal_accel_mps2 + tolerance
        or abs(policy.controller_longitudinal_min_accel_mps2)
        > policy.demonstrated_braking_decel_mps2 + tolerance
        or policy.controller_mpc_acceleration_limit_mps2
        > policy.demonstrated_longitudinal_accel_mps2 + tolerance
    ):
        raise ValueError("Controller envelope exceeds demonstrated capability")
    if not (
        policy.gate_maximum_longitudinal_accel_mps2 + tolerance
        >= max(
            policy.controller_mpc_acceleration_limit_mps2,
            policy.controller_longitudinal_max_accel_mps2,
            abs(policy.controller_longitudinal_min_accel_mps2),
        )
        and policy.gate_maximum_longitudinal_accel_mps2
        <= min(
            policy.demonstrated_longitudinal_accel_mps2,
            policy.firmware_longitudinal_command_envelope_mps2,
        )
        + tolerance
        and policy.gate_maximum_lateral_accel_mps2 + tolerance
        >= policy.max_lateral_accel_mps2
        and policy.gate_maximum_lateral_accel_mps2
        <= policy.demonstrated_lateral_accel_mps2 + tolerance
    ):
        raise ValueError("command gate is tighter than Planning or above evidence/hardware")
    if policy.gate_maximum_longitudinal_jerk_mps3 + tolerance < max(
        policy.controller_longitudinal_max_jerk_mps3,
        abs(policy.controller_longitudinal_min_jerk_mps3),
    ):
        raise ValueError("command gate jerk is tighter than the Controller envelope")
    if not (
        policy.controller_maximum_steering_rate_radps
        <= policy.gate_maximum_steering_rate_radps + tolerance
        and policy.gate_maximum_steering_rate_radps
        <= policy.firmware_steering_target_slew_radps + tolerance
    ):
        raise ValueError("steering-rate hierarchy Controller <= Gate <= firmware failed")
    return policy


def _load_published_course(
    source_course_dir: Path,
) -> tuple[dict, list[dict[str, str]], list[dict[str, float]]]:
    manifest_path = source_course_dir / "manifest.json"
    course_path = source_course_dir / "course.csv"
    manifest = parse(manifest_path.read_bytes())
    if manifest.get("schema_version") != 2:
        raise ValueError("source course manifest schema_version must be 2")
    if manifest.get("publication_status") != "PUBLISHED":
        raise ValueError("source course must be a published asset")
    validation = manifest.get("validation")
    if not isinstance(validation, dict) or validation.get("status") != "PASS":
        raise ValueError("source course validation status must be PASS")
    if validation.get("runtime_contract") != "fixed_route_v1":
        raise ValueError("source course must use the fixed_route_v1 contract")
    assets = manifest.get("assets")
    course_contract = assets.get("course.csv") if isinstance(assets, dict) else None
    if not isinstance(course_contract, dict):
        raise ValueError("source manifest has no course.csv contract")
    expected_hash = course_contract.get("sha256")
    actual_hash = sha256_file(course_path)
    if expected_hash != actual_hash:
        raise ValueError(
            "source course hash mismatch: "
            f"expected {expected_hash!r}, got {actual_hash!r}"
        )

    with course_path.open("r", encoding="utf-8", newline="") as stream:
        reader = csv.DictReader(stream)
        if tuple(reader.fieldnames or ()) != COURSE_COLUMNS:
            raise ValueError("source course columns do not match the fixed-route schema")
        text_rows = list(reader)
    if len(text_rows) < 2:
        raise ValueError("source course must contain at least two rows")
    if int(course_contract.get("rows", -1)) != len(text_rows):
        raise ValueError("source course row count does not match its manifest")

    numeric_rows: list[dict[str, float]] = []
    for line_number, row in enumerate(text_rows, start=2):
        try:
            numeric = {name: float(row[name]) for name in COURSE_COLUMNS}
        except (KeyError, TypeError, ValueError) as error:
            raise ValueError(f"source course row {line_number} is invalid") from error
        if not all(math.isfinite(value) for value in numeric.values()):
            raise ValueError(f"source course row {line_number} is not finite")
        if numeric["left_offset"] <= 0.0 or numeric["right_offset"] <= 0.0:
            raise ValueError(f"source course row {line_number} has invalid offsets")
        numeric_rows.append(numeric)
    if abs(numeric_rows[0]["s"]) > 1.0e-6 or any(
        current["s"] <= previous["s"]
        for previous, current in zip(numeric_rows, numeric_rows[1:])
    ):
        raise ValueError("source course s must start at zero and increase strictly")
    return manifest, text_rows, numeric_rows


def _segment_distances(rows: Sequence[dict[str, float]]) -> list[float]:
    distances = []
    for previous, current in zip(rows, rows[1:]):
        distance = math.hypot(
            current["x"] - previous["x"], current["y"] - previous["y"]
        )
        if not math.isfinite(distance) or distance <= 0.0:
            raise ValueError("source course contains a zero-length XY segment")
        distances.append(distance)
    return distances


def _validate_route_geometry(
    rows: Sequence[dict[str, float]], policy: RuntimeSpeedPolicy
) -> dict[str, float]:
    requirements = [
        (math.atan(policy.wheel_base_m * abs(row["curvature"])), row)
        for row in rows
    ]
    required_steering, limiting_row = max(requirements, key=lambda item: item[0])
    curvature = abs(limiting_row["curvature"])
    radius = math.inf if curvature <= 1.0e-12 else 1.0 / curvature
    available = policy.max_steering_tire_angle_rad
    if required_steering > available + 1.0e-9:
        raise ValueError(
            "route geometry is infeasible before device startup: "
            f"s={limiting_row['s']:.3f} m, radius={radius:.3f} m, "
            f"required_steering={required_steering:.6f} rad "
            f"({math.degrees(required_steering):.2f} deg), "
            f"nominal_max_steering={available:.6f} rad "
            f"({math.degrees(available):.2f} deg)"
        )
    return {
        "maximum_abs_curvature_per_m": curvature,
        "minimum_radius_m": radius,
        "required_maximum_steering_rad": required_steering,
        "nominal_max_steering_rad": available,
        "limiting_s_m": limiting_row["s"],
    }


def _build_velocity_profile(
    rows: Sequence[dict[str, float]],
    policy: RuntimeSpeedPolicy,
    requested_speed_mps: float,
) -> tuple[list[float], list[float]]:
    curve_limits = []
    for row in rows:
        curvature = abs(row["curvature"])
        limit = requested_speed_mps
        if curvature > 1.0e-9:
            limit = min(
                limit, math.sqrt(policy.max_lateral_accel_mps2 / curvature)
            )
            if policy.max_course_yaw_rate_radps > 0.0:
                limit = min(limit, policy.max_course_yaw_rate_radps / curvature)
        curve_limits.append(max(0.0, limit))

    speeds = list(curve_limits)
    speeds[0] = 0.0
    speeds[-1] = 0.0
    distances = _segment_distances(rows)
    deceleration = abs(policy.max_decel_mps2)
    for _ in range(len(rows) + 1):
        previous_speeds = list(speeds)
        for index, distance in enumerate(distances, start=1):
            acceleration_limit = math.sqrt(
                max(
                    0.0,
                    speeds[index - 1] ** 2
                    + 2.0 * policy.max_accel_mps2 * distance,
                )
            )
            speeds[index] = min(speeds[index], acceleration_limit)
        speeds[-1] = 0.0
        for index in range(len(rows) - 2, -1, -1):
            deceleration_limit = math.sqrt(
                max(
                    0.0,
                    speeds[index + 1] ** 2
                    + 2.0 * deceleration * distances[index],
                )
            )
            speeds[index] = min(speeds[index], deceleration_limit)
        speeds[0] = 0.0
        if speeds == previous_speeds:
            return speeds, curve_limits
    raise RuntimeError("longitudinal speed constraints did not converge")


def _accelerations(
    speeds: Sequence[float], distances: Sequence[float]
) -> list[float]:
    accelerations = [0.0] * len(speeds)
    for index, distance in enumerate(distances):
        accelerations[index] = (
            speeds[index + 1] ** 2 - speeds[index] ** 2
        ) / (2.0 * distance)
    return accelerations


def _truncate_toward_zero(value: float, digits: int = 9) -> float:
    scale = 10**digits
    return math.trunc(value * scale) / scale


def _quantize_constrained_speeds(
    speeds: Sequence[float],
    distances: Sequence[float],
    policy: RuntimeSpeedPolicy,
) -> list[float]:
    quantized = [_truncate_toward_zero(speed) for speed in speeds]
    quantized[0] = 0.0
    quantized[-1] = 0.0
    deceleration = abs(policy.max_decel_mps2)
    for _ in range(len(quantized) + 1):
        previous_speeds = list(quantized)
        for index, distance in enumerate(distances, start=1):
            limit = math.sqrt(
                max(
                    0.0,
                    quantized[index - 1] ** 2
                    + 2.0 * policy.max_accel_mps2 * distance,
                )
            )
            quantized[index] = min(
                quantized[index], _truncate_toward_zero(limit)
            )
        quantized[-1] = 0.0
        for index in range(len(quantized) - 2, -1, -1):
            limit = math.sqrt(
                max(
                    0.0,
                    quantized[index + 1] ** 2
                    + 2.0 * deceleration * distances[index],
                )
            )
            quantized[index] = min(
                quantized[index], _truncate_toward_zero(limit)
            )
        quantized[0] = 0.0
        if quantized == previous_speeds:
            return quantized
    raise RuntimeError("quantized longitudinal speed constraints did not converge")


def _is_open_episode_session_output(output_dir: Path) -> bool:
    product_root = Path(__file__).resolve().parents[1]
    episodes_root = product_root / "data/episodes"
    try:
        parts = output_dir.resolve().relative_to(episodes_root).parts
    except ValueError:
        return False
    if len(parts) < 3 or parts[1] != "session":
        return False
    episode = episodes_root / parts[0]
    try:
        manifest = json.loads((episode / "manifests/session_manifest.json").read_text())
        if not isinstance(manifest, dict):
            return False
        product = manifest.get("product")
        return (
            manifest.get("kind") == "fixed_route_episode"
            and manifest.get("episode_id") == episode.name
            and manifest.get("status") == "OPEN"
            and isinstance(product, dict)
            and isinstance(product.get("root"), str)
            and Path(product["root"]).resolve() == product_root
        )
    except (OSError, ValueError, TypeError):
        return False


def _validate_output_path(source_course_dir: Path, output_dir: Path) -> None:
    source = source_course_dir.resolve()
    output = output_dir.resolve()
    temporary_root = Path("/tmp").resolve()
    if output == source or source in output.parents:
        raise ValueError("output must not replace or be nested in the source course")
    if not (
        temporary_root in output.parents
        or _is_open_episode_session_output(output)
    ):
        raise ValueError(
            "runtime speed profiles may only be written below /tmp "
            "or an open fixed-route Episode session"
        )
    if output.exists():
        raise FileExistsError(f"refusing to replace existing output: {output}")


def _course_policy(profile_config, profile_id, capabilities_file, *, speed_limit_mps=None):
    policy = load_speed_policy(profile_config, profile_id)
    capabilities_bytes = capabilities_file.read_bytes() if capabilities_file is not None else None
    evidence = json.loads(capabilities_bytes) if capabilities_bytes is not None else None
    measured = MeasuredDynamics.from_document(evidence) if evidence is not None else None
    if measured is not None and measured.max_speed < policy.departure_speed_mps:
        raise ValueError("measured speed coverage is below the configured departure speed")
    if capabilities_bytes is not None:
        source = _mapping(evidence, "source_episode", "measured dynamics")
        if source.get("firmware_baseline") != policy.firmware_commit:
            raise ValueError("measured dynamics firmware differs from the active firmware contract")
        if source.get("profile_id") != policy.profile_id or source.get("surface") != policy.surface:
            raise ValueError("measured dynamics surface/profile differs from the active profile")
        if not source.get("session_id") or not source.get("raw_sha256_manifest"):
            raise ValueError("measured dynamics lacks Episode/raw-data provenance")
        quality = _mapping(evidence, "quality", "measured dynamics")
        for key, minimum in (("imu_orientation_valid_fraction", 0.99),
                             ("imu_plausible_fraction", 0.99),
                             ("ntrip_rtcm_fresh_fraction", 1.0)):
            if not minimum <= _finite_number("measured dynamics quality", quality, key) <= 1:
                raise ValueError(f"measured dynamics quality failed: {key}")
        policy = _ggv_consumer_policy(policy)
    # A request may tighten the active profile, never enlarge its approved
    # ceiling or make a larger speed appear supported by a measured route.
    selected = policy.maximum_speed_mps if speed_limit_mps is None else speed_limit_mps
    upper = min(policy.maximum_speed_mps, policy.firmware_maximum_forward_speed_mps,
                policy.demonstrated_speed_mps, SIGNED_16_MILLI_MAX_MPS)
    if measured is not None:
        upper = min(upper, measured.max_speed)
    cap = requested_speed({"speed_limit_mps": selected}, upper, policy.departure_speed_mps)
    return replace(policy, maximum_speed_mps=cap), measured, capabilities_bytes


def _validated_targets(numeric_rows, policy, measured):
    """One numerical path for read-only projections and formal generation."""
    geometry = _validate_route_geometry(numeric_rows, policy)
    requested_speed_mps = policy.maximum_speed_mps
    speeds, curve_limits = _build_velocity_profile(
        numeric_rows, policy, requested_speed_mps
    )
    distances = _segment_distances(numeric_rows)
    speeds = _quantize_constrained_speeds(speeds, distances, policy)
    if measured is not None:
        speeds = measured.constrain(
            speeds, distances, [row["curvature"] for row in numeric_rows],
            policy.max_accel_mps2, abs(policy.max_decel_mps2),
        )
        speeds = [_truncate_toward_zero(speed) for speed in speeds]
        curve_limits = [measured.curvature_speed(row["curvature"], limit)
                        for row, limit in zip(numeric_rows, curve_limits)]
    accelerations = [
        _truncate_toward_zero(acceleration)
        for acceleration in _accelerations(speeds, distances)
    ]
    if measured is not None:
        if any(v < policy.firmware_minimum_speed_mps for v in speeds[1:-1]):
            raise ValueError("GGV route has an interior speed below the firmware minimum; collect missing capability, do not clamp speed upward")
        for i, ds in enumerate(distances):
            ax = (speeds[i+1]**2-speeds[i]**2)/(2*ds)
            for k in (numeric_rows[i]["curvature"], numeric_rows[i+1]["curvature"]):
                bound = measured.longitudinal_limit(speeds[i], speeds[i+1], k, ax >= 0,
                    policy.max_accel_mps2 if ax >= 0 else abs(policy.max_decel_mps2))
                if abs(ax) > bound + 2e-8:
                    raise ValueError("quantized route exceeds its GGV envelope")

    tolerance = 2.0e-8
    maximum_lateral_accel = max(
        speed**2 * abs(row["curvature"])
        for speed, row in zip(speeds, numeric_rows)
    )
    maximum_yaw_rate = max(
        speed * abs(row["curvature"])
        for speed, row in zip(speeds, numeric_rows)
    )
    if max(speeds) > requested_speed_mps + tolerance:
        raise ValueError("generated speed exceeds the approved profile maximum")
    if max(speeds) > SIGNED_16_MILLI_MAX_MPS + tolerance:
        raise ValueError(
            "generated speed exceeds the signed 16-bit millimetre-per-second "
            "wire representation"
        )
    if maximum_lateral_accel > policy.max_lateral_accel_mps2 + tolerance:
        raise ValueError("generated speed exceeds the lateral-acceleration limit")
    if (
        policy.max_course_yaw_rate_radps > 0.0
        and maximum_yaw_rate > policy.max_course_yaw_rate_radps + tolerance
    ):
        raise ValueError("generated speed exceeds the course yaw-rate limit")
    if max(accelerations) > policy.max_accel_mps2 + tolerance or min(
        accelerations
    ) < policy.max_decel_mps2 - tolerance:
        raise ValueError("generated profile exceeds longitudinal dynamic limits")
    if speeds[0] != 0.0 or speeds[-1] != 0.0 or accelerations[-1] != 0.0:
        raise ValueError("generated profile does not preserve terminal-stop semantics")
    return geometry, speeds, curve_limits, accelerations, maximum_lateral_accel, maximum_yaw_rate


def _course_csv(text_rows, speeds, accelerations):
    stream = StringIO(newline="")
    writer = csv.DictWriter(
        stream, fieldnames=COURSE_COLUMNS, lineterminator="\n"
    )
    writer.writeheader()
    for source_row, speed, acceleration in zip(
        text_rows, speeds, accelerations
    ):
        output_row = {
            name: source_row[name] for name in IMMUTABLE_COURSE_COLUMNS
        }
        output_row["target_velocity"] = f"{speed:.9f}"
        output_row["target_acceleration"] = f"{acceleration:.9f}"
        writer.writerow(output_row)
    return stream.getvalue().encode("utf-8")


def project_limits(source_course_dir, profile_config, capabilities_file, limits, *, speed_limit_mps=None):
    """Evaluate tighter speed ceilings in memory. No profile, YAML or route is emitted."""
    policy, measured, capabilities = _course_policy(
        profile_config, None, capabilities_file, speed_limit_mps=speed_limit_mps)
    manifest, text_rows, rows = _load_published_course(source_course_dir)
    check_published_limit(published_policy(manifest), policy.maximum_speed_mps)
    distances = _segment_distances(rows)
    if not isinstance(limits, list) or not 1 <= len(limits) <= 12:
        raise ValueError("invalid speed limit list")
    limits = [requested_speed({"speed_limit_mps": value}, policy.maximum_speed_mps,
                              policy.departure_speed_mps) for value in limits]
    if len(set(limits)) != len(limits):
        raise ValueError("duplicate speed limit")
    results = []
    for cap in dict.fromkeys([policy.maximum_speed_mps, *limits]):
        _, speeds, _, accels, lateral, yaw = _validated_targets(
            rows, replace(policy, maximum_speed_mps=cap), measured)
        if not results:
            baseline = hashlib.sha256(_course_csv(text_rows, speeds, accels)).hexdigest()
        # Segment travel time under the same constant-acceleration discretization.
        seconds = math.fsum(2 * ds / (v0 + v1) for ds, v0, v1 in zip(distances, speeds, speeds[1:]))
        results.append(dict(limit_mps=cap, peak_mps=max(speeds), points=len(rows), estimated_s=seconds,
                            min_accel_mps2=min(accels), max_accel_mps2=max(accels),
                            peak_lateral_mps2=lateral, peak_yaw_rate_radps=yaw,
                            targets_sha256=hashlib.sha256(json.dumps([speeds, accels], allow_nan=False,
                                                                   separators=(",", ":")).encode()).hexdigest()))
    return dict(baseline_sha256=baseline, source_sha256=manifest["assets"]["course.csv"]["sha256"],
                profile_sha256=sha256_file(profile_config), rows=results,
                dynamics_sha256=hashlib.sha256(capabilities).hexdigest() if capabilities is not None else None)


def generate_runtime_course(
    source_course_dir: Path,
    output_dir: Path,
    profile_config: Path,
    profile_id: str | None = None,
    capabilities_file: Path | None = None,
    *,
    speed_limit_mps: float | None = None,
) -> dict:
    source_course_dir = source_course_dir.resolve()
    output_dir = output_dir.resolve()
    profile_config = profile_config.resolve()
    _validate_output_path(source_course_dir, output_dir)
    policy, measured, capabilities_bytes = _course_policy(
        profile_config, profile_id, capabilities_file, speed_limit_mps=speed_limit_mps)
    source_manifest_path = source_course_dir / "manifest.json"
    source_course_path = source_course_dir / "course.csv"
    source_manifest_hash = sha256_file(source_manifest_path)
    source_course_hash = sha256_file(source_course_path)
    config_hash = sha256_file(profile_config)
    source_manifest, text_rows, numeric_rows = _load_published_course(
        source_course_dir
    )
    requested_speed_mps = policy.maximum_speed_mps
    published = published_policy(source_manifest)
    check_published_limit(published, requested_speed_mps)
    geometry, speeds, curve_limits, accelerations, maximum_lateral_accel, maximum_yaw_rate = (
        _validated_targets(numeric_rows, policy, measured)
    )

    output_dir.parent.mkdir(parents=True, exist_ok=True)
    temporary_dir = Path(
        tempfile.mkdtemp(prefix=f".{output_dir.name}.", dir=output_dir.parent)
    )
    try:
        output_course_path = temporary_dir / "course.csv"
        output_course_path.write_bytes(_course_csv(text_rows, speeds, accelerations))

        manifest = deepcopy(source_manifest)
        assets = manifest.get("assets")
        if not isinstance(assets, dict):
            raise ValueError("source manifest assets contract is invalid")
        for filename, contract in assets.items():
            if filename == "course.csv":
                continue
            if (
                not isinstance(filename, str)
                or Path(filename).name != filename
                or not isinstance(contract, dict)
            ):
                raise ValueError("source manifest contains an invalid asset contract")
            source_asset = source_course_dir / filename
            if not source_asset.is_file() or sha256_file(source_asset) != contract.get(
                "sha256"
            ):
                raise ValueError(f"source auxiliary asset is invalid: {filename}")
            shutil.copy2(source_asset, temporary_dir / filename)

        generated_course_hash = sha256_file(output_course_path)
        assets["course.csv"] = {
            "rows": len(text_rows),
            "sha256": generated_course_hash,
        }
        if capabilities_bytes is not None:
            (temporary_dir / "vehicle_capabilities.json").write_bytes(capabilities_bytes)
            assets["vehicle_capabilities.json"] = {
                "sha256": hashlib.sha256(capabilities_bytes).hexdigest(),
            }
        manifest.pop("published_at", None)
        manifest["publication_status"] = "SESSION_DERIVED"
        manifest["version"] = (
            f"{source_manifest.get('version', 'fixed-route')}-runtime-speed-v1"
        )
        source_approval = source_manifest.get("approval", {})
        manifest["approval"] = {
            "decision": "ACTIVE_APPROVED_PRODUCT_PROFILE",
            "maximum_speed_mps": requested_speed_mps,
            "firmware_maximum_forward_speed_mps": (
                policy.firmware_maximum_forward_speed_mps
            ),
            "terminal_stop": published["terminal_stop"],
        }
        for key in ("stops_after_one_lap", "speed_upper_bound_mps"):
            if published[key] is not None:
                manifest["approval"][key] = published[key]
        if source_approval.get("real_vehicle_authorization") is False:
            manifest["approval"]["real_vehicle_authorization"] = False
        manifest["speed_profile"] = {
            "status": "ACTIVE_APPROVED_PRODUCT_PROFILE",
            "runtime_profile": policy.profile_id,
            "max_speed_mps": requested_speed_mps,
            "max_lateral_accel_mps2": policy.max_lateral_accel_mps2,
            "max_course_yaw_rate_radps": policy.max_course_yaw_rate_radps,
            "max_accel_mps2": policy.max_accel_mps2,
            "max_decel_mps2": policy.max_decel_mps2,
        }
        manifest["runtime_derivation"] = {
            "schema_version": 3,
            "published_policy": published,
            "source_approval_decision": source_approval.get("decision"),
            "immutable_columns": list(IMMUTABLE_COURSE_COLUMNS),
            "source_course_sha256": source_course_hash,
            "source_manifest_sha256": source_manifest_hash,
            "profile_config_sha256": config_hash,
            "profile_id": policy.profile_id,
            "maximum_speed_mps": requested_speed_mps,
            "firmware_commit": policy.firmware_commit,
            "measured_capabilities_sha256": (
                hashlib.sha256(capabilities_bytes).hexdigest() if capabilities_bytes is not None else None
            ),
            "measured_speed_coverage_mps": measured.max_speed if measured else None,
        }
        validation = manifest.setdefault("validation", {})
        validation["status"] = "PASS"
        checks = validation.setdefault("checks", {})
        checks.update(
            {
                "finite": True,
                "s_strictly_increasing": True,
                "positive_offsets": True,
                "speed_bounded": True,
                "terminal_stop": True,
                "geometry_columns_unchanged": True,
                "lateral_acceleration_bounded": True,
                "longitudinal_acceleration_bounded": True,
                "steering_geometry_feasible": True,
            }
        )
        metrics = validation.setdefault("metrics", {})
        metrics.update(
            {
                "point_count": len(text_rows),
                "max_target_velocity_mps": max(speeds),
                "minimum_curve_speed_mps": min(curve_limits),
                "max_abs_lateral_accel_mps2": maximum_lateral_accel,
                "max_abs_course_yaw_rate_radps": maximum_yaw_rate,
                "max_target_acceleration_mps2": max(accelerations),
                "min_target_acceleration_mps2": min(accelerations),
                **geometry,
            }
        )
        limitations = list(manifest.get("limitations", []))
        limitations.extend(
            (
                "This is a session-derived speed profile, not a published route asset.",
                "Only target_velocity and target_acceleration differ from the "
                "published source course.",
                "The active product profile is human-approved; demonstrated "
                "capability values are not claims of physical maxima.",
                "Dynamic equivalent steering evidence is diagnostic-only and "
                "never sets runtime limits or rescales steering commands.",
            )
        )
        manifest["limitations"] = limitations
        (temporary_dir / "manifest.json").write_text(
            json.dumps(manifest, indent=2, sort_keys=True) + "\n",
            encoding="utf-8",
        )
        os.replace(temporary_dir, output_dir)
    except BaseException:
        shutil.rmtree(temporary_dir, ignore_errors=True)
        raise

    if (
        sha256_file(source_manifest_path) != source_manifest_hash
        or sha256_file(source_course_path) != source_course_hash
    ):
        raise RuntimeError("published source course changed during generation")

    return {
        "actual_max_speed_mps": max(speeds),
        "generated_course_sha256": generated_course_hash,
        "max_lateral_accel_mps2": maximum_lateral_accel,
        "max_target_acceleration_mps2": max(accelerations),
        "min_target_acceleration_mps2": min(accelerations),
        "minimum_curve_speed_mps": min(curve_limits),
        "output_dir": str(output_dir),
        "requested_max_speed_mps": requested_speed_mps,
        "source_course_sha256": source_course_hash,
        "technical_wire_limit_mps": SIGNED_16_MILLI_MAX_MPS,
        "geometry": geometry,
    }


def _ros_parameters(document: dict, label: str) -> dict:
    if not isinstance(document, dict):
        raise ValueError(f"{label} parameter document must be a mapping")
    for entry in document.values():
        if isinstance(entry, dict) and isinstance(entry.get("ros__parameters"), dict):
            return entry["ros__parameters"]
    raise ValueError(f"{label} parameter document has no ros__parameters")


def _load_parameter_template(path: Path, label: str) -> tuple[dict, dict]:
    document = yaml.safe_load(path.read_text(encoding="utf-8"))
    return document, _ros_parameters(document, label)


def _write_yaml(path: Path, document: dict) -> None:
    path.write_text(
        yaml.safe_dump(document, sort_keys=False, allow_unicode=True),
        encoding="utf-8",
    )


def _materialize_parameter_files(
    output_root: Path,
    policy: RuntimeSpeedPolicy,
    controller_template: Path,
    gate_template: Path,
    vehicle_template: Path,
    vehicle_info_template: Path,
) -> dict[str, Path]:
    controller_document, controller = _load_parameter_template(
        controller_template, "Controller"
    )
    controller_rate_degps = math.degrees(
        policy.controller_maximum_steering_rate_radps
    )
    controller.update(
        {
            "mpc_acceleration_limit": policy.controller_mpc_acceleration_limit_mps2,
            "input_delay": policy.controller_steering_input_delay_sec,
            "vehicle_model_steer_tau": policy.controller_steering_time_constant_sec,
            "steer_rate_lim_dps_list_by_curvature": [
                controller_rate_degps,
                controller_rate_degps,
                controller_rate_degps,
            ],
            "steer_rate_lim_dps_list_by_velocity": [
                controller_rate_degps,
                controller_rate_degps,
                controller_rate_degps,
            ],
            "max_acc": policy.controller_longitudinal_max_accel_mps2,
            "min_acc": policy.controller_longitudinal_min_accel_mps2,
            "max_jerk": policy.controller_longitudinal_max_jerk_mps3,
            "min_jerk": policy.controller_longitudinal_min_jerk_mps3,
            "max_acc_cmd_diff": (
                policy.controller_maximum_acceleration_command_rate_mps3
            ),
            "delay_compensation_time": (
                policy.controller_longitudinal_delay_compensation_sec
            ),
        }
    )

    gate_document, gate = _load_parameter_template(gate_template, "command gate")
    reference_speed_points = [0.0, policy.maximum_speed_mps]
    for mode_name in ("nominal", "on_transition"):
        mode = gate.get(mode_name)
        if not isinstance(mode, dict):
            raise ValueError(f"command gate template is missing {mode_name}")
        mode.update(
            {
                "vel_lim": policy.maximum_speed_mps,
                "reference_speed_points": list(reference_speed_points),
                "steer_cmd_lim": [
                    policy.max_steering_tire_angle_rad,
                    policy.max_steering_tire_angle_rad,
                ],
                "steer_rate_lim_for_steer_cmd": [
                    policy.gate_maximum_steering_rate_radps,
                    policy.gate_maximum_steering_rate_radps,
                ],
                "lon_acc_lim_for_lon_vel": [
                    policy.gate_maximum_longitudinal_accel_mps2,
                    policy.gate_maximum_longitudinal_accel_mps2,
                ],
                "lon_jerk_lim_for_lon_acc": [
                    policy.gate_maximum_longitudinal_jerk_mps3,
                    policy.gate_maximum_longitudinal_jerk_mps3,
                ],
                "lat_acc_lim_for_steer_cmd": [
                    policy.gate_maximum_lateral_accel_mps2,
                    policy.gate_maximum_lateral_accel_mps2,
                ],
                "lat_jerk_lim_for_steer_cmd": [
                    policy.gate_maximum_lateral_jerk_mps3,
                    policy.gate_maximum_lateral_jerk_mps3,
                ],
                "lat_jerk_lim_for_steer_rate": (
                    policy.gate_maximum_lateral_jerk_for_steering_rate_mps3
                ),
                "steer_cmd_diff_lim_from_current_steer": [
                    policy.max_steering_tire_angle_rad,
                    policy.max_steering_tire_angle_rad,
                ],
            }
        )

    vehicle_document, vehicle = _load_parameter_template(
        vehicle_template, "RC vehicle adapter"
    )
    vehicle.update(
        {
            "maximum_command_speed_mps": policy.maximum_speed_mps,
            "maximum_reverse_command_speed_mps": min(
                policy.maximum_speed_mps, policy.firmware_maximum_reverse_speed_mps
            ),
            "minimum_command_speed_mps": policy.firmware_minimum_speed_mps,
            "max_steering_tire_angle_rad": policy.max_steering_tire_angle_rad,
        }
    )

    vehicle_info_document, vehicle_info = _load_parameter_template(
        vehicle_info_template, "vehicle info"
    )
    vehicle_info["wheel_base"] = policy.wheel_base_m
    vehicle_info["max_steer_angle"] = policy.max_steering_tire_angle_rad

    paths = {
        "controller": output_root / "controller.param.yaml",
        "gate": output_root / "vehicle_cmd_gate.param.yaml",
        "vehicle": output_root / "vehicle.param.yaml",
        "vehicle_info": output_root / "vehicle_info.param.yaml",
    }
    for path, document in (
        (paths["controller"], controller_document),
        (paths["gate"], gate_document),
        (paths["vehicle"], vehicle_document),
        (paths["vehicle_info"], vehicle_info_document),
    ):
        _write_yaml(path, document)
    return paths


def _ggv_consumer_policy(policy):
    """GGV replaces scalar planning limits, not approved consumer safeguards."""
    return replace(policy,
        max_accel_mps2=min(policy.controller_mpc_acceleration_limit_mps2,
            policy.controller_longitudinal_max_accel_mps2,
            policy.gate_maximum_longitudinal_accel_mps2,
            policy.firmware_longitudinal_command_envelope_mps2),
        max_decel_mps2=-min(abs(policy.controller_longitudinal_min_accel_mps2),
            policy.gate_maximum_longitudinal_accel_mps2,
            policy.firmware_longitudinal_command_envelope_mps2),
        max_lateral_accel_mps2=policy.gate_maximum_lateral_accel_mps2)


def materialize_runtime_profile(
    source_course_dir: Path,
    output_root: Path,
    profile_config: Path,
    controller_template: Path,
    gate_template: Path,
    vehicle_template: Path,
    vehicle_info_template: Path,
    capabilities_file: Path | None = None,
    *,
    speed_limit_mps: float | None = None,
) -> dict:
    source_course_dir = source_course_dir.resolve()
    output_root = output_root.resolve()
    profile_config = profile_config.resolve()
    templates = {
        "controller": controller_template.resolve(),
        "gate": gate_template.resolve(),
        "vehicle": vehicle_template.resolve(),
        "vehicle_info": vehicle_info_template.resolve(),
    }
    if capabilities_file is not None:
        templates["measured_dynamics"] = capabilities_file.resolve()
    _validate_output_path(source_course_dir, output_root)
    policy, _, _ = _course_policy(profile_config, None, capabilities_file, speed_limit_mps=speed_limit_mps)
    input_hashes = {
        "profile_config": sha256_file(profile_config),
        **{name: sha256_file(path) for name, path in templates.items()},
    }

    output_root.parent.mkdir(parents=True, exist_ok=True)
    temporary_root = Path(
        tempfile.mkdtemp(prefix=f".{output_root.name}.", dir=output_root.parent)
    )
    try:
        course_summary = generate_runtime_course(
            source_course_dir,
            temporary_root / "course",
            profile_config,
            capabilities_file=templates.get("measured_dynamics"),
            speed_limit_mps=policy.maximum_speed_mps,
        )
        parameter_paths = _materialize_parameter_files(
            temporary_root,
            policy,
            templates["controller"],
            templates["gate"],
            templates["vehicle"],
            templates["vehicle_info"],
        )
        resolved = {
            "schema_version": 2,
            "kind": "autoracer_rc_resolved_runtime_profile",
            "profile_id": policy.profile_id,
            "display_name": policy.display_name,
            "surface": policy.surface,
            "profile_config_sha256": input_hashes["profile_config"],
            "evidence_episode_ids": list(policy.evidence_episode_ids),
            "evidence_firmware": {
                "commit": policy.evidence_firmware_commit,
                "identity_basis": policy.evidence_firmware_identity_basis,
            },
            "firmware_contract": {
                "repository": policy.firmware_repository,
                "branch": policy.firmware_branch,
                "commit": policy.firmware_commit,
                "identity_kind": "operator/project-declared; not attested by 0xA1 telemetry",
                "minimum_nonzero_speed_mps": policy.firmware_minimum_speed_mps,
                "maximum_forward_speed_mps": policy.firmware_maximum_forward_speed_mps,
                "maximum_reverse_speed_mps": policy.firmware_maximum_reverse_speed_mps,
                "longitudinal_command_envelope_mps2": policy.firmware_longitudinal_command_envelope_mps2,
                "steering_target_slew_radps": (
                    policy.firmware_steering_target_slew_radps
                ),
                "protocol_steering_full_scale_rad": (
                    policy.firmware_protocol_steering_full_scale_rad
                ),
            },
            "vehicle_calibration": {
                "wheel_base_m": policy.wheel_base_m,
                "max_steering_tire_angle_rad": (
                    policy.max_steering_tire_angle_rad
                ),
            },
            "demonstrated_capability": {
                "speed_mps": policy.demonstrated_speed_mps,
                "longitudinal_accel_mps2": (
                    policy.demonstrated_longitudinal_accel_mps2
                ),
                "braking_decel_mps2": policy.demonstrated_braking_decel_mps2,
                "lateral_accel_mps2": policy.demonstrated_lateral_accel_mps2,
                "dynamic_steering_evidence": {
                    "method": policy.dynamic_steering_method,
                    "positive_left_equivalent_steering_rad": (
                        policy.dynamic_positive_left_equivalent_steering_rad
                    ),
                    "negative_right_equivalent_steering_rad": (
                        policy.dynamic_negative_right_equivalent_steering_rad
                    ),
                    "use": "diagnostic evidence only; not a runtime limit or "
                    "mechanical calibration",
                },
            },
            "consumers": {
                "planning": {
                    "limit_source": "measured_ggv" if capabilities_file is not None else "approved_scalar",
                    "maximum_speed_mps": policy.maximum_speed_mps,
                    "departure_speed_mps": policy.departure_speed_mps,
                    "max_lateral_accel_mps2": policy.max_lateral_accel_mps2,
                    "max_course_yaw_rate_radps": policy.max_course_yaw_rate_radps,
                    "max_accel_mps2": policy.max_accel_mps2,
                    "max_decel_mps2": policy.max_decel_mps2,
                    "command_latency_sec": policy.command_latency_sec,
                    "stopping_margin_m": policy.stopping_margin_m,
                    "obstacle_stop_reserve_m": policy.obstacle_stop_reserve_m,
                    "realized_course_maximum_speed_mps": course_summary[
                        "actual_max_speed_mps"
                    ],
                },
                "controller": {
                    "max_steering_rad": policy.max_steering_tire_angle_rad,
                    "maximum_steering_rate_radps": (
                        policy.controller_maximum_steering_rate_radps
                    ),
                    "longitudinal_max_accel_mps2": (
                        policy.controller_longitudinal_max_accel_mps2
                    ),
                    "longitudinal_min_accel_mps2": (
                        policy.controller_longitudinal_min_accel_mps2
                    ),
                },
                "command_gate": {
                    "maximum_speed_mps": policy.maximum_speed_mps,
                    "max_steering_rad": policy.max_steering_tire_angle_rad,
                    "maximum_steering_rate_radps": (
                        policy.gate_maximum_steering_rate_radps
                    ),
                    "maximum_longitudinal_accel_mps2": (
                        policy.gate_maximum_longitudinal_accel_mps2
                    ),
                    "maximum_lateral_accel_mps2": (
                        policy.gate_maximum_lateral_accel_mps2
                    ),
                },
                "rc_adapter": {
                    "maximum_speed_mps": policy.maximum_speed_mps,
                    "maximum_reverse_speed_mps": min(
                        policy.maximum_speed_mps, policy.firmware_maximum_reverse_speed_mps
                    ),
                    "max_steering_tire_angle_rad": (
                        policy.max_steering_tire_angle_rad
                    ),
                },
            },
            "route_geometry": course_summary["geometry"],
            "inputs": {
                name: {"path": str(path), "sha256": input_hashes[name]}
                for name, path in {
                    "profile_config": profile_config,
                    **templates,
                }.items()
            },
            "outputs": {},
            "checks": {
                "profile_approved": True,
                "operating_within_demonstrated_capability": True,
                "consumer_hierarchy_consistent": True,
                "dynamic_steering_evidence_not_used_as_command_scale": True,
                "route_steering_geometry_feasible": True,
                "source_course_hash_verified": True,
            },
        }
        relative_outputs = {
            "course": temporary_root / "course" / "course.csv",
            "course_manifest": temporary_root / "course" / "manifest.json",
            **parameter_paths,
        }
        if capabilities_file is not None:
            relative_outputs["measured_dynamics"] = temporary_root / "course" / "vehicle_capabilities.json"
        resolved["outputs"] = {
            name: {
                "path": str(path.relative_to(temporary_root)),
                "sha256": sha256_file(path),
            }
            for name, path in relative_outputs.items()
        }
        resolved_path = temporary_root / "resolved_profile.json"
        resolved_path.write_text(
            json.dumps(resolved, indent=2, sort_keys=True) + "\n",
            encoding="utf-8",
        )
        if input_hashes != {
            "profile_config": sha256_file(profile_config),
            **{name: sha256_file(path) for name, path in templates.items()},
        }:
            raise RuntimeError("profile or parameter template changed during materialization")
        os.replace(temporary_root, output_root)
    except BaseException:
        shutil.rmtree(temporary_root, ignore_errors=True)
        raise

    final = dict(course_summary)
    final.update(
        {
            "output_root": str(output_root),
            "output_dir": str(output_root / "course"),
            "resolved_profile": str(output_root / "resolved_profile.json"),
            "controller_param_file": str(output_root / "controller.param.yaml"),
            "gate_param_file": str(output_root / "vehicle_cmd_gate.param.yaml"),
            "vehicle_param_file": str(output_root / "vehicle.param.yaml"),
            "vehicle_info_param_file": str(output_root / "vehicle_info.param.yaml"),
            "profile_id": policy.profile_id,
            "display_name": policy.display_name,
        }
    )
    return final
