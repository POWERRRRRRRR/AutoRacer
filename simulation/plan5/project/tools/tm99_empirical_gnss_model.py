#!/usr/bin/env python3
"""Build and audit a route-indexed GNSS model from measured TM99 messages.

This module deliberately does not claim independent absolute truth.  It keeps
the measured status, receiver covariance and timestamp-delay populations, and
uses a frozen Gauss-Markov approximation only for the unobservable error
process around CarMaker truth.
"""

from __future__ import annotations

from collections import Counter
import hashlib
import json
import math
import os
from pathlib import Path
import tempfile
from typing import Any, Iterable

import numpy as np


ROUTE_LENGTH_M = 10638.0
EMPIRICAL_CONTRACT = "TM99_EMPIRICAL_GNSS_QUALITY_PROFILE_V2"
SUPPORTED_STATUS = {"FIX", "FLOAT", "PSRDIFF", "PROPOGATED", "NO_UPDATE"}


def sha256_file(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(8 * 1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def file_record(path: Path) -> dict[str, Any]:
    return {
        "path": str(path.resolve()),
        "size_bytes": path.stat().st_size,
        "sha256": sha256_file(path),
    }


def write_json_atomic(path: Path, value: Any) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    descriptor, temporary = tempfile.mkstemp(
        prefix=f".{path.name}.", dir=path.parent
    )
    try:
        with os.fdopen(descriptor, "wb") as stream:
            stream.write(
                json.dumps(value, indent=2, sort_keys=True).encode() + b"\n"
            )
            stream.flush()
        Path(temporary).replace(path)
    finally:
        temporary_path = Path(temporary)
        if temporary_path.exists():
            temporary_path.unlink()


def load_npz(path: Path) -> dict[str, np.ndarray]:
    with np.load(path, allow_pickle=False) as cached:
        return {key: np.asarray(cached[key]) for key in cached.files}


def nearest_indices(sorted_values: np.ndarray, query: np.ndarray) -> np.ndarray:
    values = np.asarray(sorted_values, dtype=np.float64)
    query_values = np.asarray(query, dtype=np.float64)
    if values.ndim != 1 or not len(values) or np.any(np.diff(values) < 0.0):
        raise ValueError("reference values must be non-empty and sorted")
    right = np.searchsorted(values, query_values, side="left")
    right = np.clip(right, 0, len(values) - 1)
    left = np.clip(right - 1, 0, len(values) - 1)
    choose_left = np.abs(query_values - values[left]) <= np.abs(
        values[right] - query_values
    )
    return np.where(choose_left, left, right).astype(np.int64)


def profile_status(measured_status: str) -> str:
    if measured_status not in SUPPORTED_STATUS:
        raise ValueError(f"unsupported measured status: {measured_status}")
    return "NO_FIX" if measured_status == "NO_UPDATE" else measured_status


def _validate_calibration(
    bin_size_m: float,
    common_bias_std_m: float,
    stochastic_common_bias_std_m: float,
    fix_white_sigma_m: float,
    bias_tau_sec: float,
    white_fraction: float,
    maximum_support_distance_m: float,
) -> None:
    numeric = {
        "bin_size_m": bin_size_m,
        "common_bias_std_m": common_bias_std_m,
        "stochastic_common_bias_std_m": stochastic_common_bias_std_m,
        "fix_white_sigma_m": fix_white_sigma_m,
        "bias_tau_sec": bias_tau_sec,
        "white_fraction": white_fraction,
        "maximum_support_distance_m": maximum_support_distance_m,
    }
    if not all(math.isfinite(value) for value in numeric.values()):
        raise ValueError(f"calibration contains non-finite values: {numeric}")
    if bin_size_m <= 0.0 or bias_tau_sec <= 0.0:
        raise ValueError("bin size and correlation time must be positive")
    if (
        common_bias_std_m < 0.0
        or stochastic_common_bias_std_m < 0.0
        or fix_white_sigma_m < 0.0
        or maximum_support_distance_m <= 0.0
    ):
        raise ValueError("bias must be non-negative and support distance positive")
    if not 0.0 <= white_fraction <= 1.0:
        raise ValueError("white fraction must be in [0, 1]")
    count = int(round(ROUTE_LENGTH_M / bin_size_m))
    if not math.isclose(count * bin_size_m, ROUTE_LENGTH_M, abs_tol=1.0e-9):
        raise ValueError("bin size must divide the frozen route length exactly")


def generate_empirical_profile(
    measured_npz: Path,
    historical_profile: Path,
    *,
    bin_size_m: float = 1.0,
    common_bias_std_m: float = 0.18407490243154828,
    stochastic_common_bias_std_m: float = 0.075,
    fix_white_sigma_m: float = 0.05,
    bias_tau_sec: float = 5.0,
    white_fraction: float = 0.54,
    maximum_support_distance_m: float = 5.0,
) -> dict[str, Any]:
    """Generate a deterministic, downhill-route empirical profile.

    The common-bias term is added to the covariance seen by the EKF and to the
    stochastic CarMaker error envelope.  No measured position is copied into
    the simulator and no ground truth is used by localization.
    """
    _validate_calibration(
        bin_size_m,
        common_bias_std_m,
        stochastic_common_bias_std_m,
        fix_white_sigma_m,
        bias_tau_sec,
        white_fraction,
        maximum_support_distance_m,
    )
    data = load_npz(measured_npz)
    required = {
        "progress_m",
        "header_stamp_ns",
        "log_time_ns",
        "raw_pose_covariance",
        "conservative_status",
        "position_update_available",
        "position_reference",
    }
    missing = sorted(required - set(data))
    if missing:
        raise ValueError(f"measured GNSS cache is missing fields: {missing}")
    if str(np.asarray(data["position_reference"]).item()) != (
        "TM99_INSPVAX_MAPPED_BODY_ORIGIN"
    ):
        raise ValueError("measured cache is not normalized to the body origin")

    progress = np.asarray(data["progress_m"], dtype=np.float64)
    if len(progress) < 2 or np.any(np.diff(progress) < 0.0):
        raise ValueError("measured route progress must be non-empty and monotonic")
    raw_covariance = np.asarray(
        data["raw_pose_covariance"], dtype=np.float64
    ).reshape((-1, 36))
    status = np.asarray(data["conservative_status"]).astype(str)
    available = np.asarray(data["position_update_available"], dtype=bool)
    delay_sec = np.maximum(
        0.0,
        (
            np.asarray(data["log_time_ns"], dtype=np.int64)
            - np.asarray(data["header_stamp_ns"], dtype=np.int64)
        )
        / 1.0e9,
    )
    old = json.loads(historical_profile.read_text(encoding="utf-8"))
    old_bins = old["bins"]
    old_bin_size_m = float(old["route"]["bin_size_m"])

    bin_count = int(round(ROUTE_LENGTH_M / bin_size_m))
    centers = (np.arange(bin_count, dtype=np.float64) + 0.5) * bin_size_m
    nearest = nearest_indices(progress, centers)
    support_distance = np.abs(progress[nearest] - centers)
    bias_fraction = math.sqrt(max(0.0, 1.0 - white_fraction**2))
    bins: list[dict[str, Any]] = []
    status_lengths: Counter[str] = Counter()
    unsupported_count = 0
    for index, center in enumerate(centers):
        source = int(nearest[index])
        measured_state = str(status[source])
        state = profile_status(measured_state)
        supported = support_distance[index] <= maximum_support_distance_m
        update_available = bool(available[source]) and state not in {
            "NO_FIX",
            "PROPOGATED",
        }
        if not supported:
            state = "NO_FIX"
            update_available = False
            unsupported_count += 1

        receiver_x = math.sqrt(max(float(raw_covariance[source, 0]), 0.0))
        receiver_y = math.sqrt(max(float(raw_covariance[source, 7]), 0.0))
        receiver_z = math.sqrt(max(float(raw_covariance[source, 14]), 0.0))
        receiver_x = max(receiver_x, 0.1)
        receiver_y = max(receiver_y, 0.1)
        receiver_z = max(receiver_z, 0.1)
        sigma_x = math.hypot(receiver_x, common_bias_std_m)
        sigma_y = math.hypot(receiver_y, common_bias_std_m)
        sigma_z = math.hypot(receiver_z, common_bias_std_m)
        if state == "FIX":
            noise_bias_x = stochastic_common_bias_std_m
            noise_bias_y = stochastic_common_bias_std_m
            noise_bias_z = stochastic_common_bias_std_m
            noise_white_x = fix_white_sigma_m
            noise_white_y = fix_white_sigma_m
            noise_white_z = fix_white_sigma_m
        else:
            noise_bias_x = math.hypot(
                bias_fraction * receiver_x, stochastic_common_bias_std_m
            )
            noise_bias_y = math.hypot(
                bias_fraction * receiver_y, stochastic_common_bias_std_m
            )
            noise_bias_z = math.hypot(
                bias_fraction * receiver_z, stochastic_common_bias_std_m
            )
            noise_white_x = white_fraction * receiver_x
            noise_white_y = white_fraction * receiver_y
            noise_white_z = white_fraction * receiver_z
        old_index = min(
            int(center / old_bin_size_m), len(old_bins) - 1
        )
        yaw_sigma = float(old_bins[old_index]["sigma_yaw_rad"])
        start_m = index * bin_size_m
        end_m = (index + 1) * bin_size_m
        item = {
            "route_bin": index,
            "route_start_m": start_m,
            "route_end_m": end_m,
            "length_m": bin_size_m,
            "measured_status": measured_state,
            "conservative_status": state,
            "position_update_available": update_available,
            "sigma_x_m": sigma_x,
            "sigma_y_m": sigma_y,
            "sigma_z_m": sigma_z,
            "sigma_yaw_rad": yaw_sigma,
            "white_sigma_x_m": noise_white_x,
            "white_sigma_y_m": noise_white_y,
            "white_sigma_z_m": noise_white_z,
            "white_sigma_yaw_rad": white_fraction * yaw_sigma,
            "bias_sigma_x_m": noise_bias_x,
            "bias_sigma_y_m": noise_bias_y,
            "bias_sigma_z_m": noise_bias_z,
            "bias_sigma_yaw_rad": bias_fraction * yaw_sigma,
            "bias_tau_sec": bias_tau_sec,
            "timestamp_delay_sec": float(delay_sec[source]),
            "source_sample_index": source,
            "source_progress_m": float(progress[source]),
            "source_support_distance_m": float(support_distance[index]),
            "receiver_sigma_x_m": receiver_x,
            "receiver_sigma_y_m": receiver_y,
            "receiver_sigma_z_m": receiver_z,
        }
        bins.append(item)
        status_lengths[state] += bin_size_m

    source_record = file_record(measured_npz)
    profile = {
        "format_version": 2,
        "contract": EMPIRICAL_CONTRACT,
        "status": "PASS_EMPIRICAL_PROFILE_GENERATED",
        "route": {
            "length_m": ROUTE_LENGTH_M,
            "bin_size_m": bin_size_m,
            "bin_count": bin_count,
            "route_direction": "formal_downhill_start_to_finish",
            "progress_definition": (
                "Nearest measured downhill BESTPOS sample in frozen formal "
                "route progress; unsupported gaps become NO_FIX."
            ),
        },
        "calibration": {
            "common_bias_std_m": common_bias_std_m,
            "stochastic_common_bias_std_m": stochastic_common_bias_std_m,
            "fix_white_sigma_m": fix_white_sigma_m,
            "bias_tau_sec": bias_tau_sec,
            "white_fraction": white_fraction,
            "maximum_support_distance_m": maximum_support_distance_m,
            "position_publish_period_sec": 0.2,
            "absolute_accuracy_certified": False,
            "reason": (
                "BESTPOS and the INSPVAX engineering reference share the "
                "same receiver/INS lineage."
            ),
        },
        "coverage": {
            "status_length_m": dict(sorted(status_lengths.items())),
            "unsupported_bin_count": unsupported_count,
        },
        "inputs": {
            "profile_source": source_record,
            "historical_yaw_profile": file_record(historical_profile),
        },
        "bins": bins,
    }
    return profile


def lookup_profile_bins(
    profile: dict[str, Any], progress_m: np.ndarray
) -> np.ndarray:
    route = profile["route"]
    bin_size_m = float(route["bin_size_m"])
    count = int(route["bin_count"])
    clamped = np.clip(
        np.asarray(progress_m, dtype=np.float64),
        0.0,
        np.nextafter(float(route["length_m"]), 0.0),
    )
    return np.minimum((clamped / bin_size_m).astype(np.int64), count - 1)


def simulate_profile_residuals(
    profile: dict[str, Any],
    timestamps_ns: np.ndarray,
    progress_m: np.ndarray,
    *,
    seed: int,
) -> tuple[np.ndarray, np.ndarray]:
    """Simulate the C++ Gauss-Markov/white process for audit only."""
    timestamps = np.asarray(timestamps_ns, dtype=np.int64)
    if len(timestamps) == 0 or np.any(np.diff(timestamps) <= 0):
        raise ValueError("timestamps must be non-empty and strictly increasing")
    indices = lookup_profile_bins(profile, progress_m)
    bins = profile["bins"]
    rng = np.random.default_rng(seed)
    bias = np.zeros(3, dtype=np.float64)
    residual = np.zeros((len(timestamps), 3), dtype=np.float64)
    publishable = np.zeros(len(timestamps), dtype=bool)
    last_time = float(timestamps[0]) / 1.0e9
    for row, (timestamp, profile_index) in enumerate(zip(timestamps, indices)):
        item = bins[int(profile_index)]
        now = float(timestamp) / 1.0e9
        dt = max(0.0, now - last_time)
        tau = float(item["bias_tau_sec"])
        alpha = math.exp(-dt / tau)
        innovation_scale = math.sqrt(max(0.0, 1.0 - alpha**2))
        bias_sigma = np.asarray(
            [
                item["bias_sigma_x_m"],
                item["bias_sigma_y_m"],
                item["bias_sigma_z_m"],
            ],
            dtype=np.float64,
        )
        white_sigma = np.asarray(
            [
                item["white_sigma_x_m"],
                item["white_sigma_y_m"],
                item["white_sigma_z_m"],
            ],
            dtype=np.float64,
        )
        bias = alpha * bias + rng.normal(0.0, bias_sigma * innovation_scale)
        residual[row] = bias + rng.normal(0.0, white_sigma)
        publishable[row] = bool(item["position_update_available"])
        last_time = now
    return residual, publishable


def vector_acf(
    values: np.ndarray,
    times_ns: np.ndarray,
    lags_sec: Iterable[float] = (0.2, 1.0, 5.0, 10.0),
) -> dict[str, float | None]:
    vectors = np.asarray(values, dtype=np.float64)
    times = np.asarray(times_ns, dtype=np.int64)
    if len(vectors) < 4:
        return {str(lag): None for lag in lags_sec}
    dt = float(np.median(np.diff(times))) / 1.0e9
    centered = vectors - np.mean(vectors, axis=0)
    result: dict[str, float | None] = {}
    for lag in lags_sec:
        shift = max(1, int(round(float(lag) / max(dt, 1.0e-9))))
        if shift >= len(centered):
            result[str(lag)] = None
            continue
        left = centered[:-shift]
        right = centered[shift:]
        denominator = math.sqrt(
            float(np.sum(left * left)) * float(np.sum(right * right))
        )
        result[str(lag)] = (
            float(np.sum(left * right)) / denominator
            if denominator > 0.0
            else None
        )
    return result


def summary(values: np.ndarray) -> dict[str, float | int | None]:
    finite = np.asarray(values, dtype=np.float64)
    finite = finite[np.isfinite(finite)]
    if not len(finite):
        return {
            "count": 0,
            "mean": None,
            "p50": None,
            "p95": None,
            "p99": None,
            "max": None,
        }
    return {
        "count": int(len(finite)),
        "mean": float(np.mean(finite)),
        "p50": float(np.percentile(finite, 50)),
        "p95": float(np.percentile(finite, 95)),
        "p99": float(np.percentile(finite, 99)),
        "max": float(np.max(finite)),
    }
