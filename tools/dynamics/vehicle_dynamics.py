#!/usr/bin/env python3
"""Offline, read-only vehicle dynamics analysis for a sealed ROS 2 episode."""

from __future__ import annotations

import argparse
import csv
from datetime import datetime
import html
import hashlib
import json
import math
from pathlib import Path
from typing import Any, Iterable

import numpy as np
import yaml


WGS84_A_M = 6378137.0
WGS84_E2 = 6.69437999014e-3


def byte_value(value: Any) -> int:
    if isinstance(value, (bytes, bytearray)):
        if len(value) != 1:
            raise ValueError("byte field must contain exactly one byte")
        return value[0]
    return int(value)


def wrap_angle(angle_rad: float) -> float:
    return (angle_rad + math.pi) % (2.0 * math.pi) - math.pi


def heading_to_enu_yaw(heading_true_deg: float, mount_offset_deg: float) -> float:
    """Match the product G90 clockwise-north to ROS counterclockwise-east rule."""
    return wrap_angle(
        math.pi / 2.0
        - math.radians(heading_true_deg)
        + math.radians(mount_offset_deg)
    )


def _coordinate(value: str, hemisphere: str, degree_digits: int) -> float:
    if len(value) <= degree_digits:
        raise ValueError("NMEA coordinate has too few digits")
    degrees = float(value[:degree_digits])
    minutes = float(value[degree_digits:])
    result = degrees + minutes / 60.0
    if hemisphere in ("S", "W"):
        result = -result
    elif hemisphere not in ("N", "E"):
        raise ValueError("invalid NMEA hemisphere")
    return result


def parse_nmea_sentence(sentence: str) -> tuple[str, dict[str, Any]]:
    """Validate checksum and decode only the GGA/GST/THS audit contract."""
    text = sentence.strip()
    if not text.startswith("$") or "*" not in text:
        raise ValueError("NMEA framing missing")
    payload, checksum_text = text[1:].split("*", 1)
    if len(checksum_text) < 2:
        raise ValueError("NMEA checksum missing")
    checksum = 0
    for character in payload:
        checksum ^= ord(character)
    if checksum != int(checksum_text[:2], 16):
        raise ValueError("NMEA checksum mismatch")
    fields = payload.split(",")
    identifier = fields[0]
    if len(identifier) != 5 or identifier[:2] not in {
        "GP",
        "GN",
        "GB",
        "BD",
        "GL",
        "GA",
    }:
        raise ValueError("unsupported NMEA identifier")
    formatter = identifier[2:]
    if formatter == "GGA":
        if len(fields) < 15:
            raise ValueError("GGA has too few fields")
        quality = int(fields[6])
        position_available = all(fields[index] != "" for index in (2, 3, 4, 5))
        latitude = (
            _coordinate(fields[2], fields[3], 2) if position_available else None
        )
        longitude = (
            _coordinate(fields[4], fields[5], 3) if position_available else None
        )
        altitude = None
        if fields[9] and fields[11] and fields[10] == "M" and fields[12] == "M":
            altitude = float(fields[9]) + float(fields[11])
        return formatter, {
            "quality": quality,
            "satellites": int(fields[7]) if fields[7] else 0,
            "hdop": float(fields[8]) if fields[8] else None,
            "latitude_deg": latitude,
            "longitude_deg": longitude,
            "altitude_ellipsoid_m": altitude,
            "differential_age_sec": float(fields[13]) if fields[13] else None,
            "reference_station_id": fields[14],
        }
    if formatter == "GST":
        if len(fields) < 9 or any(not field for field in fields[6:9]):
            raise ValueError("GST uncertainty unavailable")
        values = [float(value) for value in fields[6:9]]
        if min(values) <= 0.0:
            raise ValueError("GST uncertainty must be positive")
        return formatter, {
            "latitude_stddev_m": values[0],
            "longitude_stddev_m": values[1],
            "altitude_stddev_m": values[2],
        }
    if formatter == "THS":
        if len(fields) < 3:
            raise ValueError("THS has too few fields")
        heading = float(fields[1]) if fields[1] else None
        if heading is not None and not 0.0 <= heading <= 360.0:
            raise ValueError("THS heading outside [0, 360]")
        return formatter, {"heading_true_deg": heading, "mode": fields[2]}
    return formatter, {}


def quaternion_rotation_matrix(quaternion_xyzw: Iterable[float]) -> np.ndarray:
    x, y, z, w = (float(value) for value in quaternion_xyzw)
    norm = math.sqrt(x * x + y * y + z * z + w * w)
    if not math.isfinite(norm) or norm < 1.0e-8:
        raise ValueError("invalid quaternion")
    x, y, z, w = x / norm, y / norm, z / norm, w / norm
    return np.array(
        [
            [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)],
            [2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)],
            [2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)],
        ],
        dtype=float,
    )


def rotation_matrix_from_rpy(rpy_rad: Iterable[float]) -> np.ndarray:
    roll, pitch, yaw = (float(value) for value in rpy_rad)
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return np.array(
        [
            [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr],
        ],
        dtype=float,
    )


def acceleration_at_base_origin(
    specific_force_imu: Iterable[float],
    quaternion_map_imu_xyzw: Iterable[float],
    angular_velocity_base: Iterable[float],
    angular_acceleration_base: Iterable[float],
    imu_translation_base_m: Iterable[float],
    imu_rotation_base_imu: np.ndarray,
    gravity_mps2: float,
) -> np.ndarray:
    """Remove gravity and the rigid-body lever-arm terms from an IMU sample."""
    force_imu = np.asarray(tuple(specific_force_imu), dtype=float)
    omega = np.asarray(tuple(angular_velocity_base), dtype=float)
    alpha = np.asarray(tuple(angular_acceleration_base), dtype=float)
    lever = np.asarray(tuple(imu_translation_base_m), dtype=float)
    rotation_map_imu = quaternion_rotation_matrix(quaternion_map_imu_xyzw)
    rotation_map_base = rotation_map_imu @ imu_rotation_base_imu.T
    acceleration_map_imu = rotation_map_imu @ force_imu + np.array(
        [0.0, 0.0, -float(gravity_mps2)]
    )
    acceleration_base_imu = rotation_map_base.T @ acceleration_map_imu
    return (
        acceleration_base_imu
        - np.cross(alpha, lever)
        - np.cross(omega, np.cross(omega, lever))
    )


def geodetic_to_ecef(latitude_deg: float, longitude_deg: float, height_m: float) -> np.ndarray:
    latitude = math.radians(latitude_deg)
    longitude = math.radians(longitude_deg)
    sin_latitude = math.sin(latitude)
    radius = WGS84_A_M / math.sqrt(1.0 - WGS84_E2 * sin_latitude * sin_latitude)
    return np.array(
        [
            (radius + height_m) * math.cos(latitude) * math.cos(longitude),
            (radius + height_m) * math.cos(latitude) * math.sin(longitude),
            (radius * (1.0 - WGS84_E2) + height_m) * sin_latitude,
        ]
    )


def geodetic_to_local_enu(
    latitude_deg: float,
    longitude_deg: float,
    height_m: float,
    origin: tuple[float, float, float],
) -> np.ndarray:
    origin_latitude, origin_longitude, origin_height = origin
    delta = geodetic_to_ecef(latitude_deg, longitude_deg, height_m) - geodetic_to_ecef(
        origin_latitude, origin_longitude, origin_height
    )
    latitude = math.radians(origin_latitude)
    longitude = math.radians(origin_longitude)
    rotation = np.array(
        [
            [-math.sin(longitude), math.cos(longitude), 0.0],
            [
                -math.sin(latitude) * math.cos(longitude),
                -math.sin(latitude) * math.sin(longitude),
                math.cos(latitude),
            ],
            [
                math.cos(latitude) * math.cos(longitude),
                math.cos(latitude) * math.sin(longitude),
                math.sin(latitude),
            ],
        ]
    )
    return rotation @ delta


def rolling_mean(
    values: np.ndarray,
    times: np.ndarray,
    window_sec: float,
    minimum_samples: int = 1,
) -> np.ndarray:
    result = np.full(values.shape, np.nan, dtype=float)
    left = 0
    running_sum = 0.0
    valid_count = 0
    for right in range(len(values)):
        if math.isfinite(float(values[right])):
            running_sum += float(values[right])
            valid_count += 1
        cutoff = float(times[right]) - window_sec
        while left < right and float(times[left]) < cutoff:
            if math.isfinite(float(values[left])):
                running_sum -= float(values[left])
                valid_count -= 1
            left += 1
        if valid_count >= minimum_samples:
            result[right] = running_sum / valid_count
    return result


def _finite_peak(values: np.ndarray, mode: str) -> float | None:
    finite = values[np.isfinite(values)]
    if finite.size == 0:
        return None
    if mode == "max":
        return float(np.max(finite))
    if mode == "min":
        return float(np.min(finite))
    if mode == "absolute":
        return float(np.max(np.abs(finite)))
    raise ValueError(f"unknown peak mode: {mode}")


def _nearest_index(times: np.ndarray, target: float) -> int | None:
    if times.size == 0:
        return None
    index = int(np.searchsorted(times, target))
    candidates = [candidate for candidate in (index - 1, index) if 0 <= candidate < len(times)]
    return min(candidates, key=lambda candidate: abs(float(times[candidate]) - target))


def _message_time(message: Any, bag_time_ns: int) -> float:
    del message
    return bag_time_ns * 1.0e-9


def read_rosbag(bag_directory: Path) -> dict[str, list[dict[str, Any]]]:
    try:
        import rosbag2_py
        from rclpy.serialization import deserialize_message
        from rosidl_runtime_py.utilities import get_message
    except ImportError as error:
        raise RuntimeError("ROS 2 Python bag libraries are unavailable") from error

    streams: dict[str, list[dict[str, Any]]] = {
        "imu": [],
        "velocity": [],
        "steering": [],
        "battery": [],
        "nmea": [],
        "corrections": [],
    }
    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=str(bag_directory), storage_id="sqlite3"),
        rosbag2_py.ConverterOptions("", ""),
    )
    topic_types = {topic.name: topic.type for topic in reader.get_all_topics_and_types()}
    message_types = {name: get_message(type_name) for name, type_name in topic_types.items()}
    while reader.has_next():
        topic, data, bag_time_ns = reader.read_next()
        if topic not in message_types:
            continue
        message = deserialize_message(data, message_types[topic])
        stamp = _message_time(message, bag_time_ns)
        if topic == "/sensing/imu/raw/imu_data":
            streams["imu"].append(
                {
                    "t": stamp,
                    "accel": [
                        message.linear_acceleration.x,
                        message.linear_acceleration.y,
                        message.linear_acceleration.z,
                    ],
                    "omega": [
                        message.angular_velocity.x,
                        message.angular_velocity.y,
                        message.angular_velocity.z,
                    ],
                    "quaternion": [
                        message.orientation.x,
                        message.orientation.y,
                        message.orientation.z,
                        message.orientation.w,
                    ],
                    "orientation_available": (
                        float(message.orientation_covariance[0]) != -1.0
                    ),
                }
            )
        elif topic == "/vehicle/status/velocity_status":
            streams["velocity"].append(
                {
                    "t": stamp,
                    "speed": message.longitudinal_velocity,
                    "adapter_yaw_rate": message.heading_rate,
                }
            )
        elif topic == "/vehicle/status/steering_status":
            streams["steering"].append(
                {"t": stamp, "steering": message.steering_tire_angle}
            )
        elif topic == "/vehicle/status/battery_state":
            streams["battery"].append(
                {"t": stamp, "voltage": message.voltage, "present": message.present}
            )
        elif topic == "/g90/raw/nmea_sentence":
            try:
                formatter, parsed = parse_nmea_sentence(message.sentence)
            except (ValueError, IndexError):
                streams["nmea"].append({"t": stamp, "formatter": "ERROR", "valid": False})
            else:
                streams["nmea"].append(
                    {"t": stamp, "formatter": formatter, "valid": True, **parsed}
                )
        elif topic == "/diagnostics":
            for status in message.status:
                if "G90 NTRIP corrections" not in status.name:
                    continue
                values = {item.key: item.value for item in status.values}
                streams["corrections"].append(
                    {
                        "t": stamp,
                        "level": byte_value(status.level),
                        "rtcm_fresh": values.get("rtcm_fresh") == "true",
                        "worker_alive": values.get("worker_alive") == "true",
                        "serial_open": values.get("serial_open") == "true",
                        "caster_connected": values.get("caster_connected") == "true",
                    }
                )
    return streams


def _array(stream: list[dict[str, Any]], key: str) -> np.ndarray:
    return np.asarray([sample[key] for sample in stream], dtype=float)


def build_gnss_track(
    nmea: list[dict[str, Any]], config: dict[str, Any]
) -> dict[str, Any]:
    vehicle = config["vehicle"]
    analysis = config["analysis"]
    max_pairing = float(analysis["maximum_sensor_pairing_sec"])
    max_diff_age = float(config["preflight"]["maximum_differential_age_sec"])
    gga_all = [sample for sample in nmea if sample.get("formatter") == "GGA"]
    gst = [sample for sample in nmea if sample.get("formatter") == "GST" and sample.get("valid")]
    ths = [
        sample
        for sample in nmea
        if sample.get("formatter") == "THS"
        and sample.get("valid")
        and sample.get("mode") == "A"
        and sample.get("heading_true_deg") is not None
    ]
    gst_times = _array(gst, "t") if gst else np.array([])
    ths_times = _array(ths, "t") if ths else np.array([])
    accepted: list[dict[str, Any]] = []
    for sample in gga_all:
        quality_ok = sample.get("quality") in (4, 5)
        diff_age = sample.get("differential_age_sec")
        gga_ok = (
            sample.get("valid")
            and quality_ok
            and sample.get("latitude_deg") is not None
            and sample.get("longitude_deg") is not None
            and sample.get("altitude_ellipsoid_m") is not None
            and diff_age is not None
            and 0.0 <= float(diff_age) <= max_diff_age
            and bool(sample.get("reference_station_id"))
        )
        gst_index = _nearest_index(gst_times, float(sample["t"]))
        ths_index = _nearest_index(ths_times, float(sample["t"]))
        if not gga_ok or gst_index is None or ths_index is None:
            continue
        if abs(float(gst_times[gst_index]) - float(sample["t"])) > max_pairing:
            continue
        if abs(float(ths_times[ths_index]) - float(sample["t"])) > max_pairing:
            continue
        accepted.append({**sample, "gst": gst[gst_index], "ths": ths[ths_index]})
    if not accepted:
        return {
            "t": np.array([]),
            "x": np.array([]),
            "y": np.array([]),
            "yaw": np.array([]),
            "speed": np.array([]),
            "yaw_rate": np.array([]),
            "accepted_count": 0,
            "gga_count": len(gga_all),
            "quality_counts": {},
            "horizontal_stddev": np.array([]),
            "differential_age": np.array([]),
        }

    origin = (
        float(accepted[0]["latitude_deg"]),
        float(accepted[0]["longitude_deg"]),
        float(accepted[0]["altitude_ellipsoid_m"]),
    )
    antenna_lever = np.asarray(vehicle["gnss_ant1_translation_base_m"], dtype=float)
    offset = float(vehicle["heading_mount_offset_deg"])
    positions = []
    yaws = []
    quality_counts: dict[str, int] = {}
    horizontal_stddev = []
    differential_age = []
    for sample in accepted:
        enu = geodetic_to_local_enu(
            float(sample["latitude_deg"]),
            float(sample["longitude_deg"]),
            float(sample["altitude_ellipsoid_m"]),
            origin,
        )
        yaw = heading_to_enu_yaw(float(sample["ths"]["heading_true_deg"]), offset)
        rotation = np.array(
            [[math.cos(yaw), -math.sin(yaw)], [math.sin(yaw), math.cos(yaw)]]
        )
        base_xy = enu[:2] - rotation @ antenna_lever[:2]
        positions.append(base_xy)
        yaws.append(yaw)
        label = str(sample["quality"])
        quality_counts[label] = quality_counts.get(label, 0) + 1
        horizontal_stddev.append(
            math.hypot(
                float(sample["gst"]["longitude_stddev_m"]),
                float(sample["gst"]["latitude_stddev_m"]),
            )
        )
        differential_age.append(float(sample["differential_age_sec"]))
    times = _array(accepted, "t")
    xy = np.asarray(positions)
    unwrapped_yaw = np.unwrap(np.asarray(yaws))
    if len(times) >= 2:
        east_velocity = np.gradient(xy[:, 0], times)
        north_velocity = np.gradient(xy[:, 1], times)
        speed = rolling_mean(
            np.hypot(east_velocity, north_velocity),
            times,
            float(analysis["sustained_window_sec"]),
            int(analysis["minimum_samples_per_window"]),
        )
        yaw_rate = rolling_mean(
            np.gradient(unwrapped_yaw, times),
            times,
            float(analysis["sustained_window_sec"]),
            int(analysis["minimum_samples_per_window"]),
        )
    else:
        speed = np.full(times.shape, np.nan)
        yaw_rate = np.full(times.shape, np.nan)
    return {
        "t": times,
        "x": xy[:, 0],
        "y": xy[:, 1],
        "yaw": np.asarray(yaws),
        "speed": speed,
        "yaw_rate": yaw_rate,
        "accepted_count": len(accepted),
        "gga_count": len(gga_all),
        "quality_counts": quality_counts,
        "horizontal_stddev": np.asarray(horizontal_stddev),
        "differential_age": np.asarray(differential_age),
        "origin": origin,
    }


def build_imu_series(
    imu: list[dict[str, Any]],
    velocity: list[dict[str, Any]],
    config: dict[str, Any],
) -> dict[str, Any]:
    times = _array(imu, "t")
    if len(times) < 3 or np.any(np.diff(times) <= 0.0):
        raise RuntimeError("IMU stream needs at least three strictly ordered samples")
    force = np.asarray([sample["accel"] for sample in imu], dtype=float)
    omega_imu = np.asarray([sample["omega"] for sample in imu], dtype=float)
    quaternions = np.asarray([sample["quaternion"] for sample in imu], dtype=float)
    vehicle = config["vehicle"]
    analysis = config["analysis"]
    rotation_base_imu = rotation_matrix_from_rpy(vehicle["imu_rotation_rpy_rad"])
    omega_base = (rotation_base_imu @ omega_imu.T).T
    short_window = float(analysis["short_window_sec"])
    minimum_samples = int(analysis["minimum_samples_per_window"])
    smoothed_omega = np.column_stack(
        [rolling_mean(omega_base[:, index], times, short_window) for index in range(3)]
    )
    for column in range(3):
        missing = ~np.isfinite(smoothed_omega[:, column])
        smoothed_omega[missing, column] = omega_base[missing, column]
    alpha = np.column_stack(
        [np.gradient(smoothed_omega[:, index], times) for index in range(3)]
    )
    acceleration = np.full(force.shape, np.nan)
    orientation_valid = np.zeros(len(times), dtype=bool)
    for index in range(len(times)):
        if not bool(imu[index].get("orientation_available", True)):
            continue
        try:
            acceleration[index] = acceleration_at_base_origin(
                force[index],
                quaternions[index],
                smoothed_omega[index],
                alpha[index],
                vehicle["imu_translation_base_m"],
                rotation_base_imu,
                float(vehicle["gravity_mps2"]),
            )
            orientation_valid[index] = True
        except ValueError:
            continue

    hall_times = _array(velocity, "t")
    if len(hall_times) < 3 or np.any(np.diff(hall_times) <= 0.0):
        raise RuntimeError(
            "Chassis velocity stream needs at least three strictly ordered samples"
        )
    hall_speed = np.abs(_array(velocity, "speed"))
    interpolated_speed = np.interp(times, hall_times, hall_speed, left=np.nan, right=np.nan)
    baseline_end = float(times[0]) + float(analysis["baseline_seconds"])
    baseline_mask = (
        (times <= baseline_end)
        & (interpolated_speed <= float(analysis["stationary_speed_mps"]))
        & orientation_valid
    )
    if int(np.count_nonzero(baseline_mask)) < minimum_samples:
        raise RuntimeError("recording lacks a stationary IMU baseline after S")
    acceleration_bias = np.nanmean(acceleration[baseline_mask], axis=0)
    gyro_bias = np.nanmean(omega_base[baseline_mask], axis=0)
    acceleration -= acceleration_bias
    omega_base -= gyro_bias

    maximum_acceleration = float(analysis["maximum_reasonable_acceleration_mps2"])
    maximum_yaw_rate = float(analysis["maximum_reasonable_yaw_rate_radps"])
    plausible = np.linalg.norm(acceleration, axis=1) <= maximum_acceleration
    plausible &= np.abs(omega_base[:, 2]) <= maximum_yaw_rate
    acceleration[~plausible] = np.nan
    omega_base[~plausible] = np.nan
    return {
        "t": times,
        "acceleration": acceleration,
        "omega": omega_base,
        "orientation_valid_fraction": float(np.mean(orientation_valid)),
        "plausible_fraction": float(np.mean(plausible)),
        "baseline_sample_count": int(np.count_nonzero(baseline_mask)),
        "acceleration_bias_mps2": acceleration_bias,
        "gyro_bias_radps": gyro_bias,
    }


def _stream_rate_and_gap(stream: list[dict[str, Any]]) -> dict[str, float | int | None]:
    if not stream:
        return {"count": 0, "rate_hz": None, "maximum_gap_sec": None}
    times = _array(stream, "t")
    duration = float(times[-1] - times[0])
    gaps = np.diff(times)
    return {
        "count": len(stream),
        "rate_hz": None if duration <= 0.0 else (len(stream) - 1) / duration,
        "maximum_gap_sec": None if gaps.size == 0 else float(np.max(gaps)),
    }


def _metric_windows(
    values: np.ndarray,
    times: np.ndarray,
    config: dict[str, Any],
    mode: str,
) -> dict[str, float | None]:
    analysis = config["analysis"]
    minimum_samples = int(analysis["minimum_samples_per_window"])
    short = rolling_mean(
        values, times, float(analysis["short_window_sec"]), minimum_samples
    )
    sustained = rolling_mean(
        values, times, float(analysis["sustained_window_sec"]), minimum_samples
    )
    return {
        "sample": _finite_peak(values, mode),
        "short": _finite_peak(short, mode),
        "sustained": _finite_peak(sustained, mode),
    }


def _safe_correlation(first: np.ndarray, second: np.ndarray) -> float | None:
    mask = np.isfinite(first) & np.isfinite(second)
    if int(np.count_nonzero(mask)) < 3:
        return None
    if np.std(first[mask]) <= 1.0e-12 or np.std(second[mask]) <= 1.0e-12:
        return None
    return float(np.corrcoef(first[mask], second[mask])[0, 1])


def _masked_window_peak(
    values: np.ndarray,
    times: np.ndarray,
    mask: np.ndarray,
    window_sec: float,
    minimum_samples: int,
    mode: str,
) -> float | None:
    if values.size != times.size or mask.size != times.size:
        raise ValueError("masked window inputs must have equal lengths")
    smoothed = np.full(values.shape, np.nan, dtype=float)
    left = 0
    for right in range(len(values)):
        cutoff = float(times[right]) - window_sec
        while left < right and float(times[left]) < cutoff:
            left += 1
        window = slice(left, right + 1)
        if (
            right - left + 1 >= minimum_samples
            and float(times[right]) - float(times[left]) >= window_sec * 0.95
            and bool(np.all(mask[window]))
            and bool(np.all(np.isfinite(values[window])))
        ):
            smoothed[right] = float(np.mean(values[window]))
    return _finite_peak(smoothed, mode)


def _turn_bin_statistics(
    *,
    sign: int,
    speed_minimum: float,
    speed_maximum: float,
    speed: np.ndarray,
    yaw_rate: np.ndarray,
    lateral_acceleration: np.ndarray,
    steering: np.ndarray,
    minimum_steering: float,
    full_lock_fraction: float,
    wheel_base: float,
    minimum_samples: int,
) -> dict[str, float | int | None]:
    signed_steering = steering * float(sign)
    directional = signed_steering[signed_steering > minimum_steering]
    if directional.size == 0:
        return {"sample_count": 0}
    observed_full_scale = float(np.percentile(directional, 99.0))
    selection_threshold = max(minimum_steering, observed_full_scale * full_lock_fraction)
    mask = (
        (signed_steering >= selection_threshold)
        & (speed >= speed_minimum)
        & (speed <= speed_maximum)
        & (yaw_rate * float(sign) > 0.05)
        & np.isfinite(lateral_acceleration)
    )
    radius = np.divide(
        speed,
        np.abs(yaw_rate),
        out=np.full(speed.shape, np.nan),
        where=mask,
    )
    plausible = mask & np.isfinite(radius) & (radius >= 0.5) & (radius <= 20.0)
    count = int(np.count_nonzero(plausible))
    if count < minimum_samples:
        return {
            "sample_count": count,
            "observed_steering_full_scale_rad": observed_full_scale,
            "selection_threshold_rad": selection_threshold,
        }
    effective_steering = np.arctan(
        wheel_base * np.abs(yaw_rate[plausible]) / speed[plausible]
    )
    return {
        "sample_count": count,
        "observed_steering_full_scale_rad": observed_full_scale,
        "selection_threshold_rad": selection_threshold,
        "median_speed_mps": float(np.median(speed[plausible])),
        "median_yaw_rate_radps": float(np.median(np.abs(yaw_rate[plausible]))),
        "median_radius_m": float(np.median(radius[plausible])),
        "median_effective_steering_rad": float(np.median(effective_steering)),
        "median_lateral_accel_mps2": float(
            np.median(np.abs(lateral_acceleration[plausible]))
        ),
        "p95_lateral_accel_mps2": float(
            np.percentile(np.abs(lateral_acceleration[plausible]), 95.0)
        ),
    }


def _round_down(value: float | None, step: float = 0.1) -> float | None:
    if not math.isfinite(step) or step <= 0.0:
        raise ValueError("round-down step must be finite and positive")
    if value is None or not math.isfinite(value) or value < 0.0:
        return None
    return round(math.floor((value + 1.0e-9) / step) * step, 12)


def build_profile_candidate(
    summary: dict[str, Any], config: dict[str, Any]
) -> dict[str, Any]:
    """Create an evidence-only worksheet; it is deliberately not product schema."""
    metrics = summary["metrics"]
    stable_straight = metrics["stable_straight_dynamics"]
    stable_turning = metrics["stable_turning_lateral_acceleration_mps2"]
    full_lock = metrics["full_lock_turns"]
    analysis = config["analysis"]
    speed_step = float(analysis.get("candidate_speed_round_down_step_mps", 0.1))
    acceleration_step = float(
        analysis.get("candidate_acceleration_round_down_step_mps2", 0.1)
    )
    steering_step = float(
        analysis.get("candidate_steering_round_down_step_rad", 0.001)
    )
    proposed_evidence = {
        "demonstrated_speed_mps": _round_down(
            metrics["maximum_speed_mps"]["value"], speed_step
        ),
        "demonstrated_longitudinal_accel_mps2": _round_down(
            stable_straight["imu_acceleration_mps2"], acceleration_step
        ),
        "demonstrated_braking_decel_mps2": _round_down(
            stable_straight["imu_braking_deceleration_mps2"], acceleration_step
        ),
        "demonstrated_lateral_accel_mps2": _round_down(
            stable_turning["value"], acceleration_step
        ),
    }
    dynamic_steering_evidence = {
        "method": "atan(wheel_base * abs(yaw_rate) / speed) during full-lock turns",
        "permitted_use": "diagnostic evidence only",
        "mechanical_steering_update_permitted": False,
        "representative_low_speed_equivalent_steering_rad": {
            "positive_left": _round_down(
                full_lock["positive_left"]["low_speed"].get(
                    "median_effective_steering_rad"
                ),
                steering_step,
            ),
            "negative_right": _round_down(
                full_lock["negative_right"]["low_speed"].get(
                    "median_effective_steering_rad"
                ),
                steering_step,
            ),
        },
        "full_lock_speed_bins": full_lock,
    }
    numeric_values = list(proposed_evidence.values()) + [
        dynamic_steering_evidence[
            "representative_low_speed_equivalent_steering_rad"
        ]["positive_left"],
        dynamic_steering_evidence[
            "representative_low_speed_equivalent_steering_rad"
        ]["negative_right"],
    ]
    complete = all(value is not None and value > 0.0 for value in numeric_values)
    return {
        "schema_version": 2,
        "kind": "autoracer_rc_vehicle_dynamics_profile_candidate",
        "review_status": (
            "COMPLETE_REVIEW_REQUIRED" if complete else "INCOMPLETE_REVIEW_REQUIRED"
        ),
        "approved": False,
        "auto_apply_permitted": False,
        "source_episode": None,
        "proposed_evidence": proposed_evidence,
        "dynamic_steering_evidence": dynamic_steering_evidence,
        "round_down_steps": {
            "speed_mps": speed_step,
            "acceleration_mps2": acceleration_step,
            "steering_rad": steering_step,
        },
        "limitations": [
            "This file is a single-Episode worksheet, not an approved "
            "product profile.",
            "Compare repeated Episodes and review surface, battery, GNSS, "
            "IMU and maneuver coverage.",
            "Copy only approved vehicle-wide capability values into product "
            "driving_profiles.yaml; no automatic write is allowed.",
            "Effective steering is inferred dynamically and is not a direct "
            "road-wheel angle measurement.",
            "Never use dynamic equivalent steering to replace or rescale the "
            "approved mechanical/command steering limit.",
        ],
    }


def calculate_summary(
    streams: dict[str, list[dict[str, Any]]], config: dict[str, Any]
) -> tuple[dict[str, Any], dict[str, np.ndarray]]:
    for required in ("imu", "velocity"):
        if not streams[required]:
            raise RuntimeError(f"required recording stream is empty: {required}")
    imu = build_imu_series(streams["imu"], streams["velocity"], config)
    gnss = build_gnss_track(streams["nmea"], config)
    velocity_times = _array(streams["velocity"], "t")
    speed = np.abs(_array(streams["velocity"], "speed"))
    adapter_yaw = _array(streams["velocity"], "adapter_yaw_rate")
    steering_times = (
        _array(streams["steering"], "t") if streams["steering"] else np.array([])
    )
    steering = (
        _array(streams["steering"], "steering")
        if streams["steering"]
        else np.array([])
    )
    battery_times = (
        _array(streams["battery"], "t") if streams["battery"] else np.array([])
    )
    battery_voltage = (
        _array(streams["battery"], "voltage")
        if streams["battery"]
        else np.array([])
    )
    if streams["battery"]:
        battery_present = np.asarray(
            [bool(sample["present"]) for sample in streams["battery"]], dtype=bool
        )
        battery_voltage[~battery_present] = np.nan

    imu_times = imu["t"]
    ax = imu["acceleration"][:, 0]
    ay = imu["acceleration"][:, 1]
    yaw_rate = imu["omega"][:, 2]
    combined = np.hypot(ax, ay)
    gravity = float(config["vehicle"]["gravity_mps2"])
    wheel_base = float(config["vehicle"].get("wheel_base_m", 0.600))
    analysis = config["analysis"]
    minimum_turn_speed = float(analysis["minimum_analysis_speed_mps"])
    minimum_turn_steering = float(analysis["minimum_turn_steering_rad"])
    capability_window = float(analysis.get("capability_window_sec", 1.0))
    full_lock_fraction = float(analysis.get("full_lock_selection_fraction", 0.90))
    straight_maximum_steering = float(
        analysis.get("straight_maximum_abs_steering_rad", 0.05)
    )
    straight_maximum_yaw_rate = float(
        analysis.get("straight_maximum_abs_yaw_rate_radps", 0.20)
    )
    low_speed_turn_minimum = float(
        analysis.get("low_speed_turn_minimum_mps", 0.30)
    )
    low_speed_turn_maximum = float(
        analysis.get("low_speed_turn_maximum_mps", 1.50)
    )
    high_speed_turn_minimum = float(
        analysis.get("high_speed_turn_minimum_mps", 2.50)
    )
    high_speed_turn_maximum = float(
        analysis.get("high_speed_turn_maximum_mps", 5.00)
    )
    minimum_stable_turn_samples = int(
        analysis.get("minimum_stable_turn_samples", 20)
    )
    minimum_window_samples = int(analysis["minimum_samples_per_window"])
    speed_on_imu = np.interp(imu_times, velocity_times, speed, left=np.nan, right=np.nan)
    steering_on_imu = (
        np.interp(imu_times, steering_times, steering, left=np.nan, right=np.nan)
        if steering_times.size
        else np.full(imu_times.shape, np.nan)
    )
    turn_mask = (speed_on_imu >= minimum_turn_speed) & (
        np.abs(steering_on_imu) >= minimum_turn_steering
    )
    left_ay = np.where(turn_mask & (steering_on_imu > 0.0), ay, np.nan)
    right_ay = np.where(turn_mask & (steering_on_imu < 0.0), -ay, np.nan)
    radius = np.divide(
        speed_on_imu,
        np.abs(yaw_rate),
        out=np.full(speed_on_imu.shape, np.nan),
        where=np.abs(yaw_rate) > 0.05,
    )
    radius[~turn_mask] = np.nan

    hall_gnss_rmse = None
    hall_gnss_median_error = None
    if len(gnss["t"]) >= 2:
        gnss_speed_on_hall = np.interp(
            velocity_times, gnss["t"], gnss["speed"], left=np.nan, right=np.nan
        )
        mask = np.isfinite(gnss_speed_on_hall) & np.isfinite(speed)
        if np.count_nonzero(mask) >= 3:
            errors = speed[mask] - gnss_speed_on_hall[mask]
            hall_gnss_rmse = float(math.sqrt(np.mean(errors * errors)))
            hall_gnss_median_error = float(np.median(np.abs(errors)))
    imu_on_hall = np.interp(
        velocity_times, imu_times, yaw_rate, left=np.nan, right=np.nan
    )
    steering_on_hall = (
        np.interp(
            velocity_times, steering_times, steering, left=np.nan, right=np.nan
        )
        if steering_times.size
        else np.full(velocity_times.shape, np.nan)
    )

    straight_imu_mask = (
        (speed_on_imu >= minimum_turn_speed)
        & (np.abs(steering_on_imu) <= straight_maximum_steering)
        & (np.abs(yaw_rate) <= straight_maximum_yaw_rate)
    )
    stable_imu_acceleration = _masked_window_peak(
        ax,
        imu_times,
        straight_imu_mask,
        capability_window,
        minimum_window_samples,
        "max",
    )
    stable_imu_braking_signed = _masked_window_peak(
        ax,
        imu_times,
        straight_imu_mask,
        capability_window,
        minimum_window_samples,
        "min",
    )
    stable_imu_braking = (
        None
        if stable_imu_braking_signed is None
        else max(0.0, -stable_imu_braking_signed)
    )
    stable_turning_lateral = _masked_window_peak(
        ay,
        imu_times,
        turn_mask & (np.abs(yaw_rate) > 0.05),
        capability_window,
        minimum_window_samples,
        "absolute",
    )

    hall_acceleration = np.full(speed.shape, np.nan)
    if velocity_times.size >= 2:
        hall_dt = np.diff(velocity_times)
        hall_dv = np.diff(speed)
        valid_hall_dt = np.isfinite(hall_dt) & (hall_dt > 1.0e-6)
        valid_hall_indices = np.flatnonzero(valid_hall_dt) + 1
        hall_acceleration[valid_hall_indices] = (
            hall_dv[valid_hall_dt] / hall_dt[valid_hall_dt]
        )
    straight_hall_mask = (
        (speed >= minimum_turn_speed)
        & (np.abs(steering_on_hall) <= straight_maximum_steering)
        & (np.abs(imu_on_hall) <= straight_maximum_yaw_rate)
    )
    stable_hall_acceleration = _masked_window_peak(
        hall_acceleration,
        velocity_times,
        straight_hall_mask,
        capability_window,
        minimum_window_samples,
        "max",
    )
    stable_hall_braking_signed = _masked_window_peak(
        hall_acceleration,
        velocity_times,
        straight_hall_mask,
        capability_window,
        minimum_window_samples,
        "min",
    )
    stable_hall_braking = (
        None
        if stable_hall_braking_signed is None
        else max(0.0, -stable_hall_braking_signed)
    )

    full_lock_turns: dict[str, dict[str, dict[str, float | int | None]]] = {}
    for direction_name, sign in (("positive_left", 1), ("negative_right", -1)):
        full_lock_turns[direction_name] = {
            "low_speed": _turn_bin_statistics(
                sign=sign,
                speed_minimum=low_speed_turn_minimum,
                speed_maximum=low_speed_turn_maximum,
                speed=speed_on_imu,
                yaw_rate=yaw_rate,
                lateral_acceleration=ay,
                steering=steering_on_imu,
                minimum_steering=minimum_turn_steering,
                full_lock_fraction=full_lock_fraction,
                wheel_base=wheel_base,
                minimum_samples=minimum_stable_turn_samples,
            ),
            "high_speed": _turn_bin_statistics(
                sign=sign,
                speed_minimum=high_speed_turn_minimum,
                speed_maximum=high_speed_turn_maximum,
                speed=speed_on_imu,
                yaw_rate=yaw_rate,
                lateral_acceleration=ay,
                steering=steering_on_imu,
                minimum_steering=minimum_turn_steering,
                full_lock_fraction=full_lock_fraction,
                wheel_base=wheel_base,
                minimum_samples=minimum_stable_turn_samples,
            ),
        }

    valid_battery = battery_voltage[np.isfinite(battery_voltage)]
    battery_max = float(np.max(valid_battery)) if valid_battery.size else None
    battery_min = float(np.min(valid_battery)) if valid_battery.size else None
    battery_sag = (
        None if battery_max is None or battery_min is None else battery_max - battery_min
    )
    correction_count = len(streams["corrections"])
    correction_fresh_count = sum(
        bool(sample["rtcm_fresh"]) for sample in streams["corrections"]
    )
    gga_count = int(gnss["gga_count"])
    accepted_gnss = int(gnss["accepted_count"])
    quality = {
        "streams": {
            name: _stream_rate_and_gap(streams[name])
            for name in ("imu", "velocity", "steering", "battery", "nmea", "corrections")
        },
        "imu_orientation_valid_fraction": imu["orientation_valid_fraction"],
        "imu_plausible_fraction": imu["plausible_fraction"],
        "imu_baseline_sample_count": imu["baseline_sample_count"],
        "imu_acceleration_bias_mps2": imu["acceleration_bias_mps2"].tolist(),
        "imu_gyro_bias_radps": imu["gyro_bias_radps"].tolist(),
        "gnss_accepted_epoch_count": accepted_gnss,
        "gnss_gga_epoch_count": gga_count,
        "gnss_accepted_fraction": None if gga_count == 0 else accepted_gnss / gga_count,
        "gnss_quality_counts": gnss["quality_counts"],
        "gnss_horizontal_stddev_mean_m": (
            None
            if gnss["horizontal_stddev"].size == 0
            else float(np.mean(gnss["horizontal_stddev"]))
        ),
        "gnss_horizontal_stddev_maximum_m": (
            None
            if gnss["horizontal_stddev"].size == 0
            else float(np.max(gnss["horizontal_stddev"]))
        ),
        "gnss_differential_age_maximum_sec": (
            None
            if gnss["differential_age"].size == 0
            else float(np.max(gnss["differential_age"]))
        ),
        "ntrip_rtcm_fresh_fraction": (
            None if correction_count == 0 else correction_fresh_count / correction_count
        ),
    }
    degraded_reasons = []
    if quality["imu_orientation_valid_fraction"] < 0.99:
        degraded_reasons.append("some IMU samples had invalid orientation")
    if accepted_gnss < 3:
        degraded_reasons.append("fewer than three fully paired RTK/GST/THS epochs")
    if correction_count == 0 or correction_fresh_count < correction_count:
        degraded_reasons.append("RTCM diagnostics were missing or not continuously fresh")
    if quality["imu_plausible_fraction"] < 0.99:
        degraded_reasons.append("implausible IMU samples were excluded")
    for optional_stream in ("steering", "battery", "nmea"):
        if not streams[optional_stream]:
            degraded_reasons.append(
                f"optional audit stream was empty: {optional_stream}"
            )
    maneuver_coverage = {
        "stable_straight_acceleration_1s": (
            stable_imu_acceleration is not None and stable_imu_acceleration > 0.0
        ),
        "stable_straight_braking_1s": (
            stable_imu_braking is not None and stable_imu_braking > 0.0
        ),
        "stable_turning_lateral_1s": (
            stable_turning_lateral is not None and stable_turning_lateral > 0.0
        ),
    }
    for direction_name, bins in full_lock_turns.items():
        for speed_name, values in bins.items():
            maneuver_coverage[f"full_lock_{direction_name}_{speed_name}"] = (
                int(values.get("sample_count", 0)) >= minimum_stable_turn_samples
            )
    for maneuver, covered in maneuver_coverage.items():
        if not covered:
            degraded_reasons.append(f"required maneuver evidence missing: {maneuver}")
    quality["maneuver_coverage"] = maneuver_coverage

    summary = {
        "schema_version": 1,
        "kind": "vehicle_dynamics_measurement",
        "status": "PASS" if not degraded_reasons else "DEGRADED",
        "authoritative_offline_analysis": True,
        "generated_at": datetime.now().astimezone().isoformat(timespec="seconds"),
        "degraded_reasons": degraded_reasons,
        "metrics": {
            "maximum_speed_mps": {
                "value": _finite_peak(speed, "max"),
                "source": "firmware chassis speed magnitude (ESC on current firmware; Hall magnitude on legacy recordings)",
            },
            "longitudinal_acceleration_mps2": {
                **_metric_windows(ax, imu_times, config, "max"),
                "source": "IMU gravity/bias/lever-arm corrected",
            },
            "braking_deceleration_mps2": {
                **{
                    key: None if value is None else max(0.0, -value)
                    for key, value in _metric_windows(ax, imu_times, config, "min").items()
                },
                "source": "IMU gravity/bias/lever-arm corrected",
            },
            "stable_straight_dynamics": {
                "window_sec": capability_window,
                "imu_acceleration_mps2": stable_imu_acceleration,
                "imu_braking_deceleration_mps2": stable_imu_braking,
                "hall_acceleration_mps2": stable_hall_acceleration,
                "hall_braking_deceleration_mps2": stable_hall_braking,
                "selection": (
                    f"speed >= {minimum_turn_speed:.3f} m/s, "
                    f"|steering| <= {straight_maximum_steering:.3f} rad, "
                    f"|yaw_rate| <= {straight_maximum_yaw_rate:.3f} rad/s"
                ),
                "primary_source": "IMU gravity/bias/lever-arm corrected",
                "audit_source": "firmware chassis speed derivative (legacy hall_* report keys retained)",
            },
            "absolute_lateral_acceleration_mps2": {
                **_metric_windows(ay, imu_times, config, "absolute"),
                "source": "IMU gravity/bias/lever-arm corrected",
            },
            "left_turn_lateral_acceleration_mps2": {
                **_metric_windows(left_ay, imu_times, config, "max"),
                "source": "IMU, positive steering selection",
            },
            "right_turn_lateral_acceleration_mps2": {
                **_metric_windows(right_ay, imu_times, config, "max"),
                "source": "IMU, negative steering selection",
            },
            "stable_turning_lateral_acceleration_mps2": {
                "window_sec": capability_window,
                "value": stable_turning_lateral,
                "source": "IMU under speed/steering/yaw turn selection",
            },
            "full_lock_turns": full_lock_turns,
            "combined_acceleration_g": {
                **{
                    key: None if value is None else value / gravity
                    for key, value in _metric_windows(combined, imu_times, config, "max").items()
                },
                "source": "sqrt(ax^2 + ay^2) / g",
            },
            "absolute_yaw_rate_radps": {
                **_metric_windows(yaw_rate, imu_times, config, "absolute"),
                "source": "IMU gyro",
            },
            "minimum_turn_radius_m": {
                "value": _finite_peak(radius, "min"),
                "source": "chassis speed / IMU yaw rate under turn selection",
            },
            "battery_voltage_v": {
                "maximum": battery_max,
                "minimum": battery_min,
                "sag": battery_sag,
                "source": "optional battery telemetry; unavailable in ESC/PWM A1 layout",
            },
        },
        "cross_sensor_audit": {
            "gnss_maximum_speed_mps": _finite_peak(gnss["speed"], "max"),
            "hall_vs_gnss_speed_rmse_mps": hall_gnss_rmse,
            "hall_vs_gnss_speed_median_absolute_error_mps": hall_gnss_median_error,
            "adapter_kinematic_vs_imu_yaw_rate_correlation": _safe_correlation(
                adapter_yaw, imu_on_hall
            ),
            "steering_vs_imu_yaw_rate_correlation": _safe_correlation(
                steering_on_hall, imu_on_hall
            ),
        },
        "quality": quality,
        "interpretation_limits": [
            "Throttle and brake input percentages are unavailable in the "
            "locked firmware telemetry.",
            "Chassis speed direction is firmware-inferred during manual driving; "
            "maximum speed uses magnitude.",
            "Steering is a PWM-mapping estimate, not a measured road-wheel angle.",
            "Adapter yaw rate is kinematic; IMU yaw rate is the primary measured audit source.",
            "No value is written back to a product driving profile automatically.",
        ],
    }
    summary["profile_candidate"] = build_profile_candidate(summary, config)
    arrays = {
        "imu_t": imu_times,
        "ax": ax,
        "ay": ay,
        "combined_g": combined / gravity,
        "yaw_rate": yaw_rate,
        "velocity_t": velocity_times,
        "speed": speed,
        "signed_speed": _array(streams["velocity"], "speed"),
        "adapter_yaw": adapter_yaw,
        "steering_t": steering_times,
        "steering": steering,
        "battery_t": battery_times,
        "battery": battery_voltage,
        "gnss_t": gnss["t"],
        "gnss_x": gnss["x"],
        "gnss_y": gnss["y"],
        "gnss_speed": gnss["speed"],
        "gnss_horizontal_stddev": gnss["horizontal_stddev"],
    }
    return summary, arrays


def _relative_time(values: np.ndarray, origin: float) -> np.ndarray:
    return values - origin


def write_plots(episode: Path, arrays: dict[str, np.ndarray]) -> None:
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    nonempty_times = [
        arrays[key]
        for key in ("imu_t", "velocity_t", "steering_t", "battery_t", "gnss_t")
        if arrays[key].size
    ]
    origin = min(float(values[0]) for values in nonempty_times)
    figure, axes = plt.subplots(4, 1, figsize=(12, 11), sharex=True)
    axes[0].plot(
        _relative_time(arrays["velocity_t"], origin),
        arrays["speed"],
        label="chassis |speed|",
    )
    if arrays["gnss_t"].size:
        axes[0].plot(
            _relative_time(arrays["gnss_t"], origin),
            arrays["gnss_speed"],
            label="RTK speed audit",
            alpha=0.75,
        )
    axes[0].set_ylabel("speed (m/s)")
    axes[0].legend(loc="upper right")
    axes[0].grid(True)
    axes[1].plot(_relative_time(arrays["imu_t"], origin), arrays["ax"], label="longitudinal")
    axes[1].plot(_relative_time(arrays["imu_t"], origin), arrays["ay"], label="lateral")
    axes[1].set_ylabel("acceleration (m/s²)")
    axes[1].legend(loc="upper right")
    axes[1].grid(True)
    axes[2].plot(
        _relative_time(arrays["steering_t"], origin),
        arrays["steering"],
        label="PWM steering estimate",
    )
    axes[2].plot(_relative_time(arrays["imu_t"], origin), arrays["yaw_rate"], label="IMU yaw rate")
    axes[2].set_ylabel("rad / rad/s")
    axes[2].legend(loc="upper right")
    axes[2].grid(True)
    axes[3].plot(_relative_time(arrays["battery_t"], origin), arrays["battery"], label="battery")
    axes[3].set_ylabel("voltage (V)")
    axes[3].set_xlabel("recording time (s)")
    axes[3].grid(True)
    figure.tight_layout()
    figure.savefig(episode / "telemetry.png", dpi=150)
    plt.close(figure)

    figure, axis = plt.subplots(figsize=(8, 8))
    axis.scatter(arrays["ay"] / 9.80665, arrays["ax"] / 9.80665, s=3, alpha=0.35)
    axis.axhline(0.0, color="black", linewidth=0.5)
    axis.axvline(0.0, color="black", linewidth=0.5)
    axis.set_xlabel("lateral acceleration (g)")
    axis.set_ylabel("longitudinal acceleration (g)")
    axis.set_title("GG diagram")
    axis.grid(True)
    axis.set_aspect("equal", adjustable="datalim")
    figure.tight_layout()
    figure.savefig(episode / "gg_diagram.png", dpi=150)
    plt.close(figure)

    figure, axis = plt.subplots(figsize=(10, 8))
    capability_path = episode / "vehicle_capabilities.json"
    measured = json.loads(capability_path.read_text()) if capability_path.is_file() else {}
    points = [point for row in measured.get("speed_bins", []) for point in row.get("points", [])]
    if points:
        v, ax_observed, ay_observed = np.asarray(points).T
        scatter = axis.scatter(ay_observed, ax_observed, c=v, s=8)
        figure.colorbar(scatter, ax=axis, label="speed (m/s)", shrink=0.65)
    axis.set_xlabel("lateral acceleration (m/s²)")
    axis.set_ylabel("longitudinal acceleration (m/s²)")
    axis.set_title("GGV observations (colour = speed) — not certified physical limits")
    axis.grid(True)
    figure.savefig(episode / "ggv_diagram.png", dpi=150)
    plt.close(figure)

    figure, axis = plt.subplots(figsize=(9, 8))
    if arrays["gnss_x"].size:
        scatter = axis.scatter(
            arrays["gnss_x"], arrays["gnss_y"], c=arrays["gnss_speed"], s=9
        )
        figure.colorbar(scatter, ax=axis, label="RTK-derived speed (m/s)")
        axis.set_aspect("equal", adjustable="datalim")
    else:
        axis.text(0.5, 0.5, "No fully valid RTK/GST/THS track", ha="center", va="center")
    axis.set_xlabel("local east (m)")
    axis.set_ylabel("local north (m)")
    axis.set_title("base_link trajectory from G90 ANT1")
    axis.grid(True)
    figure.tight_layout()
    figure.savefig(episode / "trajectory.png", dpi=150)
    plt.close(figure)


def _flatten(prefix: str, value: Any) -> Iterable[tuple[str, Any]]:
    if isinstance(value, dict):
        for key, child in value.items():
            child_prefix = f"{prefix}.{key}" if prefix else str(key)
            yield from _flatten(child_prefix, child)
    elif isinstance(value, (str, int, float, bool)) or value is None:
        yield prefix, value


def build_measured_dynamics(arrays: dict, config: dict) -> dict:
    """Summarize observed forward-driving capability without enforcing a manoeuvre sequence."""
    analysis = config["analysis"]
    settings = config.get("planning_export", {})
    width = float(settings.get("speed_bin_width_mps", 0.5))
    margin = float(settings.get("planning_fraction", 0.8))
    minimum_blocks = int(settings.get("minimum_blocks_per_metric", 3))
    if not 0.1 <= width <= 2.0 or not 0 < margin < 1 or minimum_blocks < 3:
        raise ValueError("invalid planning_export settings")
    t = arrays["imu_t"]
    if len(t) < 2 or not np.all(np.isfinite(t)) or not np.all(np.diff(t) > 0):
        raise ValueError("GGV requires increasing finite IMU timestamps")

    def paired(times, values):
        if (len(times) < 2 or len(times) != len(values)
                or not np.all(np.isfinite(times)) or not np.all(np.diff(times) > 0)):
            return np.full(t.shape, np.nan)
        result = np.interp(t, times, values, left=np.nan, right=np.nan)
        right = np.clip(np.searchsorted(times, t), 1, len(times) - 1)
        # Never interpolate through sensor dropouts.
        result[times[right] - times[right - 1] > float(analysis["maximum_sensor_pairing_sec"])] = np.nan
        return result

    hall = paired(arrays["velocity_t"], arrays["speed"])
    forward = paired(arrays["velocity_t"], arrays["signed_speed"]) > 0
    steering = paired(arrays["steering_t"], arrays["steering"])
    gt = arrays["gnss_t"]
    # Centred position differences avoid assigning a trailing speed average to
    # the current IMU sample during acceleration and braking.
    if len(gt) >= 3 and np.all(np.diff(gt) > 0):
        ground = np.hypot(np.gradient(arrays["gnss_x"], gt), np.gradient(arrays["gnss_y"], gt))
        gaps = np.diff(gt) > float(analysis["maximum_sensor_pairing_sec"])
        bad = np.r_[gaps, False] | np.r_[False, gaps]
        uncertainty = arrays.get("gnss_horizontal_stddev", np.full(gt.shape, np.nan))
        bad |= ~np.isfinite(uncertainty) | (uncertainty > float(settings.get("maximum_gnss_stddev_m", 0.1)))
        ground[bad] = np.nan
    else:
        ground = np.full(gt.shape, np.nan)
    speed = paired(gt, ground)
    ground_accel = paired(gt, np.gradient(ground, gt)) if len(gt) >= 3 and np.all(np.diff(gt) > 0) else np.full(t.shape, np.nan)
    ax, ay, yaw = arrays["ax"], arrays["ay"], arrays["yaw_rate"]
    valid = (forward & np.isfinite(speed) & np.isfinite(hall)
             & np.isfinite(ax) & np.isfinite(ay) & np.isfinite(yaw)
             & (speed >= 0.15) & (np.abs(speed - hall) <= np.maximum(0.4, speed * 0.15))
             & np.isfinite(ground_accel) & (np.abs(ax-ground_accel) <= np.maximum(0.75, np.abs(ax)*0.5)))
    straight = (valid & (np.abs(steering) <= analysis["straight_maximum_abs_steering_rad"])
                & (np.abs(yaw) <= analysis["straight_maximum_abs_yaw_rate_radps"]))
    turning = (valid
               & (np.abs(ay - speed * yaw) <= np.maximum(0.4, np.abs(ay) * 0.3)))
    masks = {
        "accel_mps2": straight & (ax >= 0.15),
        "brake_mps2": straight & (ax <= -0.15),
        "left_ay_mps2": turning & (yaw > 0.02) & (ay > 0.03),
        "right_ay_mps2": turning & (yaw < -0.02) & (ay < -0.03),
    }
    actions = {"straight_accel": masks["accel_mps2"], "straight_brake": masks["brake_mps2"]}
    for side, sign in (("left", 1), ("right", -1)):
        for action, direction in (("accel", 1), ("brake", -1)):
            actions[f"{side}_{action}"] = (turning & (sign*yaw > 0.02)
                & (sign*ay > 0.03) & (direction*ax >= 0.15))
    maximum = float(np.max(speed[valid])) if np.any(valid) else 0.0
    # A partial final bin is retained for reporting, never extrapolated to its upper edge.
    count = min(1000, max(1, int(math.ceil(maximum / width))))
    blocks = np.floor((t - t[0]) / 0.1).astype(int)
    def block_points(mask):
        indices = np.flatnonzero(mask)
        boundaries = np.flatnonzero(np.diff(blocks[indices])) + 1
        result = []
        for members in np.split(indices, boundaries):
            # A handful of samples is not a complete 100 ms observation.
            if (len(members) >= 8 and t[members[-1]]-t[members[0]] >= 0.08-1e-8
                    and np.max(np.diff(t[members])) <= 0.025):
                result.append([float(np.median(value[members])) for value in (speed, ax, ay)])
        return result
    rows = []
    missing = []
    for index in range(count):
        low, high = index * width, min((index + 1) * width, maximum)
        if high <= low:
            high = low + width
        row = {"speed_min_mps": low, "speed_max_mps": high, "observations": {}}
        for key, mask in masks.items():
            selected = mask & (speed >= low) & (speed < high)
            points = block_points(selected)
            component = 1 if key in ("accel_mps2", "brake_mps2") else 2
            medians = [abs(point[component]) for point in points]
            observed = float(np.percentile(medians, 90)) if len(medians) >= minimum_blocks else None
            row[key] = observed * margin if observed is not None else None
            row["observations"][key] = {
                "blocks_100ms": len(medians), "observed_p90_mps2": observed,
                "sample_count": int(np.count_nonzero(selected)),
            }
            if observed is None:
                missing.append(f"{low:.2f}–{high:.2f} m/s: {key}")
        row["points"] = []
        row["combined_coverage"] = {}
        for name, mask in actions.items():
            points = block_points(mask & (speed >= low) & (speed < high))
            row["combined_coverage"][name] = len(points)
            if len(points) >= minimum_blocks:
                row["points"].extend(points)
            else:
                missing.append(f"{low:.2f}–{high:.2f} m/s: {name}")
        row["complete"] = all(n >= minimum_blocks for n in row["combined_coverage"].values())
        rows.append(row)
    ceiling = 0.0
    for row in rows:
        if not row["complete"]:
            break
        ceiling = row["speed_max_mps"]
    return {
        "schema_version": 2, "kind": "measured_ggv",
        "status": "USABLE_WITHIN_COVERAGE" if ceiling > 0 else "INSUFFICIENT_COVERAGE",
        "generated_at": datetime.now().astimezone().isoformat(timespec="seconds"),
        "planning_max_speed_mps": ceiling,
        "planning_fraction": margin, "speed_bins": rows, "missing_coverage": missing,
        "interpretation": {
            "quantity": "observed capability; full input and physical maxima are not verified",
            "speed_source": "GNSS centred position derivative, cross-checked against chassis speed (ESC on current firmware)",
            "aggregation": "p90 of 100 ms block medians within each speed bin",
            "low_speed": "first bin also applies to launch/stop below the 0.15 m/s analysis floor",
            "combined_load": "simultaneous 100 ms median [speed, ax, ay] observations; both turning directions and both longitudinal signs required",
            "model": "convex hull in (ay/speed^2, ax), scaled by planning_fraction; constant curvature capability within each speed band is an approximation, not a certified inner friction bound",
            "battery": "recorded only, not a model input",
            "unknown_bins": "null; no interpolation across gaps or extrapolation above coverage",
        },
    }


def write_outputs(
    episode: Path, summary: dict[str, Any], arrays: dict[str, np.ndarray]
) -> None:
    (episode / "summary.json").write_text(
        json.dumps(summary, indent=2, sort_keys=True, allow_nan=False) + "\n",
        encoding="utf-8",
    )
    with (episode / "summary.csv").open("w", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream)
        writer.writerow(["field", "value"])
        writer.writerows(_flatten("", summary))
    candidate = summary.get("profile_candidate")
    measured = summary.get("measured_dynamics")
    if measured is not None:
        (episode / "vehicle_capabilities.json").write_text(
            json.dumps(measured, indent=2, allow_nan=False) + "\n", encoding="utf-8"
        )
    if isinstance(candidate, dict):
        (episode / "profile_candidate.yaml").write_text(
            yaml.safe_dump(candidate, sort_keys=False, allow_unicode=True),
            encoding="utf-8",
        )
    write_plots(episode, arrays)
    metric_rows = "\n".join(
        f"<tr><td>{html.escape(field)}</td><td>{html.escape(str(value))}</td></tr>"
        for field, value in _flatten("metrics", summary["metrics"])
    )
    quality_rows = "\n".join(
        f"<tr><td>{html.escape(field)}</td><td>{html.escape(str(value))}</td></tr>"
        for field, value in _flatten("quality", summary["quality"])
    )
    limitations = "\n".join(
        f"<li>{html.escape(value)}</li>" for value in summary["interpretation_limits"]
    )
    candidate_section = ""
    measured_section = ""
    if measured is not None:
        measured_section = (
            '<h2>Planning capability file</h2><p><a href="vehicle_capabilities.json">'
            'vehicle_capabilities.json</a> — automatically consumed by menu 7. '
            f'Status: {html.escape(measured["status"])}. '
            f'Contiguous speed coverage: 0–{measured["planning_max_speed_mps"]:.2f} m/s. '
            'Observed capabilities with a planning margin; not verified physical maxima. '
            'Existing product limits also apply. Missing bins are listed in the file.</p>'
        )
    if isinstance(candidate, dict):
        candidate_rows = "\n".join(
            f"<tr><td>{html.escape(field)}</td><td>{html.escape(str(value))}</td></tr>"
            for field, value in _flatten("profile_candidate", candidate)
        )
        candidate_section = (
            "<h2>Evidence-only profile candidate</h2>"
            "<p>This worksheet requires human review and is never applied automatically.</p>"
            f"<table><tr><th>Field</th><th>Value</th></tr>{candidate_rows}</table>"
        )
    document = f"""<!doctype html>
<html lang="en"><head><meta charset="utf-8">
<title>Autoracer RC vehicle dynamics</title>
<style>
body{{font-family:sans-serif;max-width:1200px;margin:2rem auto;padding:0 1rem}}
table{{border-collapse:collapse;width:100%}}
td,th{{border:1px solid #ccc;padding:.35rem;text-align:left}}
img{{max-width:100%;height:auto}}
.status{{font-size:1.4rem}}
</style>
</head><body>
<h1>Autoracer RC vehicle dynamics</h1>
{measured_section}
<p class="status">Offline result: <strong>{html.escape(summary['status'])}</strong></p>
<p>Generated {html.escape(summary['generated_at'])}. Offline analysis is
authoritative; the terminal dashboard is provisional.</p>
<h2>Metrics</h2><table><tr><th>Field</th><th>Value</th></tr>{metric_rows}</table>
<h2>Telemetry</h2><img src="telemetry.png" alt="telemetry">
<h2>GG diagram</h2><img src="gg_diagram.png" alt="GG diagram">
<h2>GGV observations</h2><img src="ggv_diagram.png" alt="GGV observations">
<h2>RTK trajectory</h2><img src="trajectory.png" alt="trajectory">
<h2>Data quality</h2><table><tr><th>Field</th><th>Value</th></tr>{quality_rows}</table>
{candidate_section}
<h2>Interpretation limits</h2><ul>{limitations}</ul>
</body></html>"""
    (episode / "report.html").write_text(document + "\n", encoding="utf-8")


def analyze_episode(episode: Path, config_path: Path) -> dict[str, Any]:
    config = yaml.safe_load(config_path.read_text(encoding="utf-8"))
    if config.get("mode") != "vehicle_dynamics":
        raise RuntimeError("analysis config mode is not vehicle_dynamics")
    bag_directory = episode / "raw" / "rosbag2"
    if not (bag_directory / "metadata.yaml").is_file():
        raise RuntimeError(f"sealed rosbag metadata is missing: {bag_directory}")
    hashes_path = episode / "manifests/raw_sha256.txt"
    if not hashes_path.is_file():
        raise RuntimeError("sealed raw-data hash manifest is missing")
    verified_paths = set()
    for line in hashes_path.read_text().splitlines():
        expected, relative = line.split(maxsplit=1)
        raw_path = (episode / relative.lstrip("*")).resolve()
        if not raw_path.is_relative_to((episode / "raw").resolve()):
            raise RuntimeError("raw-data hash path escapes the Episode")
        digest = hashlib.sha256()
        with raw_path.open("rb") as stream:
            for chunk in iter(lambda: stream.read(1024*1024), b""):
                digest.update(chunk)
        if digest.hexdigest() != expected:
            raise RuntimeError(f"raw-data hash mismatch: {relative}")
        verified_paths.add(raw_path)
    if verified_paths != {p.resolve() for p in (episode / "raw").rglob("*") if p.is_file()}:
        raise RuntimeError("raw-data hash manifest does not cover every input file")
    streams = read_rosbag(bag_directory)
    summary, arrays = calculate_summary(streams, config)
    summary["measured_dynamics"] = build_measured_dynamics(arrays, config)
    quality = summary.get("quality", {})
    if any(quality.get(key) is None or quality[key] < threshold for key, threshold in (
        ("imu_orientation_valid_fraction", 0.99), ("imu_plausible_fraction", 0.99),
        ("ntrip_rtcm_fresh_fraction", 1.0),
    )):
        summary["measured_dynamics"]["status"] = "INVALID_DATA_QUALITY"
    summary["measured_dynamics"]["quality"] = quality
    summary["measured_dynamics"]["analysis_source_sha256"] = hashlib.sha256(Path(__file__).read_bytes()).hexdigest()
    summary["measured_dynamics"]["analysis_config_sha256"] = hashlib.sha256(config_path.read_bytes()).hexdigest()
    manifest_path = episode / "manifests" / "session_manifest.json"
    if manifest_path.is_file():
        manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
        summary["episode"] = {
            "session_id": manifest.get("session_id"),
            "product_head": manifest.get("product", {}).get("head"),
            "firmware_baseline": manifest.get("firmware_baseline"),
            "profile_id": manifest.get("profile_id"),
            "surface": manifest.get("surface"),
            "raw_sha256_manifest": (episode / "manifests/raw_sha256.txt").read_text()
                if (episode / "manifests/raw_sha256.txt").is_file() else None,
        }
        summary["profile_candidate"]["source_episode"] = summary["episode"]
        summary["measured_dynamics"]["source_episode"] = summary["episode"]
    write_outputs(episode, summary, arrays)
    return summary


def parse_arguments() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    subparsers = parser.add_subparsers(dest="command", required=True)
    analyze = subparsers.add_parser("analyze")
    analyze.add_argument("episode", type=Path)
    analyze.add_argument("--config", required=True, type=Path)
    return parser.parse_args()


def main() -> int:
    arguments = parse_arguments()
    if arguments.command == "analyze":
        summary = analyze_episode(arguments.episode.resolve(), arguments.config.resolve())
        print(
            json.dumps(
                {
                    "status": summary["status"],
                    "summary": str(arguments.episode / "summary.json"),
                }
            )
        )
        return 0
    raise AssertionError("unreachable")


if __name__ == "__main__":
    raise SystemExit(main())
