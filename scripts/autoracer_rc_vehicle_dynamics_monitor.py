#!/usr/bin/env python3
"""Read-only live health/telemetry monitor for vehicle dynamics recording."""

from __future__ import annotations

import argparse
from collections import deque
import json
import math
import os
from pathlib import Path
import statistics
import time
from typing import Any

from autoware_vehicle_msgs.msg import (
    ControlModeReport,
    GearReport,
    SteeringReport,
    VelocityReport,
)
from diagnostic_msgs.msg import DiagnosticArray
from nmea_msgs.msg import Sentence
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
    qos_profile_sensor_data,
)
from sensor_msgs.msg import BatteryState, Imu, PointCloud2
from tf2_msgs.msg import TFMessage
import yaml

from autoracer_rc_adapter.nmea_gnss import (
    Gga,
    Gst,
    NmeaParseError,
    Ths,
    parse_nmea_sentence,
)


GRAVITY_MPS2 = 9.80665


def _byte_value(value: Any) -> int:
    if isinstance(value, (bytes, bytearray)):
        if len(value) != 1:
            raise ValueError("byte field must contain exactly one byte")
        return value[0]
    return int(value)


def _finite_or_none(value: float | None) -> float | None:
    if value is None or not math.isfinite(value):
        return None
    return float(value)


class DynamicsMonitor(Node):
    def __init__(self, output: Path, recording_marker: Path, config: dict[str, Any], mode: str = "vehicle_dynamics"):
        super().__init__("vehicle_dynamics_monitor")
        if mode not in ("vehicle_dynamics", "manual_model") or config.get("mode") != mode:
            raise ValueError("measurement mode/config mismatch")
        self._mode = mode
        self._manual = mode == "manual_model"
        self._config = config
        self._manual_errors: dict[str, float] = {}
        self._transport_receipt: dict[str, float] = {}
        self._last_stamps: dict[str, int] = {}
        self._capture_sequence = None
        self._rx_steady_ns = None
        self._trace_valid = False
        self._trace_stopped = False
        self._trace = {}
        self._esc_feedback_reasons = ["no_valid_serial_frame"]
        self._tx_count = 0
        self._bag_directory = output.parent.parent / "raw" / "rosbag2"
        self._bag_last_check = 0.0
        self._bag_progress_time = None
        self._storage_signature = {}
        self._storage_bytes = 0
        self._recorder_log = output.parent.parent / "logs" / "recorder.log"
        self._recorder_log_offset = 0
        self._recorder_log_pending = ""
        self._recorder_subscriptions = set()
        self._recorder_subscriptions_ready = False
        self._baseline_capture_active = False
        self._received_cloud_bytes = 0
        self._bag_progress_bytes = 0
        self._bag_fault = None
        self._capture_gap_count = 0
        self._recorded_baseline = None
        self._recording_started = None
        self._output = output
        self._recording_marker = recording_marker
        preflight = config["preflight"]
        self._freshness_sec = float(preflight["topic_freshness_sec"])
        self._gnss_freshness_sec = float(preflight.get("gnss_freshness_sec", 1.5))
        self._baseline_seconds = float(preflight["stationary_baseline_seconds"])
        self._stationary_speed_mps = float(preflight["stationary_speed_mps"])
        self._minimum_imu_rate_hz = float(preflight["minimum_imu_rate_hz"])
        self._minimum_chassis_rate_hz = float(preflight["minimum_chassis_rate_hz"])
        self._minimum_gnss_rate_hz = float(
            preflight.get("minimum_gnss_sentence_rate_hz", 9.0)
        )
        self._maximum_diff_age_sec = float(preflight.get("maximum_differential_age_sec", 2.0))
        self._rate_window_sec = float(preflight["rate_window_seconds"])
        self._maximum_gravity_error = float(
            preflight["maximum_stationary_gravity_error_mps2"]
        )
        self._maximum_accel_stddev = float(
            preflight["maximum_stationary_accel_stddev_mps2"]
        )
        self._maximum_gyro_stddev = float(
            preflight["maximum_stationary_gyro_stddev_radps"]
        )
        self._gravity_mps2 = float(config["vehicle"]["gravity_mps2"])

        self._started_monotonic = time.monotonic()
        self._receipt: dict[str, float] = {}
        self._rates: dict[str, deque[float]] = {
            name: deque()
            for name in (
                "imu",
                "lidar",
                "chassis_trace",
                "nmea",
                "gga",
                "gst",
                "ths",
                "velocity",
                "steering",
                "battery",
            )
        }
        self._counts = {name: 0 for name in self._rates}
        self._parse_errors = 0
        self._static_children: set[str] = set()

        self._imu: dict[str, float | None] = {}
        self._imu_orientation_valid = False
        self._velocity_mps: float | None = None
        self._heading_rate_radps: float | None = None
        self._steering_rad: float | None = None
        self._battery_voltage: float | None = None
        self._battery_present = False
        self._control_mode: int | None = None
        self._gear: int | None = None

        self._gga: dict[str, Any] = {}
        self._gst: dict[str, Any] = {}
        self._ths: dict[str, Any] = {}
        self._corrections: dict[str, Any] = {}

        self._baseline_samples: deque[tuple[float, list[float]]] = deque()
        self._baseline: dict[str, Any] | None = None
        self._recording_seen = False
        self._peaks: dict[str, float | None] = {}
        self._reset_peaks()

        vehicle_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=200,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        static_qos = QoSProfile(
            history=HistoryPolicy.KEEP_ALL,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(
            Imu, "/sensing/imu/raw/imu_data", self._on_imu, qos_profile_sensor_data
        )
        if self._manual:
            # Metadata only: avoid expanding the full high-rate PointCloud2 payload.
            from autoracer_rc_recording_preflight import pointcloud2_metadata_from_cdr
            self._cloud_metadata = pointcloud2_metadata_from_cdr
            self.create_subscription(PointCloud2, config["topics"]["lidar"],
                                     self._on_lidar, qos_profile_sensor_data, raw=True)
            self.create_subscription(DiagnosticArray, config["topics"]["chassis"],
                                     self._on_trace, vehicle_qos)
            self.create_subscription(DiagnosticArray, config["topics"]["command_trace"],
                                     self._on_tx, vehicle_qos)
        else:
            self.create_subscription(
                Sentence, "/g90/raw/nmea_sentence", self._on_nmea, qos_profile_sensor_data
            )
        self.create_subscription(
            VelocityReport,
            "/vehicle/status/velocity_status",
            self._on_velocity,
            vehicle_qos,
        )
        self.create_subscription(
            SteeringReport,
            "/vehicle/status/steering_status",
            self._on_steering,
            vehicle_qos,
        )
        self.create_subscription(
            BatteryState,
            "/vehicle/status/battery_state",
            self._on_battery,
            vehicle_qos,
        )
        self.create_subscription(
            ControlModeReport,
            "/vehicle/status/control_mode",
            self._on_control_mode,
            vehicle_qos,
        )
        self.create_subscription(
            GearReport, "/vehicle/status/gear_status", self._on_gear, vehicle_qos
        )
        self.create_subscription(
            DiagnosticArray, "/diagnostics", self._on_diagnostics, qos_profile_sensor_data
        )
        self.create_subscription(TFMessage, "/tf_static", self._on_tf_static, static_qos)
        self.create_timer(0.2, self._write_status)

    def _note(self, name: str) -> float:
        now = time.monotonic()
        self._note_at(name, now)
        return now

    def _note_at(self, name: str, now: float) -> None:
        self._receipt[name] = now
        if name in self._rates:
            samples = self._rates[name]
            samples.append(now)
            cutoff = now - self._rate_window_sec
            while samples and samples[0] < cutoff:
                samples.popleft()
            self._counts[name] += 1

    def _rate(self, name: str) -> float:
        samples = self._rates[name]
        if len(samples) < 2:
            return 0.0
        span = samples[-1] - samples[0]
        return (len(samples) - 1) / span if span > 0.0 else 0.0

    def _age(self, name: str, now: float) -> float | None:
        receipt = self._receipt.get(name)
        return None if receipt is None else max(0.0, now - receipt)

    def _on_imu(self, message: Imu) -> None:
        if self._manual:
            self._transport_receipt["imu"] = time.monotonic()
        if self._manual:
            stamp = message.header.stamp.sec * 1000000000 + message.header.stamp.nanosec
            if not self._manual_header("imu", stamp, message.header.frame_id):
                self._baseline_samples.clear()
                self._baseline = None
                return
            previous = self._receipt.get("imu")
            if previous is not None and time.monotonic() - previous > self._config["preflight"]["maximum_imu_gap_sec"]:
                self._baseline_samples.clear()
                self._baseline = None
                self._manual_error("imu_gap")
        now = self._note("imu")
        values = [
            float(message.linear_acceleration.x),
            float(message.linear_acceleration.y),
            float(message.linear_acceleration.z),
            float(message.angular_velocity.x),
            float(message.angular_velocity.y),
            float(message.angular_velocity.z),
        ]
        orientation = [
            float(message.orientation.x),
            float(message.orientation.y),
            float(message.orientation.z),
            float(message.orientation.w),
        ]
        if not all(math.isfinite(value) for value in values + orientation):
            self._imu_orientation_valid = False
            return
        orientation_norm = math.sqrt(sum(value * value for value in orientation))
        self._imu_orientation_valid = (
            orientation_norm > 1.0e-8
            and (not self._manual or abs(orientation_norm - 1.0) < 0.05)
            and float(message.orientation_covariance[0]) != -1.0
        )
        self._imu = {
            "ax_mps2": values[0],
            "ay_mps2": values[1],
            "az_mps2": values[2],
            "gx_radps": values[3],
            "gy_radps": values[4],
            "gz_radps": values[5],
            "qx": orientation[0],
            "qy": orientation[1],
            "qz": orientation[2],
            "qw": orientation[3],
        }
        stationary = (
            self._velocity_mps is not None
            and abs(self._velocity_mps) <= self._stationary_speed_mps
            and self._imu_orientation_valid
            and (not self._recording_seen or (self._manual and self._recorded_baseline is None))
            and (not self._manual or not self._recording_seen or self._baseline_capture_active)
            and (not self._manual or (self._trace_valid and self._trace_stopped
                 and self._age("chassis_trace", now) is not None
                 and self._age("chassis_trace", now) < self._freshness_sec))
        )
        if stationary:
            self._baseline_samples.append((now, values))
            cutoff = now - self._baseline_seconds
            while len(self._baseline_samples) > 1 and self._baseline_samples[1 if self._manual else 0][0] < cutoff:
                self._baseline_samples.popleft()
            if (
                len(self._baseline_samples) >= 2
                and self._baseline_samples[-1][0] - self._baseline_samples[0][0]
                >= self._baseline_seconds * (1.0 if self._manual else 0.95)
            ):
                columns = list(zip(*(sample for _, sample in self._baseline_samples)))
                means = [statistics.fmean(column) for column in columns]
                stddevs = [statistics.pstdev(column) for column in columns]
                self._baseline = {
                    "duration_sec": self._baseline_samples[-1][0]
                    - self._baseline_samples[0][0],
                    "sample_count": len(self._baseline_samples),
                    "linear_acceleration_mean_mps2": means[:3],
                    "angular_velocity_mean_radps": means[3:],
                    "linear_acceleration_stddev_mps2": stddevs[:3],
                    "angular_velocity_stddev_radps": stddevs[3:],
                    "gravity_magnitude_mps2": math.sqrt(sum(value * value for value in means[:3])),
                }
                if self._manual and self._recording_seen and self._baseline_acceptable():
                    self._recorded_baseline = dict(self._baseline)
        elif not self._recording_seen or (self._manual and self._recorded_baseline is None):
            self._baseline_samples.clear()
            self._baseline = None
        self._update_peaks()

    def _baseline_acceptable(self) -> bool:
        b = self._baseline
        return b is not None and (
            abs(b["gravity_magnitude_mps2"] - self._gravity_mps2) <= self._maximum_gravity_error
            and max(b["linear_acceleration_stddev_mps2"]) <= self._maximum_accel_stddev
            and max(b["angular_velocity_stddev_radps"]) <= self._maximum_gyro_stddev)

    def _on_velocity(self, message: VelocityReport) -> None:
        self._note("velocity")
        if self._manual:
            return
        velocity = float(message.longitudinal_velocity)
        heading_rate = float(message.heading_rate)
        self._velocity_mps = velocity if math.isfinite(velocity) else None
        self._heading_rate_radps = heading_rate if math.isfinite(heading_rate) else None
        self._update_peaks()

    def _on_steering(self, message: SteeringReport) -> None:
        self._note("steering")
        value = float(message.steering_tire_angle)
        self._steering_rad = value if math.isfinite(value) else None

    def _on_battery(self, message: BatteryState) -> None:
        self._note("battery")
        self._battery_voltage = _finite_or_none(float(message.voltage))
        self._battery_present = bool(message.present)
        self._update_peaks()

    def _on_control_mode(self, message: ControlModeReport) -> None:
        self._receipt["control_mode"] = time.monotonic()
        self._control_mode = _byte_value(message.mode)

    def _on_gear(self, message: GearReport) -> None:
        self._receipt["gear"] = time.monotonic()
        self._gear = _byte_value(message.report)

    def _on_tf_static(self, message: TFMessage) -> None:
        self._receipt["tf_static"] = time.monotonic()
        for transform in message.transforms:
            if transform.header.frame_id.lstrip("/") == "base_link":
                self._static_children.add(transform.child_frame_id.lstrip("/"))

    def _manual_error(self, reason: str) -> None:
        self._manual_errors[reason] = time.monotonic()

    def _manual_header(self, name: str, stamp: int, frame: str) -> bool:
        now_ns = self.get_clock().now().nanoseconds
        previous = self._last_stamps.get(name)
        self._last_stamps[name] = stamp
        valid = (stamp > 0 and (previous is None or stamp > previous or (name == "chassis" and stamp == previous))
                 and -0.1 <= (now_ns - stamp) / 1e9 <= self._freshness_sec
                 and frame == self._config["frames"][name])
        if not valid:
            self._manual_error(name + "_stamp_or_frame_invalid")
        return valid

    def _on_lidar(self, serialized: bytes) -> None:
        self._transport_receipt["lidar"] = time.monotonic()
        self._received_cloud_bytes += len(serialized)
        try:
            stamp, frame, fields = self._cloud_metadata(serialized)
            required = {"x", "y", "z", "intensity", "ring"}
            if not required.issubset(fields) or not {"time", "timestamp", "t"}.intersection(fields):
                raise ValueError("missing ring or point time")
            if not self._manual_header("lidar", stamp, frame):
                return
            self._note("lidar")
        except (ValueError, IndexError, TypeError):
            self._manual_error("lidar_schema_invalid")

    def _on_tx(self, message: DiagnosticArray) -> None:
        # No TX is expected. Absence is NOT a readiness prerequisite.
        if message.status:
            self._tx_count += len(message.status)

    def _on_trace(self, message: DiagnosticArray) -> None:
        self._transport_receipt["chassis_trace"] = time.monotonic()
        self._trace_valid = False
        self._trace_stopped = False
        self._velocity_mps = None
        self._esc_feedback_reasons = ["no_valid_serial_frame"]
        try:
            if len(message.status) != 1 or message.status[0].name != "rc_chassis_feedback":
                raise ValueError("trace status name")
            data = {item.key: item.value for item in message.status[0].values}
            required = {"schema_version", "event", "capture_sequence", "rx_steady_time_ns",
                        "rx_read_sequence", "sequence", "dt_ms", "status_flags", "status_bits", "esc_pwm_us",
                        "esc_speed_mps", "hall_speed_mmps", "steering_pwm_estimate_rad",
                        "yaw_kinematic_estimate_rad_s", "esc_action", "raw_frame_hex"}
            if not required.issubset(data) or data["schema_version"] != "1" or data["event"] != "rx":
                raise ValueError("trace schema")
            raw = bytes.fromhex(data["raw_frame_hex"])
            if len(raw) != 24:
                raise ValueError("trace frame length")
            capture = int(data["capture_sequence"])
            steady = int(data["rx_steady_time_ns"])
            if capture < 1 or steady <= 0 or (self._capture_sequence is not None and
                    (capture <= self._capture_sequence or steady < self._rx_steady_ns)):
                raise ValueError("nonmonotonic trace")
            if self._capture_sequence is not None and capture != self._capture_sequence + 1:
                self._capture_gap_count += capture - self._capture_sequence - 1
                self._manual_error("trace_capture_gap")
            self._capture_sequence, self._rx_steady_ns = capture, steady
            stamp = message.header.stamp.sec * 1000000000 + message.header.stamp.nanosec
            if not self._manual_header("chassis", stamp, message.header.frame_id):
                return
            values = [float(data[k]) for k in ("esc_speed_mps", "hall_speed_mmps",
                      "steering_pwm_estimate_rad", "yaw_kinematic_estimate_rad_s")]
            if not all(math.isfinite(v) for v in values):
                raise ValueError("trace nonfinite")
            bits = int(data["status_bits"], 0)
            flags = int(data["status_flags"], 0)
            sequence = int(data["sequence"])
            if not (0 <= sequence <= 255 and 0 <= flags <= 255 and 0 <= bits <= 0xffffffff
                    and 0 < int(data["dt_ms"]) <= 1000 and 1000 <= int(data["esc_pwm_us"]) <= 2000):
                raise ValueError("trace numeric contract")
            # A valid serial RX is observable even when ESC feedback is absent.
            # Keep its raw fields and reception rate separate from speed validity.
            self._trace = data
            self._note("chassis_trace")
            self._steering_rad = values[2]
            self._heading_rate_radps = values[3]
            reasons = []
            for bit, reason in ((20, "esc_not_fresh"), (21, "esc_rpm_invalid"),
                                (22, "esc_calibration_invalid")):
                if not bits & (1 << bit):
                    reasons.append(reason)
            moving, stopped = bool(bits & (1 << 6)), bool(bits & (1 << 12))
            if moving == stopped:
                reasons.append("esc_motion_state_invalid")
            if moving and not bits & (1 << 23):
                reasons.append("esc_direction_invalid")
            if stopped and values[0] != 0.0:
                reasons.append("esc_standstill_speed_nonzero")
            self._esc_feedback_reasons = reasons
            if reasons:
                return
            self._trace_valid = True
            self._trace_stopped = stopped
            self._velocity_mps = values[0]
        except (ValueError, KeyError, TypeError, OverflowError):
            self._manual_error("chassis_trace_invalid")

    def _manual_health(self, now: float) -> list[str]:
        reasons = [k for k, t in self._manual_errors.items() if now - t <= self._rate_window_sec]
        for name, minimum in (("lidar", self._config["preflight"]["minimum_lidar_rate_hz"]),
                              ("imu", self._minimum_imu_rate_hz),
                              ("chassis_trace", self._minimum_chassis_rate_hz)):
            age = self._age(name, now)
            if age is None or age > self._freshness_sec:
                reasons.append(name + "_not_fresh")
            if self._rate(name) < minimum:
                reasons.append(name + "_rate_low")
        if not self._trace_valid:
            reasons.append("esc_feedback_invalid")
        if not self._imu_orientation_valid:
            reasons.append("imu_orientation_invalid")
        if self._tx_count:
            reasons.append("unexpected_chassis_tx")
        if self._bag_fault:
            reasons.append(self._bag_fault)
        return sorted(set(reasons))

    def _manual_capture_faults(self, now: float) -> list[str]:
        # Validity/rate/CRC warnings must not discard braking and recovery data.
        reasons = []
        if self._tx_count:
            reasons.append("unexpected_chassis_tx")
        if self._bag_fault:
            reasons.append(self._bag_fault)
        timeout = float(self._config["preflight"]["sensor_disconnect_timeout_sec"])
        for name in ("imu", "lidar", "chassis_trace"):
            receipt = self._transport_receipt.get(name)
            if receipt is None or now - receipt > timeout:
                reasons.append(name + "_transport_disconnected")
        return reasons

    def _check_bag_progress(self, now: float) -> None:
        """Stat storage and read recorder logs only; NEVER open an active database."""
        if now - self._bag_last_check < 1.0:
            return
        self._bag_last_check = now
        required = {self._config["topics"][k] for k in ("lidar", "imu", "chassis")}
        required.add("/tf_static")
        try:
            with self._recorder_log.open("r", encoding="utf-8", errors="replace") as stream:
                stream.seek(self._recorder_log_offset)
                chunk = stream.read(65536)
                self._recorder_log_offset = stream.tell()
            lines = (self._recorder_log_pending + chunk).split("\n")
            self._recorder_log_pending = lines.pop()
            for line in lines:
                if "[rosbag2_recorder]: Subscribed to topic '" in line:
                    topic = line.split("Subscribed to topic '", 1)[1].split("'", 1)[0]
                    self._recorder_subscriptions.add(topic)
                if "database is locked" in line:
                    self._bag_fault = "recorder_sqlite_locked"
                elif "SqliteException" in line or "terminate called" in line:
                    if self._bag_fault != "recorder_sqlite_locked":
                        self._bag_fault = "recorder_exception"
        except FileNotFoundError:
            pass  # recorder may not have created its log yet
        except OSError:
            self._manual_error("recorder_log_unreadable")
        try:
            signature = {}
            for path in self._bag_directory.glob("*.db3*"):
                try:
                    stat = path.stat()  # no DB connection, contents or SQLite lock
                    signature[path.name] = (stat.st_size, stat.st_mtime_ns)
                except FileNotFoundError:
                    continue  # journal/segment rotation
            self._storage_bytes = sum(size for size, _ in signature.values())
            if signature and signature != self._storage_signature:
                self._bag_progress_time = now
                self._bag_progress_bytes = self._received_cloud_bytes
            self._storage_signature = signature
            self._recorder_subscriptions_ready = required.issubset(self._recorder_subscriptions)
            if (not self._baseline_capture_active and self._recorder_subscriptions_ready
                    and self._storage_bytes > 0 and not self._bag_fault):
                # Discard all pre-subscription samples. This is monitor-observed
                # baseline after subscription, NOT proof these samples persisted.
                self._baseline_samples.clear()
                self._baseline = None
                self._baseline_capture_active = True
            if self._bag_stalled(now) and not self._bag_fault:
                self._bag_fault = "recorder_storage_progress_stalled"
        except OSError:
            if self._bag_stalled(now) and not self._bag_fault:
                self._bag_fault = "recorder_storage_stat_failed"

    def _display_baseline(self):
        if self._manual and self._recording_seen and self._recorded_baseline is not None:
            return self._recorded_baseline
        return self._baseline

    def _bag_stalled(self, now: float) -> bool:
        # A live recorder may accumulate its configured cache before committing.
        # Do not confuse that with a three-second data loss. Demand BOTH time and
        # enough observed raw data to exceed two complete recorder cache buffers.
        since = self._bag_progress_time if self._bag_progress_time is not None else self._recording_started
        budget = max(8 * 1024**2, 2 * int(self._config["recording"]["cache_bytes"]))
        return (since is not None and now - since > 10.0
                and self._received_cloud_bytes - self._bag_progress_bytes > budget)


    def _on_nmea(self, message: Sentence) -> None:
        now = self._note("nmea")
        try:
            parsed = parse_nmea_sentence(message.sentence)
            payload = message.sentence.strip()[1:].split("*", 1)[0]
            fields = payload.split(",")
            if isinstance(parsed, Gga):
                differential_age = None
                reference_station = ""
                if len(fields) >= 15:
                    differential_age = (
                        float(fields[13]) if fields[13] != "" else None
                    )
                    reference_station = fields[14]
                self._note_at("gga", now)
                self._gga = {
                    "quality": parsed.quality,
                    "satellites": parsed.satellites,
                    "hdop": parsed.hdop,
                    "latitude_deg": parsed.latitude_deg,
                    "longitude_deg": parsed.longitude_deg,
                    "altitude_ellipsoid_m": parsed.altitude_ellipsoid_m,
                    "differential_age_sec": differential_age,
                    "reference_station_id": reference_station,
                }
            elif isinstance(parsed, Gst):
                self._note_at("gst", now)
                self._gst = {
                    "latitude_stddev_m": parsed.latitude_stddev_m,
                    "longitude_stddev_m": parsed.longitude_stddev_m,
                    "altitude_stddev_m": parsed.altitude_stddev_m,
                }
            elif isinstance(parsed, Ths):
                self._note_at("ths", now)
                self._ths = {
                    "heading_true_deg": parsed.heading_true_deg,
                    "mode": parsed.mode,
                }
        except (NmeaParseError, ValueError, IndexError):
            self._parse_errors += 1

    def _on_diagnostics(self, message: DiagnosticArray) -> None:
        for status in message.status:
            if "G90 NTRIP corrections" not in status.name:
                continue
            self._receipt["corrections"] = time.monotonic()
            values = {item.key: item.value for item in status.values}
            self._corrections = {
                "level": _byte_value(status.level),
                "message": status.message,
                "worker_alive": values.get("worker_alive") == "true",
                "serial_open": values.get("serial_open") == "true",
                "caster_connected": values.get("caster_connected") == "true",
                "rtcm_fresh": values.get("rtcm_fresh") == "true",
                "credential_expired": values.get("credential_expired") == "true",
                "last_rtcm_age_sec": values.get("last_rtcm_age_sec", "unknown"),
                "last_error": values.get("last_error", ""),
            }

    def _reset_peaks(self) -> None:
        self._peaks = {
            "maximum_absolute_speed_mps": None,
            "maximum_longitudinal_acceleration_mps2": None,
            "maximum_braking_deceleration_mps2": None,
            "maximum_absolute_lateral_acceleration_mps2": None,
            "maximum_combined_acceleration_mps2": None,
            "minimum_battery_voltage_v": None,
        }

    def _replace_max(self, key: str, value: float) -> None:
        previous = self._peaks[key]
        self._peaks[key] = value if previous is None else max(previous, value)

    def _replace_min(self, key: str, value: float) -> None:
        previous = self._peaks[key]
        self._peaks[key] = value if previous is None else min(previous, value)

    def _update_peaks(self) -> None:
        if not self._recording_seen:
            return
        if self._velocity_mps is not None:
            self._replace_max("maximum_absolute_speed_mps", abs(self._velocity_mps))
        if self._battery_voltage is not None:
            self._replace_min("minimum_battery_voltage_v", self._battery_voltage)
        if self._imu and self._baseline is not None:
            baseline = self._baseline["linear_acceleration_mean_mps2"]
            ax = float(self._imu["ax_mps2"]) - baseline[0]
            ay = float(self._imu["ay_mps2"]) - baseline[1]
            self._replace_max("maximum_longitudinal_acceleration_mps2", ax)
            self._replace_max("maximum_braking_deceleration_mps2", max(0.0, -ax))
            self._replace_max("maximum_absolute_lateral_acceleration_mps2", abs(ay))
            self._replace_max("maximum_combined_acceleration_mps2", math.hypot(ax, ay))

    def _readiness(self, now: float) -> tuple[bool, list[str]]:
        reasons: list[str] = []
        names = ("imu", "lidar", "chassis_trace") if self._manual else ("imu", "velocity", "steering", "control_mode")
        for name in names:
            age = self._age(name, now)
            if age is None or age > self._freshness_sec:
                reasons.append(f"{name}_not_fresh")
        if self._rate("imu") < self._minimum_imu_rate_hz:
            reasons.append("imu_rate_low")
        if not self._imu_orientation_valid:
            reasons.append("imu_orientation_invalid")
        if self._rate("chassis_trace" if self._manual else "velocity") < self._minimum_chassis_rate_hz:
            reasons.append("chassis_rate_low")
        if not self._manual:
            for name in ("gga", "gst", "ths"):
                if self._rate(name) < self._minimum_gnss_rate_hz:
                    reasons.append(f"{name}_rate_low")
        # ESC A1 carries PWM instead of battery voltage; battery is optional audit.
        required_tf = {"imu_link", "lidar_top"} if self._manual else {"imu_link", "gnss_link"}
        if not required_tf.issubset(self._static_children):
            reasons.append("static_tf_missing")
        if self._baseline is None:
            reasons.append("stationary_imu_baseline_incomplete")
        else:
            if (
                abs(self._baseline["gravity_magnitude_mps2"] - self._gravity_mps2)
                > self._maximum_gravity_error
            ):
                reasons.append("stationary_gravity_check_failed")
            if (
                max(self._baseline["linear_acceleration_stddev_mps2"])
                > self._maximum_accel_stddev
            ):
                reasons.append("stationary_accel_noise_high")
            if (
                max(self._baseline["angular_velocity_stddev_radps"])
                > self._maximum_gyro_stddev
            ):
                reasons.append("stationary_gyro_noise_high")
        if self._manual and (self._velocity_mps is None or not math.isfinite(self._velocity_mps)):
            reasons.append("vehicle_speed_unavailable")
        elif self._velocity_mps is None or abs(self._velocity_mps) > self._stationary_speed_mps:
            reasons.append("vehicle_not_stationary")

        if self._manual:
            reasons.extend(self._manual_health(now))
            if not self._trace_stopped:
                reasons.append("esc_standstill_not_confirmed")
            return not reasons, reasons

        for name in ("gga", "gst", "ths", "corrections"):
            age = self._age(name, now)
            if age is None or age > self._gnss_freshness_sec:
                reasons.append(f"{name}_not_fresh")
        if self._gga.get("quality") not in (4, 5):
            reasons.append("gga_not_rtk_fixed_or_float")
        diff_age = self._gga.get("differential_age_sec")
        if diff_age is None or not 0.0 <= diff_age <= self._maximum_diff_age_sec:
            reasons.append("gga_differential_age_invalid")
        if not self._gga.get("reference_station_id"):
            reasons.append("gga_reference_station_missing")
        if self._ths.get("mode") != "A" or self._ths.get("heading_true_deg") is None:
            reasons.append("ths_not_autonomous")
        for key in ("worker_alive", "serial_open", "caster_connected", "rtcm_fresh"):
            if not self._corrections.get(key, False):
                reasons.append(f"corrections_{key}_false")
        if self._corrections.get("credential_expired", False):
            reasons.append("corrections_credentials_expired")
        return not reasons, reasons

    def _write_status(self) -> None:
        if self._recording_marker.exists() and not self._recording_seen:
            self._recording_seen = True
            self._reset_peaks()
            if self._manual:
                self._recording_started = time.monotonic()
                self._received_cloud_bytes = 0
                self._bag_progress_bytes = 0
                self._baseline_samples.clear()
                self._baseline = None
        now = time.monotonic()
        if self._manual and self._recording_seen:
            self._check_bag_progress(now)
        ready, reasons = self._readiness(now)
        display_baseline = self._display_baseline()
        baseline_accel = (
            display_baseline["linear_acceleration_mean_mps2"]
            if display_baseline is not None
            else [0.0, 0.0, 0.0]
        )
        ax = (
            None
            if not self._imu
            else float(self._imu["ax_mps2"]) - baseline_accel[0]
        )
        ay = (
            None
            if not self._imu
            else float(self._imu["ay_mps2"]) - baseline_accel[1]
        )
        payload = {
            "schema_version": 1,
            "mode": self._mode,
            "capture_faults": self._manual_capture_faults(now) if self._manual else [],
            "capture_warnings": self._manual_health(now) if self._manual else [],
            "recorded_baseline": self._recorded_baseline,
            "recording_baseline_ready": self._recorded_baseline is not None and self._baseline_capture_active,
            "baseline_capture_active": self._baseline_capture_active,
            "recording_baseline_evidence": "monitor_observed_after_recorder_subscriptions; persistence_unverified",
            "recorder_subscriptions_ready": self._recorder_subscriptions_ready,
            "recorder_subscriptions_observed": sorted(self._recorder_subscriptions),
            "storage_bytes_observed": self._storage_bytes,
            "storage_progress_basis": "filesystem_size_mtime_not_committed_messages",
            "bag_required_topics_ready": None,
            "bag_message_count": None,
            "bag_persistence_status": "UNVERIFIED_UNTIL_RECORDER_CLOSED",
            "chassis_trace": self._trace,
            "esc_feedback_valid": self._trace_valid,
            "esc_feedback_reasons": self._esc_feedback_reasons,
            "unexpected_tx_count": self._tx_count,
            "capture_gap_count": self._capture_gap_count,
            "phase": "RECORDING" if self._recording_seen else "WAITING_FOR_READY",
            "ready": ready and not self._recording_seen,
            "readiness_reasons": reasons,
            "uptime_sec": now - self._started_monotonic,
            "updated_at_epoch": time.time(),
            "rates_hz": {name: self._rate(name) for name in self._rates},
            "ages_sec": {
                name: self._age(name, now)
                for name in (
                    "imu",
                    "velocity",
                    "steering",
                    "battery",
                    "gga",
                    "gst",
                    "ths",
                    "corrections",
                )
            },
            "counts": {**self._counts, "nmea_parse_errors": self._parse_errors},
            "static_tf_children": sorted(self._static_children),
            "baseline": self._baseline,
            "display_baseline": display_baseline,
            "gnss": {"gga": self._gga, "gst": self._gst, "ths": self._ths},
            "corrections": self._corrections,
            "live": {
                "speed_mps": self._velocity_mps,
                "heading_rate_radps": self._heading_rate_radps,
                "steering_rad": self._steering_rad,
                "longitudinal_acceleration_mps2": ax,
                "lateral_acceleration_mps2": ay,
                "combined_g": None if ax is None or ay is None else math.hypot(ax, ay) / GRAVITY_MPS2,
                "battery_voltage_v": self._battery_voltage,
                "control_mode": self._control_mode,
                "gear": self._gear,
            },
            "provisional_peaks": self._peaks,
        }
        self._output.parent.mkdir(parents=True, exist_ok=True)
        temporary = self._output.with_suffix(self._output.suffix + ".tmp")
        temporary.write_text(
            json.dumps(payload, indent=2, sort_keys=True, allow_nan=False) + "\n",
            encoding="utf-8",
        )
        os.replace(temporary, self._output)


def parse_arguments() -> argparse.Namespace:
    parser = argparse.ArgumentParser()
    parser.add_argument("--mode", choices=("vehicle_dynamics", "manual_model"), default="vehicle_dynamics")
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--recording-marker", required=True, type=Path)
    parser.add_argument("--config", required=True, type=Path)
    return parser.parse_args()


def main() -> int:
    arguments = parse_arguments()
    config = yaml.safe_load(arguments.config.read_text(encoding="utf-8"))
    rclpy.init()
    node = DynamicsMonitor(arguments.output, arguments.recording_marker, config, arguments.mode)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
