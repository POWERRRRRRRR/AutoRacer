#!/usr/bin/env python3

import argparse
import hashlib
import json
import math
import statistics
import sys
import time
from collections import Counter, deque
from pathlib import Path

# The installed vendor overlay retains this message's native libraries but its
# generated ``.py`` files are absent.  The runtime probe is diagnostic-only,
# so expose just the existing x86_64 build-tree Python module without changing
# production AMENT/CMAKE/LD paths.
_WORKSPACE = Path(__file__).resolve().parents[2]
_PUBLISHED_TIME_PYTHON = (
    _WORKSPACE
    / "autoracer_hooke/vendor_ws/build/autoware_internal_msgs/rosidl_generator_py"
)
if _PUBLISHED_TIME_PYTHON.is_dir():
    sys.path.insert(0, str(_PUBLISHED_TIME_PYTHON))

import rclpy
from autoware_internal_debug_msgs.msg import Float64MultiArrayStamped
from autoware_internal_msgs.msg import PublishedTime
from diagnostic_msgs.msg import DiagnosticArray
from fixposition_driver_msgs.msg import FpaOdomstatus
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import NavSatFix, PointCloud2
from std_msgs.msg import Float64

from localization_probe_metrics import (
    clock_stall_completion,
    covariance_stream_summary,
    decompose_planar_error,
    diagnostic_level_uint8,
    gnss_quality_forwarding_summary,
    matched_stream_coverage,
    modifier_forwarding_stable_window,
    modifier_forwarding_summary,
)


def stamp_seconds(stamp):
    return float(stamp.sec) + float(stamp.nanosec) * 1e-9


def yaw_from_quaternion(quaternion):
    return math.atan2(
        2.0 * (quaternion.w * quaternion.z + quaternion.x * quaternion.y),
        1.0 - 2.0 * (quaternion.y * quaternion.y + quaternion.z * quaternion.z),
    )


def percentile(values, fraction):
    if not values:
        return None
    ordered = sorted(values)
    index = min(len(ordered) - 1, max(0, math.ceil(fraction * len(ordered)) - 1))
    return ordered[index]


def pose_error_record(estimate, reference):
    """Return one time-aligned 3D pose error sample without changing inputs."""
    dx = estimate["x"] - reference["x"]
    dy = estimate["y"] - reference["y"]
    dz = estimate["z"] - reference["z"]
    yaw_error = math.atan2(
        math.sin(estimate["yaw"] - reference["yaw"]),
        math.cos(estimate["yaw"] - reference["yaw"]),
    )
    return {
        "stamp_sec": estimate["stamp_sec"],
        "xy_error_m": math.hypot(dx, dy),
        "z_error_m": dz,
        **decompose_planar_error(dx, dy, reference["yaw"]),
        "yaw_error_deg": abs(math.degrees(yaw_error)),
        "match_dt_sec": estimate["stamp_sec"] - reference["stamp_sec"],
    }


def stream_timing_summary(stamps):
    if not stamps:
        return {
            "first_stamp_sec": None,
            "last_stamp_sec": None,
            "span_sec": None,
            "rate_hz_stamp": None,
            "max_gap_sec": None,
            "gaps_over_0_1_sec": 0,
            "nonmonotonic_count": 0,
            "largest_gaps": [],
        }
    positive_gaps = []
    nonmonotonic_count = 0
    for previous, current in zip(stamps, stamps[1:]):
        delta = current - previous
        if delta < -1e-9:
            nonmonotonic_count += 1
        elif delta > 0.0:
            positive_gaps.append((delta, previous, current))
    span = max(stamps) - min(stamps)
    largest_gaps = sorted(positive_gaps, reverse=True)[:10]
    return {
        "first_stamp_sec": stamps[0],
        "last_stamp_sec": stamps[-1],
        "span_sec": span,
        "rate_hz_stamp": (len(stamps) - 1) / span if span > 0.0 else None,
        "max_gap_sec": max((row[0] for row in positive_gaps), default=None),
        "gaps_over_0_1_sec": sum(row[0] > 0.1005 for row in positive_gaps),
        "nonmonotonic_count": nonmonotonic_count,
        "largest_gaps": [
            {
                "duration_sec": delta,
                "start_stamp_sec": previous,
                "end_stamp_sec": current,
            }
            for delta, previous, current in largest_gaps
        ],
    }


def threshold_excursion_summary(samples, threshold, max_gap_sec=0.1):
    excursions = []
    current = None
    previous_stamp = None
    for sample in sorted(samples, key=lambda item: item["stamp_sec"]):
        stamp = sample["stamp_sec"]
        if sample["xy_error_m"] > threshold:
            if current is None or previous_stamp is None or stamp - previous_stamp > max_gap_sec:
                if current is not None:
                    excursions.append(current)
                current = {
                    "start_stamp_sec": stamp,
                    "end_stamp_sec": stamp,
                    "duration_sec": 0.0,
                    "sample_count": 1,
                    "max_xy_error_m": sample["xy_error_m"],
                }
            else:
                current["end_stamp_sec"] = stamp
                current["duration_sec"] = stamp - current["start_stamp_sec"]
                current["sample_count"] += 1
                current["max_xy_error_m"] = max(
                    current["max_xy_error_m"], sample["xy_error_m"]
                )
            previous_stamp = stamp
        else:
            if current is not None:
                excursions.append(current)
                current = None
            previous_stamp = None
    if current is not None:
        excursions.append(current)
    excursions.sort(
        key=lambda item: (item["duration_sec"], item["max_xy_error_m"]),
        reverse=True,
    )
    exceeded = sum(sample["xy_error_m"] > threshold for sample in samples)
    return {
        "threshold_m": threshold,
        "sample_count": exceeded,
        "sample_fraction": exceeded / len(samples) if samples else None,
        "longest_excursions": excursions[:10],
    }


def error_diagnostics(samples, window_sec=100.0):
    if not samples:
        return {
            "window_sec": window_sec,
            "windows": [],
            "worst_samples": [],
            "thresholds": [],
        }
    windows = {}
    for sample in samples:
        index = math.floor(sample["stamp_sec"] / window_sec)
        windows.setdefault(index, []).append(sample)
    window_reports = []
    for index, records in sorted(windows.items()):
        xy = [record["xy_error_m"] for record in records]
        yaw = [record["yaw_error_deg"] for record in records]
        window_reports.append(
            {
                "start_stamp_sec": index * window_sec,
                "end_stamp_sec": (index + 1) * window_sec,
                "sample_count": len(records),
                "xy_error_mean_m": statistics.fmean(xy),
                "xy_error_p95_m": percentile(xy, 0.95),
                "xy_error_max_m": max(xy),
                "yaw_error_p95_deg": percentile(yaw, 0.95),
            }
        )
    worst = sorted(samples, key=lambda item: item["xy_error_m"], reverse=True)[:20]
    return {
        "window_sec": window_sec,
        "windows": window_reports,
        "worst_samples": worst,
        "thresholds": [
            threshold_excursion_summary(samples, threshold)
            for threshold in (0.3, 0.5, 1.0)
        ],
    }


def pose_measurement_key(message):
    pose = message.pose.pose
    return (
        int(message.header.stamp.sec),
        int(message.header.stamp.nanosec),
        str(message.header.frame_id),
        float(pose.position.x),
        float(pose.position.y),
        float(pose.position.z),
        float(pose.orientation.x),
        float(pose.orientation.y),
        float(pose.orientation.z),
        float(pose.orientation.w),
        *map(float, message.pose.covariance),
    )


def pose_measurement_record(message):
    pose = message.pose.pose
    covariance = message.pose.covariance
    return {
        "stamp_sec": stamp_seconds(message.header.stamp),
        "frame_id": message.header.frame_id,
        "covariance_diagonal": [
            float(covariance[index]) for index in (0, 7, 14, 21, 28, 35)
        ],
        "key": pose_measurement_key(message),
        # ``ndt_primary_position`` intentionally replaces orientation and yaw
        # covariance before publishing a GNSS observation.  Its measurement
        # identity is therefore the exact x/y payload and the 2x2 R block,
        # not full PoseWithCovariance byte identity.
        "position_measurement_key": (
            int(message.header.stamp.sec),
            int(message.header.stamp.nanosec),
            str(message.header.frame_id),
            float(pose.position.x),
            float(pose.position.y),
            float(covariance[0]),
            float(covariance[1]),
            float(covariance[6]),
            float(covariance[7]),
        ),
        # Keep position identity and its complete planar covariance separate.
        # Robust GNSS fusion is allowed to inflate the 2x2 R block while the
        # source stamp, frame and measured x/y must remain byte-identical.
        "position_identity_key": (
            int(message.header.stamp.sec),
            int(message.header.stamp.nanosec),
            str(message.header.frame_id),
            float(pose.position.x),
            float(pose.position.y),
        ),
        # A qualified GNSS/INS yaw update intentionally keeps GNSS x/y and
        # orientation while replacing z and disabling roll/pitch.  Full-pose
        # byte identity therefore cannot prove whether yaw reached the EKF.
        # Keep a dedicated source identity so the offline verifier can audit
        # that measurement without changing the estimator or its inputs.
        "heading_identity_key": (
            int(message.header.stamp.sec),
            int(message.header.stamp.nanosec),
            str(message.header.frame_id),
            float(pose.position.x),
            float(pose.position.y),
            float(pose.orientation.x),
            float(pose.orientation.y),
            float(pose.orientation.z),
            float(pose.orientation.w),
        ),
        "yaw_variance": float(covariance[35]),
        "xy_covariance_2x2": [
            float(covariance[0]),
            float(covariance[1]),
            float(covariance[6]),
            float(covariance[7]),
        ],
        "height_identity_key": (
            int(message.header.stamp.sec),
            int(message.header.stamp.nanosec),
            str(message.header.frame_id),
            float(pose.position.z),
        ),
        "height_variance": float(covariance[14]),
    }


def matched_position_residuals(reference_records, observation_records, max_dt_sec=0.075):
    """Pair two pose streams without using ground truth.

    Each observation is paired with its nearest reference timestamp.  The
    helper is intentionally deterministic and one-way: it describes raw
    GNSS-minus-NDT disagreement and is never fed back into localization by the
    probe.
    """
    if not reference_records or not observation_records:
        return []
    references = sorted(reference_records, key=lambda item: item["stamp_sec"])
    observations = sorted(
        observation_records, key=lambda item: item["stamp_sec"]
    )
    result = []
    reference_index = 0
    for observation in observations:
        stamp = observation["stamp_sec"]
        while reference_index + 1 < len(references):
            current_delta = abs(references[reference_index]["stamp_sec"] - stamp)
            next_delta = abs(references[reference_index + 1]["stamp_sec"] - stamp)
            if next_delta > current_delta:
                break
            reference_index += 1
        reference = references[reference_index]
        delta = stamp - reference["stamp_sec"]
        if abs(delta) > max_dt_sec:
            continue
        observation_key = observation["key"]
        reference_key = reference["key"]
        dx = float(observation_key[3] - reference_key[3])
        dy = float(observation_key[4] - reference_key[4])
        result.append(
            {
                "stamp_sec": stamp,
                "reference_stamp_sec": reference["stamp_sec"],
                "stamp_delta_sec": delta,
                "dx_m": dx,
                "dy_m": dy,
                "norm_m": math.hypot(dx, dy),
            }
        )
    return result


def matched_height_residuals(
    reference_records,
    observation_records,
    output_records,
    max_dt_sec=0.075,
):
    """Pair raw GNSS/NDT height and audit exact height-only forwarding.

    The modifier emits XY-only and height-only messages with the same source
    stamp.  Counting by timestamp alone would therefore misclassify an XY
    update as a forwarded height update.  This helper first identifies the
    disabled-X/Y covariance signature of a height-only message, then consumes
    each exact ``(stamp, frame, z)`` identity at most once.  It is an offline
    validator only and never feeds data back into localization.
    """
    if not reference_records or not observation_records:
        return []
    references = sorted(reference_records, key=lambda item: item["stamp_sec"])
    observations = sorted(
        observation_records, key=lambda item: item["stamp_sec"]
    )
    forwarded_height_keys = Counter()
    for output in output_records:
        diagonal = output.get("covariance_diagonal", [])
        if len(diagonal) < 3:
            continue
        x_variance, y_variance, z_variance = map(float, diagonal[:3])
        if not (
            math.isfinite(x_variance)
            and math.isfinite(y_variance)
            and math.isfinite(z_variance)
            and x_variance >= 100000.0
            and y_variance >= 100000.0
            and 0.0 < z_variance < 100000.0
        ):
            continue
        forwarded_height_keys[tuple(output["height_identity_key"])] += 1

    result = []
    reference_index = 0
    for observation in observations:
        stamp = observation["stamp_sec"]
        while reference_index + 1 < len(references):
            current_delta = abs(references[reference_index]["stamp_sec"] - stamp)
            next_delta = abs(references[reference_index + 1]["stamp_sec"] - stamp)
            if next_delta > current_delta:
                break
            reference_index += 1
        reference = references[reference_index]
        delta = stamp - reference["stamp_sec"]
        if abs(delta) > max_dt_sec:
            continue
        observation_key = observation["key"]
        reference_key = reference["key"]
        height_key = tuple(observation["height_identity_key"])
        height_only_forwarded = forwarded_height_keys[height_key] > 0
        if height_only_forwarded:
            forwarded_height_keys[height_key] -= 1
        result.append(
            {
                "stamp_sec": stamp,
                "reference_stamp_sec": reference["stamp_sec"],
                "stamp_delta_sec": delta,
                "dz_m": float(observation_key[5] - reference_key[5]),
                "height_only_forwarded": height_only_forwarded,
            }
        )
    return result


def fixposition_gnss_status_name(message):
    value = int(message.gnss1_status)
    mapping = {
        int(message.consts.GNSS_STATUS_RTK_FIXED): "FIX",
        int(message.consts.GNSS_STATUS_RTK_FLOAT): "FLOAT",
        int(message.consts.GNSS_STATUS_SPP): "PSRDIFF",
        int(message.consts.GNSS_STATUS_NO_FIX): "NO_FIX",
    }
    return mapping.get(value, f"UNKNOWN_{value}")


def topic_publishers(probe, topic):
    return sorted(
        {
            f"{info.node_namespace.rstrip('/')}/{info.node_name}".replace("//", "/")
            for info in probe.get_publishers_info_by_topic(topic)
        }
    )


class RuntimeProbe(Node):
    POINTCLOUD_PREPROCESSOR_PUBLISHED_TIME_TOPICS = {
        "crop_box_output": (
            "/localization/util/measurement_range/pointcloud/debug/published_time"
        ),
        "voxel_grid_output": (
            "/localization/util/voxel_grid_downsample/pointcloud/debug/published_time"
        ),
        "random_downsample_output": (
            "/localization/util/downsample/pointcloud/debug/published_time"
        ),
    }

    def __init__(self, compact=False, subscribe_pointcloud=True):
        super().__init__("localization_viz_runtime_probe")
        qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=100,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )
        self.clock = None
        self.first_positive_clock = None
        self.compact = compact
        self.subscribe_pointcloud = subscribe_pointcloud
        self.clouds = []
        self.localization = []
        # ``ndt`` is the historical name of the final pose-measurement stream.
        # Under Plan5 it contains the modifier union, so raw NDT and GNSS are
        # captured separately below without changing the legacy report field.
        self.ndt = []
        self.raw_ndt = []
        self.gnss = []
        self.fixposition_status = []
        # Keep the receiver-only BESTGNSSPOS stream distinct from the legacy
        # /fixposition/fix compatibility stream.  The latter is derived from
        # FP_A-ODOMETRY on real hardware and is therefore not an independent
        # GNSS measurement source.
        self.receiver_navsat_fix = []
        self.navsat_fix = []
        self.gnss_position_correction = []
        self.unique_position_innovations = []
        self.gnss_ndt_cross_source_nis = []
        # Diagnostics are small control-plane messages.  Capturing only the
        # NDT scan/map statuses gives a non-perturbing way to distinguish a
        # transport gap from a dynamic-map update stall; unlike subscribing to
        # another PointCloud2 stream this does not deserialize megabytes per
        # scan.
        self.ndt_diagnostics = []
        self.pointcloud_preprocessor_published_time = {
            name: []
            for name in self.POINTCLOUD_PREPROCESSOR_PUBLISHED_TIME_TOPICS
        }
        # Bridge publishes this small PoseStamped immediately after each
        # PointCloud2 using the same acquisition stamp.  It is therefore an
        # exact, low-overhead source-boundary witness that avoids a second
        # full pointcloud subscriber.
        self.lidar_source_witness = []
        self.last_sequential_observed_count = 0
        self.initial_poses = []
        self.ground_truth = deque(maxlen=5000) if compact else []
        self.pending_localization = deque()
        self.compact_cloud_count = 0
        self.compact_cloud_stamps = []
        self.compact_point_counts = []
        self.compact_cloud_frame_ids = set()
        self.compact_cloud_point_steps = set()
        self.compact_cloud_field_contracts = set()
        self.compact_localization_count = 0
        self.compact_localization_stamps = []
        self.compact_localization_frame_ids = set()
        self.compact_localization_child_frame_ids = set()
        self.compact_ground_truth_count = 0
        self.compact_errors_xy = []
        self.compact_errors_z = []
        self.compact_errors_longitudinal = []
        self.compact_errors_lateral = []
        self.compact_errors_yaw_deg = []
        self.compact_match_dt = []
        self.compact_error_samples = []
        self.create_subscription(Clock, "/clock", self.on_clock, qos)
        self.create_subscription(
            DiagnosticArray,
            "/diagnostics",
            self.on_diagnostics,
            qos,
        )
        for name, topic in self.POINTCLOUD_PREPROCESSOR_PUBLISHED_TIME_TOPICS.items():
            self.create_subscription(
                PublishedTime,
                topic,
                lambda message, stream_name=name: self.on_preprocessor_published_time(
                    stream_name, message
                ),
                qos,
            )
        self.create_subscription(
            PoseStamped,
            "/carmaker/sensor/lidar_extrinsic",
            self.on_lidar_source_witness,
            qos,
        )
        if self.subscribe_pointcloud:
            self.create_subscription(
                PointCloud2,
                "/sensing/lidar/concatenated/pointcloud",
                self.on_cloud,
                qos,
            )
        self.create_subscription(
            Odometry,
            "/localization/kinematic_state",
            self.on_localization,
            qos,
        )
        self.create_subscription(
            PoseWithCovarianceStamped,
            "/localization/pose_estimator/pose_with_covariance",
            self.on_ndt,
            qos,
        )
        self.create_subscription(
            PoseWithCovarianceStamped,
            "/localization/pose_estimator/ndt_scan_matcher/pose_with_covariance",
            self.on_raw_ndt,
            qos,
        )
        self.create_subscription(
            PoseWithCovarianceStamped,
            "/sensing/gnss/pose_with_covariance",
            self.on_gnss,
            qos,
        )
        self.create_subscription(
            FpaOdomstatus,
            "/fixposition/fpa/odomstatus",
            self.on_fixposition_status,
            qos,
        )
        self.create_subscription(
            NavSatFix,
            "/fixposition/fix",
            self.on_navsat_fix,
            qos,
        )
        self.create_subscription(
            NavSatFix,
            "/fixposition/gnss1",
            self.on_receiver_navsat_fix,
            qos,
        )
        self.create_subscription(
            Float64MultiArrayStamped,
            "/localization/pose_twist_fusion_filter/debug/"
            "gnss_position_correction",
            self.on_gnss_position_correction,
            qos,
        )
        self.create_subscription(
            Float64,
            "/localization/pose_estimator/pose_covariance_modifier_node/debug/"
            "gnss_ndt_cross_source_nis",
            self.on_gnss_ndt_cross_source_nis,
            qos,
        )
        self.create_subscription(
            PoseWithCovarianceStamped,
            "/initialpose3d",
            self.on_initial_pose,
            qos,
        )
        self.create_subscription(
            PoseWithCovarianceStamped,
            "/carmaker/ground_truth/pose",
            self.on_ground_truth,
            qos,
        )

    def on_clock(self, message):
        self.clock = stamp_seconds(message.clock)
        if self.clock > 0.0 and self.first_positive_clock is None:
            self.first_positive_clock = self.clock

    def on_diagnostics(self, message):
        header_stamp = stamp_seconds(message.header.stamp)
        for status in message.status:
            name = str(status.name)
            lowered = name.lower()
            if "map_update_status" not in lowered and "scan_matching_status" not in lowered:
                continue
            self.ndt_diagnostics.append(
                {
                    "header_stamp_sec": header_stamp,
                    "observed_clock_sec": self.clock,
                    "name": name,
                    "level": diagnostic_level_uint8(status.level),
                    "message": str(status.message),
                    "values": {str(item.key): str(item.value) for item in status.values},
                }
            )

    def on_preprocessor_published_time(self, stream_name, message):
        self.pointcloud_preprocessor_published_time[stream_name].append(
            {
                "stamp_sec": stamp_seconds(message.header.stamp),
                "published_stamp_sec": stamp_seconds(message.published_stamp),
                "observed_clock_sec": self.clock,
            }
        )

    def on_lidar_source_witness(self, message):
        self.lidar_source_witness.append(
            {
                "stamp_sec": stamp_seconds(message.header.stamp),
                "frame_id": str(message.header.frame_id),
                "observed_clock_sec": self.clock,
            }
        )

    def on_cloud(self, message):
        if self.compact:
            points = int(message.width) * int(message.height)
            self.compact_cloud_count += 1
            self.compact_cloud_stamps.append(stamp_seconds(message.header.stamp))
            self.compact_point_counts.append(points)
            self.compact_cloud_frame_ids.add(message.header.frame_id)
            self.compact_cloud_point_steps.add(int(message.point_step))
            self.compact_cloud_field_contracts.add(
                tuple(field.name for field in message.fields)
            )
            return
        self.clouds.append(
            {
                "stamp_sec": stamp_seconds(message.header.stamp),
                "frame_id": message.header.frame_id,
                "points": int(message.width) * int(message.height),
                "height": int(message.height),
                "width": int(message.width),
                "point_step": int(message.point_step),
                "row_step": int(message.row_step),
                "fields": [field.name for field in message.fields],
                "data_sha256": hashlib.sha256(bytes(message.data)).hexdigest(),
            }
        )

    @staticmethod
    def odometry_record(message):
        pose = message.pose.pose
        return {
            "stamp_sec": stamp_seconds(message.header.stamp),
            "frame_id": message.header.frame_id,
            "child_frame_id": message.child_frame_id,
            "x": float(pose.position.x),
            "y": float(pose.position.y),
            "z": float(pose.position.z),
            "yaw": yaw_from_quaternion(pose.orientation),
        }

    def on_localization(self, message):
        record = self.odometry_record(message)
        if not self.compact:
            self.localization.append(record)
            return
        self.compact_localization_count += 1
        self.compact_localization_stamps.append(record["stamp_sec"])
        self.compact_localization_frame_ids.add(record["frame_id"])
        self.compact_localization_child_frame_ids.add(record["child_frame_id"])
        self.pending_localization.append(record)
        self._match_pending_localization()

    def on_ndt(self, message):
        self.ndt.append(pose_measurement_record(message))

    def on_raw_ndt(self, message):
        self.raw_ndt.append(pose_measurement_record(message))

    def on_gnss(self, message):
        self.gnss.append(pose_measurement_record(message))

    def on_fixposition_status(self, message):
        self.fixposition_status.append(
            {
                "stamp_sec": stamp_seconds(message.header.stamp),
                "gnss1_status": fixposition_gnss_status_name(message),
                "fusion_gnss1": int(message.fusion_gnss1),
            }
        )

    @staticmethod
    def _navsat_record(message):
        covariance = message.position_covariance
        return {
            "stamp_sec": stamp_seconds(message.header.stamp),
            "frame_id": str(message.header.frame_id),
            "status": int(message.status.status),
            "covariance_type": int(message.position_covariance_type),
            "covariance_diagonal": [
                float(covariance[index]) for index in (0, 4, 8)
            ],
        }

    def on_navsat_fix(self, message):
        self.navsat_fix.append(self._navsat_record(message))

    def on_receiver_navsat_fix(self, message):
        self.receiver_navsat_fix.append(self._navsat_record(message))

    def on_gnss_position_correction(self, message):
        values = list(message.data)
        if len(values) < 7:
            return
        record = {
            "stamp_sec": stamp_seconds(message.stamp),
            "bias_x_m": float(values[0]),
            "bias_y_m": float(values[1]),
            "authority": float(values[2]),
            "applied_x_m": float(values[3]),
            "applied_y_m": float(values[4]),
            "accepted_unique_count": int(round(values[5])),
            "nis_rejected_application_count": int(round(values[6])),
        }
        if len(values) >= 14:
            record.update(
                {
                    "latest_position_nis": float(values[7]),
                    "standardized_innovation_x": float(values[8]),
                    "standardized_innovation_y": float(values[9]),
                    "sequential_statistic": float(values[10]),
                    "sequential_latched": bool(round(values[11])),
                    "sequential_rejected_application_count": int(
                        round(values[12])
                    ),
                    "sequential_observed_count": int(round(values[13])),
                }
            )
            observed_count = record["sequential_observed_count"]
            if observed_count > self.last_sequential_observed_count:
                self.unique_position_innovations.append(
                    {
                        "stamp_sec": record["stamp_sec"],
                        "sequence_index": observed_count,
                        "nis": record["latest_position_nis"],
                        "standardized_innovation_x": record[
                            "standardized_innovation_x"
                        ],
                        "standardized_innovation_y": record[
                            "standardized_innovation_y"
                        ],
                        "sequential_statistic": record[
                            "sequential_statistic"
                        ],
                        "sequential_latched": record[
                            "sequential_latched"
                        ],
                    }
                )
                self.last_sequential_observed_count = observed_count
        if len(values) >= 17:
            record.update(
                {
                    "height_accepted_count": int(round(values[14])),
                    "height_rejected_count": int(round(values[15])),
                    "latest_height_nis": float(values[16]),
                }
            )
        self.gnss_position_correction.append(record)

    def on_gnss_ndt_cross_source_nis(self, message):
        value = float(message.data)
        if math.isfinite(value):
            self.gnss_ndt_cross_source_nis.append(value)

    def on_initial_pose(self, message):
        pose = message.pose.pose
        self.initial_poses.append(
            {
                "stamp_sec": stamp_seconds(message.header.stamp),
                "frame_id": message.header.frame_id,
                "x": float(pose.position.x),
                "y": float(pose.position.y),
                "z": float(pose.position.z),
                "yaw": yaw_from_quaternion(pose.orientation),
            }
        )

    def on_ground_truth(self, message):
        pose = message.pose.pose
        record = {
            "stamp_sec": stamp_seconds(message.header.stamp),
            "frame_id": message.header.frame_id,
            "child_frame_id": "base_link",
            "x": float(pose.position.x),
            "y": float(pose.position.y),
            "z": float(pose.position.z),
            "yaw": yaw_from_quaternion(pose.orientation),
        }
        self.ground_truth.append(record)
        if self.compact:
            self.compact_ground_truth_count += 1
            self._match_pending_localization()

    def _nearest_ground_truth(self, stamp):
        best = None
        best_abs_delta = float("inf")
        for sample in reversed(self.ground_truth):
            abs_delta = abs(sample["stamp_sec"] - stamp)
            if abs_delta < best_abs_delta:
                best = sample
                best_abs_delta = abs_delta
            elif sample["stamp_sec"] < stamp:
                break
        return best, best_abs_delta

    def _record_compact_error(self, estimate):
        matched, abs_delta = self._nearest_ground_truth(estimate["stamp_sec"])
        if matched is None or abs_delta > 0.05:
            return
        sample = pose_error_record(estimate, matched)
        self.compact_errors_xy.append(sample["xy_error_m"])
        self.compact_errors_z.append(sample["z_error_m"])
        self.compact_errors_longitudinal.append(
            sample["longitudinal_error_m"]
        )
        self.compact_errors_lateral.append(sample["lateral_error_m"])
        self.compact_errors_yaw_deg.append(sample["yaw_error_deg"])
        self.compact_match_dt.append(sample["match_dt_sec"])
        self.compact_error_samples.append(sample)

    def _match_pending_localization(self, flush=False):
        if not self.ground_truth:
            return
        newest_gt_stamp = self.ground_truth[-1]["stamp_sec"]
        while self.pending_localization:
            estimate = self.pending_localization[0]
            if not flush and estimate["stamp_sec"] > newest_gt_stamp:
                break
            self.pending_localization.popleft()
            self._record_compact_error(estimate)


def summarize(probe, wall_elapsed, termination_reason="unknown"):
    if probe.compact:
        probe._match_pending_localization(flush=True)
        point_counts = probe.compact_point_counts
        errors_xy = probe.compact_errors_xy
        errors_z = probe.compact_errors_z
        errors_longitudinal = probe.compact_errors_longitudinal
        errors_lateral = probe.compact_errors_lateral
        errors_yaw_deg = probe.compact_errors_yaw_deg
        match_dt = probe.compact_match_dt
        error_samples = probe.compact_error_samples
        cloud_stamps = probe.compact_cloud_stamps
        localization_stamps = probe.compact_localization_stamps
    else:
        point_counts = [record["points"] for record in probe.clouds]
        errors_xy = []
        errors_z = []
        errors_longitudinal = []
        errors_lateral = []
        errors_yaw_deg = []
        match_dt = []
        error_samples = []
        cloud_stamps = [record["stamp_sec"] for record in probe.clouds]
        localization_stamps = [record["stamp_sec"] for record in probe.localization]
        ground_truth = sorted(probe.ground_truth, key=lambda item: item["stamp_sec"])
        gt_index = 0
        for estimate in sorted(probe.localization, key=lambda item: item["stamp_sec"]):
            stamp = estimate["stamp_sec"]
            while (
                gt_index + 1 < len(ground_truth)
                and ground_truth[gt_index + 1]["stamp_sec"] <= stamp
            ):
                gt_index += 1
            candidates = ground_truth[gt_index : min(gt_index + 2, len(ground_truth))]
            if gt_index > 0:
                candidates = ground_truth[gt_index - 1 : min(gt_index + 2, len(ground_truth))]
            if not candidates:
                continue
            matched = min(candidates, key=lambda item: abs(item["stamp_sec"] - stamp))
            delta_t = stamp - matched["stamp_sec"]
            if abs(delta_t) > 0.05:
                continue
            sample = pose_error_record(estimate, matched)
            errors_xy.append(sample["xy_error_m"])
            errors_z.append(sample["z_error_m"])
            errors_longitudinal.append(sample["longitudinal_error_m"])
            errors_lateral.append(sample["lateral_error_m"])
            errors_yaw_deg.append(sample["yaw_error_deg"])
            match_dt.append(delta_t)
            error_samples.append(sample)

    sim_start = probe.first_positive_clock
    sim_end = probe.clock
    sim_elapsed = (
        sim_end - sim_start
        if sim_start is not None and sim_end is not None and sim_end >= sim_start
        else None
    )
    ndt_stamps = [record["stamp_sec"] for record in probe.ndt]
    ndt_coverage = matched_stream_coverage(cloud_stamps, ndt_stamps)
    errors_longitudinal_abs = list(map(abs, errors_longitudinal))
    errors_lateral_abs = list(map(abs, errors_lateral))
    gnss_status_counts = Counter(
        record["gnss1_status"] for record in probe.fixposition_status
    )
    gnss_status_transitions = []
    previous_status = None
    for record in probe.fixposition_status:
        status = record["gnss1_status"]
        if status != previous_status:
            gnss_status_transitions.append(
                {
                    "stamp_sec": record["stamp_sec"],
                    "from": previous_status,
                    "to": status,
                }
            )
            previous_status = status
    raw_gnss_minus_ndt = matched_position_residuals(
        probe.raw_ndt, probe.gnss
    )
    raw_gnss_minus_ndt_height = matched_height_residuals(
        probe.raw_ndt, probe.gnss, probe.ndt
    )
    correction_steps = []
    for previous, current in zip(
        probe.gnss_position_correction,
        probe.gnss_position_correction[1:],
    ):
        correction_steps.append(
            math.hypot(
                current["applied_x_m"] - previous["applied_x_m"],
                current["applied_y_m"] - previous["applied_y_m"],
            )
        )
    forwarding = modifier_forwarding_summary(
        probe.raw_ndt, probe.gnss, probe.ndt
    )
    return {
        "termination_reason": termination_reason,
        "wall_elapsed_sec": wall_elapsed,
        "sim_start_sec": sim_start,
        "sim_end_sec": sim_end,
        "sim_elapsed_sec": sim_elapsed,
        "compact": probe.compact,
        "pointcloud": {
            "subscription_enabled": probe.subscribe_pointcloud,
            "message_count": (
                probe.compact_cloud_count if probe.compact else len(probe.clouds)
            ),
            "rate_hz_sim": (
                (probe.compact_cloud_count if probe.compact else len(probe.clouds))
                / sim_elapsed
                if sim_elapsed and sim_elapsed > 0.0
                else None
            ),
            "points_min": min(point_counts) if point_counts else None,
            "points_mean": statistics.fmean(point_counts) if point_counts else None,
            "points_max": max(point_counts) if point_counts else None,
            "frame_ids": (
                sorted(probe.compact_cloud_frame_ids)
                if probe.compact
                else sorted({record["frame_id"] for record in probe.clouds})
            ),
            "point_steps": (
                sorted(probe.compact_cloud_point_steps)
                if probe.compact
                else sorted({record["point_step"] for record in probe.clouds})
            ),
            "field_contracts": (
                sorted(probe.compact_cloud_field_contracts)
                if probe.compact
                else sorted({tuple(record["fields"]) for record in probe.clouds})
            ),
            "scans": [] if probe.compact else probe.clouds,
            "timing": stream_timing_summary(cloud_stamps),
        },
        "ndt_diagnostics": {
            "message_count": len(probe.ndt_diagnostics),
            "map_update": [
                row
                for row in probe.ndt_diagnostics
                if "map_update_status" in row["name"].lower()
            ],
            "scan_matching": [
                row
                for row in probe.ndt_diagnostics
                if "scan_matching_status" in row["name"].lower()
            ],
        },
        "pointcloud_preprocessor_boundaries": {
            name: {
                "topic": RuntimeProbe.POINTCLOUD_PREPROCESSOR_PUBLISHED_TIME_TOPICS[
                    name
                ],
                "message_count": len(records),
                "timing": stream_timing_summary(
                    [record["stamp_sec"] for record in records]
                ),
                "samples": records,
            }
            for name, records in probe.pointcloud_preprocessor_published_time.items()
        },
        "lidar_source_witness": {
            "topic": "/carmaker/sensor/lidar_extrinsic",
            "contract": (
                "small PoseStamped published immediately after every Bridge pointcloud "
                "with the same source acquisition stamp"
            ),
            "message_count": len(probe.lidar_source_witness),
            "frame_ids": sorted(
                {record["frame_id"] for record in probe.lidar_source_witness}
            ),
            "timing": stream_timing_summary(
                [record["stamp_sec"] for record in probe.lidar_source_witness]
            ),
            "samples": probe.lidar_source_witness,
        },
        "localization": {
            "message_count": (
                probe.compact_localization_count
                if probe.compact
                else len(probe.localization)
            ),
            "frame_ids": (
                sorted(probe.compact_localization_frame_ids)
                if probe.compact
                else sorted({record["frame_id"] for record in probe.localization})
            ),
            "child_frame_ids": (
                sorted(probe.compact_localization_child_frame_ids)
                if probe.compact
                else sorted({record["child_frame_id"] for record in probe.localization})
            ),
            "matched_error_count": len(errors_xy),
            "xy_error_mean_m": statistics.fmean(errors_xy) if errors_xy else None,
            "xy_error_p95_m": percentile(errors_xy, 0.95),
            "xy_error_max_m": max(errors_xy) if errors_xy else None,
            "z_error_signed_mean_m": (
                statistics.fmean(errors_z) if errors_z else None
            ),
            "z_error_abs_p95_m": percentile(list(map(abs, errors_z)), 0.95),
            "z_error_abs_max_m": max(map(abs, errors_z)) if errors_z else None,
            "longitudinal_error_signed_mean_m": (
                statistics.fmean(errors_longitudinal)
                if errors_longitudinal
                else None
            ),
            "longitudinal_error_abs_mean_m": (
                statistics.fmean(errors_longitudinal_abs)
                if errors_longitudinal_abs
                else None
            ),
            "longitudinal_error_abs_p95_m": percentile(
                errors_longitudinal_abs, 0.95
            ),
            "longitudinal_error_abs_max_m": (
                max(errors_longitudinal_abs) if errors_longitudinal_abs else None
            ),
            "lateral_error_signed_mean_m": (
                statistics.fmean(errors_lateral) if errors_lateral else None
            ),
            "lateral_error_abs_mean_m": (
                statistics.fmean(errors_lateral_abs) if errors_lateral_abs else None
            ),
            "lateral_error_abs_p95_m": percentile(errors_lateral_abs, 0.95),
            "lateral_error_abs_max_m": (
                max(errors_lateral_abs) if errors_lateral_abs else None
            ),
            "yaw_error_mean_deg": (
                statistics.fmean(errors_yaw_deg) if errors_yaw_deg else None
            ),
            "yaw_error_p95_deg": percentile(errors_yaw_deg, 0.95),
            "match_dt_abs_max_sec": max(map(abs, match_dt)) if match_dt else None,
            "xy_error_p99_m": percentile(errors_xy, 0.99),
            "timing": stream_timing_summary(localization_stamps),
            "error_diagnostics": error_diagnostics(error_samples),
        },
        "ndt": {
            "message_count": len(probe.ndt),
            "output_ratio_to_lidar": ndt_coverage[
                "matched_output_ratio_to_active_input"
            ],
            "output_ratio_contract": (
                "one-to-one stamp matches for observed LiDAR inputs from the first "
                "NDT output through the end of the run; initialization inputs are excluded"
            ),
            "active_stream_coverage": ndt_coverage,
            "legacy_all_run_output_count_ratio": (
                len(probe.ndt)
                / (probe.compact_cloud_count if probe.compact else len(probe.clouds))
                if (probe.compact_cloud_count if probe.compact else len(probe.clouds))
                else None
            ),
            "frame_ids": sorted({record["frame_id"] for record in probe.ndt}),
            "timing": stream_timing_summary(ndt_stamps),
            "initial_pose_to_first_output_sec": (
                ndt_stamps[0]
                - min(record["stamp_sec"] for record in probe.initial_poses)
                if ndt_stamps and probe.initial_poses
                else None
            ),
        },
        "plan5_measurement_fusion": {
            "raw_ndt": covariance_stream_summary(
                probe.raw_ndt, stream_timing_summary
            ),
            "gnss": covariance_stream_summary(probe.gnss, stream_timing_summary),
            "raw_gnss_minus_ndt": {
                "contract": (
                    "nearest-time raw GNSS minus raw NDT position and height; "
                    "height forwarding is matched only to exact height-only modifier "
                    "outputs; offline diagnostic only, no ground truth or estimator feedback"
                ),
                "max_pair_delta_sec": 0.075,
                "matched_count": len(raw_gnss_minus_ndt),
                "samples": raw_gnss_minus_ndt,
                "height_matched_count": len(raw_gnss_minus_ndt_height),
                "height_samples": raw_gnss_minus_ndt_height,
            },
            "modifier_output": covariance_stream_summary(
                probe.ndt, stream_timing_summary
            ),
            "forwarding": forwarding,
            "receiver_quality_forwarding": gnss_quality_forwarding_summary(
                probe.fixposition_status,
                probe.gnss,
                forwarding,
                tolerance_sec=0.05,
            ),
            "stable_forwarding": modifier_forwarding_stable_window(
                probe.raw_ndt,
                probe.gnss,
                probe.ndt,
                (sim_end - 0.25) if sim_end is not None else -math.inf,
            ),
            "graph": {
                "modifier_output_publishers": topic_publishers(
                    probe, "/localization/pose_estimator/pose_with_covariance"
                ),
                "ekf_output_publishers": topic_publishers(
                    probe, "/localization/kinematic_state"
                ),
            },
            "simulated_gnss_state": {
                "status_message_count": len(probe.fixposition_status),
                "status_counts": dict(sorted(gnss_status_counts.items())),
                "transition_count": max(0, len(gnss_status_transitions) - 1),
                "transitions": gnss_status_transitions,
                "navsat_fix_message_count": len(probe.navsat_fix),
                "navsat_status_counts": dict(
                    sorted(
                        Counter(
                            str(record["status"])
                            for record in probe.navsat_fix
                        ).items()
                    )
                ),
                "position_pose_message_count": len(probe.gnss),
                "receiver_navsat_fix": {
                    "topic": "/fixposition/gnss1",
                    "contract": (
                        "independent primary-receiver BESTGNSSPOS; this is the "
                        "only NavSatFix input authorized for gnss_poser"
                    ),
                    "message_count": len(probe.receiver_navsat_fix),
                    "frame_ids": sorted(
                        {record["frame_id"] for record in probe.receiver_navsat_fix}
                    ),
                    "status_counts": dict(
                        sorted(
                            Counter(
                                str(record["status"])
                                for record in probe.receiver_navsat_fix
                            ).items()
                        )
                    ),
                    "covariance_type_counts": dict(
                        sorted(
                            Counter(
                                str(record["covariance_type"])
                                for record in probe.receiver_navsat_fix
                            ).items()
                        )
                    ),
                    "timing": stream_timing_summary(
                        [
                            record["stamp_sec"]
                            for record in probe.receiver_navsat_fix
                        ]
                    ),
                },
                "status_timing": stream_timing_summary(
                    [
                        record["stamp_sec"]
                        for record in probe.fixposition_status
                    ]
                ),
                "navsat_timing": stream_timing_summary(
                    [record["stamp_sec"] for record in probe.navsat_fix]
                ),
            },
            "dual_projection": {
                "message_count": len(probe.gnss_position_correction),
                "timing": stream_timing_summary(
                    [
                        record["stamp_sec"]
                        for record in probe.gnss_position_correction
                    ]
                ),
                "authority_max": (
                    max(
                        record["authority"]
                        for record in probe.gnss_position_correction
                    )
                    if probe.gnss_position_correction
                    else None
                ),
                "applied_correction_norm_max_m": (
                    max(
                        math.hypot(
                            record["applied_x_m"],
                            record["applied_y_m"],
                        )
                        for record in probe.gnss_position_correction
                    )
                    if probe.gnss_position_correction
                    else None
                ),
                "applied_correction_step_max_m": (
                    max(correction_steps) if correction_steps else None
                ),
                "last": (
                    probe.gnss_position_correction[-1]
                    if probe.gnss_position_correction
                    else None
                ),
            },
            "position_integrity": {
                "telemetry_available": bool(
                    probe.gnss_position_correction
                    and "latest_position_nis"
                    in probe.gnss_position_correction[-1]
                ),
                "sequential_statistic_max": max(
                    (
                        record.get("sequential_statistic", 0.0)
                        for record in probe.gnss_position_correction
                    ),
                    default=None,
                ),
                "sequential_latched_observed": any(
                    record.get("sequential_latched", False)
                    for record in probe.gnss_position_correction
                ),
                "last": (
                    probe.gnss_position_correction[-1]
                    if probe.gnss_position_correction
                    else None
                ),
                "unique_innovation_samples": probe.unique_position_innovations,
            },
            "height_integrity": {
                "telemetry_available": bool(
                    probe.gnss_position_correction
                    and "height_accepted_count"
                    in probe.gnss_position_correction[-1]
                ),
                "accepted_count": (
                    probe.gnss_position_correction[-1].get(
                        "height_accepted_count", 0
                    )
                    if probe.gnss_position_correction
                    else 0
                ),
                "rejected_count": (
                    probe.gnss_position_correction[-1].get(
                        "height_rejected_count", 0
                    )
                    if probe.gnss_position_correction
                    else 0
                ),
                "latest_nis": (
                    probe.gnss_position_correction[-1].get("latest_height_nis")
                    if probe.gnss_position_correction
                    else None
                ),
                "last": (
                    probe.gnss_position_correction[-1]
                    if probe.gnss_position_correction
                    else None
                ),
            },
            "cross_source_nis": {
                "message_count": len(probe.gnss_ndt_cross_source_nis),
                "minimum": (
                    min(probe.gnss_ndt_cross_source_nis)
                    if probe.gnss_ndt_cross_source_nis
                    else None
                ),
                "p50": percentile(probe.gnss_ndt_cross_source_nis, 0.50),
                "p95": percentile(probe.gnss_ndt_cross_source_nis, 0.95),
                "p99": percentile(probe.gnss_ndt_cross_source_nis, 0.99),
                "maximum": (
                    max(probe.gnss_ndt_cross_source_nis)
                    if probe.gnss_ndt_cross_source_nis
                    else None
                ),
                "at_or_below_soft_gate_fraction": (
                    sum(
                        value <= 5.991464547107979
                        for value in probe.gnss_ndt_cross_source_nis
                    )
                    / len(probe.gnss_ndt_cross_source_nis)
                    if probe.gnss_ndt_cross_source_nis
                    else None
                ),
                "above_hard_gate_count": sum(
                    value > 13.815510557964274
                    for value in probe.gnss_ndt_cross_source_nis
                ),
            },
        },
        "initialization": {
            "message_count": len(probe.initial_poses),
            "unique_stamp_count": len(
                {round(record["stamp_sec"], 9) for record in probe.initial_poses}
            ),
            "messages": probe.initial_poses,
        },
        "ground_truth_message_count": (
            probe.compact_ground_truth_count
            if probe.compact
            else len(probe.ground_truth)
        ),
    }


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--output", required=True)
    parser.add_argument("--sim-duration", type=float, default=60.0)
    parser.add_argument("--wall-timeout", type=float, default=180.0)
    parser.add_argument("--clock-stall-timeout", type=float, default=0.0)
    parser.add_argument(
        "--clock-stall-min-sim-duration", type=float, default=0.0
    )
    parser.add_argument("--compact", action="store_true")
    parser.add_argument(
        "--disable-pointcloud-subscription",
        action="store_true",
        help=(
            "Do not deserialize the large raw pointcloud in this observer. "
            "Use an independently archived source counter for continuity."
        ),
    )
    args = parser.parse_args()

    rclpy.init()
    probe = RuntimeProbe(
        compact=args.compact,
        subscribe_pointcloud=not args.disable_pointcloud_subscription,
    )
    wall_start = time.monotonic()
    last_clock = None
    last_clock_change_wall = wall_start
    termination_reason = "ros_shutdown"
    try:
        while rclpy.ok():
            rclpy.spin_once(probe, timeout_sec=0.1)
            current_wall = time.monotonic()
            if probe.clock is not None and probe.clock != last_clock:
                last_clock = probe.clock
                last_clock_change_wall = current_wall
            wall_elapsed = current_wall - wall_start
            if wall_elapsed >= args.wall_timeout:
                termination_reason = "wall_timeout"
                break
            if (
                probe.first_positive_clock is not None
                and probe.clock is not None
                and probe.clock - probe.first_positive_clock >= args.sim_duration
            ):
                termination_reason = "requested_sim_duration"
                break
            if clock_stall_completion(
                first_positive_clock=probe.first_positive_clock,
                current_clock=probe.clock,
                last_clock_change_wall=last_clock_change_wall,
                current_wall=current_wall,
                stall_timeout_sec=args.clock_stall_timeout,
                minimum_sim_elapsed_sec=args.clock_stall_min_sim_duration,
            ):
                termination_reason = "finite_testrun_clock_stopped"
                break
    finally:
        wall_elapsed = time.monotonic() - wall_start
        result = summarize(probe, wall_elapsed, termination_reason)
        output = Path(args.output)
        output.parent.mkdir(parents=True, exist_ok=True)
        output.write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
        probe.destroy_node()
        rclpy.shutdown()

    return 1 if termination_reason == "wall_timeout" else 0


if __name__ == "__main__":
    raise SystemExit(main())
