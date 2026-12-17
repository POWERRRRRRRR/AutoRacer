#!/usr/bin/env python3

import argparse
from collections import defaultdict, deque
from dataclasses import dataclass
import json
import math
from pathlib import Path
import time

from autoware_adapi_v1_msgs.msg import OperationModeState
from autoware_control_msgs.msg import Control
from autoware_internal_debug_msgs.msg import (
    Float32MultiArrayStamped,
    Float32Stamped,
    Int32Stamped,
)
from autoware_planning_msgs.msg import RouteState, Trajectory
from autoware_vehicle_msgs.msg import ControlModeReport, GearReport, VelocityReport
from autoware_vehicle_msgs.msg import SteeringReport
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rosgraph_msgs.msg import Clock
from std_msgs.msg import String

from autoracer_planning.fixed_course import (
    CourseSample,
    RoadExtentSample,
    load_course_asset,
    load_road_extents,
)


COMMAND_QOS = QoSProfile(
    depth=10,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.VOLATILE,
)
GROUND_TRUTH_QOS = QoSProfile(
    depth=100,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.VOLATILE,
)
STATE_QOS = QoSProfile(
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
)
COURSE_MATCH_METHOD = (
    "continuous_3d_segment_projection_with_segment_tangent_v2"
)

# Stable order published by Autoware's DebugValues::TYPE.  Keeping the names
# beside the probe avoids changing the controller merely to obtain telemetry.
LONGITUDINAL_DIAGNOSTIC_FIELDS = (
    "dt_sec",
    "current_velocity_mps",
    "target_velocity_mps",
    "target_acceleration_mps2",
    "nearest_velocity_mps",
    "nearest_acceleration_mps2",
    "shift",
    "pitch_used_rad",
    "raw_pose_pitch_rad",
    "pitch_used_deg",
    "raw_pose_pitch_deg",
    "velocity_error_mps",
    "filtered_velocity_error_mps",
    "control_state",
    "pid_acceleration_mps2",
    "acceleration_limited_mps2",
    "jerk_limited_acceleration_mps2",
    "slope_applied_acceleration_mps2",
    "published_acceleration_mps2",
    "pid_p_contribution_mps2",
    "pid_i_contribution_mps2",
    "pid_d_contribution_mps2",
    "stopping_flag",
    "emergency_stop_flag",
    "predicted_velocity_mps",
    "calculated_acceleration_mps2",
    "raw_trajectory_pitch_rad",
    "raw_trajectory_pitch_deg",
    "stop_distance_m",
    "feedforward_scale",
    "feedforward_acceleration_mps2",
    "acceleration_error_mps2",
    "filtered_acceleration_error_mps2",
    "acceleration_feedback_applied_mps2",
    "filtered_pose_pitch_rad",
    "filtered_pose_pitch_deg",
    "smooth_stop_mode",
)

# Stable order emitted by autoware_mpc_lateral_controller::MPC::generateDiagData.
LATERAL_DIAGNOSTIC_FIELDS = (
    "final_steer_rad",
    "mpc_steer_rad",
    "feedforward_steer_rad",
    "raw_feedforward_steer_rad",
    "measured_steer_rad",
    "lateral_error_m",
    "current_yaw_rad",
    "nearest_yaw_rad",
    "yaw_error_rad",
    "reference_velocity_mps",
    "measured_velocity_mps",
    "command_yaw_rate_radps",
    "measured_steer_yaw_rate_radps",
    "path_curvature_yaw_rate_radps",
    "smoothed_path_curvature_1pm",
    "raw_path_curvature_1pm",
    "predicted_steer_rad",
    "predicted_yaw_rate_radps",
    "qp_iteration_count",
    "qp_runtime_sec",
    "qp_objective",
)


@dataclass(frozen=True)
class _CourseMatch:
    index: int
    segment_index: int
    segment_ratio: float
    progress_s_m: float
    reference_yaw_rad: float
    course_curvature_1pm: float
    course_target_acceleration_mps2: float
    cross_track_m: float
    heading_error_rad: float
    boundary_margin_m: float
    physical_road_margin_m: float | None


def _validated_road_extents(
    samples: list[CourseSample], extents: list[RoadExtentSample]
) -> list[RoadExtentSample]:
    if len(samples) != len(extents):
        raise ValueError(
            f"RoadEval extent count mismatch: course={len(samples)}, extents={len(extents)}"
        )
    for index, (sample, extent) in enumerate(zip(samples, extents)):
        heading_delta = math.atan2(
            math.sin(sample.yaw - extent.yaw), math.cos(sample.yaw - extent.yaw)
        )
        if (
            extent.index != index
            or not extent.center_on_road
            or abs(sample.s - extent.s) > 1.0e-6
            or abs(sample.x - extent.x) > 1.0e-6
            or abs(sample.y - extent.y) > 1.0e-6
            or abs(heading_delta) > 1.0e-6
        ):
            raise ValueError(f"RoadEval extent geometry mismatch at row {index}")
    return extents


class _CourseIndex:
    """Stateful continuous-course matcher used only by this validation probe."""

    def __init__(
        self,
        samples: list[CourseSample],
        vehicle_width_m: float,
        vehicle_length_m: float,
        road_extents: list[RoadExtentSample] | None = None,
        initial_search_distance_m: float = 30.0,
    ):
        if len(samples) < 2:
            raise ValueError("fixed course requires at least two samples")
        if not math.isfinite(initial_search_distance_m) or initial_search_distance_m <= 0.0:
            raise ValueError("initial course search distance must be finite and positive")
        self._samples = samples
        self._road_extents = road_extents
        self._half_width = vehicle_width_m * 0.5
        self._half_length = vehicle_length_m * 0.5
        self._initial_search_end_s = samples[0].s + initial_search_distance_m
        self._cells = defaultdict(list)
        for index, point in enumerate(samples):
            self._cells[self._cell(point.x, point.y)].append(index)
        self._last_segment_index = None

    @staticmethod
    def _cell(x, y):
        return math.floor(x / 10.0), math.floor(y / 10.0)

    def _candidate_indices(self, x, y):
        if self._last_segment_index is not None:
            return range(
                max(0, self._last_segment_index - 20),
                min(len(self._samples), self._last_segment_index + 82),
            )
        # A closed course can end centimetres from its start.  A purely
        # spatial first lookup then aliases the stationary start pose to the
        # final segment and poisons every progress/clearance metric.  The
        # online planner already binds its first match to the first 30 m and
        # then advances in a bounded, monotonic window.  Mirror that route
        # topology contract here; spatial proximity alone is not route
        # identity (Apollo/Autoware use the same route-sequence principle).
        initial = [
            index
            for index, sample in enumerate(self._samples)
            if sample.s <= self._initial_search_end_s
        ]
        if initial:
            return initial
        cell_x, cell_y = self._cell(x, y)
        for radius in range(4):
            indices = []
            for delta_x in range(-radius, radius + 1):
                for delta_y in range(-radius, radius + 1):
                    indices.extend(
                        self._cells.get((cell_x + delta_x, cell_y + delta_y), ())
                    )
            if indices:
                return indices
        return ()

    def _project_to_segment(self, segment_index, x, y, z, yaw):
        start = self._samples[segment_index]
        end = self._samples[segment_index + 1]
        delta_x = end.x - start.x
        delta_y = end.y - start.y
        delta_z = end.z - start.z
        length_squared = (
            delta_x * delta_x + delta_y * delta_y + delta_z * delta_z
        )
        if length_squared <= 1.0e-12:
            ratio = 0.0
        else:
            ratio = max(
                0.0,
                min(
                    1.0,
                    (
                        (x - start.x) * delta_x
                        + (y - start.y) * delta_y
                        + (z - start.z) * delta_z
                    )
                    / length_squared,
                ),
            )
        reference_x = start.x + ratio * delta_x
        reference_y = start.y + ratio * delta_y
        reference_z = start.z + ratio * delta_z
        # A CourseSample yaw is the outgoing-segment tangent (enforced by
        # fixed_course.validate_course).  Interpolating the yaw stored at two
        # adjacent vertices therefore rotates the reference toward the *next*
        # segment before the vehicle reaches that vertex.  The bias is small
        # on straight roads but several degrees on a 0.5 m sampled hairpin.
        # Score the same piecewise-linear geometry used by the projection:
        # its unambiguous local tangent is the projected segment direction.
        reference_yaw = math.atan2(delta_y, delta_x)
        heading_error = math.atan2(
            math.sin(yaw - reference_yaw), math.cos(yaw - reference_yaw)
        )
        return {
            "segment_index": segment_index,
            "ratio": ratio,
            "distance_squared": (
                (x - reference_x) ** 2
                + (y - reference_y) ** 2
                + (z - reference_z) ** 2
            ),
            "z_error": abs(z - reference_z),
            "reference_x": reference_x,
            "reference_y": reference_y,
            "reference_yaw": reference_yaw,
            "heading_error": heading_error,
        }

    def match(self, x, y, z, yaw):
        point_candidates = list(self._candidate_indices(x, y))
        if not point_candidates:
            return None
        segment_indices = sorted(
            {
                segment_index
                for point_index in point_candidates
                for segment_index in (point_index - 1, point_index)
                if 0 <= segment_index < len(self._samples) - 1
            }
        )
        candidates = [
            self._project_to_segment(segment_index, x, y, z, yaw)
            for segment_index in segment_indices
        ]
        plausible = [
            candidate
            for candidate in candidates
            if candidate["z_error"] <= 3.0
            and abs(candidate["heading_error"]) <= math.pi * 0.5
        ]
        if plausible:
            candidates = plausible
        projection = min(
            candidates,
            key=lambda candidate: (
                candidate["distance_squared"],
                candidate["segment_index"],
            ),
        )
        segment_index = projection["segment_index"]
        ratio = projection["ratio"]
        if self._last_segment_index is None:
            self._last_segment_index = segment_index
        else:
            self._last_segment_index = max(
                self._last_segment_index, segment_index
            )
        start = self._samples[segment_index]
        end = self._samples[segment_index + 1]
        index = segment_index + int(ratio >= 0.5)
        reference_yaw = projection["reference_yaw"]
        delta_x = x - projection["reference_x"]
        delta_y = y - projection["reference_y"]
        cross_track = (
            -math.sin(reference_yaw) * delta_x
            + math.cos(reference_yaw) * delta_y
        )
        heading_error = projection["heading_error"]
        left_offset = start.left_offset + ratio * (
            end.left_offset - start.left_offset
        )
        right_offset = start.right_offset + ratio * (
            end.right_offset - start.right_offset
        )
        heading_sweep = self._half_length * abs(math.sin(heading_error))
        left_margin = (
            left_offset - self._half_width - heading_sweep - cross_track
        )
        right_margin = (
            right_offset - self._half_width - heading_sweep + cross_track
        )
        physical_road_margin = None
        if self._road_extents is not None:
            start_extent = self._road_extents[segment_index]
            end_extent = self._road_extents[segment_index + 1]
            left_road_extent = start_extent.left_road_extent + ratio * (
                end_extent.left_road_extent - start_extent.left_road_extent
            )
            right_road_extent = start_extent.right_road_extent + ratio * (
                end_extent.right_road_extent - start_extent.right_road_extent
            )
            physical_road_margin = min(
                left_road_extent
                - self._half_width
                - heading_sweep
                - cross_track,
                right_road_extent
                - self._half_width
                - heading_sweep
                + cross_track,
            )
        return _CourseMatch(
            index=index,
            segment_index=segment_index,
            segment_ratio=ratio,
            progress_s_m=start.s + ratio * (end.s - start.s),
            reference_yaw_rad=reference_yaw,
            course_curvature_1pm=start.curvature + ratio * (
                end.curvature - start.curvature
            ),
            course_target_acceleration_mps2=start.target_acceleration
            + ratio * (end.target_acceleration - start.target_acceleration),
            cross_track_m=cross_track,
            heading_error_rad=heading_error,
            boundary_margin_m=min(left_margin, right_margin),
            physical_road_margin_m=physical_road_margin,
        )


class RateMetric:
    def __init__(self):
        self.count = 0
        self.first = None
        self.last = None
        self.max_gap_sec = 0.0
        self.non_monotonic = 0

    def update(self, stamp):
        if not math.isfinite(stamp):
            return
        if self.first is None:
            self.first = stamp
        if self.last is not None:
            gap = stamp - self.last
            if gap <= 0.0:
                self.non_monotonic += 1
            else:
                self.max_gap_sec = max(self.max_gap_sec, gap)
        self.last = stamp
        self.count += 1

    def summary(self):
        duration = 0.0 if self.first is None or self.last is None else self.last - self.first
        rate = (self.count - 1) / duration if self.count > 1 and duration > 0.0 else 0.0
        return {
            "count": self.count,
            "rate_hz": rate,
            "max_gap_sec": self.max_gap_sec,
            "non_monotonic": self.non_monotonic,
            "first_stamp_sec": self.first,
            "last_stamp_sec": self.last,
        }


def stamp_seconds(stamp):
    return float(stamp.sec) + float(stamp.nanosec) * 1.0e-9


def percentile(values, fraction):
    if not values:
        return None
    ordered = sorted(values)
    index = min(len(ordered) - 1, max(0, math.ceil(fraction * len(ordered)) - 1))
    return ordered[index]


def yaw_from_pose(pose):
    q = pose.orientation
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z),
    )


def validated_trace_period_sec(value):
    period = float(value)
    if not math.isfinite(period) or not 0.01 <= period <= 1.0:
        raise ValueError("trace period must be finite and within [0.01, 1.0] seconds")
    return period


def runtime_state_allows_steady_speed_sample(runtime_manager):
    """Return true only while the race manager is actively driving.

    The steady-speed population describes tracking during the race.  Keeping
    samples collected after the manager enters STOPPING/FINISHED mixes the
    route terminal stop into a constant-speed control metric.
    """
    return bool(runtime_manager) and runtime_manager.get("state") == "ACTIVE"


def progress_allows_steady_speed_sample(progress_s_m, course_end_s_m):
    """Exclude the existing 5 m route-completion tolerance from steady driving."""
    return float(progress_s_m) < float(course_end_s_m) - 5.0


class RaceRuntimeProbe(Node):
    def __init__(
        self,
        course_path,
        output,
        trace_output=None,
        speed_limit_mps=100.0,
        trace_period_sec=0.1,
    ):
        super().__init__("race_runtime_probe")
        _, samples = load_course_asset(course_path)
        road_extents = _validated_road_extents(
            samples, load_road_extents(course_path / "road_extents.csv")
        )
        self._samples = samples
        self._course = _CourseIndex(
            samples,
            vehicle_width_m=1.801,
            vehicle_length_m=4.381,
            road_extents=road_extents,
        )
        self._localization_course = _CourseIndex(
            samples, vehicle_width_m=1.801, vehicle_length_m=4.381
        )
        self._ndt_course = _CourseIndex(
            samples, vehicle_width_m=1.801, vehicle_length_m=4.381
        )
        self._output = output
        self._speed_limit_mps = speed_limit_mps
        self._trace_output = trace_output
        self._trace_period_sec = validated_trace_period_sec(trace_period_sec)
        self._trace_min_interval_sec = self._trace_period_sec - min(
            0.005, 0.05 * self._trace_period_sec
        )
        self._trace_stream = None
        self._last_trace_stamp = -math.inf
        self._trace_line_count = 0
        if trace_output is not None:
            trace_output.parent.mkdir(parents=True, exist_ok=True)
            self._trace_stream = trace_output.open("w", encoding="utf-8")
        self._started_wall = time.time()
        self._finished = False
        self._route_state = None
        self._runtime_manager = None
        self._latest_localization = None
        self._latest_localization_stamp = None
        self._latest_trajectory_stamp = None
        self._latest_trajectory_point_count = 0
        self._latest_ndt = None
        self._latest_ndt_stamp = None
        self._ground_truth_history = deque(maxlen=100)
        self._pending_localization_samples = deque()
        self._latest_clock = None
        self._latest_raw_control = None
        self._latest_final_control = None
        self._latest_steering = None
        self._latest_velocity = None
        self._latest_ekf_pose_gate = None
        self._latest_ndt_quality = {}
        self._latest_longitudinal_diagnostic = None
        self._latest_lateral_diagnostic = None
        self._latest_controller_slope = None
        self._latest_speed_mps = 0.0
        self._metrics_started = False
        self._metrics_start_sim = None
        self._metrics_start_wall = None
        self._last_metric_sim = None
        self._arrived_wall = None
        self._rates = {
            "ground_truth": RateMetric(),
            "localization": RateMetric(),
            "trajectory": RateMetric(),
            "raw_control": RateMetric(),
            "final_control": RateMetric(),
            "vehicle_status": RateMetric(),
        }
        self._progress_s = 0.0
        self._latest_course_match = None
        self._distance_m = 0.0
        self._previous_gt = None
        self._max_abs_cross_track_m = 0.0
        self._max_abs_heading_error_deg = 0.0
        self._min_boundary_margin_m = math.inf
        self._min_physical_road_margin_m = math.inf
        self._max_speed_mps = 0.0
        self._max_localization_xy_error_m = 0.0
        self._cross_track_samples = []
        self._heading_error_samples_deg = []
        self._localized_course_cross_track_samples = []
        self._localized_course_heading_error_samples_deg = []
        self._localization_error_samples_m = []
        self._localization_yaw_error_samples_deg = []
        self._localization_evaluated_samples = 0
        self._localization_matched_samples = 0
        self._localization_over_1m_since = None
        self._localization_longest_over_1m_sec = 0.0
        self._steady_speed_error_samples_mps = []
        self._final_apply_age_samples_sec = []
        self._steady_candidate_since_sim = None
        self._ground_truth_discontinuities = 0
        self._extrema = {}
        self._fault_reasons = []
        self._control_mode = None
        self._gear = None
        self._operation_mode = None

        self.create_subscription(Clock, "/clock", self._on_clock, COMMAND_QOS)
        self.create_subscription(
            PoseWithCovarianceStamped,
            "/carmaker/ground_truth/pose",
            self._on_ground_truth,
            GROUND_TRUTH_QOS,
        )
        self.create_subscription(
            Odometry, "/localization/kinematic_state", self._on_localization, COMMAND_QOS
        )
        self.create_subscription(
            PoseWithCovarianceStamped,
            "/localization/pose_estimator/pose_with_covariance",
            self._on_ndt,
            COMMAND_QOS,
        )
        self.create_subscription(
            Trajectory,
            "/planning/trajectory",
            self._on_trajectory,
            COMMAND_QOS,
        )
        self.create_subscription(
            Control,
            "/control/trajectory_follower/control_cmd",
            self._on_raw_control,
            COMMAND_QOS,
        )
        self.create_subscription(
            Control,
            "/control/command/control_cmd",
            self._on_final_control,
            COMMAND_QOS,
        )
        self.create_subscription(
            VelocityReport,
            "/vehicle/status/velocity_status",
            self._on_velocity,
            COMMAND_QOS,
        )
        self.create_subscription(
            SteeringReport,
            "/vehicle/status/steering_status",
            self._on_steering,
            COMMAND_QOS,
        )
        self.create_subscription(
            String,
            "/system/race_runtime/state",
            self._on_runtime_manager,
            STATE_QOS,
        )
        self.create_subscription(
            RouteState, "/planning/route_state", self._on_route_state, STATE_QOS
        )
        self.create_subscription(
            ControlModeReport,
            "/vehicle/status/control_mode",
            lambda msg: setattr(self, "_control_mode", int(msg.mode)),
            COMMAND_QOS,
        )
        self.create_subscription(
            GearReport,
            "/vehicle/status/gear_status",
            lambda msg: setattr(self, "_gear", int(msg.report)),
            COMMAND_QOS,
        )
        self.create_subscription(
            OperationModeState,
            "/system/operation_mode/state",
            lambda msg: setattr(
                self,
                "_operation_mode",
                {
                    "mode": int(msg.mode),
                    "control_enabled": bool(msg.is_autoware_control_enabled),
                },
            ),
            STATE_QOS,
        )
        if self._trace_stream is not None:
            self.create_subscription(
                DiagnosticArray,
                "/diagnostics",
                self._on_diagnostics,
                COMMAND_QOS,
            )
            for topic, key, msg_type in (
                (
                    "/localization/pose_estimator/transform_probability",
                    "transform_probability",
                    Float32Stamped,
                ),
                (
                    "/localization/pose_estimator/nearest_voxel_transformation_likelihood",
                    "nearest_voxel_transformation_likelihood",
                    Float32Stamped,
                ),
                (
                    "/localization/pose_estimator/iteration_num",
                    "iteration_num",
                    Int32Stamped,
                ),
                (
                    "/localization/pose_estimator/initial_to_result_distance",
                    "initial_to_result_distance_m",
                    Float32Stamped,
                ),
                (
                    "/localization/pose_estimator/exe_time_ms",
                    "execution_time_ms",
                    Float32Stamped,
                ),
            ):
                self.create_subscription(
                    msg_type,
                    topic,
                    lambda msg, name=key: self._on_ndt_quality(name, msg),
                    COMMAND_QOS,
                )
            self.create_subscription(
                Float32MultiArrayStamped,
                "/controller/output/longitudinal_diagnostic",
                self._on_longitudinal_diagnostic,
                COMMAND_QOS,
            )
            self.create_subscription(
                Float32MultiArrayStamped,
                "/controller/output/lateral_diagnostic",
                self._on_lateral_diagnostic,
                COMMAND_QOS,
            )
            self.create_subscription(
                Float32MultiArrayStamped,
                "/controller/output/slope_angle",
                self._on_controller_slope,
                COMMAND_QOS,
            )
        self.create_timer(5.0, self._write_running)

    def _on_clock(self, msg):
        self._latest_clock = stamp_seconds(msg.clock)

    def _on_localization(self, msg):
        self._latest_localization = msg
        self._latest_localization_stamp = stamp_seconds(msg.header.stamp)
        self._rates["localization"].update(self._latest_localization_stamp)
        if not self._metrics_started:
            return
        estimate_pose = msg.pose.pose
        estimate = estimate_pose.position
        estimate_yaw = yaw_from_pose(estimate_pose)
        course_match = self._localization_course.match(
            float(estimate.x),
            float(estimate.y),
            float(estimate.z),
            estimate_yaw,
        )
        if course_match is not None:
            self._localized_course_cross_track_samples.append(
                abs(course_match.cross_track_m)
            )
            self._localized_course_heading_error_samples_deg.append(
                abs(math.degrees(course_match.heading_error_rad))
            )
        self._pending_localization_samples.append(
            (
                self._latest_localization_stamp,
                float(estimate.x),
                float(estimate.y),
                estimate_yaw,
            )
        )
        self._drain_pending_localization_samples()

    def _drain_pending_localization_samples(self):
        if not self._ground_truth_history:
            return
        latest_ground_truth_stamp = self._ground_truth_history[-1][0]
        while (
            self._pending_localization_samples
            and self._pending_localization_samples[0][0]
            <= latest_ground_truth_stamp
        ):
            localization = self._pending_localization_samples.popleft()
            localization_stamp, estimate_x, estimate_y, estimate_yaw = localization
            self._localization_evaluated_samples += 1
            ground_truth = min(
                self._ground_truth_history,
                key=lambda sample: abs(sample[0] - localization_stamp),
            )
            if abs(ground_truth[0] - localization_stamp) > 0.03:
                self._end_localization_excursion(localization_stamp)
                continue

            self._localization_matched_samples += 1
            error = math.hypot(
                ground_truth[1] - estimate_x,
                ground_truth[2] - estimate_y,
            )
            self._localization_error_samples_m.append(error)
            yaw_delta = ground_truth[3] - estimate_yaw
            localization_yaw_error = abs(
                math.degrees(math.atan2(math.sin(yaw_delta), math.cos(yaw_delta)))
            )
            self._localization_yaw_error_samples_deg.append(
                localization_yaw_error
            )
            if error > 1.0:
                if self._localization_over_1m_since is None:
                    self._localization_over_1m_since = localization_stamp
            else:
                self._end_localization_excursion(localization_stamp)
            if error > self._max_localization_xy_error_m:
                self._max_localization_xy_error_m = error
                self._extrema["max_localization_xy_error"] = {
                    "sim_stamp": localization_stamp,
                    "progress_s_m": self._progress_s,
                    "x": ground_truth[1],
                    "y": ground_truth[2],
                    "xy_error_m": error,
                }

    def _on_ndt(self, msg):
        self._latest_ndt = msg
        self._latest_ndt_stamp = stamp_seconds(msg.header.stamp)

    def _on_trajectory(self, msg):
        self._latest_trajectory_stamp = stamp_seconds(msg.header.stamp)
        self._latest_trajectory_point_count = len(msg.points)
        self._rates["trajectory"].update(self._latest_trajectory_stamp)

    def _on_raw_control(self, msg):
        self._rates["raw_control"].update(stamp_seconds(msg.stamp))
        self._latest_raw_control = msg

    def _end_localization_excursion(self, stamp):
        if self._localization_over_1m_since is None:
            return
        self._localization_longest_over_1m_sec = max(
            self._localization_longest_over_1m_sec,
            stamp - self._localization_over_1m_since,
        )
        self._localization_over_1m_since = None

    def _on_final_control(self, msg):
        stamp = stamp_seconds(msg.stamp)
        self._rates["final_control"].update(stamp)
        self._latest_final_control = msg
        if self._metrics_started and self._latest_clock is not None:
            age = self._latest_clock - stamp
            if 0.0 <= age <= 1.0:
                self._final_apply_age_samples_sec.append(age)
        steady = (
            float(msg.longitudinal.velocity) > 0.5
            and self._latest_course_match is not None
            # The actuator command already contains gravity compensation.  On
            # a slope it can be near zero while the immutable course reference
            # is deliberately accelerating or braking, so it must not define
            # the steady-speed scoring population.
            and abs(self._latest_course_match.course_target_acceleration_mps2)
            < 0.2
        )
        if steady:
            if self._steady_candidate_since_sim is None:
                self._steady_candidate_since_sim = stamp
        else:
            self._steady_candidate_since_sim = None

    def _on_steering(self, msg):
        self._latest_steering = msg

    def _on_diagnostics(self, msg):
        for status in msg.status:
            values = {entry.key: entry.value for entry in status.values}
            if "pose_mahalanobis_distance" not in values:
                continue
            try:
                self._latest_ekf_pose_gate = {
                    "stamp": stamp_seconds(msg.header.stamp),
                    "passed": values.get("pose_is_passed_mahalanobis_gate") == "True",
                    "distance": float(values["pose_mahalanobis_distance"]),
                    "threshold": float(values["pose_mahalanobis_distance_threshold"]),
                }
            except (KeyError, ValueError):
                continue

    def _on_ndt_quality(self, name, msg):
        self._latest_ndt_quality[name] = {
            "stamp": stamp_seconds(msg.stamp),
            "value": float(msg.data),
        }

    def _on_longitudinal_diagnostic(self, msg):
        values = tuple(float(value) for value in msg.data)
        if len(values) != len(LONGITUDINAL_DIAGNOSTIC_FIELDS):
            self._latest_longitudinal_diagnostic = {
                "stamp": stamp_seconds(msg.stamp),
                "valid": False,
                "value_count": len(values),
                "expected_value_count": len(LONGITUDINAL_DIAGNOSTIC_FIELDS),
            }
            return
        self._latest_longitudinal_diagnostic = {
            "stamp": stamp_seconds(msg.stamp),
            "valid": True,
            **dict(zip(LONGITUDINAL_DIAGNOSTIC_FIELDS, values)),
        }

    def _on_lateral_diagnostic(self, msg):
        values = tuple(float(value) for value in msg.data)
        if len(values) != len(LATERAL_DIAGNOSTIC_FIELDS):
            self._latest_lateral_diagnostic = {
                "stamp": stamp_seconds(msg.stamp),
                "valid": False,
                "value_count": len(values),
                "expected_value_count": len(LATERAL_DIAGNOSTIC_FIELDS),
            }
            return
        self._latest_lateral_diagnostic = {
            "stamp": stamp_seconds(msg.stamp),
            "valid": True,
            **dict(zip(LATERAL_DIAGNOSTIC_FIELDS, values)),
        }

    def _on_controller_slope(self, msg):
        self._latest_controller_slope = {
            "stamp": stamp_seconds(msg.stamp),
            "valid": len(msg.data) == 1,
            "pitch_used_rad": None if len(msg.data) != 1 else float(msg.data[0]),
        }

    def _on_ground_truth(self, msg):
        self._rates["ground_truth"].update(stamp_seconds(msg.header.stamp))
        sim_stamp = stamp_seconds(msg.header.stamp)
        pose = msg.pose.pose
        x = float(pose.position.x)
        y = float(pose.position.y)
        self._ground_truth_history.append((sim_stamp, x, y, yaw_from_pose(pose)))
        if not self._metrics_started:
            return
        self._last_metric_sim = sim_stamp
        if self._previous_gt is not None:
            step = math.hypot(x - self._previous_gt[0], y - self._previous_gt[1])
            if step <= 2.0:
                self._distance_m += step
            else:
                self._ground_truth_discontinuities += 1
        self._previous_gt = (x, y)
        match = self._course.match(
            x, y, float(pose.position.z), yaw_from_pose(pose)
        )
        if match is not None:
            self._latest_course_match = match
            self._progress_s = max(self._progress_s, match.progress_s_m)
            cross_track = abs(match.cross_track_m)
            heading_error_deg = abs(math.degrees(match.heading_error_rad))
            self._cross_track_samples.append(cross_track)
            self._heading_error_samples_deg.append(heading_error_deg)
            detail = {
                "sim_stamp": sim_stamp,
                "progress_s_m": match.progress_s_m,
                "course_index": int(match.index),
                "course_segment_index": int(match.segment_index),
                "course_segment_ratio": match.segment_ratio,
                "course_reference_yaw_deg": math.degrees(
                    match.reference_yaw_rad
                ),
                "x": x,
                "y": y,
                "cross_track_m": float(match.cross_track_m),
                "heading_error_deg": math.degrees(match.heading_error_rad),
                "boundary_margin_m": float(match.boundary_margin_m),
                "physical_road_margin_m": match.physical_road_margin_m,
                "speed_mps": self._latest_speed_mps,
            }
            if cross_track > self._max_abs_cross_track_m:
                self._extrema["max_abs_cross_track"] = detail
            self._max_abs_cross_track_m = max(
                self._max_abs_cross_track_m, cross_track
            )
            if heading_error_deg > self._max_abs_heading_error_deg:
                self._extrema["max_abs_heading_error"] = detail
            self._max_abs_heading_error_deg = max(
                self._max_abs_heading_error_deg,
                heading_error_deg,
            )
            if match.boundary_margin_m < self._min_boundary_margin_m:
                self._extrema["min_boundary_margin"] = detail
            self._min_boundary_margin_m = min(
                self._min_boundary_margin_m, match.boundary_margin_m
            )
            if (
                match.physical_road_margin_m is not None
                and match.physical_road_margin_m < self._min_physical_road_margin_m
            ):
                self._extrema["min_physical_road_margin"] = detail
                self._min_physical_road_margin_m = match.physical_road_margin_m
            self._write_trace_sample(sim_stamp, x, y, pose, match)
        self._drain_pending_localization_samples()

    @staticmethod
    def _control_trace(msg):
        if msg is None:
            return None
        return {
            "stamp": stamp_seconds(msg.stamp),
            "steering_tire_angle_rad": float(msg.lateral.steering_tire_angle),
            "steering_tire_rate_radps": float(
                msg.lateral.steering_tire_rotation_rate
            ),
            "velocity_mps": float(msg.longitudinal.velocity),
            "acceleration_mps2": float(msg.longitudinal.acceleration),
        }

    @staticmethod
    def _pose_trace(
        msg, stamp, course, gt_x, gt_y, max_age, sim_stamp, gt_z=None
    ):
        if msg is None or stamp is None or abs(sim_stamp - stamp) > max_age:
            return None
        pose = msg.pose.pose
        x = float(pose.position.x)
        y = float(pose.position.y)
        match = course.match(x, y, float(pose.position.z), yaw_from_pose(pose))
        covariance = msg.pose.covariance
        trace = {
            "stamp": stamp,
            "age_sec": sim_stamp - stamp,
            "x": x,
            "y": y,
            "z": float(pose.position.z),
            "yaw_rad": yaw_from_pose(pose),
            "xy_error_to_gt_m": math.hypot(x - gt_x, y - gt_y),
            "z_error_to_gt_m": None
            if gt_z is None
            else float(pose.position.z) - gt_z,
            "cross_track_m": None if match is None else match.cross_track_m,
            "heading_error_deg": None
            if match is None
            else math.degrees(match.heading_error_rad),
            "covariance_xy_yaw": [
                float(covariance[0]),
                float(covariance[1]),
                float(covariance[6]),
                float(covariance[7]),
                float(covariance[35]),
            ],
        }
        if hasattr(msg, "twist"):
            trace["longitudinal_velocity_mps"] = float(
                msg.twist.twist.linear.x
            )
        return trace

    def _write_trace_sample(self, sim_stamp, x, y, pose, match):
        if (
            self._trace_stream is None
            or sim_stamp - self._last_trace_stamp < self._trace_min_interval_sec
        ):
            return
        self._last_trace_stamp = sim_stamp
        payload = {
            "schema_version": 7,
            "sim_stamp": sim_stamp,
            "progress_s_m": match.progress_s_m,
            "course_index": int(match.index),
            "course_segment_index": int(match.segment_index),
            "course_segment_ratio": match.segment_ratio,
            "course_reference_yaw_deg": math.degrees(
                match.reference_yaw_rad
            ),
            "course_curvature_1pm": match.course_curvature_1pm,
            "speed_mps": self._latest_speed_mps,
            "ground_truth": {
                "x": x,
                "y": y,
                "z": float(pose.position.z),
                "yaw_rad": yaw_from_pose(pose),
                "cross_track_m": match.cross_track_m,
                "heading_error_deg": math.degrees(match.heading_error_rad),
                "boundary_margin_m": match.boundary_margin_m,
                "physical_road_margin_m": match.physical_road_margin_m,
            },
            "localization": self._pose_trace(
                self._latest_localization,
                self._latest_localization_stamp,
                self._localization_course,
                x,
                y,
                0.05,
                sim_stamp,
                gt_z=float(pose.position.z),
            ),
            "raw_ndt": self._pose_trace(
                self._latest_ndt,
                self._latest_ndt_stamp,
                self._ndt_course,
                x,
                y,
                0.15,
                sim_stamp,
                gt_z=float(pose.position.z),
            ),
            "trajectory": None
            if self._latest_trajectory_stamp is None
            else {
                "stamp": self._latest_trajectory_stamp,
                "age_sec": sim_stamp - self._latest_trajectory_stamp,
                "point_count": self._latest_trajectory_point_count,
            },
            "raw_control": self._control_trace(self._latest_raw_control),
            "final_control": self._control_trace(self._latest_final_control),
            "actual_steering_tire_angle_rad": None
            if self._latest_steering is None
            else float(self._latest_steering.steering_tire_angle),
            "steering_status": None
            if self._latest_steering is None
            else {
                "stamp": stamp_seconds(self._latest_steering.stamp),
                "steering_tire_angle_rad": float(
                    self._latest_steering.steering_tire_angle
                ),
            },
            "vehicle_status": None
            if self._latest_velocity is None
            else {
                "stamp": stamp_seconds(self._latest_velocity.header.stamp),
                "longitudinal_velocity_mps": float(
                    self._latest_velocity.longitudinal_velocity
                ),
                "lateral_velocity_mps": float(
                    self._latest_velocity.lateral_velocity
                ),
                "yaw_rate_radps": float(self._latest_velocity.heading_rate),
            },
            "ekf_pose_gate": self._latest_ekf_pose_gate,
            "ndt_quality": dict(self._latest_ndt_quality),
            "longitudinal_controller": self._latest_longitudinal_diagnostic,
            "lateral_controller": self._latest_lateral_diagnostic,
            "controller_slope": self._latest_controller_slope,
        }
        self._trace_stream.write(json.dumps(payload, sort_keys=True) + "\n")
        self._trace_line_count += 1
        if self._trace_line_count % 50 == 0:
            self._trace_stream.flush()

    def close_trace(self):
        if self._trace_stream is None:
            return
        self._trace_stream.flush()
        self._trace_stream.close()
        self._trace_stream = None

    def _on_velocity(self, msg):
        self._rates["vehicle_status"].update(stamp_seconds(msg.header.stamp))
        self._latest_velocity = msg
        stamp = stamp_seconds(msg.header.stamp)
        speed = abs(float(msg.longitudinal_velocity))
        self._latest_speed_mps = speed
        self._max_speed_mps = max(self._max_speed_mps, speed)
        if (
            self._metrics_started
            and runtime_state_allows_steady_speed_sample(self._runtime_manager)
            and progress_allows_steady_speed_sample(
                self._progress_s, self._samples[-1].s
            )
            and self._latest_final_control is not None
            and self._steady_candidate_since_sim is not None
            and stamp - self._steady_candidate_since_sim >= 1.0
        ):
            target = float(self._latest_final_control.longitudinal.velocity)
            self._steady_speed_error_samples_mps.append(abs(target - speed))

    def _on_runtime_manager(self, msg):
        self._runtime_manager = json.loads(msg.data)
        if self._runtime_manager.get("state") == "ACTIVE" and not self._metrics_started:
            for name in ("trajectory", "raw_control", "final_control"):
                self._rates[name] = RateMetric()
            self._metrics_started = True
            self._metrics_start_wall = time.monotonic()
            self._metrics_start_sim = float(self._runtime_manager.get("stamp", 0.0))
        if self._runtime_manager.get("state") == "FAULT":
            reason = str(self._runtime_manager.get("reason", "RUNTIME_FAULT"))
            if reason not in self._fault_reasons:
                self._fault_reasons.append(reason)

    def _on_route_state(self, msg):
        self._route_state = int(msg.state)
        if self._route_state == RouteState.ARRIVED:
            if self._arrived_wall is None:
                self._arrived_wall = time.monotonic()

    def _passes(self):
        raw = self._rates["raw_control"].summary()
        final = self._rates["final_control"].summary()
        trajectory = self._rates["trajectory"].summary()
        localization = self._rates["localization"].summary()
        vehicle_status = self._rates["vehicle_status"].summary()
        speed_p95 = percentile(self._steady_speed_error_samples_mps, 0.95)
        speed_max = max(self._steady_speed_error_samples_mps, default=math.inf)
        apply_p95 = percentile(self._final_apply_age_samples_sec, 0.95)
        apply_max = max(self._final_apply_age_samples_sec, default=math.inf)
        localization_p95 = percentile(self._localization_error_samples_m, 0.95)
        localization_p99 = percentile(self._localization_error_samples_m, 0.99)
        localization_yaw_p95 = percentile(
            self._localization_yaw_error_samples_deg, 0.95
        )
        localization_matched_ratio = self._localization_matched_ratio()
        localization_first_output_delay = self._rates["localization"].first
        localized_course_cross_track_p95 = percentile(
            self._localized_course_cross_track_samples, 0.95
        )
        localized_course_heading_error_max = max(
            self._localized_course_heading_error_samples_deg,
            default=math.inf,
        )
        heading_error_p95 = percentile(self._heading_error_samples_deg, 0.95)
        sim_to_wall_ratio = self._sim_to_wall_ratio()
        return (
            not self._fault_reasons
            and self._route_state == RouteState.ARRIVED
            and self._progress_s >= self._samples[-1].s - 5.0
            and raw["rate_hz"] >= 30.0
            and final["rate_hz"] >= 30.0
            and trajectory["rate_hz"] >= 9.0
            and localization["rate_hz"] >= 45.0
            and vehicle_status["rate_hz"] >= 18.0
            and raw["max_gap_sec"] <= 0.20
            and final["max_gap_sec"] <= 0.20
            and trajectory["max_gap_sec"] <= 0.35
            and localized_course_cross_track_p95 is not None
            and localized_course_cross_track_p95 <= 0.50
            and localized_course_heading_error_max <= 8.0
            and heading_error_p95 is not None
            and heading_error_p95 <= 3.0
            and self._min_physical_road_margin_m >= 0.20
            and math.isfinite(self._max_speed_mps)
            and self._max_speed_mps <= self._speed_limit_mps + 0.50
            and localization_p95 is not None
            and localization_p95 <= 1.0
            and localization_p99 is not None
            and localization_p99 <= 1.50
            and self._max_localization_xy_error_m <= 2.0
            and localization_yaw_p95 is not None
            and localization_yaw_p95 <= 1.50
            and localization_matched_ratio >= 0.995
            and localization_first_output_delay is not None
            and localization_first_output_delay <= 25.0
            and localization["max_gap_sec"] <= 0.50
            and speed_p95 is not None
            and speed_p95 <= 0.50
            and speed_max <= 1.00
            and apply_p95 is not None
            and apply_p95 <= 0.05
            and apply_max <= 0.10
            and self._ground_truth_discontinuities == 0
            and sim_to_wall_ratio is not None
            and 0.90 <= sim_to_wall_ratio <= 1.10
        )

    def summary(self, result, *, full_metrics=True):
        minimum_margin = (
            None if not math.isfinite(self._min_boundary_margin_m)
            else self._min_boundary_margin_m
        )
        minimum_physical_road_margin = (
            None
            if not math.isfinite(self._min_physical_road_margin_m)
            else self._min_physical_road_margin_m
        )
        return {
            "schema_version": 6,
            "result": result,
            "wall_duration_sec": time.time() - self._started_wall,
            "route_state": self._route_state,
            "course_length_m": self._samples[-1].s,
            "progress_s_m": self._progress_s,
            "ground_truth_distance_m": self._distance_m,
            "max_abs_cross_track_m": self._max_abs_cross_track_m,
            "p95_abs_cross_track_m": percentile(self._cross_track_samples, 0.95)
            if full_metrics
            else None,
            "max_abs_heading_error_deg": self._max_abs_heading_error_deg,
            "p95_abs_heading_error_deg": (
                percentile(self._heading_error_samples_deg, 0.95)
                if full_metrics
                else None
            ),
            "course_tracking": {
                "reference_pose": "localization/kinematic_state",
                "course_match": COURSE_MATCH_METHOD,
                "cross_track_abs_p95_m": (
                    percentile(self._localized_course_cross_track_samples, 0.95)
                    if full_metrics
                    else None
                ),
                "cross_track_abs_max_m": (
                    max(self._localized_course_cross_track_samples, default=None)
                    if full_metrics
                    else None
                ),
                "heading_error_abs_p95_deg": (
                    percentile(
                        self._localized_course_heading_error_samples_deg, 0.95
                    )
                    if full_metrics
                    else None
                ),
                "heading_error_abs_max_deg": (
                    max(
                        self._localized_course_heading_error_samples_deg,
                        default=None,
                    )
                    if full_metrics
                    else None
                ),
            },
            "min_boundary_margin_m": minimum_margin,
            "min_physical_road_margin_m": minimum_physical_road_margin,
            "max_speed_mps": self._max_speed_mps,
            "configured_speed_limit_mps": self._speed_limit_mps,
            "localization": {
                "xy_error_m": {
                    "mean": (
                        sum(self._localization_error_samples_m)
                        / len(self._localization_error_samples_m)
                        if full_metrics and self._localization_error_samples_m
                        else None
                    ),
                    "p95": (
                        percentile(self._localization_error_samples_m, 0.95)
                        if full_metrics
                        else None
                    ),
                    "p99": (
                        percentile(self._localization_error_samples_m, 0.99)
                        if full_metrics
                        else None
                    ),
                    "max": self._max_localization_xy_error_m,
                },
                "yaw_error_p95_deg": (
                    percentile(self._localization_yaw_error_samples_deg, 0.95)
                    if full_metrics
                    else None
                ),
                "matched_ratio": self._localization_matched_ratio(),
                "first_output_delay_sec": self._rates["localization"].first,
                "max_output_gap_sec": self._rates["localization"].max_gap_sec,
                "longest_over_1m_sec": self._longest_localization_over_1m(),
                "evaluated_samples": self._localization_evaluated_samples,
                "matched_samples": self._localization_matched_samples,
                "pending_samples": len(self._pending_localization_samples),
            },
            "steady_speed_error_mps": {
                "population": "active_course_reference_abs_acceleration_below_0.2_mps2",
                "count": len(self._steady_speed_error_samples_mps),
                "p95": (
                    percentile(self._steady_speed_error_samples_mps, 0.95)
                    if full_metrics
                    else None
                ),
                "max": (
                    max(self._steady_speed_error_samples_mps, default=None)
                    if full_metrics
                    else None
                ),
            },
            "final_control_apply_age_sec": {
                "count": len(self._final_apply_age_samples_sec),
                "p95": (
                    percentile(self._final_apply_age_samples_sec, 0.95)
                    if full_metrics
                    else None
                ),
                "max": (
                    max(self._final_apply_age_samples_sec, default=None)
                    if full_metrics
                    else None
                ),
            },
            "sim_to_wall_ratio": self._sim_to_wall_ratio(),
            "ground_truth_discontinuities": self._ground_truth_discontinuities,
            "control_mode": self._control_mode,
            "gear": self._gear,
            "operation_mode": self._operation_mode,
            "extrema": self._extrema,
            "fault_reasons": self._fault_reasons,
            "runtime_manager": self._runtime_manager,
            "rates": {name: metric.summary() for name, metric in self._rates.items()},
            "diagnostic_trace": None
            if self._trace_output is None
            else {
                "path": str(self._trace_output),
                "schema_version": 7,
                "sample_count": self._trace_line_count,
            },
            "report_generation": {
                "running_summary": "lightweight_no_distribution_sort",
                "full_metrics": full_metrics,
            },
        }

    def write(self, result):
        payload = (
            json.dumps(
                self.summary(result, full_metrics=result != "RUNNING"),
                indent=2,
                sort_keys=True,
            )
            + "\n"
        )
        temporary = self._output.with_suffix(self._output.suffix + ".tmp")
        temporary.write_text(payload, encoding="utf-8")
        temporary.replace(self._output)

    def _write_running(self):
        if self._finished:
            return
        if self._fault_reasons:
            self._finished = True
            self.write("FAIL")
            return
        if self._arrived_wall is not None and time.monotonic() - self._arrived_wall >= 2.0:
            self._finished = True
            self.write("PASS" if self._passes() else "FAIL")
            return
        self.write("RUNNING")

    def _sim_to_wall_ratio(self):
        if (
            self._metrics_start_sim is None
            or self._metrics_start_wall is None
            or self._last_metric_sim is None
        ):
            return None
        wall_duration = time.monotonic() - self._metrics_start_wall
        if wall_duration <= 0.0:
            return None
        return (self._last_metric_sim - self._metrics_start_sim) / wall_duration

    def _localization_matched_ratio(self):
        if self._localization_evaluated_samples == 0:
            return 0.0
        return self._localization_matched_samples / self._localization_evaluated_samples

    def _longest_localization_over_1m(self):
        longest = self._localization_longest_over_1m_sec
        if (
            self._localization_over_1m_since is not None
            and self._last_metric_sim is not None
        ):
            longest = max(
                longest,
                self._last_metric_sim - self._localization_over_1m_since,
            )
        return longest


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--course", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--trace", type=Path)
    parser.add_argument("--trace-period-sec", type=float, default=0.1)
    parser.add_argument("--speed-limit-mps", type=float, default=100.0)
    args = parser.parse_args()
    if not math.isfinite(args.speed_limit_mps) or args.speed_limit_mps <= 0.0:
        raise ValueError("speed limit must be positive and finite")
    validated_trace_period_sec(args.trace_period_sec)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    node = RaceRuntimeProbe(
        args.course,
        args.output,
        args.trace,
        args.speed_limit_mps,
        args.trace_period_sec,
    )
    try:
        while rclpy.ok() and not node._finished:
            rclpy.spin_once(node, timeout_sec=0.2)
    finally:
        if not node._finished:
            node.write("INCOMPLETE")
        node.close_trace()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
