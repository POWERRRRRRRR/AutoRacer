import bisect
import copy
import csv
from dataclasses import dataclass
import math
from pathlib import Path
import time

from autoracer_planning.measured_dynamics import MeasuredDynamics

from autoware_adapi_v1_msgs.msg import LocalizationInitializationState
from autoware_planning_msgs.msg import RouteState, Trajectory
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import Point, Pose
from nav_msgs.msg import Odometry
import rclpy
from rclpy._rclpy_pybind11 import RCLError
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from visualization_msgs.msg import Marker, MarkerArray


@dataclass(frozen=True)
class LocalPlannerConfig:
    lookahead_distance_m: float = 40.0
    backward_distance_m: float = 2.0
    min_point_distance_m: float = 0.05
    max_speed_mps: float = 5.0
    max_accel_mps2: float = 0.8
    max_decel_mps2: float = -1.5
    nearest_search_forward_distance_m: float = 3.0
    nearest_search_forward_time_sec: float = 0.35
    initial_search_distance_m: float = 30.0
    nearest_position_gate_m: float = 3.0
    heading_gate_rad: float = math.radians(60.0)
    z_gate_m: float = 3.0
    command_latency_sec: float = 0.2
    stopping_margin_m: float = 5.0
    departure_speed_mps: float = 0.1
    measured_dynamics: MeasuredDynamics | None = None
    vehicle_width_m: float = 0.6
    vehicle_length_m: float = 0.8
    boundary_margin_m: float = 0.05
    boundary_check_enabled: bool = True


@dataclass(frozen=True)
class PreparedTrajectory:
    header: object
    points: tuple
    distances: tuple
    curvatures: tuple = ()


@dataclass(frozen=True)
class BoundaryProfile:
    left_offsets: tuple
    right_offsets: tuple
    poses: tuple = ()


def load_boundary_profile(course_path: str) -> BoundaryProfile | None:
    """Load route-reference offsets; they do not establish physical edges."""
    if not course_path:
        return None
    path = Path(course_path) / "course.csv"
    if not path.exists():
        return None
    left = []
    right = []
    poses = []
    try:
        with path.open(newline="", encoding="utf-8") as stream:
            for row in csv.DictReader(stream):
                left_value = float(row["left_offset"])
                right_value = float(row["right_offset"])
                pose = tuple(float(row[key]) for key in ("x", "y", "z", "yaw"))
                if not all(math.isfinite(value) for value in (left_value, right_value, *pose)):
                    return None
                if left_value < 0.0 or right_value < 0.0:
                    return None
                left.append(left_value)
                right.append(right_value)
                poses.append(pose)
    except (KeyError, OSError, ValueError):
        return None
    if len(left) < 2 or len(left) != len(right):
        return None
    return BoundaryProfile(tuple(left), tuple(right), tuple(poses))


def boundary_profile_matches(points, boundary: BoundaryProfile) -> bool:
    """Verify offsets belong to this exact route geometry, not just its size."""
    if len(boundary.poses) != len(points):
        return False
    for point, (x, y, z, yaw) in zip(points, boundary.poses):
        pose = point.pose
        if (math.sqrt((pose.position.x-x)**2 + (pose.position.y-y)**2 +
                      (pose.position.z-z)**2) > 1e-4 or
                abs(_normalize_angle(_yaw_from_quaternion(pose.orientation)-yaw)) > 1e-4):
            return False
    return True


def boundary_clearance(
    prepared: PreparedTrajectory,
    boundary: BoundaryProfile | None,
    index: int,
    ego_pose: Pose,
    vehicle_width_m: float,
    vehicle_length_m: float,
    boundary_margin_m: float,
):
    """Return signed body-edge clearance at the current route point."""
    if boundary is None or index < 0 or index >= len(boundary.left_offsets):
        return None
    if len(boundary.left_offsets) != len(prepared.points):
        return None
    route_point = prepared.points[index]
    # Offsets are expressed in the course file's normal direction.  The
    # prepared trajectory recomputes its orientation for control, which may
    # differ slightly and must not rotate the boundary reference frame.
    yaw = (boundary.poses[index][3] if len(boundary.poses) == len(prepared.points)
           else _yaw_from_quaternion(route_point.pose.orientation))
    dx = float(ego_pose.position.x - route_point.pose.position.x)
    dy = float(ego_pose.position.y - route_point.pose.position.y)
    signed_error = -math.sin(yaw) * dx + math.cos(yaw) * dy
    ego_yaw = _yaw_from_quaternion(ego_pose.orientation)
    yaw_delta = _normalize_angle(ego_yaw - yaw)
    half_width = (
        max(float(vehicle_width_m), 0.0) * 0.5 * abs(math.cos(yaw_delta))
        + max(float(vehicle_length_m), 0.0) * 0.5 * abs(math.sin(yaw_delta))
    )
    # The closer edge is not necessarily on the side of the route point on
    # which the vehicle is located: the two offsets can be asymmetric.
    edge_clearance = min(
        boundary.left_offsets[index] - signed_error,
        boundary.right_offsets[index] + signed_error,
    ) - half_width
    return edge_clearance - max(float(boundary_margin_m), 0.0)


def source_stamp_is_fresh(
    source_stamp_sec: float,
    now_sec: float,
    max_age_sec: float,
    future_tolerance_sec: float = 0.05,
) -> bool:
    age_sec = now_sec - source_stamp_sec
    return (
        math.isfinite(source_stamp_sec)
        and math.isfinite(now_sec)
        and math.isfinite(max_age_sec)
        and max_age_sec >= 0.0
        and -future_tolerance_sec <= age_sec <= max_age_sec
    )


def sanitize_points(points, min_point_distance_m: float):
    sanitized = []
    for point in points:
        if not _is_finite_point(point):
            continue
        if sanitized and _point_distance(sanitized[-1], point) < min_point_distance_m:
            continue
        sanitized.append(copy.deepcopy(point))
    return sanitized


def prepare_global_trajectory(
    global_trajectory: Trajectory, min_point_distance_m: float = 0.05
) -> PreparedTrajectory:
    points = sanitize_points(global_trajectory.points, min_point_distance_m)
    if len(points) < 2:
        raise ValueError("global trajectory has fewer than two valid points")
    _update_orientations(points)
    return PreparedTrajectory(
        header=copy.deepcopy(global_trajectory.header),
        points=tuple(points),
        distances=tuple(_cumulative_distances(points)),
        curvatures=tuple(_trajectory_curvatures(points)),
    )


def select_progress_index(
    prepared: PreparedTrajectory,
    ego_pose: Pose,
    previous_index,
    config: LocalPlannerConfig,
    forward_distance_m=None,
):
    initial_search = previous_index is None
    if previous_index is None:
        end_index = max(
            1,
            bisect.bisect_right(prepared.distances, config.initial_search_distance_m),
        )
        candidates = range(0, min(end_index, len(prepared.points)))
    else:
        previous_index = min(max(int(previous_index), 0), len(prepared.points) - 1)
        forward_distance = (
            config.nearest_search_forward_distance_m
            if forward_distance_m is None
            else max(float(forward_distance_m), 0.0)
        )
        max_s = (
            prepared.distances[previous_index]
            + forward_distance
        )
        end_index = bisect.bisect_right(prepared.distances, max_s)
        candidates = range(previous_index, max(previous_index + 1, end_index))

    ego_yaw = _yaw_from_quaternion(ego_pose.orientation)
    gated = []
    for index in candidates:
        point = prepared.points[index]
        dz = abs(point.pose.position.z - ego_pose.position.z)
        position_error = _pose_distance(point.pose, ego_pose)
        point_yaw = _yaw_from_quaternion(point.pose.orientation)
        heading_error = abs(_normalize_angle(point_yaw - ego_yaw))
        # EKF height is measurement-held when pose updates pause. After the
        # route layer is initialized, the monotonic forward window provides
        # layer disambiguation without treating stale height as a track loss.
        if (
            position_error <= config.nearest_position_gate_m
            and (not initial_search or dz <= config.z_gate_m)
            and heading_error <= config.heading_gate_rad
        ):
            gated.append(index)
    if not gated:
        return None
    return min(gated, key=lambda index: _pose_distance(prepared.points[index].pose, ego_pose))


def progress_search_forward_distance(current_speed_mps, config: LocalPlannerConfig):
    return max(
        config.nearest_search_forward_distance_m,
        max(float(current_speed_mps), 0.0) * config.nearest_search_forward_time_sec,
    )


def dynamic_horizon_distance(current_speed_mps: float, config: LocalPlannerConfig) -> float:
    speed = max(0.0, current_speed_mps)
    decel = max(abs(config.max_decel_mps2), 1e-3)
    if config.measured_dynamics is not None:
        decel = config.measured_dynamics.longitudinal_limit(
            0.0, config.measured_dynamics.max_speed, 0.0, False, decel
        )
        if decel <= 0:
            raise ValueError("GGV has no stopping capability")
    stopping_distance = speed * speed / (2.0 * decel)
    latency_distance = speed * max(config.command_latency_sec, 0.0)
    return max(
        config.lookahead_distance_m,
        stopping_distance + latency_distance + max(config.stopping_margin_m, 0.0),
    )


def arrival_conditions_met(
    prepared: PreparedTrajectory,
    nearest_index: int,
    ego_pose: Pose,
    speed_mps: float,
    distance_limit_m: float,
    speed_limit_mps: float,
) -> bool:
    endpoint = prepared.points[-1].pose.position
    endpoint_distance = math.hypot(
        endpoint.x - ego_pose.position.x,
        endpoint.y - ego_pose.position.y,
    )
    remaining = prepared.distances[-1] - prepared.distances[nearest_index]
    return (
        remaining <= distance_limit_m
        and endpoint_distance <= distance_limit_m
        and speed_mps < speed_limit_mps
    )


def build_local_from_prepared(
    prepared: PreparedTrajectory,
    ego_pose: Pose,
    current_speed_mps: float,
    config: LocalPlannerConfig,
    previous_nearest_index=None,
    velocity_limit_mps=None,
):
    if (config.measured_dynamics is not None
            and (not math.isfinite(current_speed_mps)
                 or current_speed_mps > config.measured_dynamics.max_speed + 1e-8)):
        raise ValueError("current speed is outside GGV coverage")
    output = Trajectory()
    output.header = copy.deepcopy(prepared.header)
    nearest_index = select_progress_index(
        prepared,
        ego_pose,
        previous_nearest_index,
        config,
        progress_search_forward_distance(current_speed_mps, config),
    )
    if nearest_index is None:
        return output, None, False

    ego_s = prepared.distances[nearest_index]
    start_s = max(0.0, ego_s - max(config.backward_distance_m, 0.0))
    end_s = min(
        prepared.distances[-1],
        ego_s + dynamic_horizon_distance(current_speed_mps, config),
    )
    if config.measured_dynamics is not None:
        # Include the worst feasible combined-load braking along this route.
        braking = config.measured_dynamics.braking_bound(
            prepared.curvatures, abs(config.max_decel_mps2)
        )
        stopping_horizon = (current_speed_mps**2/(2*braking)
                            + current_speed_mps*max(config.command_latency_sec, 0)
                            + max(config.stopping_margin_m, 0))
        end_s = min(prepared.distances[-1], max(end_s, ego_s+stopping_horizon))
    start_index = max(0, bisect.bisect_right(prepared.distances, start_s) - 1)
    end_index = min(
        len(prepared.points) - 1,
        bisect.bisect_left(prepared.distances, end_s),
    )
    includes_goal = end_index == len(prepared.points) - 1
    points = [
        copy.deepcopy(point)
        for point in prepared.points[start_index : end_index + 1]
    ]
    if len(points) < 2:
        return output, nearest_index, includes_goal
    _apply_local_velocity_envelope(
        points,
        current_speed_mps,
        config,
        includes_goal,
        velocity_limit_mps,
    )
    _update_time_from_start(points)
    output.points = points
    return output, nearest_index, includes_goal


class LocalTrajectoryPlanner(Node):
    def __init__(self):
        super().__init__("local_trajectory_planner")
        self.declare_parameter("global_trajectory_topic", "/planning/global_trajectory")
        self.declare_parameter("odometry_topic", "/localization/kinematic_state")
        self.declare_parameter(
            "localization_state_topic", "/api/localization/initialization_state"
        )
        self.declare_parameter("trajectory_topic", "/planning/trajectory")
        self.declare_parameter("route_state_topic", "/planning/route_state")
        self.declare_parameter("marker_topic", "/planning/local_trajectory_marker")
        self.declare_parameter("publish_rate_hz", 10.0)
        self.declare_parameter("lookahead_distance_m", 40.0)
        self.declare_parameter("backward_distance_m", 2.0)
        self.declare_parameter("min_point_distance_m", 0.05)
        self.declare_parameter("max_speed_mps", 5.0)
        self.declare_parameter("max_accel_mps2", 0.8)
        self.declare_parameter("max_decel_mps2", -1.5)
        self.declare_parameter("course_path", "")
        self.declare_parameter("nearest_search_forward_distance_m", 3.0)
        self.declare_parameter("nearest_search_forward_time_sec", 0.35)
        self.declare_parameter("initial_search_distance_m", 30.0)
        self.declare_parameter("nearest_position_gate_m", 3.0)
        self.declare_parameter("heading_gate_rad", math.radians(60.0))
        self.declare_parameter("z_gate_m", 3.0)
        self.declare_parameter("command_latency_sec", 0.2)
        self.declare_parameter("stopping_margin_m", 5.0)
        self.declare_parameter("departure_speed_mps", 0.1)
        self.declare_parameter("arrived_distance_m", 2.0)
        self.declare_parameter("arrived_speed_mps", 0.1)
        self.declare_parameter("arrived_dwell_sec", 2.0)
        self.declare_parameter("odometry_timeout_sec", 0.35)
        self.declare_parameter("publish_markers", False)
        self.declare_parameter("diagnostic_log_period_sec", 1.0)
        self.declare_parameter("vehicle_width_m", 0.6)
        self.declare_parameter("vehicle_length_m", 0.8)
        self.declare_parameter("boundary_margin_m", 0.05)
        self.declare_parameter("boundary_check_enabled", True)

        course_path = str(self.get_parameter("course_path").value)
        capabilities_path = Path(course_path) / "vehicle_capabilities.json"
        measured = MeasuredDynamics.from_course(course_path)
        self._boundary_profile = load_boundary_profile(course_path)
        if self._boundary_profile is None:
            self.get_logger().error(
                "No left_offset/right_offset boundary contract found; "
                "routes will be rejected fail-closed"
            )
        elif len(self._boundary_profile.left_offsets) < 2:
            raise ValueError("boundary contract has fewer than two samples")
        if measured is not None:
            self.get_logger().info(f"Measured dynamics loaded: {capabilities_path}; coverage {measured.max_speed:.2f} m/s")
        self._config = LocalPlannerConfig(
            measured_dynamics=measured,
            lookahead_distance_m=float(self.get_parameter("lookahead_distance_m").value),
            backward_distance_m=float(self.get_parameter("backward_distance_m").value),
            min_point_distance_m=float(self.get_parameter("min_point_distance_m").value),
            max_speed_mps=float(self.get_parameter("max_speed_mps").value),
            max_accel_mps2=float(self.get_parameter("max_accel_mps2").value),
            max_decel_mps2=float(self.get_parameter("max_decel_mps2").value),
            nearest_search_forward_distance_m=float(
                self.get_parameter("nearest_search_forward_distance_m").value
            ),
            nearest_search_forward_time_sec=float(
                self.get_parameter("nearest_search_forward_time_sec").value
            ),
            initial_search_distance_m=float(
                self.get_parameter("initial_search_distance_m").value
            ),
            nearest_position_gate_m=float(
                self.get_parameter("nearest_position_gate_m").value
            ),
            heading_gate_rad=float(self.get_parameter("heading_gate_rad").value),
            z_gate_m=float(self.get_parameter("z_gate_m").value),
            command_latency_sec=float(self.get_parameter("command_latency_sec").value),
            stopping_margin_m=float(self.get_parameter("stopping_margin_m").value),
            departure_speed_mps=float(self.get_parameter("departure_speed_mps").value),
            vehicle_width_m=float(self.get_parameter("vehicle_width_m").value),
            vehicle_length_m=float(self.get_parameter("vehicle_length_m").value),
            boundary_margin_m=float(self.get_parameter("boundary_margin_m").value),
            boundary_check_enabled=bool(self.get_parameter("boundary_check_enabled").value),
        )
        self._prepared = None
        self._hard_boundary_abort = False
        self._odometry = None
        self._nearest_index = None
        self._last_odom_stamp = -1.0
        self._route_state = RouteState.UNSET
        self._localization_initialized = False
        self._arrival_candidate_since = None
        self._last_diagnostic_time = None

        volatile_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        state_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self._trajectory_pub = self.create_publisher(
            Trajectory, str(self.get_parameter("trajectory_topic").value), volatile_qos
        )
        self._route_state_pub = self.create_publisher(
            RouteState, str(self.get_parameter("route_state_topic").value), state_qos
        )
        self._marker_pub = None
        if bool(self.get_parameter("publish_markers").value):
            self._marker_pub = self.create_publisher(
                MarkerArray, str(self.get_parameter("marker_topic").value), volatile_qos
            )

        self.create_subscription(
            Trajectory,
            str(self.get_parameter("global_trajectory_topic").value),
            self._on_global_trajectory,
            state_qos,
        )
        self.create_subscription(
            Odometry,
            str(self.get_parameter("odometry_topic").value),
            self._on_odometry,
            QoSProfile(
                depth=5,
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.VOLATILE,
            ),
        )
        self.create_subscription(
            LocalizationInitializationState,
            str(self.get_parameter("localization_state_topic").value),
            self._on_localization_state,
            state_qos,
        )
        period = 1.0 / max(float(self.get_parameter("publish_rate_hz").value), 0.1)
        self.create_timer(period, self._on_timer)
        self._publish_route_state(RouteState.UNSET)

    def _on_global_trajectory(self, msg):
        # A new route must replace the cached route atomically.  If validation
        # fails, the planner must not continue publishing the previous route.
        self._prepared = None
        self._nearest_index = None
        self._hard_boundary_abort = False
        if msg.header.frame_id != "map":
            self.get_logger().error(
                f"Rejected global trajectory frame: {msg.header.frame_id!r}"
            )
            self._hard_boundary_abort = True
            self._publish_route_state(RouteState.ABORTED)
            return
        try:
            self._prepared = prepare_global_trajectory(
                msg, self._config.min_point_distance_m
            )
            if (
                self._config.boundary_check_enabled
                and self._boundary_profile is None
            ):
                raise ValueError("route-reference boundary data is required")
            if (
                self._config.boundary_check_enabled
                and len(self._boundary_profile.left_offsets) != len(self._prepared.points)
            ):
                raise ValueError(
                    "boundary contract sample count does not match trajectory points"
                )
            if (self._config.boundary_check_enabled and
                    not boundary_profile_matches(msg.points, self._boundary_profile)):
                raise ValueError("boundary contract geometry does not match trajectory")
            if self._config.boundary_check_enabled:
                required_clearance = (
                    max(self._config.vehicle_width_m, 0.0) * 0.5
                    + max(self._config.boundary_margin_m, 0.0)
                )
                if any(
                    left < required_clearance or right < required_clearance
                    for left, right in zip(
                        self._boundary_profile.left_offsets,
                        self._boundary_profile.right_offsets,
                    )
                ):
                    raise ValueError(
                        "route-reference boundary leaves insufficient static "
                        "lateral clearance for the vehicle footprint"
                    )
        except ValueError as exc:
            self.get_logger().error(str(exc))
            self._hard_boundary_abort = True
            self._publish_route_state(RouteState.ABORTED)
            return
        self._nearest_index = None
        self._hard_boundary_abort = False
        self._arrival_candidate_since = None
        self._publish_route_state(RouteState.SET)
        self.get_logger().info(
            f"Cached fixed course once: points={len(self._prepared.points)} "
            f"length_m={self._prepared.distances[-1]:.3f}"
        )

    def _on_odometry(self, msg):
        stamp = _stamp_seconds(msg.header.stamp)
        if msg.header.frame_id != "map" or (
            msg.child_frame_id and msg.child_frame_id != "base_link"
        ):
            return
        if not _is_finite_pose(msg.pose.pose) or not math.isfinite(
            float(msg.twist.twist.linear.x)
        ):
            return
        now = self.get_clock().now().nanoseconds * 1e-9
        if stamp < self._last_odom_stamp or stamp > now + 0.05:
            return
        self._last_odom_stamp = stamp
        self._odometry = msg

    def _on_localization_state(self, msg):
        self._localization_initialized = (
            msg.state == LocalizationInitializationState.INITIALIZED
        )

    def _on_timer(self):
        if (
            self._prepared is None
            or self._odometry is None
            or not self._localization_initialized
            or self._hard_boundary_abort
        ):
            return
        now_sec = self.get_clock().now().nanoseconds * 1e-9
        if not source_stamp_is_fresh(
            self._last_odom_stamp,
            now_sec,
            float(self.get_parameter("odometry_timeout_sec").value),
        ):
            return
        started = time.perf_counter()
        speed = abs(float(self._odometry.twist.twist.linear.x))
        effective_limit = self._config.max_speed_mps
        try:
            trajectory, nearest_index, _ = build_local_from_prepared(
                self._prepared, self._odometry.pose.pose, speed, self._config,
                self._nearest_index, effective_limit,
            )
        except ValueError as exc:
            # Withhold output: the existing freshness gate stops the vehicle.
            self.get_logger().error(f"Rejected local speed profile: {exc}", throttle_duration_sec=1.0)
            return
        if nearest_index is not None:
            self._nearest_index = nearest_index
            if self._config.boundary_check_enabled:
                clearance = boundary_clearance(
                    self._prepared,
                    self._boundary_profile,
                    nearest_index,
                    self._odometry.pose.pose,
                    self._config.vehicle_width_m,
                    self._config.vehicle_length_m,
                    self._config.boundary_margin_m,
                )
                if clearance is not None and clearance < 0.0:
                    self.get_logger().error(
                        "Route-reference boundary guard tripped (not a physical-edge proof): "
                        f"body_clearance_m={clearance:.3f}; withholding control"
                    )
                    self._hard_boundary_abort = True
                    self._publish_route_state(RouteState.ABORTED)
                    return
        if len(trajectory.points) < 2:
            return
        trajectory.header.stamp = self.get_clock().now().to_msg()
        self._trajectory_pub.publish(trajectory)
        if self._marker_pub is not None:
            self._publish_marker(trajectory)
        elapsed_ms = (time.perf_counter() - started) * 1000.0
        self._update_arrival(speed)
        self._maybe_log_diagnostics(trajectory, effective_limit, elapsed_ms)

    def _update_arrival(self, speed):
        if self._prepared is None or self._nearest_index is None:
            return
        ready = arrival_conditions_met(
            self._prepared,
            self._nearest_index,
            self._odometry.pose.pose,
            speed,
            float(self.get_parameter("arrived_distance_m").value),
            float(self.get_parameter("arrived_speed_mps").value),
        )
        now = self.get_clock().now().nanoseconds * 1e-9
        if not ready:
            self._arrival_candidate_since = None
            if self._route_state == RouteState.ARRIVED:
                self._publish_route_state(RouteState.SET)
            return
        if self._arrival_candidate_since is None:
            self._arrival_candidate_since = now
            return
        if now - self._arrival_candidate_since >= float(
            self.get_parameter("arrived_dwell_sec").value
        ):
            self._publish_route_state(RouteState.ARRIVED)

    def _publish_route_state(self, state):
        if state == self._route_state and state != RouteState.UNSET:
            return
        self._route_state = state
        message = RouteState()
        message.stamp = self.get_clock().now().to_msg()
        message.state = state
        self._route_state_pub.publish(message)

    def _maybe_log_diagnostics(self, trajectory, effective_limit, elapsed_ms):
        now = self.get_clock().now()
        period = float(self.get_parameter("diagnostic_log_period_sec").value)
        if self._last_diagnostic_time is not None:
            elapsed = (now - self._last_diagnostic_time).nanoseconds * 1e-9
            if elapsed < period:
                return
        self._last_diagnostic_time = now
        speeds = [point.longitudinal_velocity_mps for point in trajectory.points]
        self.get_logger().info(
            "Planning shadow: "
            f"progress_index={self._nearest_index} points={len(trajectory.points)} "
            f"speed_mps=({min(speeds):.2f},{max(speeds):.2f}) "
            f"limit_mps={effective_limit:.2f} cycle_ms={elapsed_ms:.2f}"
        )

    def _publish_marker(self, trajectory):
        marker = Marker()
        marker.header = trajectory.header
        marker.ns = "autoracer_local_trajectory"
        marker.id = 0
        marker.type = Marker.LINE_STRIP
        marker.action = Marker.ADD
        marker.scale.x = 0.18
        marker.color.r = 0.65
        marker.color.g = 0.1
        marker.color.b = 1.0
        marker.color.a = 0.95
        for trajectory_point in trajectory.points:
            point = Point()
            point.x = trajectory_point.pose.position.x
            point.y = trajectory_point.pose.position.y
            point.z = trajectory_point.pose.position.z + 0.15
            marker.points.append(point)
        self._marker_pub.publish(MarkerArray(markers=[marker]))


def _is_finite_point(point):
    return _is_finite_pose(point.pose) and all(
        math.isfinite(float(value))
        for value in (
            point.longitudinal_velocity_mps,
            point.acceleration_mps2,
        )
    )


def _is_finite_pose(pose):
    values = (
        pose.position.x,
        pose.position.y,
        pose.position.z,
        pose.orientation.x,
        pose.orientation.y,
        pose.orientation.z,
        pose.orientation.w,
    )
    norm = math.sqrt(sum(float(value) ** 2 for value in values[3:]))
    return all(math.isfinite(float(value)) for value in values) and norm > 1e-6


def _point_distance(a, b):
    return _pose_distance(a.pose, b.pose)


def _pose_distance(a, b):
    return math.hypot(a.position.x - b.position.x, a.position.y - b.position.y)


def _cumulative_distances(points):
    distances = [0.0]
    for previous, current in zip(points, points[1:]):
        distances.append(distances[-1] + _point_distance(previous, current))
    return distances


def _update_orientations(points):
    if len(points) < 2:
        return
    for index, point in enumerate(points):
        if index < len(points) - 1:
            dx = points[index + 1].pose.position.x - point.pose.position.x
            dy = points[index + 1].pose.position.y - point.pose.position.y
        else:
            dx = point.pose.position.x - points[index - 1].pose.position.x
            dy = point.pose.position.y - points[index - 1].pose.position.y
        point.pose.orientation = _yaw_to_quaternion(math.atan2(dy, dx))


def _yaw_to_quaternion(yaw):
    pose = Pose()
    pose.orientation.z = math.sin(yaw * 0.5)
    pose.orientation.w = math.cos(yaw * 0.5)
    return pose.orientation


def _yaw_from_quaternion(quaternion):
    return math.atan2(
        2.0 * (quaternion.w * quaternion.z + quaternion.x * quaternion.y),
        1.0 - 2.0 * (quaternion.y * quaternion.y + quaternion.z * quaternion.z),
    )


def _normalize_angle(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def _apply_local_velocity_envelope(
    points,
    current_speed_mps,
    config,
    includes_goal,
    velocity_limit_mps,
):
    effective_limit = config.max_speed_mps
    if velocity_limit_mps is not None:
        effective_limit = min(effective_limit, max(0.0, velocity_limit_mps))
    speeds = [
        min(effective_limit, max(0.0, float(point.longitudinal_velocity_mps)))
        for point in points
    ]
    speeds[0] = min(speeds[0], max(0.0, current_speed_mps))
    if speeds[0] <= 1e-3:
        next_positive_speed = next((speed for speed in speeds[1:] if speed > 1e-3), 0.0)
        if next_positive_speed > 0.0:
            speeds[0] = min(
                next_positive_speed,
                effective_limit,
                max(max(0.0, current_speed_mps), config.departure_speed_mps),
            )
    if includes_goal:
        speeds[-1] = 0.0
    decel = abs(config.max_decel_mps2)
    for _ in range(2 if config.measured_dynamics is None else 0):
        for index in range(1, len(points)):
            ds = _point_distance(points[index - 1], points[index])
            limit = math.sqrt(
                max(0.0, speeds[index - 1] ** 2 + 2.0 * config.max_accel_mps2 * ds)
            )
            speeds[index] = min(speeds[index], limit)
        if includes_goal:
            speeds[-1] = 0.0
        for index in range(len(points) - 2, -1, -1):
            ds = _point_distance(points[index], points[index + 1])
            limit = math.sqrt(max(0.0, speeds[index + 1] ** 2 + 2.0 * decel * ds))
            speeds[index] = min(speeds[index], limit)

    if config.measured_dynamics is not None:
        distances = [_point_distance(a, b) for a, b in zip(points, points[1:])]
        speeds = config.measured_dynamics.constrain(
            speeds, distances, _trajectory_curvatures(points), config.max_accel_mps2, decel
        )

    for index, point in enumerate(points):
        point.longitudinal_velocity_mps = float(speeds[index])
    for index in range(len(points) - 1):
        ds = max(_point_distance(points[index], points[index + 1]), 1e-3)
        points[index].acceleration_mps2 = (
            speeds[index + 1] ** 2 - speeds[index] ** 2
        ) / (2.0 * ds)
    points[-1].acceleration_mps2 = 0.0


def _trajectory_curvatures(points):
    distances = [_point_distance(a, b) for a, b in zip(points, points[1:])]
    result = [0.0]*len(points)
    for index in range(1, len(points)-1):
        a, b, c = (points[j].pose.position for j in (index-1, index, index+1))
        denominator = distances[index-1]*distances[index]*math.hypot(c.x-a.x, c.y-a.y)
        if denominator > 1e-9:
            result[index] = 2*((b.x-a.x)*(c.y-a.y)-(b.y-a.y)*(c.x-a.x))/denominator
    if len(points) > 2:
        result[0], result[-1] = result[1], result[-2]
    return result


def _update_time_from_start(points):
    elapsed = 0.0
    points[0].time_from_start = _duration_from_seconds(elapsed)
    for previous, current in zip(points, points[1:]):
        ds = _point_distance(previous, current)
        average_speed = 0.5 * (
            previous.longitudinal_velocity_mps + current.longitudinal_velocity_mps
        )
        elapsed += ds / max(average_speed, 0.1)
        current.time_from_start = _duration_from_seconds(elapsed)


def _duration_from_seconds(seconds):
    duration = Duration()
    duration.sec = int(seconds)
    duration.nanosec = int(round((seconds - duration.sec) * 1_000_000_000))
    if duration.nanosec >= 1_000_000_000:
        duration.sec += 1
        duration.nanosec -= 1_000_000_000
    return duration


def _stamp_seconds(stamp):
    return float(stamp.sec) + float(stamp.nanosec) * 1e-9


def _shutdown_if_context_ok():
    if not rclpy.ok():
        return
    try:
        rclpy.shutdown()
    except RCLError as exc:
        if not _is_shutdown_rcl_error(exc):
            raise


def _is_shutdown_rcl_error(exc: Exception) -> bool:
    text = str(exc)
    return (
        "rcl_shutdown already called" in text
        or "context is not valid" in text
        or "rcl_init() was not called or rcl_shutdown() was called" in text
        or "publisher's context is invalid" in text
    )


def main():
    rclpy.init()
    node = LocalTrajectoryPlanner()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except RCLError as exc:
        if not _is_shutdown_rcl_error(exc):
            raise
    finally:
        node.destroy_node()
        _shutdown_if_context_ok()


if __name__ == "__main__":
    main()
