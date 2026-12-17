"""Fit RViz poses to route height and serialize manual initialization with start."""

from copy import deepcopy
import json
import math
import time
from typing import Optional, Sequence

from autoware_adapi_v1_msgs.srv import InitializeLocalization
from autoware_planning_msgs.msg import Trajectory
from autoware_vehicle_msgs.msg import ControlModeReport, VelocityReport
from geometry_msgs.msg import PoseWithCovarianceStamped
import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from std_srvs.srv import Trigger


RoutePoint = tuple[float, float, float]


class ManualInitialPoseBridge(Node):
    """Adapt RViz's topic contract to Autoware's initialization service."""

    # Match the formal RC runtime's freshness and stopped-vehicle contracts.
    VEHICLE_TIMEOUT_SEC = 0.25
    VELOCITY_TIMEOUT_SEC = 1.75
    NDT_TIMEOUT_SEC = 0.50
    STOP_SPEED_MPS = 0.10

    def __init__(self, **kwargs) -> None:
        super().__init__("manual_initial_pose_bridge", **kwargs)
        input_topic = str(self.declare_parameter("input_topic", "/initialpose").value)
        trajectory_topic = str(
            self.declare_parameter(
                "trajectory_topic", "/planning/global_trajectory"
            ).value
        )
        initialize_service = str(
            self.declare_parameter(
                "initialize_service", "/api/localization/initialize"
            ).value
        )
        if not input_topic or not trajectory_topic or not initialize_service:
            raise ValueError(
                "input_topic, trajectory_topic, and initialize_service must not be empty"
            )

        self._client = self.create_client(InitializeLocalization, initialize_service)
        trajectory_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self._trajectory_subscription = self.create_subscription(
            Trajectory,
            trajectory_topic,
            self._on_global_trajectory,
            trajectory_qos,
        )
        self._subscription = self.create_subscription(
            PoseWithCovarianceStamped,
            input_topic,
            self._on_initial_pose,
            10,
        )
        self._request_in_flight = False
        self._initialization_complete = False
        self._start_locked = False
        self._initialized_at = math.inf
        self._ndt_stamp = -math.inf
        self._ndt_received = -math.inf
        self._runtime = None
        self._runtime_received = -math.inf
        self._velocity = None
        self._control_mode = None
        self._manual_reason = "MANUAL_INITIAL_POSE_REQUIRED"
        self._initialize_service = initialize_service
        self._trajectory_topic = trajectory_topic
        self._route_points: Optional[tuple[RoutePoint, ...]] = None

        # Only ndt_only wires the Core endpoints to these internal names. Core
        # remains the runtime state machine; this bridge can only withdraw READY.
        self._runtime_subscription = self.create_subscription(
            String, "/system/race_runtime/core_state", self._on_runtime_state,
            trajectory_qos,
        )
        self._state_pub = self.create_publisher(
            String, "/system/race_runtime/state", trajectory_qos
        )
        self._velocity_subscription = self.create_subscription(
            VelocityReport, "/vehicle/status/velocity_status", self._on_velocity, 1
        )
        self._mode_subscription = self.create_subscription(
            ControlModeReport, "/vehicle/status/control_mode", self._on_control_mode, 1
        )
        self._ndt_subscription = self.create_subscription(
            PoseWithCovarianceStamped,
            "/localization/pose_estimator/pose_with_covariance", self._on_ndt_pose, 1,
        )
        self._start_response_group = ReentrantCallbackGroup()
        self._start_client = self.create_client(
            Trigger, "/autoracer/race/core_start",
            callback_group=self._start_response_group,
        )
        self._start_service = self.create_service(
            Trigger, "/autoracer/race/start", self._on_start
        )

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1.0e-9

    @staticmethod
    def _stamp(message) -> float:
        stamp = message.header.stamp if hasattr(message, "header") else message.stamp
        return stamp.sec + stamp.nanosec * 1.0e-9

    def _fresh(self, received: float, stamp: float, timeout: float) -> bool:
        return (
            0.0 <= time.monotonic() - received <= timeout
            and 0.0 <= self._now() - stamp <= timeout
        )

    def _on_velocity(self, message: VelocityReport) -> None:
        self._velocity = (time.monotonic(), message)

    def _on_control_mode(self, message: ControlModeReport) -> None:
        self._control_mode = (time.monotonic(), message)

    def _on_ndt_pose(self, message: PoseWithCovarianceStamped) -> None:
        if self._rejection_reason(message) is None:
            self._ndt_stamp = self._stamp(message)
            self._ndt_received = time.monotonic()

    def _on_runtime_state(self, message: String) -> None:
        try:
            state = json.loads(message.data)
            if not isinstance(state, dict) or not math.isfinite(float(state["stamp"])):
                raise ValueError("invalid runtime stamp")
            if not isinstance(state["state"], str):
                raise ValueError("invalid runtime phase")
            state["stamp"] = float(state["stamp"])
        except (KeyError, TypeError, ValueError) as exc:
            self._runtime = None
            self.get_logger().error(f"Runtime state rejected: {exc}")
            return
        self._runtime = state
        self._runtime_received = time.monotonic()
        if state["state"] != "IDLE":
            self._start_locked = True
        self._publish_state()

    def _manual_ready(self) -> bool:
        return (
            self._initialization_complete
            and not self._request_in_flight
            and self._ndt_stamp > self._initialized_at
            and self._fresh(self._ndt_received, self._ndt_stamp, self.NDT_TIMEOUT_SEC)
            and self._runtime is not None
            and self._runtime["stamp"] > self._initialized_at
        )

    def _publish_state(self) -> None:
        if self._runtime is None:
            return
        state = dict(self._runtime)
        if state["state"] == "IDLE" and not self._manual_ready():
            state["ready"] = False
            state["reason"] = self._manual_reason
        message = String()
        message.data = json.dumps(state, sort_keys=True)
        self._state_pub.publish(message)

    def _prestart_rejection(self) -> Optional[str]:
        if self._start_locked:
            return "start has already been submitted; RViz poses are locked for this session"
        state = self._runtime
        if state is None or not self._fresh(
            self._runtime_received, state["stamp"], self.VEHICLE_TIMEOUT_SEC
        ):
            return "runtime state is not fresh"
        if (
            state["state"] != "IDLE"
            or state.get("control_enabled", True)
            or state.get("engaged", True)
        ):
            return "runtime must be IDLE, disengaged, and not controlling the vehicle"
        if self._control_mode is None:
            return "manual control-mode feedback is missing"
        received, mode = self._control_mode
        if (
            not self._fresh(received, self._stamp(mode), self.VEHICLE_TIMEOUT_SEC)
            or mode.mode not in (ControlModeReport.MANUAL, ControlModeReport.NO_COMMAND)
        ):
            return "fresh manual control-mode feedback is required"
        if self._velocity is None:
            return "vehicle velocity feedback is missing"
        received, velocity = self._velocity
        if not self._fresh(received, self._stamp(velocity), self.VELOCITY_TIMEOUT_SEC):
            return "vehicle velocity feedback is not fresh"
        speed = velocity.longitudinal_velocity
        if not math.isfinite(speed) or abs(speed) >= self.STOP_SPEED_MPS:
            return "stop the vehicle before initializing or starting"
        return None

    async def _on_start(self, _request, response):
        # This callback and RViz callbacks share the default mutually exclusive
        # group. Latch before awaiting Core; the client response has its own group.
        rejection = self._prestart_rejection()
        if rejection is None and (
            not self._manual_ready() or not self._runtime.get("ready", False)
        ):
            rejection = "localization is not ready; wait for READY and press S again"
        if rejection is not None:
            response.success = False
            response.message = f"RC_MANUAL_START_NOT_READY: {rejection}"
            return response
        if not self._start_client.service_is_ready():
            response.success = False
            response.message = "Core start service is unavailable"
            return response
        self._start_locked = True
        try:
            result = await self._start_client.call_async(Trigger.Request())
        except Exception as exc:  # An uncertain start must stay locked until Q.
            response.success = False
            response.message = f"Core start response failed: {exc}"
            return response
        if result is None:
            response.success = False
            response.message = "Core start returned no response"
            return response
        response.success = result.success
        response.message = result.message
        return response

    @staticmethod
    def _validated_route_points(message: Trajectory) -> tuple[RoutePoint, ...]:
        if message.header.frame_id.lstrip("/") != "map":
            raise ValueError("global trajectory frame must be map")
        if len(message.points) < 2:
            raise ValueError("global trajectory must contain at least two points")

        points = tuple(
            (
                point.pose.position.x,
                point.pose.position.y,
                point.pose.position.z,
            )
            for point in message.points
        )
        if not all(math.isfinite(value) for point in points for value in point):
            raise ValueError("global trajectory positions must be finite")
        if not any(
            (current[0] - previous[0]) ** 2
            + (current[1] - previous[1]) ** 2
            > 1.0e-12
            for previous, current in zip(points, points[1:])
        ):
            raise ValueError("global trajectory has no usable XY segment")
        return points

    @staticmethod
    def _route_height_at_xy(
        points: Sequence[RoutePoint], x: float, y: float
    ) -> tuple[float, float]:
        best_distance_squared = math.inf
        best_height = math.nan
        for start, end in zip(points, points[1:]):
            dx = end[0] - start[0]
            dy = end[1] - start[1]
            segment_length_squared = dx * dx + dy * dy
            if segment_length_squared <= 1.0e-12:
                interpolation = 0.0
            else:
                interpolation = max(
                    0.0,
                    min(
                        1.0,
                        ((x - start[0]) * dx + (y - start[1]) * dy)
                        / segment_length_squared,
                    ),
                )
            route_x = start[0] + interpolation * dx
            route_y = start[1] + interpolation * dy
            distance_squared = (x - route_x) ** 2 + (y - route_y) ** 2
            if distance_squared < best_distance_squared:
                best_distance_squared = distance_squared
                best_height = start[2] + interpolation * (end[2] - start[2])

        if not math.isfinite(best_height) or not math.isfinite(best_distance_squared):
            raise ValueError("global trajectory has no usable height")
        return best_height, math.sqrt(best_distance_squared)

    def _on_global_trajectory(self, message: Trajectory) -> None:
        try:
            points = self._validated_route_points(message)
        except ValueError as exc:
            self._route_points = None
            self.get_logger().error(f"Global trajectory rejected for pose height: {exc}")
            return
        self._route_points = points
        self.get_logger().info(
            "Validated global trajectory is ready for RViz pose height fitting: "
            f"points={len(points)} topic={self._trajectory_topic}"
        )

    @staticmethod
    def _rejection_reason(message: PoseWithCovarianceStamped) -> Optional[str]:
        if message.header.frame_id.lstrip("/") != "map":
            return "initial pose frame must be map"

        pose = message.pose.pose
        values = (
            pose.position.x,
            pose.position.y,
            pose.position.z,
            pose.orientation.x,
            pose.orientation.y,
            pose.orientation.z,
            pose.orientation.w,
            *message.pose.covariance,
        )
        if not all(math.isfinite(value) for value in values):
            return "initial pose and covariance must be finite"

        quaternion_norm_squared = (
            pose.orientation.x * pose.orientation.x
            + pose.orientation.y * pose.orientation.y
            + pose.orientation.z * pose.orientation.z
            + pose.orientation.w * pose.orientation.w
        )
        if quaternion_norm_squared <= 1.0e-12:
            return "initial pose orientation must be a valid quaternion"
        return None

    def _on_initial_pose(self, message: PoseWithCovarianceStamped) -> None:
        rejection = self._rejection_reason(message)
        if rejection is not None:
            self.get_logger().error(f"RViz initial pose rejected: {rejection}")
            return
        rejection = self._prestart_rejection()
        if rejection is not None:
            self.get_logger().warning(f"RViz initial pose ignored: {rejection}")
            return
        if self._request_in_flight:
            self.get_logger().warning(
                "RViz initial pose ignored: initialization request is already in flight"
            )
            return
        if self._route_points is None:
            self.get_logger().warning(
                "RViz initial pose not sent: validated global trajectory is not ready; "
                "click Set Initial Pose again after the route is visible"
            )
            return
        if not self._client.service_is_ready():
            self.get_logger().warning(
                f"RViz initial pose not sent: {self._initialize_service} is not ready; "
                "click Set Initial Pose again after localization has started"
            )
            return

        fitted_message = deepcopy(message)
        fitted_height, route_distance = self._route_height_at_xy(
            self._route_points,
            message.pose.pose.position.x,
            message.pose.pose.position.y,
        )
        original_height = message.pose.pose.position.z
        fitted_message.pose.pose.position.z = fitted_height
        request = InitializeLocalization.Request()
        request.pose.append(fitted_message)
        self._request_in_flight = True
        self._initialization_complete = False
        self._initialized_at = math.inf
        self._manual_reason = "MANUAL_INITIALIZING"
        self._publish_state()
        try:
            future = self._client.call_async(request)
        except Exception as exc:  # noqa: BLE001 - synchronous client errors are reported.
            self._request_in_flight = False
            self._manual_reason = "MANUAL_INITIALIZATION_FAILED_CLICK_AGAIN"
            self._publish_state()
            self.get_logger().error(
                f"Manual localization initialization could not be sent: {exc}"
            )
            return
        future.add_done_callback(self._on_initialize_response)
        self.get_logger().info(
            "RViz initial pose height fitted and forwarded to localization: "
            f"z={original_height:.3f}->{fitted_height:.3f} "
            f"route_xy_distance={route_distance:.3f}m"
        )

    def _on_initialize_response(self, future) -> None:
        self._request_in_flight = False
        self._manual_reason = "MANUAL_INITIALIZATION_FAILED_CLICK_AGAIN"
        try:
            response = future.result()
        except Exception as exc:  # noqa: BLE001 - async service failures are reported.
            self._manual_reason = f"MANUAL_INITIALIZATION_FAILED: {exc}; click again"
            self._publish_state()
            self.get_logger().error(f"Manual localization initialization failed: {exc}")
            return
        if response is None:
            self._publish_state()
            self.get_logger().error("Manual localization initialization returned no response")
            return
        if response.status.success:
            self._initialization_complete = True
            self._initialized_at = self._now()
            self._manual_reason = "WAITING_FOR_NEW_NDT_POSE"
            self._publish_state()
            self.get_logger().info(
                "Manual localization initialization accepted; wait for fresh NDT. "
                "Before S, stop and draw another RViz pose to correct it."
            )
            return
        self._manual_reason = (
            f"MANUAL_INITIALIZATION_REJECTED: {response.status.message}; click again"
        )
        self._publish_state()
        self.get_logger().error(
            "Manual localization initialization rejected: "
            f"code={response.status.code} message={response.status.message}"
        )


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ManualInitialPoseBridge()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
