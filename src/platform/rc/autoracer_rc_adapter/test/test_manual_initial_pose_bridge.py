import asyncio
import json
import math
import time

from autoware_adapi_v1_msgs.srv import InitializeLocalization
from autoware_planning_msgs.msg import Trajectory, TrajectoryPoint
from autoware_vehicle_msgs.msg import ControlModeReport, VelocityReport
from geometry_msgs.msg import PoseWithCovarianceStamped
import pytest
import rclpy
from rclpy.executors import ExternalShutdownException
from std_msgs.msg import String
from std_srvs.srv import Trigger

import autoracer_rc_adapter.manual_initial_pose_bridge as bridge_module
from autoracer_rc_adapter.manual_initial_pose_bridge import ManualInitialPoseBridge


class ImmediateFuture:
    def __init__(self, response=None, error=None):
        self._response = response
        self._error = error

    def add_done_callback(self, callback):
        callback(self)

    def result(self):
        if self._error is not None:
            raise self._error
        return self._response

    def __await__(self):
        if False:
            yield
        return self.result()


class FakeClient:
    def __init__(self, response, ready=True, error=None):
        self.response = response
        self.ready = ready
        self.error = error
        self.requests = []

    def service_is_ready(self):
        return self.ready

    def call_async(self, request):
        self.requests.append(request)
        if self.error is not None:
            raise self.error
        return ImmediateFuture(self.response)


def initial_pose() -> PoseWithCovarianceStamped:
    message = PoseWithCovarianceStamped()
    message.header.frame_id = "map"
    message.pose.pose.position.x = 12.5
    message.pose.pose.position.y = -3.0
    message.pose.pose.orientation.z = math.sin(0.25)
    message.pose.pose.orientation.w = math.cos(0.25)
    message.pose.covariance[0] = 0.25
    message.pose.covariance[7] = 0.25
    message.pose.covariance[35] = 0.0685
    return message


def global_trajectory() -> Trajectory:
    message = Trajectory()
    message.header.frame_id = "map"
    for x, y, z in ((0.0, 0.0, 18.0), (10.0, 0.0, 20.0), (20.0, 0.0, 22.0)):
        point = TrajectoryPoint()
        point.pose.position.x = x
        point.pose.position.y = y
        point.pose.position.z = z
        message.points.append(point)
    return message


def response(success: bool):
    result = InitializeLocalization.Response()
    result.status.success = success
    result.status.code = 0 if success else InitializeLocalization.Response.ERROR_ESTIMATION
    result.status.message = "accepted" if success else "alignment failed"
    return result


def runtime(node, *, ready=False, phase="IDLE", engaged=False):
    state = dict(state=phase, stamp=node._now(), ready=ready, reason="WAITING_FOR_START",
                 control_enabled=False, engaged=engaged)
    node._on_runtime_state(String(data=json.dumps(state)))


def vehicle(node, speed=0.0, mode=ControlModeReport.MANUAL):
    velocity = VelocityReport()
    velocity.header.stamp = node.get_clock().now().to_msg()
    velocity.longitudinal_velocity = speed
    node._on_velocity(velocity)
    report = ControlModeReport()
    report.stamp = node.get_clock().now().to_msg()
    report.mode = mode
    node._on_control_mode(report)


def make_ready(node):
    node._client = FakeClient(response(True))
    node._on_initial_pose(initial_pose())
    fresh = initial_pose()
    fresh.header.stamp = node.get_clock().now().to_msg()
    node._on_ndt_pose(fresh)
    runtime(node, ready=True)
    vehicle(node)
    assert node._manual_ready()


@pytest.fixture
def node():
    rclpy.init()
    bridge = ManualInitialPoseBridge()
    bridge._on_global_trajectory(global_trajectory())
    runtime(bridge)
    vehicle(bridge)
    try:
        yield bridge
    finally:
        bridge.destroy_node()
        rclpy.shutdown()


def test_valid_rviz_pose_can_be_corrected_after_success_before_start(node):
    client = FakeClient(response(True))
    node._client = client
    message = initial_pose()

    node._on_initial_pose(message)
    node._on_initial_pose(message)

    assert len(client.requests) == 2
    forwarded = client.requests[0].pose[0]
    assert forwarded.pose.pose.position.x == message.pose.pose.position.x
    assert forwarded.pose.pose.position.y == message.pose.pose.position.y
    assert forwarded.pose.pose.position.z == pytest.approx(20.5)
    assert forwarded.pose.pose.orientation == message.pose.pose.orientation
    assert list(forwarded.pose.covariance) == list(message.pose.covariance)
    assert message.pose.pose.position.z == 0.0
    assert node._initialization_complete is True


def test_reinitialization_withdraws_old_ready_and_requires_new_ndt(node):
    make_ready(node)
    old_stamp = node._ndt_stamp
    node._on_initial_pose(initial_pose())
    assert node._initialization_complete
    assert node._ndt_stamp == old_stamp
    assert not node._manual_ready()
    fresh = initial_pose()
    fresh.header.stamp = node.get_clock().now().to_msg()
    node._on_ndt_pose(fresh)
    runtime(node, ready=True)
    assert node._manual_ready()


def test_failed_reinitialization_cannot_reuse_previous_success(node):
    make_ready(node)
    node._client = FakeClient(response(False))
    node._on_initial_pose(initial_pose())
    runtime(node, ready=True)
    assert not node._manual_ready()
    assert not node._initialization_complete
    start = FakeClient(Trigger.Response(success=True))
    node._start_client = start
    result = asyncio.run(node._on_start(None, Trigger.Response()))
    assert not result.success
    assert start.requests == []
    node._client.response = response(True)
    node._on_initial_pose(initial_pose())
    assert node._initialization_complete


def test_inflight_initialization_rejects_second_click_and_start(node):
    from rclpy.task import Future
    pending = Future()
    requests = []
    client = FakeClient(response(True))
    client.call_async = lambda request: (requests.append(request), pending)[1]
    node._client = client
    node._start_client = FakeClient(Trigger.Response(success=True))
    node._on_initial_pose(initial_pose())
    node._on_initial_pose(initial_pose())
    result = asyncio.run(node._on_start(None, Trigger.Response()))
    assert len(requests) == 1
    assert not result.success
    assert node._start_client.requests == []
    pending.set_result(response(False))
    assert not node._request_in_flight
    node._on_initial_pose(initial_pose())
    assert len(requests) == 2


def test_start_latches_before_core_response_and_blocks_new_pose(node):
    make_ready(node)
    async def exercise():
        pending = asyncio.get_running_loop().create_future()
        client = FakeClient(None)
        client.call_async = lambda request: pending
        node._start_client = client
        start = asyncio.create_task(node._on_start(None, Trigger.Response()))
        await asyncio.sleep(0)
        assert node._start_locked
        before = len(node._client.requests)
        node._on_initial_pose(initial_pose())
        assert len(node._client.requests) == before
        pending.set_result(Trigger.Response(success=True, message="start accepted"))
        assert (await start).success
        node._on_initial_pose(initial_pose())
        assert len(node._client.requests) == before
    asyncio.run(exercise())


def test_start_proxy_completes_over_ros_without_callback_deadlock(node):
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node

    peer = Node("manual_initialization_test_core")
    calls = []
    def core_start(_request, result):
        calls.append("start")
        result.success = True
        result.message = "start accepted"
        return result
    peer.create_service(Trigger, "/autoracer/race/core_start", core_start)
    client = peer.create_client(Trigger, "/autoracer/race/start")
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    executor.add_node(peer)
    try:
        assert client.wait_for_service(timeout_sec=2.0)
        assert node._start_client.wait_for_service(timeout_sec=2.0)
        make_ready(node)
        future = client.call_async(Trigger.Request())
        executor.spin_until_future_complete(future, timeout_sec=2.0)
        assert future.done()
        assert future.result().success, future.result().message
        assert calls == ["start"]
        assert node._start_locked
    finally:
        executor.shutdown()
        peer.destroy_node()


@pytest.mark.parametrize("state", ["READY", "ARMING", "ACTIVE", "STOPPING", "FAULT", "FINISHED"])
def test_runtime_after_start_never_allows_relocation(node, state):
    client = FakeClient(response(True))
    node._client = client
    runtime(node, phase=state)
    node._on_initial_pose(initial_pose())
    assert client.requests == []
    runtime(node, phase="IDLE")
    node._on_initial_pose(initial_pose())
    assert client.requests == []


@pytest.mark.parametrize("condition", ["moving", "automatic", "engaged", "stale_runtime", "stale_mode", "stale_speed"])
def test_relocation_requires_fresh_stopped_manual_feedback(node, condition):
    node._client = FakeClient(response(True))
    if condition == "moving":
        vehicle(node, speed=0.1)
    elif condition == "automatic":
        vehicle(node, mode=ControlModeReport.AUTONOMOUS)
    elif condition == "engaged":
        runtime(node, engaged=True)
    elif condition == "stale_runtime":
        node._runtime_received = time.monotonic() - 1.0
    elif condition == "stale_mode":
        node._control_mode = (time.monotonic() - 1.0, node._control_mode[1])
    else:
        node._velocity = (time.monotonic() - 2.0, node._velocity[1])
    node._on_initial_pose(initial_pose())
    assert node._client.requests == []


def test_route_height_interpolates_nearest_xy_segment():
    height, distance = ManualInitialPoseBridge._route_height_at_xy(
        ((0.0, 0.0, 18.0), (10.0, 0.0, 20.0), (20.0, 0.0, 24.0)),
        15.0,
        3.0,
    )

    assert height == pytest.approx(22.0)
    assert distance == pytest.approx(3.0)


def test_missing_or_invalid_trajectory_never_calls_service(node):
    client = FakeClient(response(True))
    node._client = client
    node._route_points = None

    node._on_initial_pose(initial_pose())

    invalid = global_trajectory()
    invalid.header.frame_id = "odom"
    node._on_global_trajectory(invalid)
    node._on_initial_pose(initial_pose())

    invalid = global_trajectory()
    invalid.points[1].pose.position.z = math.nan
    node._on_global_trajectory(invalid)
    node._on_initial_pose(initial_pose())

    assert client.requests == []


def test_rejected_service_response_allows_corrected_pose_retry(node):
    client = FakeClient(response(False))
    node._client = client
    message = initial_pose()

    node._on_initial_pose(message)
    node._on_initial_pose(message)

    assert len(client.requests) == 2
    assert node._initialization_complete is False


def test_invalid_or_non_map_pose_never_calls_service(node):
    client = FakeClient(response(True))
    node._client = client
    wrong_frame = initial_pose()
    wrong_frame.header.frame_id = "odom"
    invalid = initial_pose()
    invalid.pose.pose.position.x = math.nan

    node._on_initial_pose(wrong_frame)
    node._on_initial_pose(invalid)

    assert client.requests == []


def test_unready_service_requires_a_fresh_operator_click(node):
    client = FakeClient(response(True), ready=False)
    node._client = client
    message = initial_pose()

    node._on_initial_pose(message)
    client.ready = True
    node._on_initial_pose(message)

    assert len(client.requests) == 1


def test_synchronous_client_failure_does_not_lock_out_retry(node):
    client = FakeClient(response(True), error=RuntimeError("transport failed"))
    node._client = client
    message = initial_pose()

    node._on_initial_pose(message)
    client.error = None
    node._on_initial_pose(message)

    assert len(client.requests) == 2
    assert node._initialization_complete is True


def test_external_shutdown_is_a_clean_exit(monkeypatch):
    events = []

    class FakeNode:
        def destroy_node(self):
            events.append("destroy")

    fake_node = FakeNode()
    monkeypatch.setattr(
        bridge_module.rclpy, "init", lambda args=None: events.append("init")
    )
    monkeypatch.setattr(bridge_module, "ManualInitialPoseBridge", lambda: fake_node)

    def stop_spin(node):
        assert node is fake_node
        events.append("spin")
        raise ExternalShutdownException()

    monkeypatch.setattr(bridge_module.rclpy, "spin", stop_spin)
    monkeypatch.setattr(bridge_module.rclpy, "ok", lambda: False)

    bridge_module.main()

    assert events == ["init", "spin", "destroy"]
