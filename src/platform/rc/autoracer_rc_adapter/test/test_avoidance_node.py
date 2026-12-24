"""ROS contracts without hardware, launch acquisition, or control commands."""
import os
os.environ.setdefault('ROS_DOMAIN_ID', '163')
os.environ.setdefault('ROS_LOCALHOST_ONLY', '1')

from copy import deepcopy
import json
import time

import numpy as np
import pytest
import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from nav_msgs.msg import OccupancyGrid, Odometry
from autoware_planning_msgs.msg import Trajectory, TrajectoryPoint
from autoware_vehicle_msgs.msg import SteeringReport

from autoracer_rc_adapter.avoidance_node import AvoidanceNode, decode_grid, fuse_grids


@pytest.fixture
def context():
    c = Context()
    rclpy.init(context=c)
    yield c
    c.shutdown()


def node(context, mode='shadow'):
    values = dict(avoidance_mode=mode, max_speed_mps=2., max_accel_mps2=1.,
                  max_decel_mps2=-1., max_lateral_accel_mps2=1., obstacle_stop_reserve_m=.2,
                  planning_budget_sec=1.)
    return AvoidanceNode(context=context,
        parameter_overrides=[Parameter(k, value=v) for k, v in values.items()])


def inputs(n):
    stamp = n.get_clock().now().to_msg()
    grid = OccupancyGrid()
    grid.header.stamp, grid.header.frame_id = stamp, 'map'
    grid.info.width, grid.info.height, grid.info.resolution = 200, 100, .1
    grid.info.origin.position.x, grid.info.origin.position.y = -2., -5.
    grid.info.origin.orientation.w = 1.
    grid.data = [0]*20000
    odom = Odometry()
    odom.header = deepcopy(grid.header)
    odom.child_frame_id = 'base_link'
    odom.pose.pose.orientation.w = 1.
    odom.twist.twist.linear.x = .5
    steer = SteeringReport()
    steer.stamp = stamp
    ref = Trajectory()
    ref.header = deepcopy(grid.header)
    for x in np.arange(0, 16, .25):
        p = TrajectoryPoint()
        p.pose.position.x = float(x)
        p.pose.orientation.w = 1.
        p.longitudinal_velocity_mps = 2.
        ref.points.append(p)
    return dict(camera=grid, lidar=deepcopy(grid), odom=odom, steer=steer, reference=ref)


class Capture:
    def __init__(self): self.messages = []
    def publish(self, msg): self.messages.append(msg)


def captures(n):
    n.output, n.path_output, n.status = Capture(), Capture(), Capture()


def test_shadow_cannot_publish_to_control_trajectory(context):
    n = node(context)
    try:
        assert n.output.topic_name == '/planning/avoidance/trajectory'
        names = [p.topic_name for p in n.publishers]
        assert '/planning/trajectory' not in names
        assert not any('/control/' in topic for topic in names)
        assert not n.set_parameters([Parameter('avoidance_mode', value='enabled')])[0].successful
    finally: n.destroy_node()


def test_enabled_missing_input_emits_invalid_not_reference(context):
    n = node(context, 'enabled')
    try:
        assert n.output.topic_name == '/planning/trajectory'
        captures(n)
        n.tick()
        assert n.output.messages[-1].points == []
        assert json.loads(n.status.messages[-1].data)['state'] == 'UNAVAILABLE'
    finally: n.destroy_node()


def test_full_input_to_trajectory_and_expiry(context):
    n = node(context)
    try:
        data = inputs(n)
        for k, msg in data.items(): n.receive(k, msg)
        captures(n)
        n.tick()
        msg = n.output.messages[-1]
        assert len(msg.points) > 4, n.status.messages[-1].data
        assert msg.header.frame_id == 'map'
        assert msg.points[-1].longitudinal_velocity_mps == 0.
        old = n.inputs['camera']
        n.inputs['camera'] = (old[0], time.monotonic()-1., old[2])
        n.tick()
        assert n.output.messages[-1].points == []
        assert json.loads(n.status.messages[-1].data)['reason'] == 'STALE_CAMERA'
    finally: n.destroy_node()


def test_duplicate_timestamp_does_not_refresh_watchdog(context):
    n = node(context)
    try:
        msg = inputs(n)['camera']
        n.receive('camera', msg)
        first = n.inputs['camera'][1]
        n.receive('camera', msg)
        assert n.inputs['camera'][1] == first
    finally: n.destroy_node()


@pytest.mark.parametrize("prior", [
    "matched", "missing", "wrong_frame", "invalid_yaw", "expired", "disabled",
])
def test_viewpoint_at_grid_stamp_preserves_latest_planning_pose(context, prior):
    """An odometry callback can arrive before both grid callbacks."""
    n = node(context)
    try:
        n.perception_input = "indoor_fused"
        if prior != "disabled":
            n._observer_offset = .25
        data = inputs(n)
        now = n.get_clock().now()
        earlier = rclpy.time.Time(nanoseconds=now.nanoseconds - 50_000_000).to_msg()
        old = deepcopy(data["odom"])
        old.header.stamp = earlier
        old.pose.pose.position.x = .1
        if prior == "wrong_frame":
            old.header.frame_id = "odom"
        if prior == "invalid_yaw":
            old.pose.pose.orientation.w = 0.
        if prior != "missing":
            n.receive("odom", old)
        if prior == "expired":
            stamp = n.inputs["odom"][0]
            n._scan_poses[stamp] = (time.monotonic()-1., old)
        if prior == "matched":
            duplicate = deepcopy(old)
            duplicate.pose.pose.position.x = 99.
            n.receive("odom", duplicate)
        data["odom"].header.stamp = now.to_msg()
        data["odom"].pose.pose.position.x = .16
        for k in ("odom", "steer", "reference"):
            n.receive(k, data[k])
        grid = data["camera"]
        grid.header.stamp = earlier
        n.receive("fused", grid)
        n.receive("objects", grid)
        observed = []
        n.tracker.update = lambda grid, observer: observed.append(observer) or ()
        result = n.compute(now.nanoseconds)
        assert len(observed) == 1
        if prior == "matched":
            assert observed[0] is not None
            np.testing.assert_allclose(observed[0], [.35, 0.])
        else:
            assert observed[0] is None
        np.testing.assert_allclose(result.xy[0], [.16, 0.], atol=1e-6)
        assert n.compute(now.nanoseconds + 210_000_000).reason.startswith("STALE_")
    finally:
        n.destroy_node()


def test_scan_pose_history_bounded_and_reset_after_clock_rollback(context):
    n = node(context)
    try:
        n._observer_offset = .25
        msg = inputs(n)["odom"]
        now = n.get_clock().now().nanoseconds
        for i in range(12, 0, -1):
            sample = deepcopy(msg)
            sample.header.stamp = rclpy.time.Time(nanoseconds=now-i*10_000_000).to_msg()
            n.receive("odom", sample)
        assert len(n._scan_poses) == 8
        assert n._scan_origin(now-120_000_000) is None
        assert n._scan_origin(now-10_000_000) is not None
        captures(n)
        n.last_now = now + 10_000_000_000
        n.tick()
        assert not n._scan_poses
        assert n.output.messages[-1].points == []
    finally:
        n.destroy_node()


@pytest.mark.parametrize('bad_field', ['frame', 'values', 'rotation', 'length'])
def test_invalid_camera_clears_previous_valid_input(context, bad_field):
    n = node(context)
    try:
        msg = inputs(n)['camera']
        n.receive('camera', msg)
        msg.header.stamp.nanosec += 1
        if bad_field == 'frame': msg.header.frame_id = 'base_link'
        if bad_field == 'values': msg.data[0] = 42
        if bad_field == 'rotation': msg.info.origin.orientation.z = .1
        if bad_field == 'length': msg.data.pop()
        n.receive('camera', msg)
        assert 'camera' not in n.inputs
    finally: n.destroy_node()


def test_lidar_occupancy_veto_and_no_unknown_fill(context):
    n = node(context)
    try:
        d = inputs(n)
        d['camera'].data[50*200+100] = -1
        d['lidar'].data[50*200+80] = 100
        camera, lidar = decode_grid(d['camera']), decode_grid(d['lidar'])
        result = fuse_grids(camera, lidar)
        assert result.cells[50, 80] == 100
        assert result.cells[50, 100] == -1
        assert camera.cells[50, 80] == 0  # no in-place corruption
        d['lidar'].header.stamp.sec += 1
        with pytest.raises(ValueError, match='time mismatch'):
            fuse_grids(camera, decode_grid(d['lidar']))
    finally: n.destroy_node()


def test_node_qualified_remap_does_not_redirect_controller(context):
    args = ['--ros-args', '-r', 'local_trajectory_planner:/planning/trajectory:=/planning/avoidance/reference']
    planner = Node('local_trajectory_planner', context=context, cli_args=args)
    controller = Node('controller', context=context, cli_args=args)
    try:
        pub = planner.create_publisher(Trajectory, '/planning/trajectory', 1)
        sub = controller.create_subscription(Trajectory, '/planning/trajectory', lambda x: None, 1)
        assert pub.topic_name == '/planning/avoidance/reference'
        assert sub.topic_name == '/planning/trajectory'
    finally:
        planner.destroy_node()
        controller.destroy_node()


def test_ros_transport_and_sensor_dropout_with_no_hardware(context):
    n = node(context, 'enabled')
    source = Node('avoidance_test_source', context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(n)
    executor.add_node(source)
    topics = dict(camera='/perception/road/camera_grid', lidar='/perception/road/lidar_grid',
                  odom='/localization/kinematic_state', steer='/vehicle/status/steering_status',
                  reference='/planning/avoidance/reference')
    pubs = {k: source.create_publisher(type(v), topics[k], 1) for k, v in inputs(n).items()}
    received = []
    source.create_subscription(Trajectory, '/planning/trajectory', received.append, 1)
    try:
        deadline, next_send = time.monotonic()+2., 0.
        while time.monotonic() < deadline and not any(m.points for m in received):
            if time.monotonic() >= next_send:
                for k, msg in inputs(n).items(): pubs[k].publish(msg)
                next_send = time.monotonic()+.08
            executor.spin_once(timeout_sec=.005)
        assert any(m.points for m in received), 'no valid trajectory received over DDS'
        deadline = time.monotonic()+.5
        while time.monotonic() < deadline:
            executor.spin_once(timeout_sec=.005)
        assert received[-1].points == [], 'dropout must withdraw control trajectory'
    finally:
        executor.shutdown()
        source.destroy_node()
        n.destroy_node()


def test_obstacle_reserve_is_independent_of_core_lookahead(context):
    n = AvoidanceNode(context=context, parameter_overrides=[
        Parameter(k, value=v) for k, v in dict(
            max_speed_mps=.5, max_accel_mps2=2., max_decel_mps2=-1.,
            max_lateral_accel_mps2=1., stopping_margin_m=5.,
            obstacle_stop_reserve_m=.30).items()])
    try:
        assert n.limits.stopping_margin == .30
        # Old Core argument must never silently set the obstacle reserve.
        assert not n.has_parameter('stopping_margin_m')
    finally:
        n.destroy_node()

