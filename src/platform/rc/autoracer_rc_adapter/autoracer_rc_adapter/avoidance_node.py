"""Optional trajectory adapter. Only the existing controller/gate drives the car."""
from copy import deepcopy
from dataclasses import replace
import json
import math
import time

import numpy as np
from autoware_planning_msgs.msg import Trajectory, TrajectoryPoint
from autoware_vehicle_msgs.msg import SteeringReport
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from geometry_msgs.msg import PoseStamped
from rcl_interfaces.msg import ParameterDescriptor
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

from .indoor_contract import ros_stamp_ns, NS
from .avoidance import Grid, GridTracker, Limits, Planner, Result


def seconds(stamp):
    return stamp.sec + stamp.nanosec*1e-9


def yaw_of(q):
    a = np.array([q.x, q.y, q.z, q.w])
    if not np.isfinite(a).all() or abs(np.linalg.norm(a)-1.) > .01:
        raise ValueError('invalid quaternion')
    return math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))


def decode_grid(msg):
    if msg.header.frame_id != 'map':
        raise ValueError('grid must be in map, transformed at acquisition time')
    p = msg.info.origin
    if abs(yaw_of(p.orientation)) > 1e-6 or abs(p.orientation.x)+abs(p.orientation.y) > 1e-6:
        raise ValueError('only axis-aligned map grids are accepted')
    if msg.info.width*msg.info.height != len(msg.data) or len(msg.data) > 250000:
        raise ValueError('invalid grid dimensions')
    g = Grid(np.array(msg.data, dtype=np.int8, copy=True).reshape(msg.info.height, msg.info.width),
             msg.info.resolution, (p.position.x, p.position.y), seconds(msg.header.stamp))
    g.distance()  # Validate before accepting or tracking.
    return g


def fuse_grids(camera, lidar, max_skew=.10):
    """Camera supplies observed road/free support; either sensor can veto occupancy.

    Both grids already use calibrated acquisition-time map coordinates. LiDAR
    unknown cells do not invent free space; LiDAR-only free cells cannot extend
    the road. Observed physical road borders remain separate upstream.
    """
    if abs(camera.stamp-lidar.stamp) > max_skew:
        raise ValueError('sensor time mismatch')
    yy, xx = np.indices(camera.cells.shape)
    xy = np.stack([xx+.5, yy+.5], axis=-1)*camera.resolution+camera.origin
    ij = np.floor((xy-lidar.origin)/lidar.resolution).astype(int)
    x, y = ij[..., 0], ij[..., 1]
    inside = (x >= 0) & (y >= 0) & (x < lidar.cells.shape[1]) & (y < lidar.cells.shape[0])
    occupied = np.zeros(camera.cells.shape, dtype=bool)
    occupied[inside] = lidar.cells[y[inside], x[inside]] == 100
    # Dilate resampled occupied cells by the coarser source-cell half diagonal.
    from scipy.ndimage import maximum_filter
    radius = max(1, int(math.ceil(lidar.resolution/camera.resolution)))
    occupied = maximum_filter(occupied, size=2*radius+1)
    cells = camera.cells.copy()
    cells[occupied] = 100
    return Grid(cells, camera.resolution, camera.origin, min(camera.stamp, lidar.stamp))


class AvoidanceNode(Node):
    def __init__(self, **kwargs):
        super().__init__('rc_obstacle_avoidance', **kwargs)
        def param(name, default):
            return self.declare_parameter(name, default,
                                          ParameterDescriptor(read_only=True)).value
        self.mode = param('avoidance_mode', 'shadow')
        if self.mode not in ('shadow', 'enabled'):
            raise ValueError('off is implemented by not launching this node')
        self.perception_input = param('perception_input', 'separate')
        if self.perception_input not in ('separate', 'indoor_fused'):
            raise ValueError('invalid perception input')
        horizon = 16.
        if self.perception_input == 'indoor_fused':
            from .indoor_contract import PLANNING_HORIZON_M
            horizon = PLANNING_HORIZON_M
        wheelbase = float(param('wheel_base', .6))
        self.limits = Limits(
            speed=float(param('max_speed_mps', 0.)),
            departure_speed=float(param('departure_speed_mps', 0.)),
            accel=float(param('max_accel_mps2', 0.)),
            decel=-float(param('max_decel_mps2', 0.)),
            lateral=float(param('max_lateral_accel_mps2', 0.)),
            latency=float(param('command_latency_sec', .2)),
            # Required RC reserve; Core stopping_margin_m extends lookahead only.
            stopping_margin=float(param('obstacle_stop_reserve_m', -1.)),
            wheelbase=wheelbase,
            steering=float(param('max_steer_angle', .349)),
            steering_rate=float(param('steering_rate_radps', .85)),
            width=float(param('wheel_tread', .5))+float(param('left_overhang', .05))+float(param('right_overhang', .05)),
            front=wheelbase+float(param('front_overhang', .15)),
            rear=float(param('rear_overhang', .13)),
            clearance=float(param('clearance_m', .10)),
            max_age=float(param('input_max_age_sec', .20)),
            horizon=float(param('horizon_m', horizon)),
            budget=float(param('planning_budget_sec', .045)),
        )
        course = str(param('course_path', ''))
        dynamics = None
        if course:
            from autoracer_planning.measured_dynamics import MeasuredDynamics
            dynamics = MeasuredDynamics.from_course(course)
        if self.perception_input == 'indoor_fused':
            from pathlib import Path as FilePath
            from ament_index_python.packages import get_package_prefix
            from .indoor_planning import IndoorPlanner
            library = FilePath(get_package_prefix('autoracer_rc_adapter'))/'lib/libindoor_geometry.so'
            self.planner = IndoorPlanner(self.limits, library, dynamics)
        else:
            self.planner = Planner(self.limits, dynamics)
        self.tracker = GridTracker()
        self._observer_offset = None
        self._scan_poses = {}
        self.inputs = {}
        self.pending_grids = {}
        self.error = 'WAITING_INPUT'
        self.last_grid_stamp = None
        self.objects = ()
        self.last_now = None
        self.require_lidar = bool(param('require_lidar', True))
        best_effort = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        grid_topics = (
            ('fused', OccupancyGrid, '/perception/road/local_grid', best_effort),
            ('objects', OccupancyGrid, '/perception/road/obstacle_grid', best_effort),
        ) if self.perception_input == 'indoor_fused' else (
            ('camera', OccupancyGrid, '/perception/road/camera_grid', best_effort),
            ('lidar', OccupancyGrid, '/perception/road/lidar_grid', best_effort),
        )
        for key, msg_type, topic, qos in grid_topics + (
            ('odom', Odometry, '/localization/kinematic_state', 1),
            ('steer', SteeringReport, '/vehicle/status/steering_status', 1),
            ('reference', Trajectory, '/planning/avoidance/reference' if self.mode == 'enabled' else '/planning/trajectory', 1),
        ):
            self.create_subscription(msg_type, topic, lambda msg, k=key: self.receive(k, msg), qos)
        self.output = self.create_publisher(Trajectory,
            '/planning/trajectory' if self.mode == 'enabled' else '/planning/avoidance/trajectory', 1)
        self.path_output = self.create_publisher(Path, '/planning/avoidance/path', 1)
        self.status = self.create_publisher(String, '/planning/avoidance/status', 1)
        self.create_timer(.05, self.tick)

    def receive(self, key, msg):
        try:
            stamp = ros_stamp_ns(msg.stamp if key == 'steer' else msg.header.stamp)
            value = decode_grid(msg) if key in ('camera', 'lidar', 'fused', 'objects') else msg
            if stamp > self.get_clock().now().nanoseconds + 20_000_000:
                raise ValueError('future timestamp')
            previous = self.inputs.get(key)
            if previous is not None and stamp <= previous[0]:
                # A repeated timestamp does not renew the receipt watchdog.
                return
            received = time.monotonic()
            if key in ('fused', 'objects'):
                pair = self.pending_grids.setdefault(stamp, {})
                pair.setdefault(key, (stamp, received, value))
                if 'fused' in pair and 'objects' in pair:
                    self.inputs.update(pair)
                    self.pending_grids = {s: p for s, p in self.pending_grids.items() if s > stamp}
                # Keep the previous complete pair until expiry, rather than
                # emitting an invalid trajectory between two DDS callbacks.
                for old in sorted(self.pending_grids)[:-2]:
                    del self.pending_grids[old]
            else:
                self.inputs[key] = (stamp, received, value)
                if key == 'odom' and self._observer_offset is not None:
                    # A newer odometry callback may precede the matching
                    # grid pair. Keep a bounded history only for optical
                    # origin lookup, never for driving or receipt freshness.
                    self._scan_poses[stamp] = (received, value)
                    while len(self._scan_poses) > 8:
                        del self._scan_poses[next(iter(self._scan_poses))]
        except (ValueError, TypeError, OverflowError):
            self.inputs.pop(key, None)
            if key == 'odom':
                self._scan_poses.clear()
            if key in ('fused', 'objects'):
                self.inputs.pop('fused', None)
                self.inputs.pop('objects', None)
                self.pending_grids.clear()
            self.error = 'INVALID_'+key.upper()

    def _scan_origin(self, source_ns):
        sample = self._scan_poses.get(source_ns)
        if self._observer_offset is None or sample is None:
            return None
        received, msg = sample
        if (time.monotonic()-received > self.limits.max_age
                or msg.header.frame_id != 'map' or msg.child_frame_id != 'base_link'):
            return None
        pose = msg.pose.pose
        x, y = pose.position.x, pose.position.y
        if not (math.isfinite(x) and math.isfinite(y)):
            return None
        try:
            yaw = yaw_of(pose.orientation)
        except ValueError:
            return None
        return np.array([x + self._observer_offset*math.cos(yaw),
                         y + self._observer_offset*math.sin(yaw)])

    def compute(self, now):
        keys = ['odom', 'steer', 'reference'] + (
            ['fused', 'objects'] if self.perception_input == 'indoor_fused' else
            ['camera'] + (['lidar'] if self.require_lidar else []))
        for k in keys:
            if k not in self.inputs:
                return Result('UNAVAILABLE', 'MISSING_'+k.upper())
            stamp, received, _ = self.inputs[k]
            if not 0 <= now-stamp <= round(self.limits.max_age * NS) or time.monotonic()-received > self.limits.max_age:
                return Result('UNAVAILABLE', 'STALE_'+k.upper())
        if self.perception_input == 'indoor_fused':
            source_ns = self.inputs['fused'][0]
            grid, tracks = self.inputs['fused'][2], self.inputs['objects'][2]
            if (grid.stamp != tracks.stamp or grid.resolution != tracks.resolution
                    or grid.origin != tracks.origin or grid.cells.shape != tracks.cells.shape
                    or np.any((tracks.cells == 100) & (grid.cells != 100))):
                return Result('UNAVAILABLE', 'FUSED_GRID_PAIR_MISMATCH')
        else:
            cam = self.inputs['camera'][2]
            grid = fuse_grids(cam, self.inputs['lidar'][2]) if self.require_lidar else cam
            tracks = grid
            source_ns = min(self.inputs[k][0] for k in keys if k in ('camera', 'lidar'))
        odom = self.inputs['odom'][2]
        reference = self.inputs['reference'][2]
        if odom.header.frame_id != 'map' or odom.child_frame_id != 'base_link' or reference.header.frame_id != 'map':
            return Result('UNAVAILABLE', 'INVALID_FRAME')
        pose = odom.pose.pose
        yaw = yaw_of(pose.orientation)
        if self.last_grid_stamp is None or source_ns > self.last_grid_stamp:
            if self.last_grid_stamp is None:
                self.tracking_epoch_ns = source_ns
            self.objects = self.tracker.update(
                replace(tracks, stamp=(source_ns-self.tracking_epoch_ns)/NS), self._scan_origin(source_ns))
            self.last_grid_stamp = source_ns
        points = [(p.pose.position.x, p.pose.position.y, p.longitudinal_velocity_mps) for p in reference.points]
        if not all(math.isfinite(p.pose.position.z) for p in reference.points):
            return Result('UNAVAILABLE', 'INVALID_HEIGHT')
        # Subtract epoch timestamps before converting to floating seconds.
        return self.planner.plan(replace(grid, stamp=0.), points, (pose.position.x, pose.position.y, yaw),
                                 odom.twist.twist.linear.x, self.inputs['steer'][2].steering_tire_angle,
                                 (now-source_ns)/NS, self.objects)

    def tick(self):
        now = self.get_clock().now().nanoseconds
        if self.last_now is not None and now < self.last_now:
            self.inputs.clear()
            self.pending_grids.clear()
            self._scan_poses.clear()
            self.tracker = GridTracker()
            self.tracker._view_changes = self._observer_offset is not None
            self.last_grid_stamp = None
            self.planner.previous = None
        self.last_now = now
        try:
            result = self.compute(now)
        except (ValueError, TypeError, IndexError, FloatingPointError):
            result = Result('UNAVAILABLE', 'INVALID_INPUT')
        # Do not certify an output whose source expired while solving.
        end = self.get_clock().now().nanoseconds
        if len(result.xy) and (end < now or end-min(v[0] for v in self.inputs.values()) > round(self.limits.max_age * NS)):
            result = Result('UNAVAILABLE', 'EXPIRED_DURING_PLAN')
        msg = Trajectory()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        path = Path()
        path.header = deepcopy(msg.header)
        if len(result.xy):
            ref = self.inputs['reference'][2]
            ref_xy = np.array([(p.pose.position.x, p.pose.position.y) for p in ref.points])
            for xy, v, yaw, a, t in zip(result.xy, result.speed, result.yaw, result.acceleration, result.times):
                p = TrajectoryPoint()
                p.pose.position.x, p.pose.position.y = map(float, xy)
                nearest = int(np.argmin(np.linalg.norm(ref_xy-xy, axis=1)))
                p.pose.position.z = ref.points[nearest].pose.position.z
                p.pose.orientation.z, p.pose.orientation.w = math.sin(yaw/2), math.cos(yaw/2)
                p.longitudinal_velocity_mps = float(v)
                p.acceleration_mps2 = float(a)
                p.time_from_start.sec = int(t)
                p.time_from_start.nanosec = int((t-int(t))*1e9)
                msg.points.append(p)
                pose = PoseStamped()
                pose.header, pose.pose = deepcopy(msg.header), deepcopy(p.pose)
                path.poses.append(pose)
        # Empty output intentionally triggers existing runtime TRAJECTORY_INVALID.
        # Never fabricate a verified zero-speed trajectory when no stop is feasible.
        self.output.publish(msg)
        self.path_output.publish(path)
        self.status.publish(String(data=json.dumps(dict(mode=self.mode, state=result.state,
            reason=result.reason, planning_ms=result.elapsed*1000, points=len(msg.points)))))


def main(args=None):
    rclpy.init(args=args)
    node = AvoidanceNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
