"""Live indoor sensing owned by the formal RC launch; no control publisher."""
import array
from collections import deque
from concurrent.futures import ThreadPoolExecutor
import json
import os
from pathlib import Path
import queue
import subprocess
import threading
import time
from multiprocessing import shared_memory

import numpy as np
import rclpy
from ament_index_python.packages import get_package_prefix
from nav_msgs.msg import OccupancyGrid, Odometry
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import String

from .indoor_contract import CELL_SIZE_M, LOCAL_SHAPE, IndoorAssets, PoseBuffer, local_origin
from .indoor_perception import CausalLocalMap, IndoorPerception, depth_to_xyz


def seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def decode_cloud(msg):
    if msg.header.frame_id != 'lidar_top' or msg.is_bigendian:
        raise ValueError('LiDAR frame/endianness mismatch')
    fields = {f.name: f for f in msg.fields}
    if (not msg.width or not msg.height or msg.width * msg.height > 1000000
            or msg.row_step < msg.width * msg.point_step
            or len(msg.data) != msg.row_step * msg.height):
        raise ValueError('invalid LiDAR layout')
    for k in ('x', 'y', 'z'):
        f = fields.get(k)
        if f is None or f.datatype != 7 or f.count != 1 or f.offset+4 > msg.point_step:
            raise ValueError('LiDAR requires float32 XYZ')
    dtype = np.dtype(dict(names=['x', 'y', 'z'], formats=['<f4'] * 3,
                         offsets=[fields[k].offset for k in ('x', 'y', 'z')], itemsize=msg.point_step))
    points = np.ndarray((msg.height, msg.width), dtype=dtype, buffer=msg.data,
                        strides=(msg.row_step, msg.point_step))
    return np.stack([points[k].ravel() for k in ('x', 'y', 'z')], axis=1)


def grid_message(cells, origin, stamp):
    msg = OccupancyGrid()
    msg.header.frame_id = 'map'
    msg.header.stamp.sec = int(stamp)
    msg.header.stamp.nanosec = int(round((stamp-int(stamp))*1e9))
    if msg.header.stamp.nanosec == 1000000000:
        msg.header.stamp.sec += 1
        msg.header.stamp.nanosec = 0
    msg.info.width, msg.info.height = cells.shape[1], cells.shape[0]
    msg.info.resolution = CELL_SIZE_M
    msg.info.origin.position.x, msg.info.origin.position.y = map(float, origin)
    msg.info.origin.orientation.w = 1.
    msg.data = array.array('b', np.ascontiguousarray(cells, np.int8).tobytes())
    return msg


class DepthStream:
    def __init__(self, serial):
        self.shm = shared_memory.SharedMemory(create=True, size=2*2*600*960*4)
        self.buffers = np.ndarray((2, 2, 600, 960), np.float32, buffer=self.shm.buf)
        self.frames = queue.Queue(maxsize=2)
        self.fault = None
        self.closed = False
        self.process = None
        self.thread = None
        env = os.environ.copy()
        env.pop('PYTHONNOUSERSITE', None)
        env['OPENBLAS_NUM_THREADS'] = '1'
        try:
            self.process = subprocess.Popen([
                '/usr/bin/python3', str(Path(__file__).with_name('zed_depth_worker.py')),
                '--shared-memory', self.shm.name, '--serial', str(serial)],
                stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True, env=env)
            self.thread = threading.Thread(target=self.read, daemon=True)
            self.thread.start()
        except BaseException:
            self.close()
            raise

    def read(self):
        expected = 0
        try:
            for line in self.process.stdout:
                if not line.startswith('{'):
                    continue  # SDK informational output, not the IPC protocol.
                packet = json.loads(line)
                if packet.get('type') == 'fault':
                    self.fault = packet['reason']
                    break
                if packet.get('type') == 'frame':
                    intrinsics = np.asarray(packet['intrinsics'], dtype=float)
                    if (packet['seq'] != expected or packet['slot'] != expected % 2
                            or not np.isfinite(packet['stamp']) or intrinsics.shape != (4,)
                            or not np.isfinite(intrinsics).all() or np.any(intrinsics[:2] <= 0)):
                        raise ValueError('SDK frame identity or calibration mismatch')
                    self.frames.put_nowait(packet)
                    expected += 1
        except (ValueError, KeyError, TypeError, queue.Full) as error:
            self.fault = 'invalid SDK stream: ' + str(error)
        finally:
            if not self.closed and self.fault is None:
                self.fault = 'ZED worker exited'

    def acknowledge(self):
        if self.process.poll() is not None:
            raise RuntimeError('ZED worker exited')
        self.process.stdin.write('ok\n')
        self.process.stdin.flush()

    def close(self):
        if self.closed:
            return
        self.closed = True
        if self.process is not None:
            if self.process.poll() is None:
                self.process.terminate()
                try:
                    self.process.wait(timeout=2.)
                except subprocess.TimeoutExpired:
                    self.process.kill()
                    self.process.wait(timeout=2.)
            for pipe in (self.process.stdin, self.process.stdout):
                if pipe is not None:
                    pipe.close()
        if self.thread is not None:
            self.thread.join(timeout=1.)
        self.shm.close()
        self.shm.unlink()


class IndoorPerceptionNode(Node):
    def __init__(self, *, stream_factory=DepthStream, **kwargs):
        super().__init__('rc_indoor_perception', **kwargs)
        def param(name, default):
            return self.declare_parameter(name, default, ParameterDescriptor(read_only=True)).value
        self.stream = None
        self.pool = None
        self.engine = None
        self.assets = IndoorAssets(param('map_path', ''), param('course_path', ''))
        self.library = str(Path(get_package_prefix('autoracer_rc_adapter'))/'lib/libindoor_geometry.so')
        self.poses = PoseBuffer()
        self.scans = deque(maxlen=12)
        self.memory = None
        self.future = None
        self.pending = None
        self.last_stamp = None
        self.last_now = None
        self.fault = None
        self.status_reason = None
        self.grid_pub = self.create_publisher(OccupancyGrid, '/perception/road/local_grid', qos_profile_sensor_data)
        self.objects_pub = self.create_publisher(OccupancyGrid, '/perception/road/obstacle_grid', qos_profile_sensor_data)
        self.status_pub = self.create_publisher(String, '/perception/road/status', 1)
        self.boundary_pub = self.create_publisher(OccupancyGrid, '/perception/road/map_constraints',
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        # This is the fixed navigation corridor, including labeled virtual closures.
        boundary = np.full(self.assets.corridor.shape, -1, np.int8)
        boundary[self.assets.corridor] = 0
        boundary[self.assets.static] = 100
        self.boundary_pub.publish(grid_message(boundary, self.assets.origin, 0.))
        self.create_subscription(Odometry, '/localization/kinematic_state', self.odometry, 20)
        self.create_subscription(PointCloud2, '/sensing/lidar/raw/pointcloud', self.cloud, qos_profile_sensor_data)
        try:
            self.pool = ThreadPoolExecutor(max_workers=1, thread_name_prefix='indoor_cpu')
            self.stream = stream_factory(self.assets.serial)
        except BaseException:
            if self.pool:
                self.pool.shutdown(wait=True)
            raise
        self.create_timer(.01, self.tick)

    def odometry(self, msg):
        try:
            if msg.header.frame_id != 'map' or msg.child_frame_id != 'base_link':
                raise ValueError('invalid localization frame')
            p, q = msg.pose.pose.position, msg.pose.pose.orientation
            quaternion = np.array([q.x, q.y, q.z, q.w])
            if not np.isfinite(quaternion).all() or abs(np.linalg.norm(quaternion)-1.) > .01:
                raise ValueError('invalid localization quaternion')
            stamp = seconds(msg.header.stamp)
            now = self.get_clock().now().nanoseconds*1e-9
            if not 0 <= now-stamp <= .20:
                raise ValueError('stale/future localization')
            matrix = np.eye(4)
            matrix[:3, :3] = Rotation.from_quat(quaternion).as_matrix()
            matrix[:3, 3] = [p.x, p.y, p.z]
            self.poses.add(stamp, matrix)
        except (ValueError, TypeError):
            self.poses.clear()

    def cloud(self, msg):
        try:
            stamp = seconds(msg.header.stamp)
            now = self.get_clock().now().nanoseconds*1e-9
            if not 0 <= now-stamp <= .20 or (self.scans and stamp <= self.scans[-1][0]):
                raise ValueError('invalid LiDAR timestamp')
            self.scans.append((stamp, decode_cloud(msg)))
        except (ValueError, TypeError):
            self.scans.clear()

    def report(self, state, reason, **values):
        self.status_pub.publish(String(data=json.dumps(dict(state=state, reason=reason, **values))))
        if reason != self.status_reason:
            self.get_logger().info(state + ': ' + reason)
            self.status_reason = reason

    def invalidate(self, reason):
        # Invalid dimensions clear consumers immediately; no fabricated fresh grid.
        msg = OccupancyGrid()
        msg.header.frame_id = 'map'
        self.grid_pub.publish(msg)
        self.objects_pub.publish(msg)
        self.report('UNAVAILABLE', reason)

    def process(self, packet, scan, base_camera, base_lidar):
        started = time.monotonic()
        stamp, cloud = scan
        camera_stamp = packet['stamp'] + self.assets.offset
        current = max(stamp, camera_stamp)
        slot = packet['slot']
        depth, confidence = self.stream.buffers[slot]
        if self.engine is None:
            self.engine = IndoorPerception(packet['intrinsics'], self.library)
        origin = local_origin(self.assets.origin, base_camera[:2, 3])
        shape = LOCAL_SHAPE
        corridor, static = self.assets.tile(origin, shape)
        cam, lidar, timing = self.engine.process(depth_to_xyz(depth, packet['intrinsics']), confidence,
            cloud, base_camera @ self.assets.camera_to_base, base_lidar @ self.assets.lidar_to_base, origin, shape)
        if cam['status'] != 'OBSERVED' or lidar['status'] != 'OBSERVED':
            raise ValueError('camera/LiDAR floor hypothesis unavailable')
        if self.memory is None:
            self.memory = CausalLocalMap(origin, shape)
        else:
            self.memory.recenter(origin)
        pose = (*base_camera[:2, 3], np.arctan2(base_camera[1, 0], base_camera[0, 0]))
        cells = self.memory.update(cam['cells'], lidar['cells'], corridor, static, current, pose,
                                  camera_stamp=camera_stamp, lidar_stamp=stamp)
        objects = cells.copy()
        # Static map walls remain collision constraints but are not moving tracks.
        objects[static] = -1
        return cells, objects, origin, min(stamp, camera_stamp), dict(timing, cpu_ms=1000*(time.monotonic()-started))

    def tick(self):
        now = self.get_clock().now().nanoseconds*1e-9
        if self.last_now is not None and now < self.last_now:
            self.fault = 'ROS clock moved backwards'
        self.last_now = now
        if self.future is not None:
            if not self.future.done():
                if self.last_stamp is None or now-self.last_stamp > .20:
                    self.invalidate('WAITING_FRESH_FUSED_GRID')
                return
            try:
                cells, objects, origin, stamp, timing = self.future.result()
                if self.fault or self.stream.fault:
                    raise ValueError(self.fault or self.stream.fault)
                if not 0 <= now-stamp <= .20:
                    raise ValueError('perception expired during computation')
                self.grid_pub.publish(grid_message(cells, origin, stamp))
                self.objects_pub.publish(grid_message(objects, origin, stamp))
                self.last_stamp = stamp
                self.report('OBSERVED', 'FUSED_CAMERA_LIDAR', capture_age_ms=1000*(now-stamp), **timing)
            except (ValueError, RuntimeError) as error:
                self.invalidate(str(error))
            except Exception as error:
                self.fault = 'perception computation failed: ' + str(error)
                self.invalidate(self.fault)
            finally:
                self.future = None
                try:
                    self.stream.acknowledge()
                except (RuntimeError, OSError) as error:
                    self.fault = str(error)
        if self.stream.fault or self.fault:
            self.fault = self.fault or self.stream.fault
            self.invalidate(self.fault)
            # A proved worker/device failure ends this owned node. The formal
            # launch reports the exit, stops its graph, and the menu waits for Q.
            raise RuntimeError(self.fault)
        if self.pending is None:
            try:
                self.pending = self.stream.frames.get_nowait()
            except queue.Empty:
                if self.last_stamp is None or now-self.last_stamp > .20:
                    self.invalidate('WAITING_ZED_FRAME')
                return
        packet = self.pending
        stamp = packet['stamp'] + self.assets.offset
        if not 0 <= now-stamp <= .20:
            self.pending = None
            try:
                self.stream.acknowledge()
            except (OSError, RuntimeError) as error:
                self.fault = str(error)
            self.invalidate('CAMERA_CLOCK_OR_FRAME_AGE')
            return
        try:
            scans = [s for s in self.scans if s[0] <= stamp]
            if not scans or stamp-scans[-1][0] > .10:
                raise ValueError('WAITING_SYNCHRONIZED_LIDAR')
            scan = scans[-1]
            base_camera, base_lidar = self.poses.at(stamp), self.poses.at(scan[0])
        except ValueError as error:
            self.invalidate(str(error))
            return  # Keep this slot until a bracketing pose arrives or frame expires.
        self.pending = None
        self.future = self.pool.submit(self.process, packet, scan, base_camera, base_lidar)

    def destroy_node(self):
        if self.pool is not None:
            self.pool.shutdown(wait=True)
        if self.engine is not None:
            self.engine.close()
        if self.stream is not None:
            self.stream.close()
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = IndoorPerceptionNode()
        rclpy.spin(node)
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
