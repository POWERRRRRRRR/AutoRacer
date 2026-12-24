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

from .indoor_contract import (
    CELL_SIZE_M, LOCAL_SHAPE, NS, IndoorAssets, PoseBuffer, fresh_ns,
    local_origin, native_algorithms, paired_scan, ros_stamp_ns,
)
from .indoor_perception import CausalLocalMap, IndoorPerception, depth_to_xyz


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


def grid_message(cells, origin, stamp_ns):
    msg = OccupancyGrid()
    msg.header.frame_id = 'map'
    if not isinstance(stamp_ns, int) or stamp_ns < 0:
        raise ValueError('grid requires integer ROS nanoseconds')
    msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(stamp_ns, NS)
    msg.info.width, msg.info.height = cells.shape[1], cells.shape[0]
    msg.info.resolution = CELL_SIZE_M
    msg.info.origin.position.x, msg.info.origin.position.y = map(float, origin)
    msg.info.origin.orientation.w = 1.
    msg.data = array.array('b', np.ascontiguousarray(cells, np.int8).tobytes())
    return msg


class DepthStream:
    def __init__(self, serial):
        self.serial = serial
        self.shm = shared_memory.SharedMemory(create=True, size=2*2*600*960*4)
        self.buffers = np.ndarray((2, 2, 600, 960), np.float32, buffer=self.shm.buf)
        self.frames = queue.Queue(maxsize=2)
        self.fault = None
        self.duplicate = None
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
        previous = None
        duplicate_count = 0
        last_drops = 0
        try:
            for line in self.process.stdout:
                if not line.startswith('{'):
                    continue  # SDK informational output, not the IPC protocol.
                packet = json.loads(line)
                if not isinstance(packet, dict):
                    raise ValueError('invalid worker message')
                if packet.get('type') == 'fault':
                    self.fault = str(packet['reason'])
                    break
                if packet.get('type') == 'duplicate':
                    if (previous is None or any(type(packet[k]) is not int for k in
                            ('seq', 'stamp_ns', 'sdk_drops', 'grab_ns'))
                            or packet['seq'] != expected or packet['grab_ns'] < 0
                            or packet['stamp_ns'] != previous['stamp_ns']
                            or packet['sdk_drops'] < last_drops
                            or (duplicate_count and self.duplicate[1] == expected)):
                        raise ValueError('invalid duplicate notification')
                    last_drops = packet['sdk_drops']
                    duplicate_count += 1
                    # Single writer. The timer reads an immutable snapshot, never
                    # clears it, and cannot erase a newer event from this thread.
                    self.duplicate = (duplicate_count, expected, packet['stamp_ns'], line.strip())
                    continue
                if packet.get('type') != 'frame':
                    raise ValueError('unknown worker message')
                for field in ('seq', 'slot', 'stamp_ns', 'serial', 'sdk_drops',
                              'started_ns', 'grabbed_ns', 'ready_ns'):
                    if type(packet[field]) is not int or packet[field] < 0:
                        raise ValueError('invalid ' + field)
                intrinsics = np.asarray(packet['intrinsics'], dtype=float)
                receipt = time.monotonic_ns()
                if (packet['serial'] != self.serial or packet['fps'] != 30
                        or packet['seq'] != expected or packet['slot'] != expected % 2
                        or packet['stamp_ns'] <= 0 or intrinsics.shape != (4,)
                        or not np.isfinite(intrinsics).all() or np.any(intrinsics[:2] <= 0)
                        or not (0 <= intrinsics[2] < 960 and 0 <= intrinsics[3] < 600)
                        or not packet['started_ns'] <= packet['grabbed_ns'] <= packet['ready_ns'] <= receipt):
                    raise ValueError('SDK frame identity, timing or calibration mismatch')
                if previous is not None and (
                        packet['stamp_ns'] <= previous['stamp_ns']
                        or packet['sdk_drops'] < last_drops
                        or packet['started_ns'] < previous['ready_ns']
                        or packet['intrinsics'] != previous['intrinsics']):
                    raise ValueError('SDK clock, counter or calibration discontinuity')
                packet['received_ns'] = receipt
                packet['frame_gap_ns'] = None if previous is None else packet['stamp_ns']-previous['stamp_ns']
                self.frames.put_nowait(packet)
                last_drops = packet['sdk_drops']
                previous = packet
                expected += 1
        except (ValueError, KeyError, TypeError, OverflowError, OSError, queue.Full) as error:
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
                # EOF wakes the worker when both slots are awaiting acknowledgements.
                if self.process.stdin is not None:
                    try:
                        self.process.stdin.close()
                    except OSError:
                        pass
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
        native_algorithms()  # Fail before opening the SDK if a required symbol is absent.
        self.duplicate_count = 0
        self.discard_through_ns = None
        self.poses = PoseBuffer()
        # Keep epoch comparisons in integer ns. Interpolate and store grid
        # history in relative seconds to preserve sub-microsecond differences.
        self.epoch_ns = self.get_clock().now().nanoseconds
        self.offset_ns = round(self.assets.offset * NS)
        self.last_scan_ns = None
        self.last_scan_received_ns = None
        self.last_submitted_ns = None
        self.skipped_images = 0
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
        self.boundary_pub.publish(grid_message(boundary, self.assets.origin, 0))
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
            stamp = ros_stamp_ns(msg.header.stamp)
            now = self.get_clock().now().nanoseconds
            if not fresh_ns(now, stamp):
                raise ValueError('stale/future localization')
            matrix = np.eye(4)
            matrix[:3, :3] = Rotation.from_quat(quaternion).as_matrix()
            matrix[:3, 3] = [p.x, p.y, p.z]
            self.poses.add((stamp-self.epoch_ns)/NS, matrix)
        except (ValueError, TypeError):
            self.poses.clear()

    def cloud(self, msg):
        try:
            stamp = ros_stamp_ns(msg.header.stamp)
            now = self.get_clock().now().nanoseconds
            received = time.monotonic_ns()
            if not fresh_ns(now, stamp) or (self.last_scan_ns is not None and stamp <= self.last_scan_ns):
                raise ValueError('invalid LiDAR timestamp')
            timing = dict(lidar_age_at_callback_ns=now-stamp,
                          lidar_source_gap_ns=None if self.last_scan_ns is None else stamp-self.last_scan_ns,
                          lidar_callback_gap_ns=None if self.last_scan_received_ns is None
                          else received-self.last_scan_received_ns)
            self.scans.append((stamp, decode_cloud(msg), timing))
            self.last_scan_ns, self.last_scan_received_ns = stamp, received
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
        started = time.monotonic_ns()
        scan_ns, cloud, scan_timing = scan
        camera_ns = packet['stamp_ns'] + self.offset_ns
        stamp = (scan_ns-self.epoch_ns)/NS
        camera_stamp = (camera_ns-self.epoch_ns)/NS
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
        cells = self.memory.update(cam['cells'], lidar['cells'], corridor, static, camera_stamp, pose,
                                  camera_stamp=camera_stamp, lidar_stamp=stamp)
        # History protects the driving grid, but never counts as a new detection.
        objects = self.memory.observations
        elapsed = time.monotonic_ns() - started
        timing.update(scan_timing, camera_lidar_skew_ns=camera_ns-scan_ns,
                      camera_offset_ns=self.offset_ns, skipped_images=self.skipped_images,
                      image_gap_ns=packet['frame_gap_ns'], sdk_drops=packet['sdk_drops'],
                      grab_ns=packet['grabbed_ns']-packet['started_ns'],
                      depth_copy_ns=packet['ready_ns']-packet['grabbed_ns'],
                      ipc_ns=packet['received_ns']-packet['ready_ns'],
                      queue_ns=started-packet['received_ns'], cpu_ms=elapsed/1e6)
        return cells, objects, origin, scan_ns, timing

    def release_frame(self):
        try:
            self.stream.acknowledge()
        except (RuntimeError, OSError) as error:
            self.fault = 'ZED acknowledgement failed: ' + str(error)
            self.invalidate(self.fault)
            raise RuntimeError(self.fault) from error

    def tick(self):
        now = self.get_clock().now().nanoseconds
        if self.last_now is not None and now < self.last_now:
            self.fault = 'ROS clock moved backwards'
        self.last_now = now
        if self.stream.fault or self.fault:
            self.fault = self.fault or self.stream.fault
            self.invalidate(self.fault)
            raise RuntimeError(self.fault)
        duplicate = getattr(self.stream, 'duplicate', None)
        if duplicate and duplicate[0] != self.duplicate_count:
            count, _, stamp, details = duplicate
            self.skipped_images += count - self.duplicate_count
            self.duplicate_count = count
            self.discard_through_ns = stamp + self.offset_ns
            self.last_stamp = None
            self.invalidate('duplicate ZED capture time: ' + details)
            return
        if self.future is not None:
            if not self.future.done():
                if self.last_stamp is None or not fresh_ns(now, self.last_stamp):
                    self.invalidate('WAITING_FRESH_FUSED_GRID')
                return
            try:
                cells, objects, origin, stamp, timing = self.future.result()
                grid = grid_message(cells, origin, stamp)
                hits = grid_message(objects, origin, stamp)
                now = self.get_clock().now().nanoseconds
                if self.stream.fault:
                    raise RuntimeError(self.stream.fault)
                # A duplicate may arrive while an older result is being built.
                if (getattr(self.stream, 'duplicate', None) != duplicate
                        or (self.discard_through_ns is not None and stamp <= self.discard_through_ns)):
                    raise ValueError('discarding pre-duplicate fusion')
                if not fresh_ns(now, stamp):
                    raise ValueError('perception expired during computation')
                self.grid_pub.publish(grid)
                self.objects_pub.publish(hits)
                self.last_stamp = stamp
                self.report('OBSERVED', 'FUSED_CAMERA_LIDAR', capture_age_ms=(now-stamp)/1e6, **timing)
            except (ValueError, RuntimeError) as error:
                # An unpublished result must never feed the next map.
                self.memory = None
                self.invalidate(str(error))
                return
            except Exception as error:
                self.fault = 'perception computation failed: ' + str(error)
                self.invalidate(self.fault)
                raise RuntimeError(self.fault) from error
            finally:
                self.future = None
                self.release_frame()
        now = self.get_clock().now().nanoseconds
        if self.pending is None:
            try:
                self.pending = self.stream.frames.get_nowait()
            except queue.Empty:
                if self.last_stamp is None or not fresh_ns(now, self.last_stamp):
                    self.invalidate('WAITING_ZED_FRAME')
                return
        packet = self.pending
        stamp = packet['stamp_ns'] + self.offset_ns
        scan = None
        try:
            scan = paired_scan(self.scans, stamp, now)
            if self.discard_through_ns is not None and scan[0] <= self.discard_through_ns:
                self.pending = None
                self.skipped_images += 1
                self.release_frame()
                self.invalidate('WAITING_POST_DUPLICATE_SCAN')
                return
            if self.last_submitted_ns is not None and scan[0] <= self.last_submitted_ns:
                # A faster camera cannot refresh a previously used scan.
                self.pending = None
                self.skipped_images += 1
                self.release_frame()
                return
            base_camera = self.poses.at((stamp-self.epoch_ns)/NS)
            base_lidar = self.poses.at((scan[0]-self.epoch_ns)/NS)
        except ValueError as error:
            self.invalidate(str(error))
            # Wait for a bracket only if a new admissible sample can still
            # arrive. Do not hold both shared slots behind an obsolete camera.
            if (not fresh_ns(now, stamp)
                    or (scan is None and self.scans and self.scans[-1][0] > stamp)
                    or (scan is not None and self.poses.samples
                        and self.poses.samples[-1][0] >= (stamp-self.epoch_ns)/NS)):
                self.pending = None
                self.skipped_images += 1
                self.release_frame()
            return
        self.pending = None
        self.last_submitted_ns = scan[0]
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
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
