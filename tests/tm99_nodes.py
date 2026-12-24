"""Isolated TM99 probes using the installed Hooke ROS binaries, never vehicle commands."""

import json
import math
import sys
import time
from pathlib import Path

import numpy as np
from ament_index_python.packages import get_package_prefix
from autoware_map_msgs.msg import PointCloudMapCellWithID
from autoware_map_msgs.srv import GetDifferentialPointCloudMap
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import TwistWithCovarianceStamped as Twist
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import PointCloud2, PointField
from std_srvs.srv import SetBool

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped as Pose
from tests.ros_isolation import ROOT, process_group, require_isolation

require_isolation()
CONFIG = ROOT / "src/core/autoracer_localization/config/pilot_compatible"


def command(name, *args):
    package = "autoware_" + name
    binary = Path(get_package_prefix(package)) / "lib" / package / (package + "_node")
    params = CONFIG / (name if name == "ndt_scan_matcher" else "") / (name + ".param.yaml")
    return [
        str(binary),
        "--ros-args",
        "--params-file",
        str(params),
        "-p",
        "use_sim_time:=true",
        *args,
    ]


def stamp(tick):
    return rclpy.time.Time(nanoseconds=int(tick) * 20_000_000).to_msg()


def pose(tick, x, y, z, yaw, std=0.4):
    msg = Pose()
    msg.header.stamp = stamp(tick)
    msg.header.frame_id = "map"
    p = msg.pose.pose
    p.position.x, p.position.y, p.position.z = map(float, (x, y, z))
    p.orientation.z, p.orientation.w = math.sin(yaw * 0.5), math.cos(yaw * 0.5)
    for i in (0, 7, 14, 21, 28, 35):
        msg.pose.covariance[i] = std**2 if i <= 14 else 0.025**2
    return msg


def vector(msg):
    p = msg.pose.pose
    q = p.orientation
    return [
        p.position.x,
        p.position.y,
        math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.z**2 + q.y**2)),
    ]


def cloud(data, tick, frame):
    msg = PointCloud2()
    msg.header.frame_id = frame
    msg.header.stamp = stamp(tick)
    msg.fields = [
        PointField(name=name, offset=i * 4, datatype=PointField.FLOAT32, count=1)
        for i, name in enumerate("xyz")
    ]
    msg.height = 1
    msg.width = len(data)
    msg.point_step = 12
    msg.row_step = msg.width * 12
    # PointCloud2.data is an array('B'). Fill it as one block instead of
    # subjecting every byte of each scan and map tile to Python type checks.
    msg.data.frombytes(data.astype("<f4", copy=False).tobytes())
    msg.is_dense = True
    return msg


class Probe:
    def __init__(self):
        self.node = rclpy.create_node("tm99_probe")
        # Keep a single wait set owner for high-rate diagnostics. Reattaching
        # the same node to the global executor for every callback is expensive.
        self.executor = rclpy.executors.SingleThreadedExecutor()
        self.executor.add_node(self.node)
        self.clock = self.node.create_publisher(Clock, "/clock", 10)
        self.trigger = self.node.create_client(SetBool, "trigger_node_srv")

    def until(self, condition, what, seconds=10):
        deadline = time.monotonic() + seconds
        while not condition():
            if time.monotonic() > deadline:
                raise TimeoutError(what)
            self.executor.spin_once(timeout_sec=0.005)

    def settle(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.executor.spin_once(timeout_sec=min(0.001, max(0.0, end - time.monotonic())))

    def advance(self, tick):
        self.clock.publish(Clock(clock=stamp(tick)))

    def enable(self, on=True):
        result = self.trigger.call_async(SetBool.Request(data=on))
        self.until(result.done, "trigger")
        if not result.result().success:
            raise RuntimeError("activation failed")


def ndt(root, mode, *, component=False):
    from simulation.carmaker.pix_localization import voxel
    from simulation.carmaker.pix_sensors import SCANS, scan, speed_step

    live = mode in ("stream", "timed")
    if live:
        from simulation.carmaker.pix_stream import MapTiles, run

        if mode == "timed":
            from tests.tm99_timing import matching as run

        maps = MapTiles(root / "map.pcd")
    rows = [dict()] if live else json.loads((root / "windows.json").read_text())
    if not rows or any(("scans" in row) != component for row in rows):
        raise ValueError("NDT source does not match the requested study")
    size = 3.0 if mode == "coarse" else 1.0
    p = Probe()
    node = p.node
    prior = node.create_publisher(Pose, "ekf_pose_with_covariance", 10)
    lidar = node.create_publisher(PointCloud2, "points_raw", 1)
    poses = {}
    reports = {}
    initial_stamps = set()

    def receive(msg):
        poses[(msg.header.stamp.sec, msg.header.stamp.nanosec)] = [
            *vector(msg),
            msg.pose.pose.position.z,
        ]

    def diagnostics(msg):
        for status in msg.status:
            if "initial_pose_subscriber_status" in status.name and status.level == status.OK:
                initial_stamps.add(msg.header.stamp.sec * 1000000000 + msg.header.stamp.nanosec)
            if "scan_matching_status" in status.name and msg.header.stamp != stamp(tick):
                continue
            if "scan_matching_status" in status.name or "map_update_status" in status.name:
                reports[status.name.split(":")[-1].strip()] = status.message

    node.create_subscription(Pose, "ndt_pose_with_covariance", receive, 10)
    node.create_subscription(DiagnosticArray, "/diagnostics", diagnostics, 50)
    section = -1
    calls = []

    def tile(req, res):
        if live:
            active = maps.available(req.area)
            if not active:
                raise ValueError("NDT requested area outside the map")
            res.new_pointcloud_with_ids = [
                PointCloudMapCellWithID(cell_id=k, pointcloud=cloud(maps.tiles[k], tick, "map"))
                for k in sorted(active.difference(req.cached_ids))
            ]
            res.ids_to_remove = sorted(set(req.cached_ids).difference(active))
            calls.append(len(active))
            return res
        key = str(section)
        if key not in req.cached_ids:
            data = np.load(root / f"map{section}.npy")
            res.new_pointcloud_with_ids = [
                PointCloudMapCellWithID(cell_id=key, pointcloud=cloud(data, tick, "map"))
            ]
            res.ids_to_remove = list(req.cached_ids)
        calls.append(key)
        return res

    node.create_service(GetDifferentialPointCloudMap, "pcd_loader_service", tile)
    tick = 100

    def match(j, vscan, resolution, guess, speed=None):
        nonlocal tick
        if not live:
            tick += 5
        data = voxel(vscan, resolution, j)
        p.advance(tick)
        prior.publish(pose(tick - 1, *guess))
        prior.publish(pose(tick, *guess))
        p.until(
            lambda: {(tick - 1) * 20000000, tick * 20000000} <= initial_stamps,
            f"NDT prior not enqueued at {tick}",
        )
        initial_stamps.clear()
        start = time.monotonic()
        reports.clear()
        lidar.publish(cloud(data, tick, "base_link"))
        key = (tick // 50, tick % 50 * 20000000)
        p.until(
            lambda: "scan_matching_status" in reports,
            f"NDT frame {j} {reports}",
            12,
        )
        elapsed = time.monotonic() - start
        # A successful matcher publishes both topics. Do not mistake
        # DDS delivery order for a rejection.
        if key not in poses and reports["scan_matching_status"] == "OK":
            p.until(lambda: key in poses, "missing accepted pose")
        elif key not in poses:
            p.settle(0.025)
        if "interpolate pose" in reports["scan_matching_status"]:
            raise RuntimeError("NDT did not receive synchronized prior")
        measured = poses.pop(key, None)
        row = dict(
            frame=j,
            prior_confirmed=True,
            window=section,
            size=resolution,
            points=len(data),
            pose=measured,
            prior=guess,
            elapsed=elapsed,
            diagnostic=reports,
        )
        if component:
            if measured is not None:
                row["pose"] = measured[:3]
        else:
            row["speed"] = speed
        if not live:
            print(json.dumps(row), flush=True)
        return measured

    opts = ["-p", "ndt.num_threads:=2"]
    if component:
        # Each batch has its own fixed map tile. Adjacent batches can be less
        # than 20 m apart, so the normal driving trigger may skip a tile.
        # The service always returns the whole 360 m section and its padding.
        # Avoid rebuilding that same tile on every large jump between snapshots.
        opts += [
            "-p",
            "dynamic_map_loading.update_distance:=1.0",
            "-p",
            "dynamic_map_loading.map_radius:=500.0",
        ]
    if live:
        opts += [
            "-p",
            "dynamic_map_loading.update_distance:=25.0",
            "-p",
            "dynamic_map_loading.map_radius:=100.0",
            "-p",
            "dynamic_map_loading.lidar_radius:=60.0",
        ]
    with process_group("NDT", command("ndt_scan_matcher", *opts)):
        p.until(
            lambda: (
                p.trigger.service_is_ready()
                and prior.get_subscription_count()
                and lidar.get_subscription_count()
                and p.clock.get_subscription_count()
            ),
            "NDT startup",
            25,
        )
        p.enable()
        p.advance(tick)
        p.settle(0.15)
        if live:

            def seed_map(guess):
                nonlocal tick
                prior.publish(pose(tick, *guess))
                p.until(lambda: tick * 20000000 in initial_stamps, "map seed")
                reports.clear()
                tick += 60
                p.advance(tick)
                p.until(lambda: calls and "map_update_status" in reports, "initial map", 40)
                initial_stamps.clear()
                p.settle(0.04)

            from contextlib import ExitStack

            with ExitStack() as stack:
                reference = LiveReference(p, stack)

                def emit(j, frame, points, speed, rate):
                    nonlocal tick
                    tick += 1
                    p.advance(tick)
                    reference.sensors(tick, frame, points)

                run(
                    root,
                    seed_map,
                    match,
                    emit,
                    lambda j, v, w, m, r: reference.update(tick, v, w, m, r),
                    maps,
                )
        for row in [] if live else rows:
            section = row["window"]
            if component:
                x, y, z, yaw = row["scans"][0]["prior"]
            else:
                x, y, z, yaw, v = row["initial"]
                gyro = np.load(root / f"gyro{section}.npy")
                last = None
            tick += 60
            prior.publish(pose(tick - 2, x, y, z, yaw))
            p.until(lambda: (tick - 2) * 20000000 in initial_stamps, "map seed not enqueued")
            initial_stamps.clear()
            reports.clear()
            p.advance(tick)
            p.until(
                lambda: str(section) in calls and "map_update_status" in reports,
                "map request",
                45,
            )
            p.settle(0.04)
            if component:
                for sample in row["scans"]:
                    j = sample["frame"]
                    cloud_points = np.load(root / f"frame{j}.npy")
                    for resolution in row["sizes"]:
                        match(j, cloud_points, float(resolution), sample["prior"])
                continue
            for j in range(SCANS):
                rate = float(gyro[max(0, 5 * j - 4) : 5 * j + 1].mean())
                vscan = scan(root, section, j, v, rate)
                if mode == "sparse" and 40 <= j < 200:
                    # Degradation acts on returns before matching AND relative odometry.
                    d = np.linalg.norm(vscan, axis=1)
                    vscan = vscan[d < 18][::3]
                if last is not None:
                    da = rate * 0.10
                    x += 0.1 * v * math.cos(yaw + 0.5 * da)
                    y += 0.1 * v * math.sin(yaw + 0.5 * da)
                    yaw += da
                    v = speed_step(vscan, last, da, v)
                last = vscan
                guess = [x, y, z, yaw]
                measured = match(j, vscan, size, guess, v)
                if measured is not None:
                    x, y, yaw, z = measured
    node.destroy_node()


class LiveReference:
    """The same official ROS nodes as fusion(), on one stream alongside the PIX estimator."""

    def __init__(self, p, stack):
        from sensor_msgs.msg import Imu
        from fixposition_driver_msgs.msg import FpaOdomstatus
        from std_msgs.msg import String

        n = p.node
        self.p = p
        self.initial = n.create_publisher(Pose, "initialpose", 10)
        self.ndt = n.create_publisher(Pose, "input_ndt_pose_with_cov_topic", 10)
        self.gps = n.create_publisher(Pose, "input_gnss_pose_with_cov_topic", 10)
        self.twist = n.create_publisher(Twist, "in_twist_with_covariance", 10)
        self.lidar = n.create_publisher(PointCloud2, "/sensing/lidar/concatenated/pointcloud", 1)
        self.imu = n.create_publisher(Imu, "/fixposition/rawimu", 10)
        self.quality = n.create_publisher(FpaOdomstatus, "input_gnss_quality_status_topic", 10)
        self.decision = []
        n.create_subscription(
            String,
            "/live_modifier/selected_pose_type",
            lambda msg: self.decision.append(msg.data),
            10,
        )
        self.trigger = n.create_client(SetBool, "live_trigger")
        self.enabled = False
        self.result = {}
        self.acks = set()

        def output(msg):
            t = msg.header.stamp
            self.result[t.sec * 50 + t.nanosec // 20000000] = vector(msg)

        def arrival(msg):
            for status in msg.status:
                if status.hardware_id == "live_ekf":
                    kind = status.name.split(": ")[-1]
                    if kind in ("callback_pose", "callback_twist"):
                        for v in status.values:
                            if v.key == "topic_time_stamp":
                                self.acks.add((kind, int(v.value)))

        n.create_subscription(Pose, "live_result", output, 10)
        n.create_subscription(DiagnosticArray, "/diagnostics", arrival, 100)
        config = ROOT / "simulation/plan5/project/config"
        modifier = config / "tm99_pose_covariance_modifier_official_ekf_v110.param.yaml"
        ekf = config / "tm99_ekf_competition_high_dynamics_smoothing1_v19.param.yaml"
        stack.enter_context(
            process_group(
                "modifier",
                command(
                    "pose_covariance_modifier",
                    "--params-file",
                    str(modifier),
                    "-r",
                    "__node:=live_modifier",
                    "-r",
                    "output_pose_with_covariance_topic:=in_pose_with_covariance",
                ),
            )
        )
        stack.enter_context(
            process_group(
                "EKF",
                command(
                    "ekf_localizer",
                    "--params-file",
                    str(ekf),
                    "-r",
                    "__node:=live_ekf",
                    "-r",
                    "ekf_pose_with_covariance:=live_result",
                    "-r",
                    "trigger_node_srv:=live_trigger",
                ),
            )
        )
        p.until(
            lambda: (
                self.trigger.service_is_ready()
                and self.quality.get_subscription_count()
                and self.ndt.get_subscription_count()
                and self.gps.get_subscription_count()
                and self.initial.get_subscription_count()
                and self.twist.get_subscription_count()
                and n.count_subscribers("in_pose_with_covariance")
            ),
            "fusion graph",
            25,
        )
        for _ in range(6):
            p.advance(100)
            p.settle(0.04)

    def sensors(self, tick, m, pts):
        from sensor_msgs.msg import Imu

        imu = Imu()
        imu.header.frame_id = "imu_link"
        imu.header.stamp = stamp(tick)
        imu.orientation_covariance[0] = -1.0
        a, b = imu.angular_velocity, imu.linear_acceleration
        a.x, a.y, a.z, b.x, b.y, b.z = m["imu"][2:]
        self.imu.publish(imu)
        if len(pts):
            message = PointCloud2()
            message.header.frame_id = "base_link"
            message.header.stamp = stamp(tick)
            message.fields = [
                PointField(name=k, offset=i, datatype=t, count=1)
                for k, i, t in (
                    ("x", 0, 7),
                    ("y", 4, 7),
                    ("z", 8, 7),
                    ("intensity", 12, 2),
                    ("return_type", 13, 2),
                    ("channel", 14, 4),
                )
            ]
            message.width = len(pts)
            message.height = 1
            if "offset_ns" in pts.dtype.names:
                message.fields.append(PointField(name="offset_ns", offset=16, datatype=5, count=1))
            message.point_step = pts.dtype.itemsize
            message.row_step = len(pts) * message.point_step
            message.data.frombytes(pts.tobytes())
            message.is_dense = True
            self.lidar.publish(message)

    def update(self, t, v, w, ndt, result):
        if not self.enabled:
            if not ndt:
                return None
            self.initial.publish(pose(t, ndt[0], ndt[1], ndt[3], ndt[2]))
            self.p.settle(0.04)
            call = self.trigger.call_async(SetBool.Request(data=True))
            self.p.until(call.done, "EKF activation")
            if not call.result().success:
                raise RuntimeError("EKF activation")
            self.enabled = True

        def send(pub, msg, kind):
            key = ("callback_" + kind, t * 20000000)
            self.acks.discard(key)
            self.decision.clear()
            pub.publish(msg)
            if kind == "pose":
                self.p.until(lambda: self.decision, "missing covariance modifier decision", 3)
                if pub is self.gps and self.decision[-1] == "NDT":
                    return False
            self.p.until(lambda: key in self.acks, "missing " + kind + " receipt " + str(t), 3)
            self.acks.remove(key)
            return True

        twist = Twist()
        twist.header.stamp = stamp(t)
        twist.header.frame_id = "base_link"
        twist.twist.twist.linear.x = v
        twist.twist.twist.angular.z = w
        # Retain Plan 5 ROS2Bridge's velocity and angular-rate uncertainty.
        # Wheel speed and a projected gyro are proxies for the chassis twist.
        twist.twist.covariance[0] = 0.1**2
        twist.twist.covariance[35] = 0.01
        if result[10]:
            # The receiver adapter already screened and motion-compensated this FIX.
            # Both fields describe that same compensated epoch. Raw stamp is retained
            # separately in the sensor journal.
            from fixposition_driver_msgs.msg import FpaOdomstatus

            status = FpaOdomstatus()
            status.header.stamp = stamp(t)
            status.header.frame_id = "gnss_base_link"
            status.init_status = status.consts.INIT_STATUS_GLOBAL_INIT
            status.fusion_gnss1 = status.consts.MEAS_STATUS_USED
            status.gnss1_status = status.consts.GNSS_STATUS_RTK_FIXED
            self.quality.publish(status)

        send(self.twist, twist, "twist")
        if ndt:
            send(self.ndt, pose(t, ndt[0], ndt[1], ndt[3], ndt[2], 0.1), "pose")
        admitted = False
        if result[10]:
            msg = pose(t, result[11], result[12], 0.0, 0.0, 0.05)
            msg.pose.covariance[35] = 0.000001
            admitted = send(self.gps, msg, "pose")
        self.p.advance(t + 1)
        self.p.until(lambda: t + 1 in self.result, "EKF output " + str(t + 1), 3)
        return dict(pose=self.result.pop(t + 1), gnss=admitted)


def fusion(root, std=0.4):
    from contextlib import ExitStack

    p = Probe()
    n = p.node
    initial = n.create_publisher(Pose, "initialpose", 10)
    ndt_pub = n.create_publisher(Pose, "input_ndt_pose_with_cov_topic", 10)
    gnss = n.create_publisher(Pose, "input_gnss_pose_with_cov_topic", 10)
    twist = n.create_publisher(Twist, "in_twist_with_covariance", 10)
    received = []
    twists = []
    n.create_subscription(Twist, "in_twist_with_covariance", twists.append, 10)
    n.create_subscription(Pose, "in_pose_with_covariance", received.append, 20)
    results = [{}, {}, {}]
    triggers = []
    # The probe's own subscription is not a delivery receipt from any EKF.
    # Each real EKF emits this diagnostic after the input reaches its queue.
    receipts = set()
    receipt_count = 0

    def acknowledge(msg):
        for status in msg.status:
            if status.hardware_id not in ("ekf0", "ekf1", "ekf2"):
                continue
            suffix = status.name.split(": ")[-1]
            if suffix not in ("callback_pose", "callback_twist"):
                continue
            ns = next(
                (int(v.value) for v in status.values if v.key == "topic_time_stamp"),
                None,
            )
            if ns is not None:
                receipts.add((status.hardware_id, suffix, ns))

    n.create_subscription(DiagnosticArray, "/diagnostics", acknowledge, 100)

    def queued(kind, tick):
        nonlocal receipt_count
        expected = {(f"ekf{i}", "callback_" + kind, tick * 20000000) for i in range(3)}
        p.until(lambda: expected <= receipts, f"missing {kind} receipt at tick {tick}", 3.0)
        receipts.difference_update(expected)
        receipt_count += len(expected)

    def save_pose(k, msg):
        s = msg.header.stamp
        results[k][s.sec * 50 + s.nanosec // 20_000_000] = vector(msg)

    for k in range(len(results)):
        n.create_subscription(Pose, f"result{k}", lambda msg, k=k: save_pose(k, msg), 10)
        triggers.append(n.create_client(SetBool, f"trigger{k}"))
    from simulation.carmaker.pix_sensors import packets

    runs = packets(root)
    with ExitStack() as stack:
        stack.enter_context(
            process_group(
                "modifier",
                command(
                    "pose_covariance_modifier",
                    "-r",
                    "output_pose_with_covariance_topic:=in_pose_with_covariance",
                ),
            )
        )
        settings = (
            [None, 0.04, 0.12]
            if std >= 0.12
            else [0.015, 0.06, 0.24]
            if std >= 0.085
            else [0.12, 0.24, 0.48]
        )
        smoothing = 1 if std < 0.085 else 2
        for k, noise in enumerate(settings):
            override = (
                []
                if noise is None
                else [
                    "-p",
                    f"process_noise.proc_stddev_yaw_c:={noise}",
                    "-p",
                    f"pose_measurement.pose_smoothing_steps:={smoothing}",
                ]
            )
            stack.enter_context(
                process_group(
                    "ekf",
                    command(
                        "ekf_localizer",
                        "-r",
                        f"__node:=ekf{k}",
                        "-r",
                        f"ekf_pose_with_covariance:=result{k}",
                        "-r",
                        f"trigger_node_srv:=trigger{k}",
                        *override,
                    ),
                )
            )
        p.until(
            lambda: (
                all(t.service_is_ready() for t in triggers)
                and initial.get_subscription_count() == 3
                and twist.get_subscription_count() == 4
                and ndt_pub.get_subscription_count()
                and gnss.get_subscription_count()
                and p.clock.get_subscription_count() >= 4
                and n.count_subscribers("in_pose_with_covariance") >= 4
            ),
            "EKF graph",
            25,
        )
        tick = 100
        # /clock is volatile. Let each newly discovered node see the same
        # initial stamp before we publish a pose, without advancing time.
        for _ in range(10):
            p.advance(tick)
            p.settle(0.04)
        for idx, batch in enumerate(runs):

            def activate(enabled):
                calls = [t.call_async(SetBool.Request(data=enabled)) for t in triggers]
                p.until(lambda: all(c.done() for c in calls), "EKF trigger")
                if not all(c.result().success for c in calls):
                    raise RuntimeError("EKF activation")

            activate(False)
            initial.publish(pose(tick, *batch[0, 2:4], 0.0, batch[0, 4]))
            p.settle(0.025)
            activate(True)
            receipt_count = 0
            counts = [0, 0]
            outputs = []
            delivered = []
            for j, row in enumerate(batch):
                tick += 1
                msg = Twist()
                msg.header.stamp = stamp(tick)
                msg.header.frame_id = "base_link"
                msg.twist.twist.linear.x = float(row[0])
                msg.twist.twist.angular.z = float(row[1])
                msg.twist.covariance[0] = 0.04**2
                msg.twist.covariance[35] = 0.005**2
                twists.clear()
                twist.publish(msg)
                queued("twist", tick)
                observed = [None, None]
                if row[7] or row[8]:
                    for g, pub in enumerate((ndt_pub, gnss)):
                        if not row[7 + g]:
                            continue
                        received.clear()
                        m = (
                            pose(tick, *row[5:7], 0.0, 0.0, 0.05)
                            if g
                            else pose(tick, *row[2:4], 0.0, row[4], std)
                        )
                        if g:
                            m.pose.covariance[35] = 0.000001
                        pub.publish(m)
                        p.until(
                            lambda: received,
                            f"batch {idx} tick {j} source {g} not forwarded",
                            1.5,
                        )
                        r = received[-1]
                        if (
                            r.header.stamp != m.header.stamp
                            or r.pose.pose.position.x != m.pose.pose.position.x
                            or (r.pose.covariance[35] == 1.0) != bool(g)
                        ):
                            raise ValueError("unexpected EKF input")
                        queued("pose", tick)
                        counts[g] += 1
                        observed[g] = vector(r)[: 2 if g else 3]
                p.until(lambda: twists, "twist not received")
                feedback = twists[-1]
                if feedback.header.stamp != msg.header.stamp:
                    raise ValueError("wrong twist timestamp")
                delivered.append(
                    [
                        feedback.twist.twist.linear.x,
                        feedback.twist.twist.angular.z,
                        *observed,
                    ]
                )
                p.advance(tick)
                p.until(
                    lambda: all(tick in r for r in results),
                    f"EKF did not publish step {tick}",
                    2.0,
                )
                outputs.append([r.pop(tick) for r in results])
            print(
                json.dumps(
                    dict(
                        batch=idx,
                        queued_callbacks=receipt_count,
                        counts=counts,
                        ndt_std=std,
                        noise=settings,
                        smoothing=smoothing,
                        delivered=delivered,
                        outputs=outputs,
                    )
                ),
                flush=True,
            )
    n.destroy_node()


if __name__ == "__main__":
    root = Path("/tmp/replay")
    if (ROOT / "dist/tm99").exists() or (ROOT / "data/references/hooke").exists():
        raise RuntimeError("scoring archive or raw recording exposed")
    rclpy.init(args=[])
    try:
        {
            **{
                k: lambda path: ndt(path, sys.argv[1], component=sys.argv[2] == "--tm99-component")
                for k in ("ndt", "coarse", "sparse", "stream", "timed")
            },
            "fusion": fusion,
            "covariance": lambda path: fusion(path, 0.12),
            "response": lambda path: fusion(path, 0.085),
            "fast": lambda path: fusion(path, 0.05),
        }[sys.argv[1]](root)
    finally:
        rclpy.shutdown()
