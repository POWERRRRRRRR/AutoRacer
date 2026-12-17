"""Run only the installed software localization chain in the isolation harness."""
import json
from copy import deepcopy
import math
from pathlib import Path
import runpy
import sys
import tempfile
import time

# This import enforces the bwrap checks before any ROS initialization.
from tests.verify_chain import (LATCH, NDT, ROOT, STATE, ControlModeReport, PoseWithCovarianceStamped,
                                String, Trajectory, Trigger, VelocityReport, get_package_share_directory,
                                process_group, rclpy)
from autoware_adapi_v1_msgs.msg import LocalizationInitializationState
from autoware_internal_localization_msgs.srv import PoseWithCovarianceStamped as Align
from launch import LaunchContext, LaunchDescription, LaunchService
from launch.actions import IncludeLaunchDescription, SetEnvironmentVariable, SetLaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import SetRemap, Node
from autoracer_planning.fixed_course_publisher import course_to_trajectory, load_course_asset
from autoracer.common import Invalid
from autoracer.rc import materialize

GNSS = "/sensing/gnss/pose_with_covariance"
EKF_INPUT = "/localization/pose_estimator/pose_with_covariance"
ALIGN = "/probe/ndt_align"
API = "/api/localization/initialization_state"
CAMPUS = "rc_campus_long_route_v1"
INDOOR = "rc_indoor01_run02_lio_loop_v2_1"
MANUAL = "ndt_only"
FUSION = "ndt_gnss_fusion"
MODES = (MANUAL, "ndt_gnss_init", FUSION)


def installed_launch(package, filename):
    return Path(get_package_share_directory(package)) / "launch" / filename


def launch_nodes(mode):
    rc = runpy.run_path(str(installed_launch("autoracer_rc_bringup", "race.launch.py")))
    context = LaunchContext()
    context.launch_configurations["localization_mode"] = mode
    actions = [SetLaunchConfiguration("localization_mode", mode)]
    for action in rc["generate_launch_description"]().entities:
        if isinstance(action, SetEnvironmentVariable):
            action.execute(context)
        if isinstance(action, Node) and action.node_executable == "manual_initial_pose_bridge":
            actions.append(action)
    path = installed_launch("autoracer_localization", "localization.launch.py")
    route = INDOOR if mode == MANUAL else CAMPUS
    args = dict(localization_map_path=str(ROOT / "maps" / route), use_sim_time="false", system_run_mode="online")
    actions += [
        # Preserve the real initializer, API, EKF and scan matcher. Only the
        # alignment service response is supplied by the synthetic input node.
        SetRemap(src="pose_initializer:ndt_align", dst=ALIGN),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(path)), launch_arguments=args.items()),
    ]
    service = LaunchService(argv=[])
    service.include_launch_description(LaunchDescription(actions))
    return service.run()


class Localization:
    def __init__(self, mode):
        self.node = rclpy.create_node("localization_fixture")
        self.mode = mode
        self.output = {}
        self.calls = []
        self.samples = []
        self.starts = 0
        self.node.create_service(Align, ALIGN, self.align)
        for topic, message in [(API, LocalizationInitializationState),
                               ("/initialpose3d", PoseWithCovarianceStamped),
                               (EKF_INPUT, PoseWithCovarianceStamped), (STATE, String)]:
            self.node.create_subscription(message, topic,
                lambda msg, name=topic: self.capture(name, msg), 10)
        self.velocity = self.node.create_publisher(VelocityReport, "/vehicle/status/velocity_status", 1)
        self.control = self.node.create_publisher(ControlModeReport, "/vehicle/status/control_mode", 1)
        self.gnss = None
        self.synthetic_ndt = None
        self.core = None
        self.expired = False
        self.node.create_timer(.05, self.feed)

    def capture(self, topic, msg):
        self.output[topic] = json.loads(msg.data) if topic == STATE else msg
        if topic == EKF_INPUT:
            self.samples.append((msg.pose.pose.position.x, msg.pose.covariance[35]))

    def align(self, request, response):
        self.calls.append(request.pose_with_covariance)
        response.pose_with_covariance = request.pose_with_covariance
        response.success = response.reliable = True
        return response

    def start(self, request, response):
        self.starts += 1
        response.success = True
        return response

    def pose(self, stamp, x):
        msg = PoseWithCovarianceStamped()
        msg.header.stamp, msg.header.frame_id = deepcopy(stamp), "map"
        msg.pose.pose.position.x = x
        msg.pose.pose.orientation.w = 1.
        for index in (0, 7, 14, 21, 28, 35):
            msg.pose.covariance[index] = .001
        return msg

    def feed(self):
        stamp = self.node.get_clock().now().to_msg()
        velocity = VelocityReport()
        velocity.header.frame_id = "base_link"
        velocity.header.stamp = stamp
        self.velocity.publish(velocity)
        self.control.publish(ControlModeReport(stamp=stamp, mode=ControlModeReport.MANUAL))
        if self.gnss:
            msg = self.pose(stamp, 2.5 if self.expired else 2.25)
            if self.expired:
                msg.header.stamp.sec -= 5
            self.gnss.publish(msg)
        if self.synthetic_ndt:
            self.synthetic_ndt.publish(self.pose(stamp, 2.))
        if self.core:
            self.core.publish(String(data=json.dumps(dict(
                state="IDLE", ready=True, control_enabled=False, engaged=False,
                stamp=stamp.sec+stamp.nanosec*1e-9))))

    def until(self, predicate, description, timeout=10):
        deadline = time.monotonic()+timeout
        while time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=.02)
            if predicate():
                return
        raise AssertionError(f"{self.mode}: {description}, {list(self.output)}, {len(self.calls)} NDT calls, "
                             f"state={self.output.get(STATE)}, samples={self.samples[-5:]}")

    def dwell(self, seconds):
        end = time.monotonic() + seconds
        self.until(lambda: time.monotonic() >= end, "collect observations")

    def graph(self):
        manual = self.mode == MANUAL
        fusion = self.mode == FUSION
        nodes = set(self.node.get_node_names())
        def consumers(topic):
            return {item.node_name for item in self.node.get_subscriptions_info_by_topic(topic)}
        def sources(topic):
            return [item.node_name for item in self.node.get_publishers_info_by_topic(topic)]
        # The API bridge observes GNSS for its optional consistency check even
        # with the manual route. Its publisher and both GNSS consumers are absent.
        expected = {"localization_adapi_bridge"}
        if not manual:
            expected.add("pose_initializer")
        if fusion:
            expected.add("pose_covariance_modifier_node")
        return (("manual_initial_pose_bridge" in nodes) == manual
                and ("autoware_automatic_pose_initializer" in nodes) != manual
                and ("pose_covariance_modifier_node" in nodes) == fusion
                and consumers(GNSS) == expected and not sources(GNSS)
                and sources(NDT) == (["ndt_scan_matcher"] if fusion else [])
                and sources(EKF_INPUT) == (["pose_covariance_modifier_node"] if fusion else ["ndt_scan_matcher"])
                and "ekf_localizer" in consumers(EKF_INPUT)
                and (not fusion or "pose_covariance_modifier_node" in consumers(NDT)))

    def request_start(self, accepted):
        client = self.node.create_client(Trigger, "/autoracer/race/start")
        self.until(client.service_is_ready, "public start service")
        future = client.call_async(Trigger.Request())
        self.until(future.done, "manual request result")
        self.node.destroy_client(client)
        if future.result().success != accepted:
            raise AssertionError(future.result().message)

    def manual(self, course):
        route = course_to_trajectory(*load_course_asset(course))
        self.node.create_service(Trigger, "/autoracer/race/core_start", self.start)
        self.core = self.node.create_publisher(String, "/system/race_runtime/core_state", LATCH)
        writer = self.node.create_publisher(Trajectory, "/planning/global_trajectory", LATCH)
        writer.publish(route)
        initial = self.node.create_publisher(PoseWithCovarianceStamped, "/initialpose", 1)
        self.until(lambda: STATE in self.output and initial.get_subscription_count() == 1, "manual bridge")
        self.request_start(False)
        self.dwell(3.5)
        if self.calls or self.starts or self.output[STATE]["ready"]:
            raise AssertionError("No fresh manual pose was supplied")
        msg = self.pose(self.node.get_clock().now().to_msg(), 0.)
        msg.pose.pose = deepcopy(route.points[0].pose)
        msg.pose.pose.position.z += 8.
        initial.publish(msg)
        self.until(lambda: "/initialpose3d" in self.output, "manual pose fitted")
        if not math.isclose(self.calls[-1].pose.pose.position.z, route.points[0].pose.position.z, abs_tol=1e-5):
            raise AssertionError("manual height did not follow the selected route")
        self.request_start(False)
        if self.output[STATE]["ready"] or self.starts:
            raise AssertionError("Missing post-alignment NDT observation must block the public start")
        self.synthetic_ndt = self.node.create_publisher(PoseWithCovarianceStamped, EKF_INPUT, 1)
        self.until(lambda: self.output[STATE]["ready"], "fresh post-initialization observation")
        self.request_start(True)
        self.request_start(False)
        if self.starts != 1:
            raise AssertionError("manual bridge forwarded more than one request")

    def automatic(self):
        self.gnss = self.node.create_publisher(PoseWithCovarianceStamped, GNSS, 1)
        self.until(lambda: "/initialpose3d" in self.output, "GNSS initialization", 14)
        if not self.calls or self.calls[-1].pose.pose.position.x != 2.25:
            raise AssertionError("initialization did not use synthetic GNSS")
        self.dwell(.25)
        if self.samples:
            raise AssertionError("GNSS bypassed the initial NDT observation")
        self.synthetic_ndt = self.node.create_publisher(
            PoseWithCovarianceStamped, NDT if self.mode == FUSION else EKF_INPUT, 1)
        self.until(lambda: any(x == 2. for x, _ in self.samples), "NDT reaches EKF input")
        self.dwell(.65)
        if self.mode == FUSION:
            self.until(lambda: (2.25, 1.) in self.samples, "position-only GNSS reaches EKF input", 3.)
            self.expired = True
            self.samples.clear()
            self.dwell(.5)
            if not any(x == 2. for x, _ in self.samples) or any(x == 2.5 for x, _ in self.samples):
                raise AssertionError(f"Expired GNSS affected fusion: {self.samples}")
        elif any(x != 2. for x, _ in self.samples):
            raise AssertionError("GNSS entered the init-only EKF input")

    def run(self, course):
        self.until(self.graph, "installed localization graph")
        if self.mode == MANUAL:
            self.manual(course)
        else:
            self.automatic()
        self.until(lambda: API in self.output and self.output[API].state == LocalizationInitializationState.INITIALIZED,
                   "initialized API state")
        print(f"{self.mode} graph and synthetic pose inputs passed", flush=True)


def profiles(mode, folder):
    """Check all nine selections against real map and indoor asset contracts."""
    route = INDOOR if mode == MANUAL else CAMPUS
    for avoidance in ("off", "shadow", "enabled"):
        request = dict(vehicle="rc", map=route, localization=mode, avoidance=avoidance)
        if avoidance == "off" or mode == MANUAL:
            packet = materialize(request, folder / avoidance)
            if packet["actual"]["localization"] != mode or packet["actual"]["avoidance"] != avoidance:
                raise AssertionError(f"Unexpected fallback for {request}")
            continue
        for name, expected in ((CAMPUS, "indoor_perception.json"), (INDOOR, "地图不支持所选定位模式")):
            try:
                materialize(dict(request, map=name), folder / f"{avoidance}_{name}")
            except Invalid as exc:
                if expected not in str(exc):
                    raise
            else:
                raise AssertionError(f"Unexpected compatibility for {name} {mode} {avoidance}")
        print(f"{mode}/{avoidance} rejected: campus lacks indoor calibration, indoor map lacks GNSS", flush=True)
    return folder / "off"


def verify(mode):
    rclpy.init()
    fixture = Localization(mode)
    try:
        with tempfile.TemporaryDirectory() as folder:
            profile = profiles(mode, Path(folder))
            with process_group(mode, [sys.executable, "-B", "-m", "tests.verify_localization", mode]):
                fixture.run(profile / "course")
    finally:
        fixture.node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    if len(sys.argv) == 2 and sys.argv[1] in MODES:
        sys.exit(launch_nodes(sys.argv[1]))
    for mode in MODES:
        verify(mode)
