"""Exercise the installed, software-only RC chain in verify_isolation.sh."""

from contextlib import contextmanager
from copy import deepcopy
from dataclasses import replace
import json
import math
import os
from pathlib import Path
import runpy
import signal
import subprocess
import sys
import tempfile
import time

ROOT = Path(__file__).resolve().parents[1]
RUNTIME = ROOT / "src/platform/rc/autoracer_rc_bringup/config/rc/race_runtime.param.yaml"
PLAN = "/planning/trajectory"
RAW = "/control/trajectory_follower/control_cmd"
FINAL = "/control/command/control_cmd"
NDT = "/localization/pose_estimator/ndt_scan_matcher/pose_with_covariance"
STATE = "/system/race_runtime/state"
ODOM = "/localization/kinematic_state"
GEAR = "/vehicle/status/gear_status"
STATUS = "/planning/avoidance/status"
ROUTE_STATE = "/planning/route_state"
SHADOW = "/planning/avoidance/trajectory"
REFERENCE = "/planning/avoidance/reference"
GRIDS = ("/perception/road/local_grid", "/perception/road/obstacle_grid")
EPSILON = 1e-5


def require_isolation():
    mounts = {line.split()[4]: line.split(" - ")[1].split()[0]
              for line in Path("/proc/self/mountinfo").read_text().splitlines()}
    if not (Path("/proc/1/comm").read_text().strip() == "bwrap"
            and os.statvfs(ROOT).f_flag & os.ST_RDONLY
            and all(mounts.get(path) == "tmpfs" for path in ("/dev", "/home", "/run", "/tmp"))
            and {line.split(":")[0].strip() for line in Path("/proc/net/dev").read_text().splitlines()[2:]} == {"lo"}
            and {p.name for p in Path("/dev").iterdir()} <= set(
                "core fd full null ptmx pts random shm stderr stdin stdout tty urandom zero".split())
            and os.getenv("ROS_LOCALHOST_ONLY") == "1" and os.getenv("ROS_DOMAIN_ID") == "101"):
        raise SystemExit("Only available inside tests/verify_isolation.sh --rc")


require_isolation()
os.environ.update(OPENBLAS_NUM_THREADS="1", OMP_NUM_THREADS="2")

import numpy as np
import rclpy
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchContext, LaunchDescription, LaunchService
from launch.actions import IncludeLaunchDescription, SetLaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import SetRemap
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile
from autoware_adapi_v1_msgs.msg import LocalizationInitializationState
from autoware_control_msgs.msg import Control
from autoware_planning_msgs.msg import RouteState, Trajectory, TrajectoryPoint
from autoware_vehicle_msgs.msg import ControlModeReport, GearReport, SteeringReport, VelocityReport
from autoware_vehicle_msgs.srv import ControlModeCommand
from geometry_msgs.msg import AccelWithCovarianceStamped, PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from std_msgs.msg import String
from std_srvs.srv import Trigger

from autoracer.rc import materialize
from autoracer_planning.fixed_course_publisher import course_to_trajectory, load_course_asset
from autoracer_planning.local_trajectory_planner import LocalTrajectoryPlanner
from autoracer_rc_adapter.avoidance import Grid, Limits, Obstacle, Planner

LATCH = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


def launch_safety(localization, args):
    # Reuse the RC top-level topic mapping, without loading sensing or vehicle bringup.
    rc = Path(get_package_share_directory("autoracer_rc_bringup")) / "launch/race.launch.py"
    safety = Path(get_package_share_directory("autoracer_safety")) / "launch/race_safety.launch.py"
    actions = runpy.run_path(str(rc))["generate_launch_description"]().entities
    service = LaunchService(argv=[])
    service.include_launch_description(LaunchDescription([
        SetLaunchConfiguration("localization_mode", localization),
        *(action for action in actions if isinstance(action, SetRemap)),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(safety)),
                                 launch_arguments=[item.split(":=", 1) for item in args]),
    ]))
    return service.run()


@contextmanager
def launch(profile, role, localization="ndt_gnss_fusion"):
    args = {
        "safety": [f"runtime_param_file:={RUNTIME}", f"gate_param_file:={profile}/vehicle_cmd_gate.param.yaml"],
        "control": [f"race_param_file:={profile}/controller.param.yaml"],
    }[role]
    args = ["use_sim_time:=false", f"vehicle_info_param_file:={profile}/vehicle_info.param.yaml", *args]
    if role == "safety" and localization != "ndt_gnss_fusion":
        cmd = [sys.executable, "-B", "-m", "tests.verify_chain", "--safety", localization, *args]
    else:
        cmd = ["ros2", "launch", f"autoracer_{role}", f"race_{role}.launch.py", *args]
    with process_group(role, cmd):
        yield


@contextmanager
def process_group(role, cmd):
    with tempfile.TemporaryFile() as log:
        process = subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        try:
            yield
            if process.poll() is not None:
                raise RuntimeError(f"{role} launch exited early")
        except BaseException:
            log.seek(0)
            print(log.read().decode(errors="replace")[-1800:])
            raise
        finally:
            for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGKILL):
                try:
                    os.killpg(process.pid, sig)
                except ProcessLookupError:
                    break
                try:
                    process.wait(timeout=4)
                except subprocess.TimeoutExpired:
                    continue


def make_course(directory):
    trajectory = Trajectory()
    trajectory.header.frame_id = "map"
    with (directory / "course.csv").open("w") as stream:
        stream.write("x,y,z,yaw,left_offset,right_offset\n")
        for index in range(101):
            point = TrajectoryPoint()
            point.pose.position.x = index * .2
            point.pose.orientation.w = 1.
            point.longitudinal_velocity_mps = .35 if index < 100 else 0.
            trajectory.points.append(point)
            stream.write(f"{point.pose.position.x},0,0,0,2,2\n")
    return trajectory


class Fixture:
    def __init__(self, trajectory, localization):
        self.node = rclpy.create_node("chain_fixture")
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.node)
        self.last = {}
        self.writers = {}
        self.frozen = set()
        for topic, message in [(PLAN, Trajectory), (RAW, Control), (FINAL, Control), (STATE, String),
                               (ROUTE_STATE, RouteState),
                               (STATUS, String), (REFERENCE, Trajectory), (SHADOW, Trajectory)]:
            self.node.create_subscription(message, topic, lambda msg, key=topic: self.capture(key, msg), 1)
        pose = Odometry(child_frame_id="base_link")
        pose.header.frame_id = "map"
        pose.pose.pose = deepcopy(trajectory.points[0].pose)
        ndt = PoseWithCovarianceStamped(pose=pose.pose)
        ndt.header.frame_id = "map"
        self.add(ODOM, pose)
        self.localization = localization
        self.ndt_topic = (NDT if localization == "ndt_gnss_fusion"
                          else "/localization/pose_estimator/pose_with_covariance")
        self.add(self.ndt_topic, ndt)
        self.add("/localization/acceleration", AccelWithCovarianceStamped())
        self.add("/vehicle/status/steering_status", SteeringReport())
        self.add("/vehicle/status/velocity_status", VelocityReport())
        self.add(GEAR, GearReport(report=GearReport.DRIVE))
        self.mode = ControlModeReport(mode=ControlModeReport.MANUAL)
        self.add("/vehicle/status/control_mode", self.mode)
        self.node.create_service(ControlModeCommand, "/control/control_mode_request", self.request_mode)
        self.add("/api/localization/initialization_state",
                 LocalizationInitializationState(state=LocalizationInitializationState.INITIALIZED), LATCH)
        trajectory.header.stamp = self.node.get_clock().now().to_msg()
        self.route = trajectory
        self.route_writer = self.node.create_publisher(Trajectory, "/planning/global_trajectory", LATCH)
        self.route_writer.publish(trajectory)
        self.node.create_timer(.03, self.publish)

    def request_mode(self, request, response):
        self.mode.mode = (ControlModeReport.AUTONOMOUS if request.mode == ControlModeCommand.Request.AUTONOMOUS
                          else ControlModeReport.MANUAL)
        response.success = True
        return response

    def trigger(self, action):
        client = self.node.create_client(Trigger, f"/autoracer/race/{action}")
        self.until(f"{action} service", client.service_is_ready)
        result = client.call_async(Trigger.Request())
        self.until(action, result.done)
        self.node.destroy_client(client)
        if not result.result().success:
            raise AssertionError(result.result().message)

    def capture(self, key, msg):
        self.last[key] = json.loads(msg.data) if key in (STATE, STATUS) else msg

    def add(self, topic, msg, qos=1):
        self.writers[topic] = (self.node.create_publisher(type(msg), topic, qos), msg)

    def remove(self, topic):
        self.node.destroy_publisher(self.writers.pop(topic)[0])

    def publish(self):
        now = self.node.get_clock().now().to_msg()
        for topic, (writer, msg) in self.writers.items():
            if topic not in self.frozen:
                getattr(msg, "header", msg).stamp = now
                if isinstance(msg, Control):
                    msg.lateral.stamp = msg.longitudinal.stamp = now
            writer.publish(msg)

    def until(self, description, condition, timeout=5):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            self.executor.spin_once(timeout_sec=.01)
            if condition():
                return
        raise AssertionError(f"{description}: {self.last.get(STATE)}, {self.last.get(STATUS)}, topics={list(self.last)}")

    def ready(self):
        state = self.last.get(STATE, {})
        return (state.get("ready") and state["raw_control_fresh"] and state["final_control_fresh"]
                and all(key in self.last for key in (PLAN, RAW, FINAL)))

    def check_graph(self, topic, source, *consumers):
        def matches():
            publishers = [p.node_name for p in self.node.get_publishers_info_by_topic(topic)]
            subscribers = {p.node_name for p in self.node.get_subscriptions_info_by_topic(topic)}
            return publishers == [source] and set(consumers) <= subscribers
        self.until(f"{topic} source={source}, subscribers={consumers}", matches)

    def start(self):
        self.until("ready", self.ready)
        self.trigger("start")
        self.until("active", lambda: self.last[STATE]["state"] == "ACTIVE" and self.last[STATE]["control_enabled"])
        self.until("positive gated velocity", lambda: self.last[STATE]["state"] == "ACTIVE"
                   and 0. < self.last[RAW].longitudinal.velocity <= .5 + EPSILON
                   and 0. < self.last[FINAL].longitudinal.velocity <= .5 + EPSILON)

    def fault(self, reason):
        self.until(reason, lambda: self.last[STATE]["state"] == "FAULT", 2)
        state = self.last[STATE]
        if state["reason"] != reason or state["ready"] or state["control_enabled"]:
            raise AssertionError(f"Expected {reason} with control disabled, got {state}")
        if FINAL in self.writers:
            # A fixture stop on the shared topic cannot stand in for a gate stop.
            self.remove(FINAL)
            self.check_graph(FINAL, "vehicle_cmd_gate", "race_runtime_manager")
        after_fault = self.node.get_clock().now().nanoseconds
        self.until("manual and disengaged", lambda: not self.last[STATE]["engaged"]
                   and self.last[STATE]["control_mode"] == ControlModeReport.MANUAL)
        self.until("gate stopped", lambda: rclpy.time.Time.from_msg(self.last[FINAL].stamp).nanoseconds > after_fault
                   and abs(self.last[FINAL].longitudinal.velocity) <= EPSILON
                   and self.last[FINAL].longitudinal.acceleration <= 0.)

    def reset(self):
        self.trigger("reset")
        self.until("reset", self.ready)

    def duplicates(self):
        for topic, role in ((PLAN, "TRAJECTORY"), (RAW, "RAW_CONTROL"), (FINAL, "FINAL_CONTROL")):
            self.add(topic, deepcopy(self.last[topic]))
            self.until(f"{topic} conflict", lambda: self.node.count_publishers(topic) == 2
                       and not self.last[STATE]["ready"] and not self.last[STATE]["control_enabled"])
            self.remove(topic)
            self.until("single source restored", self.ready)
            self.start()
            # The conflicting writer sends a valid message, so staleness cannot explain the fault.
            self.add(topic, deepcopy(self.last[PLAN]) if topic == PLAN else Control())
            self.fault(f"MULTIPLE_{role}_PUBLISHERS")
            if topic != FINAL:
                self.remove(topic)
            self.reset()

    def sample(self):
        self.last.pop(PLAN, None)
        self.last.pop(RAW, None)
        self.until("new plan and control", self.ready)
        plan = self.last[PLAN]
        raw = self.last[RAW]
        if len(plan.points) != 101 or not any(p.longitudinal_velocity_mps > .2 for p in plan.points):
            raise AssertionError("Expected 101 points with nonzero reference speed")
        return [raw.longitudinal.velocity, raw.lateral.steering_tire_angle,
                *(v for p in plan.points for v in (p.pose.position.x, p.pose.position.y,
                                                  p.longitudinal_velocity_mps))]

    def remove_planner(self, planner):
        self.executor.remove_node(planner)
        planner.destroy_node()
        self.until("planner unloaded", lambda: self.node.count_publishers(PLAN) == 0)

    def stopping(self):
        self.start()
        self.trigger("stop")
        self.until("stopping", lambda: self.last[STATE]["state"] == "STOPPING")
        self.frozen.add(GEAR)
        self.fault("GEAR_STALE")
        self.frozen.remove(GEAR)
        self.reset()
        self.start()
        self.trigger("stop")
        self.until("stopping", lambda: self.last[STATE]["state"] == "STOPPING")
        self.writers[GEAR][1].report = GearReport.PARK
        self.until("confirmed stop", lambda: self.last[STATE]["state"] == "FINISHED"
                   and not self.last[STATE]["control_enabled"])
        self.writers[GEAR][1].report = GearReport.DRIVE
        self.reset()

    def invalid_routes(self):
        def replace_route(message, expected):
            self.last.pop(ROUTE_STATE, None)
            message.header.stamp = self.node.get_clock().now().to_msg()
            self.route_writer.publish(message)
            self.until(f"route state {expected}", lambda: ROUTE_STATE in self.last
                       and self.last[ROUTE_STATE].state == expected)

        for defect in ("duplicate", "non-finite", "wrong geometry"):
            route = deepcopy(self.route)
            if defect == "duplicate":
                route.points[1] = deepcopy(route.points[0])
            elif defect == "non-finite":
                route.points[1].pose.position.x = math.nan
            else:
                route.points[1].pose.position.y += .1
            replace_route(route, RouteState.ABORTED)
            self.until(f"reject {defect}", lambda: not self.last[STATE]["ready"])
            replace_route(self.route, RouteState.SET)
            self.until("dense route restored", self.ready)

    def run(self, profile):
        planner = LocalTrajectoryPlanner()
        self.executor.add_node(planner)
        with launch(profile, "safety", self.localization):
            with launch(profile, "control"):
                self.until("planning + control + gate", self.ready, 15)
                self.check_graph(PLAN, "local_trajectory_planner", "controller", "race_runtime_manager")
                self.check_graph(RAW, "controller", "vehicle_cmd_gate", "race_runtime_manager")
                self.check_graph(FINAL, "vehicle_cmd_gate", "race_runtime_manager")
                baseline = self.sample()
                self.duplicates()
                self.stopping()
                self.start()
                self.frozen.add(self.ndt_topic)
                self.fault("NDT_POSE_STALE")
                self.frozen.remove(self.ndt_topic)
                self.reset()
                self.remove_planner(planner)
                self.add(PLAN, deepcopy(self.last[PLAN]))
                self.check_graph(PLAN, "chain_fixture", "controller", "race_runtime_manager")
                self.start()
                self.frozen.add(PLAN)
                self.fault("TRAJECTORY_STALE")
                self.remove(PLAN)
                self.executor.add_node(LocalTrajectoryPlanner())
                self.reset()
            self.until("controller unloaded", lambda: self.node.count_publishers(RAW) == 0
                       and not self.last[STATE]["raw_control_fresh"])
            replacement = Control()
            replacement.longitudinal.velocity = self.last[PLAN].points[0].longitudinal_velocity_mps
            self.add(RAW, replacement)
            self.check_graph(RAW, "chain_fixture", "vehicle_cmd_gate", "race_runtime_manager")
            self.start()
            self.trigger("stop")
            self.writers[GEAR][1].report = GearReport.PARK
            self.until("replacement stop", lambda: self.last[STATE]["state"] == "FINISHED")
            self.writers[GEAR][1].report = GearReport.DRIVE
            self.reset()
            self.remove(RAW)
            with launch(profile, "control"):
                self.check_graph(PLAN, "local_trajectory_planner", "controller", "race_runtime_manager")
                self.check_graph(RAW, "controller", "vehicle_cmd_gate", "race_runtime_manager")
                restored = self.sample()
                if not all(math.isclose(x, y, abs_tol=EPSILON, rel_tol=0.) for x, y in zip(baseline, restored)):
                    raise AssertionError(f"Plan or control changed after restore, {baseline[:2]} -> {restored[:2]}")
                print(f"RC Core chain: duplicate sources, stale NDT/trajectory/gear, stop and replacements passed (abs {EPSILON})")

    def fixed_route(self, profile):
        with launch(profile, "safety", self.localization), launch(profile, "control"):
            self.until("fixed-route chain", self.ready, 15)
            self.check_graph(self.ndt_topic, "chain_fixture", "race_runtime_manager")
            self.check_graph(PLAN, "local_trajectory_planner", "controller", "race_runtime_manager")
            self.check_graph(RAW, "controller", "vehicle_cmd_gate", "race_runtime_manager")
            self.check_graph(FINAL, "vehicle_cmd_gate", "race_runtime_manager")
            if ("rc_obstacle_avoidance" in self.node.get_node_names()
                    or any(self.node.count_publishers(topic) for topic in (REFERENCE, SHADOW, STATUS))):
                raise AssertionError("Unexpected avoidance component with avoidance off")
            first, planned = self.route.points[0].pose.position, self.last[PLAN].points[0].pose.position
            if math.hypot(first.x-planned.x, first.y-planned.y) > EPSILON:
                raise AssertionError("Planned path does not start on selected course")
            self.start()
            self.frozen.add(self.ndt_topic)
            self.fault("NDT_POSE_STALE")
            print(f"RC {self.localization}/off: {len(self.route.points)} fixed route points, gated output and stale NDT rejection passed")

    def avoidance(self, profile, mode, route):
        from autoracer_rc_adapter.indoor_contract import IndoorAssets, local_origin, LOCAL_SHAPE, CELL_SIZE_M
        assets = IndoorAssets(ROOT / "maps" / route, profile / "course")
        start = self.route.points[0].pose.position
        origin = local_origin(assets.origin, np.array([start.x, start.y]))
        corridor, static = assets.tile(origin)
        # A synthetic observation of free floor only inside the published corridor.
        # Match the actual sensor window. A larger test map hides failures to depart.
        cells = np.full(LOCAL_SHAPE, -1, dtype=np.int8)
        cells[corridor] = 0
        cells[static] = 100
        grid = OccupancyGrid()
        grid.header.frame_id = "map"
        grid.info.resolution = CELL_SIZE_M
        grid.info.height, grid.info.width = cells.shape
        grid.info.origin.position.x, grid.info.origin.position.y = map(float, origin)
        grid.info.origin.orientation.w = 1.
        objects = deepcopy(grid)

        def observe(rect=None):
            frame = cells.copy()
            if rect:
                x, y = np.floor((np.array([4., 0.]) - origin) / CELL_SIZE_M).astype(int)
                frame[y + rect[0]:y + rect[1], x:x + rect[2]] = 100
            grid.data = frame.ravel().tolist()
            frame[static] = -1
            objects.data = frame.ravel().tolist()

        def candidate(state, check):
            points = self.last[PLAN].points
            return (self.last[STATUS]["state"] == state and self.last[STATUS]["reason"] == "VERIFIED"
                    and len(points) >= 4 and points[-1].longitudinal_velocity_mps == 0.
                    and all(0. <= p.longitudinal_velocity_mps <= .5 + EPSILON for p in points)
                    and check(points))

        observe()
        self.add(GRIDS[0], grid)
        self.add(GRIDS[1], objects)
        with launch(profile, "safety", self.localization), launch(profile, "control"):
            self.until(f"{mode} chain", self.ready, 15)
            self.check_graph(self.ndt_topic, "chain_fixture", "race_runtime_manager")
            self.until(f"{mode} candidate", lambda: self.last.get(STATUS, {}).get("points", 0) > 1)
            if mode == "enabled":
                self.check_graph(REFERENCE, "local_trajectory_planner", "rc_obstacle_avoidance")
                self.check_graph(PLAN, "rc_obstacle_avoidance", "controller", "race_runtime_manager")
                # Keep the feedback pose stationary and the gate disengaged throughout.
                # The v2_1 start is a narrow corridor. A side box can be bypassed,
                # a central box or a wall must end the path before the obstacle.
                def clear():
                    return candidate("FOLLOW", lambda p: 0. < p[0].longitudinal_velocity_mps <= .3 + EPSILON)

                self.until("verified indoor departure", clear)
                for name, rectangle in (("side", (1, 5, 5)), ("center", (-6, 0, 6)), ("wall", (-24, 14, 6))):
                    observe(rectangle)
                    if name == "side":
                        self.until(name, lambda: candidate("BYPASS", lambda p: p[0].longitudinal_velocity_mps == 0. and any(
                            3.9 <= pt.pose.position.x <= 4.2 and pt.pose.position.y < -.35 for pt in p)))
                    else:
                        self.until(name, lambda: candidate("STOP", lambda p:
                            p[0].longitudinal_velocity_mps == 0. and max(pt.pose.position.x for pt in p) < 3.25))
                    if self.last[STATE]["control_enabled"]:
                        raise AssertionError("Control enabled before start request")
                    observe()
                    self.until(name + " removed", clear)
                print("RC indoor v2_1: departure, bypass, two stops and clear recovery passed")
            else:
                self.check_graph(PLAN, "local_trajectory_planner", "controller", "race_runtime_manager",
                                 "rc_obstacle_avoidance")
                self.check_graph(SHADOW, "rc_obstacle_avoidance")
            self.start()
            if mode == "enabled":
                # Hold position fixed. Inject a speed reading, then report rest
                # only after the actual controller and gate request a stop.
                def active():
                    state = self.last[STATE]
                    if (not state["control_enabled"] or state["state"] != "ACTIVE"
                            or not self.last[PLAN].points or not self.last[STATUS]["points"]):
                        raise AssertionError(f"Lost trajectory or engagement: {state}, {self.last[STATUS]}")
                    return state["raw_control_fresh"] and state["final_control_fresh"]

                def stopped():
                    return all(abs(self.last[key].longitudinal.velocity) <= EPSILON for key in (RAW, FINAL))

                def feedback(speed):
                    self.writers[ODOM][1].twist.twist.linear.x = speed
                    self.writers["/vehicle/status/velocity_status"][1].longitudinal_velocity = speed

                feedback(.3)
                # Let the previous stationary tracks expire before inserting a new one.
                since = time.monotonic()
                self.until("moving on clear road", lambda: active() and time.monotonic()-since > .65
                           and self.last[STATUS]["state"] == "FOLLOW" and self.last[FINAL].longitudinal.velocity > 0.)
                observe((1, 5, 5))
                self.until("new track braking", lambda: active()
                           and self.last[STATUS]["reason"] == "VERIFIED_BRAKING_FALLBACK")
                self.until("braking command", lambda: active() and stopped())
                feedback(0.)
                self.until("stationary bypass", lambda: active() and stopped()
                           and candidate("BYPASS", lambda p: p[0].longitudinal_velocity_mps == 0.))
                since = time.monotonic()

                def holds():
                    if not stopped():
                        raise AssertionError("Departed with obstacle present and stationary feedback")
                    return active() and time.monotonic()-since >= .4

                self.until("remain stopped", holds)
                observe()
                self.until("obstacle cleared", lambda: active() and clear()
                           and 0. < self.last[FINAL].longitudinal.velocity <= .5 + EPSILON)
                print("RC indoor v2_1: active braking, stationary hold and clear recovery passed")
            self.frozen.update(GRIDS)
            self.until(f"{mode} grid timeout", lambda: self.last[STATUS]["reason"] == "STALE_FUSED"
                       and self.last[STATUS]["points"] == 0)
            if mode == "enabled":
                self.until("no fallback after timeout", lambda: not self.last[PLAN].points)
                self.fault("TRAJECTORY_INVALID")
            else:
                self.until("shadow timeout", lambda: not self.last[SHADOW].points)
                if not self.last[PLAN].points or not self.last[STATE]["control_enabled"]:
                    raise AssertionError("Shadow timeout changed active chain")
                self.trigger("stop")
                self.writers[GEAR][1].report = GearReport.PARK
                self.until("finish shadow", lambda: self.last[STATE]["state"] == "FINISHED")
                self.reset()
                self.invalid_routes()
            print(f"RC avoidance: {mode} source and paired grid timeout passed")

    def close(self):
        for node in self.executor.get_nodes():
            node.destroy_node()
        self.executor.shutdown()


def spacing(course):
    path = Path(get_package_share_directory("autoracer_rc_bringup")) / "launch/race.launch.py"
    context = LaunchContext()
    context.launch_configurations["course_path"] = str(course)
    actions = runpy.run_path(str(path))["_fixed_course_spacing"](context)
    for action in actions:
        action.execute(context)
    return dict(context.launch_configurations["global_params"])["min_point_distance_m"]


def check_departure():
    limits = Limits(speed=.5, accel=2., decel=1., lateral=1., latency=.2, stopping_margin=.3,
                    departure_speed=.3, budget=1.)
    grid = Grid(np.zeros((120, 240), dtype=np.int8), .1, (-2., -6.), 1.)
    ref = np.array([(x, 0., .5) for x in np.arange(0., 19., .1)])

    def solve(route=ref, config=limits, occupancy=grid, objects=(), now=1.):
        return Planner(config).plan(occupancy, route, (0., 0., 0.), 0., 0., now, objects)

    started = solve()
    baseline = solve(config=replace(limits, departure_speed=0.))
    if (started.state != "FOLLOW" or started.speed[0] != limits.departure_speed
            or baseline.speed[0] != 0. or not np.array_equal(started.speed[1:], baseline.speed[1:])
            or not np.array_equal(started.xy, baseline.xy) or started.speed[-1] != 0.):
        raise AssertionError("Only the stationary start reference may change")
    ds = np.linalg.norm(np.diff(started.xy, axis=0), axis=1)
    np.testing.assert_allclose(np.diff(started.times), 2*ds/(started.speed[:-1]+started.speed[1:]))
    np.testing.assert_allclose(started.acceleration[:-1], np.diff(started.speed**2)/(2*ds), atol=1e-9)
    if max(started.acceleration) > limits.accel or min(started.acceleration) < -limits.decel - 1e-8:
        raise AssertionError("Departure acceleration is outside the envelope")

    blocked = grid.cells.copy()
    blocked[:, 32:40] = 100
    cases = {"no departure profile": baseline, "blocked": solve(occupancy=replace(grid, cells=blocked)),
             "stale": solve(now=1.3), "deadline": solve(config=replace(limits, budget=1e-9)),
             "tracked obstacle": solve(objects=(Obstacle((0., 5.), (0., 0.), .1),))}
    for label, index, value in (("stop", 0, 0.), ("zero ahead", 6, 0.), ("braking", 5, .2),
                                ("invalid", 1, np.nan)):
        route = ref.copy()
        route[index, 2] = value
        cases[label] = solve(route)
    for label, result in cases.items():
        if result.speed.size and result.speed[0] != 0.:
            raise AssertionError(f"Unexpected departure for {label}: {result}")


def verify_recorder():
    """Exercise both writers and read back a real SQLite bag before any driving graph."""
    from autoracer import lifecycle, mission, rc, rc_runtime
    from autoracer.common import require
    from scripts import autoracer_rc_run_recording as recording

    plan = mission.resolve(mission.named("rc-indoor-v2-1"))
    request = plan["request"]
    with tempfile.TemporaryDirectory() as scratch, rc.field_lease("rc") as lease:
        root = Path(scratch)
        episode = recording.create_episode(ROOT, root / "data")
        io = rc_runtime.RuntimeIO(plan, episode, lease)
        rc.materialize_mission(plan, io.output)
        recording.configure(episode, ROOT, request["map"], request["localization"],
                            io.output / "resolved_profile.json", request["avoidance"])
        io.env = os.environ.copy()
        rclpy.init()
        try:
            node = rclpy.create_node("verify_recording")
            publisher = node.create_publisher(Odometry, ODOM, 10)
            io.start_recorder()
            try:
                deadline = time.monotonic() + 20
                while time.monotonic() < deadline:
                    require(io.recording() == 2, "recording failed or incorrectly ready with only odometry")
                    msg = Odometry()
                    msg.header.stamp = node.get_clock().now().to_msg()
                    publisher.publish(msg)
                    rclpy.spin_once(node, timeout_sec=.1)
                    status = episode / "manifests/recording_status.json"
                    if status.is_file() and ODOM in recording.read_json(status)["topics"]:
                        break
                else:
                    raise AssertionError("no committed odometry in the supervised recording")
                io.event("q_cancel")
            finally:
                io.reap("recorder")
            require(io.finish("cancelled_before_start", ""), "forced or incomplete recorder cleanup")
        finally:
            rclpy.shutdown()
        report = lifecycle.session(root, episode.name, plan)
        require(report["recording"] == "COMPLETE" and report["status"] == "cancelled"
                and report["owners"] == {"recorder": "clean"} and "ready" not in report["events"],
                "cancelled recording did not seal cleanly")
        require(not (io.directory / "recorder-helper.log").samefile(io.directory / "recorder.log"),
                "recorder and helper must have separate logs")
        bag = recording.BagProgress()
        bag.update(episode / "raw/rosbag2")
        count = bag.topics[ODOM]["count"]
        require(count > 0, "missing simulated odometry after sealing")
        print(f"RC recorder: {count} synthetic odometry messages, separate logs, clean cancellation", flush=True)


def verify(mode, localization, synthetic=False):
    with tempfile.TemporaryDirectory() as scratch:
        directory = Path(scratch)
        profile = directory / "profile"
        route = ("rc_campus_long_route_v1" if localization != "ndt_only"
                 else "rc_indoor01_run02_lio_loop_v2" if mode == "shadow"
                 else "rc_indoor01_run02_lio_loop_v2_1")
        packet = materialize(dict(vehicle="rc", map=route, localization=localization, avoidance=mode), profile)
        course = profile / "course"
        if mode != "shadow" and spacing(course) != .05:
            raise AssertionError(f"Unexpected spacing change for {route}")
        trajectory = make_course(directory) if synthetic else course_to_trajectory(*load_course_asset(course))
        args = ["--ros-args", "--params-file", str(profile / "vehicle_info.param.yaml"),
                "-p", f"local_trajectory_planner:course_path:={directory if synthetic else course}",
                "-p", f"local_trajectory_planner:min_point_distance_m:={spacing(course)}",
                "-p", "local_trajectory_planner:publish_markers:=false"]
        for item in packet["arguments"]:
            if item.split(":=")[0] in {"max_speed_mps", "max_accel_mps2", "max_decel_mps2",
                                       "command_latency_sec", "max_lateral_accel_mps2", "obstacle_stop_reserve_m",
                                       "steering_rate_radps", "avoidance_mode", "departure_speed_mps", "stopping_margin_m"}:
                args += ["-p", item]
        if mode != "off":
            args += ["-p", "rc_obstacle_avoidance:perception_input:=indoor_fused",
                     "-p", f"rc_obstacle_avoidance:course_path:={course}"]
        if mode == "enabled":
            args += ["-r", f"local_trajectory_planner:{PLAN}:={REFERENCE}"]
        rclpy.init(args=args)
        try:
            fixture = Fixture(trajectory, localization)
            try:
                if synthetic:
                    fixture.run(profile)
                else:
                    planner = Path(get_package_prefix("autoracer_planning")) / "lib/autoracer_planning/local_trajectory_planner"
                    with process_group("planner", [planner, *args]):
                        if mode == "off":
                            fixture.fixed_route(profile)
                        else:
                            avoidance = (Path(get_package_prefix("autoracer_rc_adapter"))
                                         / "lib/autoracer_rc_adapter/rc_obstacle_avoidance")
                            with process_group("avoidance", [avoidance, *args]):
                                fixture.avoidance(profile, mode, route)
            finally:
                fixture.close()
        finally:
            rclpy.shutdown()


if __name__ == "__main__":
    if sys.argv[1:2] == ["--safety"]:
        sys.exit(launch_safety(sys.argv[2], sys.argv[3:]))
    verify_recorder()
    check_departure()
    verify("off", "ndt_gnss_fusion", synthetic=True)
    for localization in ("ndt_only", "ndt_gnss_init", "ndt_gnss_fusion"):
        verify("off", localization)
    for mode in ("shadow", "enabled"):
        verify(mode, "ndt_only")
