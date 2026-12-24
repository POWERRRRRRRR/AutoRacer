"""Exercise the installed, software-only RC chain in verify_isolation.sh."""

from contextlib import contextmanager
from copy import deepcopy
from dataclasses import replace
import json
import math
import os
from pathlib import Path
import runpy
import sys
import tempfile
import time

from tests.ros_isolation import ROOT, process_group, require_isolation
RUNTIME = ROOT / "src/platform/rc/autoracer_rc_bringup/config/rc/race_runtime.param.yaml"
PLAN = "/planning/trajectory"
RAW = "/control/trajectory_follower/control_cmd"
FINAL = "/control/command/control_cmd"
NDT = "/localization/pose_estimator/ndt_scan_matcher/pose_with_covariance"
STATE = "/system/race_runtime/state"
ODOM = "/localization/kinematic_state"
GEAR = "/vehicle/status/gear_status"
GEAR_CMD = "/control/command/gear_cmd"
STATUS = "/planning/avoidance/status"
TRIAL_TIMING = "/test/avoidance_timing"
ROUTE_STATE = "/planning/route_state"
SHADOW = "/planning/avoidance/trajectory"
REFERENCE = "/planning/avoidance/reference"
GRIDS = ("/perception/road/local_grid", "/perception/road/obstacle_grid")
INDOOR_BOXES = {"side": (1, 5, 5), "center": (-6, 0, 6), "wall": (-24, 14, 6)}
EPSILON = 1e-5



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
from autoware_vehicle_msgs.msg import ControlModeReport, GearCommand, GearReport, SteeringReport, VelocityReport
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
        self.publish_timer = self.node.create_timer(.03, self.publish)

    def follow_gear(self):
        """Emulate RC logical direction feedback from the final gate output."""
        reports = {GearCommand.DRIVE: GearReport.DRIVE, GearCommand.PARK: GearReport.PARK,
                   GearCommand.NEUTRAL: GearReport.NEUTRAL, GearCommand.REVERSE: GearReport.REVERSE}
        status = self.writers[GEAR][1]
        status.report = GearReport.PARK

        def receive(msg):
            if msg.command in reports:
                self.last[GEAR_CMD] = msg
                status.report = reports[msg.command]

        return self.node.create_subscription(GearCommand, GEAR_CMD, receive, 1)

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
                for name, rectangle in INDOOR_BOXES.items():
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
                observe(INDOOR_BOXES["side"])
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


def check_indoor_scoring():
    from simulation.indoor.client import box_mask, contacts
    from simulation.indoor.lidar import Perception, raster, scan
    from simulation.indoor.outdoor import observed_cells
    from autoracer_rc_adapter.indoor_contract import CELL_SIZE_M, LOCAL_SHAPE, local_origin

    anchor = np.array([-6.1, -16.4])
    for x in np.arange(.6, 5., .025):
        origin = local_origin(anchor, np.array([x, -.05]))
        mask = box_mask(origin, "side")
        rows, cols = np.nonzero(mask)
        assert len(cols) == 20
        np.testing.assert_allclose(origin + CELL_SIZE_M*np.array([min(cols), min(rows)]), [4., .05])
    origin = np.array([-6., -6.])
    at = np.zeros(2)
    wall = np.zeros(LOCAL_SHAPE, dtype=bool)
    box = wall.copy()
    assert not any(contacts(origin, at, 0., wall, box).values())
    box[120, 136] = True
    assert contacts(origin, at, 0., wall, box) == dict(boundary=False, obstacle=False, margin=True)
    box[120, 134] = True
    assert contacts(origin, at, 0., wall, box)["obstacle"]
    wall[134, 120] = True
    hit = contacts(origin, at, np.pi/2, wall, box)
    assert hit["boundary"] and not hit["obstacle"]

    # A face at 2.99 m returns points in cells centred at 2.975 m.
    # The old cell-centre test misses the entire visible surface.
    near = (3.24, 0., 0., .50, .20, .48, "box")
    far = (4.24, *near[1:])
    road = np.zeros((480, 480), np.float32)
    args = road, np.ones_like(road, np.uint8), origin*2, at, 0., 1
    sensor = Perception(Path(get_package_prefix("autoracer_rc_adapter")) / "lib/libindoor_geometry.so")
    xyz, transform = scan(*args, [near, far])
    _, obs, lidar = sensor.update(xyz, transform, origin, np.ones(LOCAL_SHAPE, bool), 1., (0., 0., 0.))
    plane = lidar["plane"]
    assert lidar["status"] == "OBSERVED"
    assert not np.any((obs == 100) & (raster(origin, [near]) > 0))

    def counts(groups, current=obs, floor=plane):
        return observed_cells(groups, sensor.projector, floor, transform, origin, current)

    groups = []
    for objects, front in (([near, far], 0), ([far, near], 1)):
        points, pose = scan(*args, objects, score_returns=groups)
        assert points.tobytes() == xyz.tobytes() and np.array_equal(pose, transform)
        visible = groups[front]
        assert len(visible) and not len(groups[1-front])
        assert counts(groups)[front] > 0 and counts(groups)[1-front] == 0
        assert counts([visible[:1]]) == [0]
        assert counts([visible], floor=None) == [0]
        assert counts([visible], np.roll(obs, 1, axis=1)) == [0]
    scan(*args, [near, near], score_returns=groups)
    assert counts(groups) == [0, 0]
    scan(*args, [(9., *near[1:])], score_returns=groups)
    assert not len(groups[0])
    scan(*args, score_returns=groups)
    assert groups == []


def configure_restart_test(planner):
    # The RC adapter maps sub-threshold speed commands to zero. Only the
    # isolated test holds a departure target while accelerating through it.
    planner._departure_speed_ceiling = dict.fromkeys(
        ("FOLLOW", "BYPASS"), planner.limits.departure_speed)
    # Between a wall and a box the free interval can contain only one 10 cm
    # probe. Refine near the route while retaining the full search width.
    from autoracer_rc_adapter.indoor_contract import CELL_SIZE_M
    count = round(planner.limits.width / (CELL_SIZE_M / 2))
    near = np.arange(-count, count+1) * (CELL_SIZE_M / 2)
    planner._probe_offsets = np.unique(np.round(np.r_[planner._probe_offsets, near], 6))


def configure_outdoor_test(planner, terminal=None):
    from simulation.indoor.field_course import preview_speed

    # One command cycle plus a full solver budget before replanning. Never
    # shorten the independent stop, trajectory timing or footprint checks.
    c = planner.limits
    planner._launch_speed_bound = c.departure_speed + c.accel * (.05 + c.budget)
    if terminal is not None:
        planner._preview_target = preview_speed(c)
        # Allow the rear axle to be one protected width off the route
        # plus the lateral reach of the protected body. This only selects
        # rows to search. The grid, dense sweep and stop checks still apply.
        planner._correction_band = 1.5 * (c.width + 2*c.clearance)
        planner._course_end = terminal


def check_outdoor_comparison():
    """The 4.3 m/s historical profile cannot depart on the 4.5 m horizon.

    Reproduce it before exercising the isolated candidate and its guards.
    """
    from autoracer_rc_adapter.indoor_contract import CELL_SIZE_M, PLANNING_HORIZON_M
    from autoracer_rc_adapter.indoor_planning import IndoorPlanner
    from simulation.indoor.outdoor import separation, station_and_offset

    lib = Path(get_package_prefix("autoracer_rc_adapter")) / "lib/libindoor_geometry.so"
    c = Limits(4.3, 2., 1., 1., .2, .3, departure_speed=.3, horizon=PLANNING_HORIZON_M)
    grid = Grid(np.zeros((240, 240), np.int8), CELL_SIZE_M, (-6., -6.), 1.)
    ref = np.array([(x, 0., 4.3) for x in np.arange(0., 10.01, .2)])
    ref[0, 2] = .3

    def solve(route=ref, stage="preview", speed=0., now=1.035, wall=False,
              terminal=(10., 0.), objects=(), scene=grid, lateral=0., yaw=0., steering=0.):
        p = IndoorPlanner(c, lib)
        configure_restart_test(p)
        if stage != "stock":
            configure_outdoor_test(p, np.array(terminal) if stage == "preview" else None)
        g = deepcopy(scene)
        if wall:
            g.cells[:, 142:152] = 100
        return p.plan(g, route, (0., lateral, yaw), speed, steering, now, objects)

    assert solve(stage="stock").speed[0] == 0.
    launch, preview = solve(stage="local"), solve()
    assert launch.speed[0] == preview.speed[0] == c.departure_speed
    assert 1.15 < max(preview.speed) < 1.16 < max(launch.speed) <= c.speed
    cases = [solve(wall=True), solve(now=1.3),
             solve(objects=(Obstacle((2., 1.), (0., -.25), .2),))]
    for j in (0, 5):
        stop = ref.copy()
        stop[j, 2] = 0.
        cases.append(solve(stop))
    assert all(not r.speed.size or r.speed[0] == 0. for r in cases)
    short = ref[:8].copy()
    assert solve(short, speed=.7, terminal=(1.4, 0.)).reason == "SHORT_REFERENCE"
    short[-1, 2] = 0.
    assert solve(short, speed=.7).reason == "SHORT_REFERENCE"
    end = solve(short, speed=.7, terminal=(1.4, 0.))
    assert end.state in ("FOLLOW", "STOP") and end.speed[-1] == 0. and max(end.xy[:, 0]) <= 1.4
    assert solve(short, speed=.7, terminal=(1.4, 0.), wall=True).state == "UNAVAILABLE"

    # Wangu at 75.5 m. An edge missing across several metres can become
    # unobservable beside the rear axle. Distinguish one bad cell, a narrow
    # symmetric road, and a persistent loss of the right or left shoulder.
    cruising = ref.copy()
    cruising[0, 2] = c.speed
    # In a bypass barely wider than the protected body, even a small
    # correction can exceed the available steering rate at cruising speed.
    # Approach under braking, keep moving, and release the limit on exit.
    for sign in (-1, 1):
        for edge in (-1, 100):
            band = np.zeros_like(grid.cells)
            band[:100] = band[140:] = -1
            band[100:120, 94:156] = edge
            if sign < 0:
                band = np.flipud(band).copy()
            args = dict(lateral=sign*.475, speed=1.155)
            through = solve(cruising, scene=replace(grid, cells=band), **args)
            assert through.state == 'BYPASS' and through.speed[0] == args['speed']
            assert .30 <= through.speed[4] < 1.
            open_lane = solve(cruising, **args)
            assert open_lane.speed[4] > 1.1
            # Do not accelerate while the tail is still in the opening.
            band[:, 130:] = 0
            leaving = solve(cruising, scene=replace(grid, cells=band), speed=.74,
                            lateral=sign*.475)
            assert leaving.state == "BYPASS" and .30 <= leaving.speed[2] < .8
    # Keep the range and speed fixed. A roadside object must not change
    # the reference line, a central box can be passed, and a continuous
    # barrier cannot. Check geometry independently of the planner label.
    from simulation.indoor.lidar import contacts

    for begin, end_row, expect in ((134, 138, "FOLLOW"), (118, 122, "BYPASS"), (0, 240, "STOP")):
        layer = np.zeros_like(grid.cells)
        layer[:80] = layer[160:] = -1
        layer[begin:end_row, 182:188] = 100
        result = solve(cruising, scene=replace(grid, cells=layer), speed=1.15)
        assert result.state == expect and result.speed[-1] == 0.
        assert all(not contacts(np.asarray(grid.origin), xy, yaw, layer < 0, layer == 100)["margin"]
                   for xy, yaw in zip(result.xy, result.yaw))
        if expect == "STOP":
            assert result.xy[-1, 0]+c.front+c.stopping_margin <= 3.1
        else:
            assert result.xy[-1, 0]-c.rear > 3.4
            if expect == "FOLLOW":
                assert max(abs(result.xy[:, 1])) < 1e-4
            else:
                assert abs(np.interp(3.1, result.xy[:, 0], result.xy[:, 1])) > c.width/2+c.clearance+.1

    # An immobile car must hold without a bypass until the same lane
    # actually clears. The same planner must then authorize a restart.
    waiting = IndoorPlanner(c, lib)
    configure_restart_test(waiting)
    configure_outdoor_test(waiting, np.array([10., 0.]))
    for k in range(5):
        g = replace(grid, stamp=1.+k*.05, cells=grid.cells.copy())
        if k < 4:
            g.cells[:, 154:160] = 100
        step = waiting.plan(g, ref, (0., 0., 0.), 0., 0., g.stamp+.05)
        if k < 4:
            assert step.state == "STOP" and not step.speed.any()
        else:
            assert step.state == "FOLLOW" and step.speed[0] == c.departure_speed

    for sign in (1, -1):
        # On entering the scan, a box can briefly produce an uncertain
        # velocity. A shorter safe prefix must not steer across the entire
        # lane to buy a longer tail. A real conflict must still change it.
        for col in (218, 227):
            layer = np.zeros_like(grid.cells)
            layer[:80] = layer[160:] = -1
            layer[114:118, col:col+10] = 100
            case = replace(grid, cells=layer if sign > 0 else np.flipud(layer).copy())
            driver = IndoorPlanner(c, lib)
            configure_restart_test(driver)
            configure_outdoor_test(driver, np.array([10., 0.]))
            args = (case, cruising, (0., .33*sign, -.14*sign), 1.155, -.004*sign, 1.05)
            nominal = driver.plan(*args)
            uncertain = Obstacle(((col-120)*.05+.1, -.225*sign), (.18, .11*sign), .29, .10, .203)
            prefix = driver.plan(*args, (uncertain,))
            settled = driver.plan(*args)
            assert all(len(p.xy) and p.xy[-1, 1]*sign > .20 and p.speed[-1] == 0.
                       for p in (nominal, prefix, settled))
            assert len(prefix.xy) < len(nominal.xy) == len(settled.xy)
            assert prefix.speed[1] > 1.15 and settled.state == "BYPASS"
            blocked = Obstacle((3., .55*sign), (0., .01*sign), .25, .05, .02)
            switched = driver.plan(*args, (blocked,))
            assert switched.state == "BYPASS" and switched.xy[-1, 1]*sign < -.6

        # Site2 at 610.86 m. While both choices are short, a single
        # search increment in their stop positions must not induce a
        # steering reversal. Reflect the whole scene, including velocity.
        layer = np.zeros_like(grid.cells)
        layer[:80] = layer[160:] = -1
        layer[124:130, 225:231] = 100
        case = replace(grid, cells=layer if sign > 0 else np.flipud(layer).copy())
        driver = IndoorPlanner(c, lib)
        configure_restart_test(driver)
        configure_outdoor_test(driver, np.array([10., 0.]))
        args = (case, cruising, (0., 0., 0.), 1.155, 0., 1.05)
        nominal = driver.plan(*args)
        uncertain = Obstacle((5.40, .325*sign), (-.15, -.10*sign), .15, .10, .191)
        prefix = driver.plan(*args, (uncertain,))
        settled = driver.plan(*args)
        assert nominal.state == settled.state == "BYPASS"
        assert prefix.state == "STOP" and prefix.speed[-1] == 0. and prefix.speed[1] >= args[3]
        assert all(p.xy[-1, 1]*sign < -.05 for p in (nominal, prefix, settled))
        blocked = Obstacle((3., -.55*sign), (0., -.01*sign), .25, .05, .02)
        switched = driver.plan(*args, (blocked,))
        assert switched.state == "BYPASS" and switched.xy[-1, 1]*sign > .60

        # Both prefixes may end at a stop even when moving off the
        # current side is necessary to avoid braking immediately.
        layer = np.zeros_like(grid.cells)
        layer[:80] = layer[160:] = -1
        layer[123:129, 213:219] = 100
        case = replace(grid, cells=layer if sign > 0 else np.flipud(layer).copy())
        args = (case, cruising, (0., -.06*sign, .007*sign), 1.155, -.03*sign, 1.067)
        driver.previous, driver.side = None, 0
        nominal = driver.plan(*args)
        assert nominal.state == "BYPASS" and nominal.xy[-1, 1]*sign < -.25
        obstacle = Obstacle((2.92, -.30*sign), (-.027, -.01*sign), .23, .08, .025)
        switched = driver.plan(*args, (obstacle,))
        assert switched.state == "STOP" and switched.speed[1] >= args[3]
        assert switched.xy[-1, 1]*sign > .05 and switched.speed[-1] == 0.

        # Site2 at 414 m. A stopped car is already beside a box. A
        # verified opening at 0.90 m must not disappear solely because
        # the previous search was centred on the nominal route.
        layer = np.zeros_like(grid.cells)
        layer[:80] = layer[160:] = -1
        layer[80:121, 125:134] = -1
        layer[121:129, 125:134] = 100
        if sign == -1:
            layer = np.flipud(layer).copy()
        case = replace(grid, cells=layer)
        beside = solve(scene=case, lateral=sign*.987)
        assert beside.state == "BYPASS" and beside.speed[0] == c.departure_speed
        for blocked in (-1, 100):
            closed = deepcopy(case)
            closed.cells[:, 141:145] = blocked
            stop = solve(scene=closed, lateral=sign*.987)
            assert not stop.speed.size or stop.speed[0] == 0.
        # Wangu after the third box. Its shadow widens away from
        # the road, leaving the same bypass fully visible. It must
        # not pull the car another 13 cm towards the far shoulder.
        excursions = []
        for shadow in (0, 18):
            layer = np.zeros_like(grid.cells)
            layer[:100] = layer[140:] = -1
            layer[128:132, 170:175] = 100
            for j in range(shadow):
                layer[132+j//4:140, 175+j] = -1
            if sign == -1:
                layer = np.flipud(layer).copy()
            path = solve(cruising, scene=replace(grid, cells=layer), speed=1.15)
            assert path.state == "BYPASS"
            excursions.append(np.max(-sign*path.xy[:, 1]))
        assert min(excursions) > .10 and abs(excursions[1]-excursions[0]) < CELL_SIZE_M
        # Alternating turns at 146 and 152 m. Account for an existing
        # lateral velocity in a narrow gap without relaxing hard clearance.
        layer = np.zeros_like(grid.cells)
        layer[:100] = layer[140:] = -1
        layer[127:131, 176:183] = 100
        if sign == -1:
            layer = np.flipud(layer).copy()
        case = replace(grid, cells=layer)
        through = solve(cruising, scene=case, speed=1.15, lateral=sign*.13,
                        yaw=-sign*.16, steering=sign*.01)
        assert through.state in ("FOLLOW", "BYPASS") and through.speed[0] > 0.
        assert .11 < max(-sign*through.xy[:, 1]) < .17
        # Once the chosen side persists, verify the exit as well as entry.
        driver.previous, driver.side = None, 0
        args = (case, cruising, (0., sign*.13, -sign*.16), 1.15, sign*.01, 1.035)
        first, next_path = driver.plan(*args), driver.plan(*args)
        assert -sign*first.xy[-1, 1] > .10
        assert next_path.reason == "VERIFIED" and abs(next_path.xy[-1, 1]) < .03
        # Measure clearance from the strip rather than the lateral
        # displacement from an arbitrary route. Include the turning nose.
        near_edge = 7*CELL_SIZE_M
        projected = (sign*next_path.xy[:, 1] + c.width/2*np.abs(np.cos(next_path.yaw))
                     + np.maximum(c.front*sign*np.sin(next_path.yaw), -c.rear*sign*np.sin(next_path.yaw)))
        alongside = (next_path.xy[:, 0] + c.front >= 56*CELL_SIZE_M) & (
            next_path.xy[:, 0] - c.rear <= 63*CELL_SIZE_M)
        assert alongside.any() and min(near_edge-projected[alongside]) > c.clearance
        assert not any(contacts(np.asarray(grid.origin), xy, yaw, layer < 0, layer == 100)["margin"]
                       for xy, yaw in zip(next_path.xy, next_path.yaw))
        # Use the actual restart probes on either side of the route. The
        # protected footprint must veto missing and occupied strips alike.
        probes = driver._probe_offsets
        points = np.column_stack((np.full(len(probes), 3.), probes))
        for kind in (-1, 100):
            for shift in (0, 1):
                band = np.zeros_like(layer)
                band[127+shift:131+shift, 176:183] = kind
                if sign == -1:
                    band = np.flipud(band).copy()
                safe = driver._footprint(replace(grid, cells=band), None, points,
                                         np.zeros(len(probes)))
                assert abs(max(sign*probes[safe & (abs(probes) <= .1)]) + .075 - shift*CELL_SIZE_M) < 1.e-6
        assert solve(cruising, scene=case, speed=1.15, lateral=sign*.13).state == "BYPASS"
        # Once the car is already on the free side of a shallow intrusion,
        # do not spend another quarter of the available width. A shoulder
        # can leave the sensor's field of view as the car moves beside it.
        aligned = solve(cruising, scene=case, speed=1.155, lateral=-sign*.06, yaw=-sign*.02)
        assert aligned.state == "FOLLOW" and .10 < max(-sign*aligned.xy[:, 1]) < .15
        assert not any(contacts(np.asarray(grid.origin), xy, yaw, layer < 0, layer == 100)["margin"]
                       for xy, yaw in zip(aligned.xy, aligned.yaw))
        driver.previous, driver.side = aligned.xy, aligned.side
        settled = driver.plan(case, cruising, (0., -sign*.06, -sign*.02), 1.155, 0., 1.035)
        assert settled.state == "FOLLOW" and max(-sign*settled.xy[:, 1]) < .10
        assert not any(contacts(np.asarray(grid.origin), xy, yaw, layer < 0, layer == 100)["margin"]
                       for xy, yaw in zip(settled.xy, settled.yaw))
        # A persistent loss of shoulder after a bypass calls for a gradual
        # shift. A full half-width request at the first narrow row is too late.
        layer = np.zeros_like(grid.cells)
        layer[:100] = layer[140:] = -1
        layer[100:104, 167:201] = -1
        if sign == -1:
            layer = np.flipud(layer).copy()
        ramp = solve(cruising, scene=replace(grid, cells=layer), speed=1.15,
                     lateral=-.08*sign, yaw=.06*sign)
        assert ramp.state == "BYPASS"
        assert .05 < sign*ramp.xy[6, 1] < .16 and .18 < max(sign*ramp.xy[:, 1]) < .30
        # A pinch on the right before a box on the left needs two turns.
        # Removing the pinch must remove the first steering request.
        for pinch in (False, True):
            layer = np.zeros_like(grid.cells)
            layer[:100] = layer[140:] = -1
            if pinch:
                layer[100:104, 161:180] = -1
            layer[128:132, 210:218] = 100
            if sign == -1:
                layer = np.flipud(layer).copy()
            pair = solve(cruising, scene=replace(grid, cells=layer), speed=1.15,
                         lateral=.15*sign, yaw=.05*sign)
            assert pair.state == "BYPASS" and sign*pair.xy[-1, 1] < -.10
            assert (sign*pair.xy[8, 1] > .20) == pinch
            assert not any(contacts(np.asarray(grid.origin), xy, yaw, layer < 0, layer == 100)["margin"]
                           for xy, yaw in zip(pair.xy, pair.yaw))
        for kind in ("pinch", "straight", "symmetric", "post"):
            layer = np.zeros_like(grid.cells)
            layer[:100] = layer[140:] = -1
            if kind == "pinch":
                layer[100:104, 170:198] = -1
            elif kind == "straight":
                layer[100:102, 174:176] = -1
            elif kind == "symmetric":
                layer[100:111] = layer[129:140] = -1
            elif kind == "post":
                layer[117:119, 180:182] = 100
            if sign == -1:
                layer = np.flipud(layer).copy()
            case = replace(grid, cells=layer)
            result = solve(cruising, scene=case, speed=1.15)
            if kind in ("straight", "symmetric"):
                assert result.state == "FOLLOW" and np.max(abs(result.xy[:, 1])) < .01
            elif kind == "pinch":
                assert result.state == "BYPASS" and np.max(sign*result.xy[:, 1]) > .15
                assert solve(cruising, scene=case, speed=1.15, stage="local").state == "FOLLOW"
            else:
                assert result.state == "BYPASS" and .43 < np.max(sign*result.xy[:, 1]) < .47

    # A one-metre lane leaves only 0.10 m of nominal lateral freedom
    # on either side of the protected body. Crawl through it without
    # modifying a wider lane or treating a single row as a bottleneck.
    restricted = np.zeros_like(grid.cells)
    restricted[:110] = restricted[130:] = -1
    crawl = solve(cruising, scene=replace(grid, cells=restricted), speed=.4)
    assert crawl.state == "FOLLOW" and .40 <= max(crawl.speed) < .45
    assert max(abs(crawl.xy[:, 1])) < 1e-4
    assert max(solve(cruising, speed=.4).speed) > 1.15
    profile = np.ones((19, 3), bool)
    x = np.array([-.15, 0., .15])
    profile[5, [0, 2]] = False
    assert not waiting._restricted_lane(profile, x, .25)
    profile[6:10, 0] = profile[6:10, 2] = False
    assert waiting._restricted_lane(profile, x, .25)

    # Left and right bends with a small initial heading error. The axle
    # should share the available clearance with the outward-sweeping nose.
    y, x = np.mgrid[:240, :240] * CELL_SIZE_M + grid.origin[0] + CELL_SIZE_M/2
    stations = np.arange(0., 6.01, .2)
    for radius in (3.7, 4., 5.):
        for sign in (-1, 1):
            occupied = abs(np.hypot(x, y-sign*radius)-radius) > .50
            bend = np.column_stack((radius*np.sin(stations/radius),
                                    sign*radius*(1-np.cos(stations/radius)),
                                    np.full(len(stations), c.speed)))
            lane = replace(grid, cells=np.where(occupied, -1, 0).astype(np.int8))
            offset = .5*radius*(1-np.cos((c.front+c.clearance)/radius))
            curve = solve(bend, scene=lane, speed=.428, lateral=sign*offset,
                          yaw=sign*.012, steering=sign*np.arctan(c.wheelbase/radius))
            assert curve.state == "FOLLOW" and curve.speed[-1] == 0.
            error = radius-np.hypot(curve.xy[:, 0], curve.xy[:, 1]-sign*radius)
            assert np.all((error > 0.) & (error < .060))
            assert np.linalg.norm(curve.xy[-1]-curve.xy[0]) > 3.9
            assert all(not contacts(np.asarray(grid.origin), pt, ang, occupied, grid.cells > 0)["margin"]
                       for pt, ang in zip(curve.xy, curve.yaw))

    # At a tight bend the linear offset approximation can force the first
    # three QP knots above the curvature bound even with the whole road free.
    # Check both directions and measure the actual trajectory at the join.
    from autoracer_rc_adapter.avoidance import _geometry
    for radius in (1.85, 2., 2.4, 3., 5.):
        for sign in (-1, 1):
            turn = np.column_stack((radius*np.sin(stations/radius),
                                    sign*radius*(1-np.cos(stations/radius)),
                                    np.full(len(stations), c.speed)))
            for bias in (0., .08, .12, .16):
                entry = dict(speed=.82, lateral=sign*bias, yaw=sign*.08, steering=sign*.343)
                curve = solve(turn, **entry)
                assert curve.state in ("FOLLOW", "BYPASS") and curve.speed[-1] == 0.
                arc, angle, k = _geometry(curve.xy)
                steer = np.arctan(c.wheelbase*k)
                assert arc[-1] > 3.5 and abs(angle[0]-entry["yaw"]) <= .005
                assert abs(steer[0]-entry["steering"]) <= .005
                assert np.max(abs(steer)) <= c.steering
                assert np.all((curve.speed**2)*abs(k) <= c.lateral+1e-6)
                stop = np.flatnonzero(curve.speed == 0.)[0]
                assert not curve.speed[stop:].any() and np.all(np.diff(curve.times) > 0.)
                if radius == 1.85:
                    # Cropping off the geometric support at the stop
                    # changes the endpoint stencil enough to exceed 20°.
                    assert stop == len(arc)-2 and np.isclose(np.diff(curve.times)[-1], .1)
                    assert max(abs(np.arctan(c.wheelbase*_geometry(curve.xy[:-1])[2]))) > c.steering
            assert solve(turn, stage="local", **entry).state == "STOP"
            assert solve(turn, wall=True, **entry).state == "UNAVAILABLE"
            assert solve(turn, now=1.3, **entry).reason == "STALE_GRID"
            assert solve(turn, objects=(Obstacle((.5, 0.), (0., 0.), .25),), **entry).state == "UNAVAILABLE"
    assert solve(cruising, speed=-.002, wall=True).reason == 'INVALID_INPUT'
    # The finer sweep has a smaller interpolation allowance only. Keep
    # every millimetre of body clearance and reject unseen/interior cells.
    for value in (-1, 100):
        layer = grid.cells.copy()
        layer[128:, :] = value
        wall = replace(grid, cells=layer)
        route = np.array([[0., -.005], [2., -.005]])
        angle = np.zeros(2)
        assert not waiting._footprint(wall, None, route, angle).any()
        assert waiting._fine_sweep(wall, route, angle)
        assert not waiting._fine_sweep(wall, route + [0., .006], angle)
        layer[120, 143] = value
        assert waiting._restricted_footprint(wall, None, route, angle).all()
        assert not waiting._fine_sweep(wall, route, angle)
        layer[120, 143] = 0
        assert not waiting._fine_sweep(wall, route, np.array([0., .04]))

    course = np.array([[0., 0., 0.], [.2, .2, 0.], [.4, .2, .2], [1., 0., 0.]])
    np.testing.assert_allclose(station_and_offset(course, 0, (.08, -.03)), [.08, -.03])
    np.testing.assert_allclose(station_and_offset(course, 1, (.21, .07)), [.27, -.01])
    assert station_and_offset(course, 0, (0., 0.))[0] == 0.
    assert station_and_offset(course, 3, (0., 0.))[0] == 1.
    assert separation((0., 0.), 0., (0., .55, 0., .30, .30)) < .101
    assert separation((0., 0.), 0., (0., .57, 0., .30, .30)) > .11


def check_side_box_restart():
    """Replay the stopped CM pose from 20261217-114322 without a simulator."""
    from autoracer_rc_adapter.indoor_contract import CELL_SIZE_M, IndoorAssets, local_origin
    from autoracer_rc_adapter.indoor_planning import IndoorPlanner
    from simulation.indoor.client import box_mask

    route = "rc_indoor01_run02_lio_loop_v2_1"
    assets = IndoorAssets(ROOT / "maps" / route, ROOT / "courses" / route)
    course = np.loadtxt(ROOT / "courses" / route / "course.csv", delimiter=",", skiprows=1)
    reference = course[:85, [1, 2, 8]].copy()
    reference[:, 2] = .5
    pose = (2.67629676, -.26548005, course[0, 4] - .09103117)
    origin = local_origin(assets.origin, np.array(pose[:2]))
    corridor, static = assets.tile(origin)
    cells = np.where(static, 100, np.where(corridor, 0, -1)).astype(np.int8)
    cells[box_mask(origin, "side")] = 100
    grid = Grid(cells, CELL_SIZE_M, tuple(origin), 1.)
    library = Path(get_package_prefix("autoracer_rc_adapter")) / "lib/libindoor_geometry.so"
    limits = Limits(.5, 2., 1., 1., .2, .3, departure_speed=.3, horizon=4.5)
    planner = IndoorPlanner(limits, library)
    configure_restart_test(planner)
    result = planner.plan(grid, reference, pose, 0., 0., 1.05)
    assert result.state == "BYPASS" and result.speed[0] == .3
    cells[box_mask(origin, "wall")] = 100
    result = planner.plan(grid, reference, pose, 0., 0., 1.05)
    assert result.state == "STOP" and result.speed[0] == 0.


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
             "crossing obstacle": solve(objects=(Obstacle((2., 1.), (0., -.25), .2),))}
    for label, index, value in (("stop", 0, 0.), ("zero ahead", 6, 0.), ("braking", 5, .2),
                                ("invalid", 1, np.nan)):
        route = ref.copy()
        route[index, 2] = value
        cases[label] = solve(route)
    for label, result in cases.items():
        if result.speed.size and result.speed[0] != 0.:
            raise AssertionError(f"Unexpected departure for {label}: {result}")

    candidate = Planner(limits)
    configure_restart_test(candidate)
    stock = Planner(limits)
    for current in (0., .16, .3, .4):
        for state in ("FOLLOW", "BYPASS", "STOP"):
            for planner in (candidate, stock):
                sample = deepcopy(baseline)
                sample.state = state
                sample.speed[0] = current
                planner._departure_reference(sample, .5, ref[:, 0], ref[:, 2])
                allow = (planner is candidate and state in ("FOLLOW", "BYPASS")
                         or state == "FOLLOW" and current == 0.)
                assert sample.speed[0] == (max(.3, current) if allow else current)
                assert np.array_equal(sample.speed[1:], baseline.speed[1:])
    for objects in ((), (Obstacle((0., 5.), (0., 0.), .1),)):
        route = ref.copy()
        if not objects:
            route[5, 2] = .2
        result = candidate.plan(grid, route, (0., 0., 0.), .16, 0., 1., objects)
        assert result.speed.size and result.speed[0] == (.3 if objects else .16)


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


def verify(mode, localization, synthetic=False, *, experiment=None, indoor_map=None, variant="original"):
    with tempfile.TemporaryDirectory() as scratch:
        directory = Path(scratch)
        profile = directory / "profile"
        route = ("rc_campus_long_route_v1" if localization != "ndt_only"
                 else "rc_indoor01_run02_lio_loop_v2" if mode == "shadow"
                 else "rc_indoor01_run02_lio_loop_v2_1")
        if experiment is not None:
            if synthetic or mode != "enabled" or localization != "ndt_only" or not indoor_map:
                raise ValueError("Expected an isolated indoor avoidance test")
            route = indoor_map
        elif variant != "original":
            raise ValueError("A candidate requires the isolated simulator")
        if experiment is not None:
            from simulation.indoor.scenes import MAPS, simulation_profile
        if experiment is not None and route in (MAPS["site2"], MAPS["wangu"]):
            from simulation.indoor import field_course
            if variant in field_course.VARIANTS:
                packet = field_course.simulation_profile(ROOT, route, profile, variant)
            else:
                packet = simulation_profile(ROOT, route, profile)
        else:
            packet = materialize(dict(vehicle="rc", map=route, localization=localization, avoidance=mode), profile)
        course = profile / "course"
        if experiment is None and mode != "shadow" and spacing(course) != .05:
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
        if experiment is not None and variant != "original":
            # Only the portion observable by the local window can be planned.
            # Core retains its own progress window and braking-distance bound.
            from autoracer_rc_adapter.indoor_contract import HALF_EXTENT_M
            args += ["-p", f"local_trajectory_planner:lookahead_distance_m:={HALF_EXTENT_M}"]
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
                            executable = [avoidance]
                            if variant in ("restart", "field", "field-local", "field-preview", "field-width"):
                                executable = [sys.executable, "-B", "-m", "tests.verify_chain",
                                              "--preview-test" if variant in ("field-preview", "field-width") else
                                              "--outdoor-test" if variant == "field-local" else "--restart-test"]
                            with process_group("avoidance", [*executable, *args]):
                                if experiment is None:
                                    fixture.avoidance(profile, mode, route)
                                else:
                                    experiment(fixture, profile, route)
            finally:
                fixture.close()
        finally:
            rclpy.shutdown()


if __name__ == "__main__":
    if sys.argv[1:2] in (["--restart-test"], ["--outdoor-test"], ["--preview-test"]):
        # Only this isolated process can try a departure on a fully checked
        # static bypass. The planner retains all time and obstacle guards.
        from autoracer_rc_adapter.avoidance_node import AvoidanceNode
        from autoracer_rc_adapter.indoor_planning import IndoorPlanner

        class TimedAvoidance(AvoidanceNode):
            """Publish timing only in the test namespace, after the control outputs."""

            def __init__(self):
                super().__init__()
                self.diagnostics = self.create_publisher(String, TRIAL_TIMING, 1)
                self.step_number = 0
                self.recent_steps = []

            def compute(self, now):
                result = super().compute(now)
                self.solved = self.get_clock().now().nanoseconds
                return result

            def tick(self):
                self.solved = None
                super().tick()
                self.step_number += 1
                if self.solved is None:
                    return
                ages = {name: round((self.solved - entry[0])/1e6, 2)
                        for name, entry in self.inputs.items()}
                # Scan production, planning and receipt of diagnostics run
                # independently. Repeat recent input stamps so a delayed
                # diagnostic does not look like a skipped scan. The grid
                # stamp comes from the last actual update of the tracker.
                pose_ns = self.inputs["odom"][0] if "odom" in self.inputs else None
                self.recent_steps.append((self.step_number, self.last_grid_stamp, pose_ns, len(self.objects)))
                self.recent_steps = self.recent_steps[-4:]
                self.diagnostics.publish(String(data=json.dumps(dict(
                    solve_ms=round((self.solved-self.last_now)/1e6, 2), age_ms=ages,
                    steps=self.recent_steps))))

        rclpy.init(args=sys.argv[2:])
        node = TimedAvoidance() if sys.argv[1] != "--restart-test" else AvoidanceNode()
        try:
            if not isinstance(node.planner, IndoorPlanner):
                raise ValueError("RC indoor simulation only")
            configure_restart_test(node.planner)
            if sys.argv[1] == "--outdoor-test":
                configure_outdoor_test(node.planner)
            if sys.argv[1] == "--preview-test":
                from simulation.indoor.lidar import OFFSET
                path = Path(node.get_parameter("course_path").value) / "course.csv"
                goal = np.loadtxt(path, delimiter=",", skiprows=1, usecols=(1, 2))[-1]
                configure_outdoor_test(node.planner, goal)
                node.tracker._view_changes = True
                node._observer_offset = OFFSET
            rclpy.spin(node)
        finally:
            node.destroy_node()
            rclpy.shutdown()
        sys.exit(0)
    if sys.argv[1:2] == ["--safety"]:
        sys.exit(launch_safety(sys.argv[2], sys.argv[3:]))
    verify_recorder()
    check_indoor_scoring()
    check_outdoor_comparison()
    check_side_box_restart()
    check_departure()
    verify("off", "ndt_gnss_fusion", synthetic=True)
    for localization in ("ndt_only", "ndt_gnss_init", "ndt_gnss_fusion"):
        verify("off", localization)
    for mode in ("shadow", "enabled"):
        verify(mode, "ndt_only")
