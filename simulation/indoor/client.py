"""Isolated ROS side of the RC plant test. Simulated pose and observations only."""

import array
import base64
import json
import math
import select
import sys
import time
import traceback
import zlib
from contextlib import contextmanager
from copy import deepcopy
from pathlib import Path

import numpy as np
import yaml
from ament_index_python.packages import get_package_prefix
from autoracer_rc_adapter.avoidance import Limits
from autoracer_rc_adapter.indoor_contract import (
    CELL_SIZE_M,
    LOCAL_SHAPE,
    IndoorAssets,
    local_origin,
)
from rcl_interfaces.srv import GetParameters

from tests.verify_chain import (
    FINAL,
    GEAR,
    GEAR_CMD,
    GearCommand,
    GearReport,
    GRIDS,
    INDOOR_BOXES,
    ODOM,
    PLAN,
    RAW,
    REFERENCE,
    ROOT,
    ROUTE_STATE,
    RouteState,
    STATE,
    STATUS,
    TRIAL_TIMING,
    OccupancyGrid,
    launch,
    verify,
)

from . import field_course as field
from .lidar import Perception, Terrain, contacts, raster
from .scenes import BYPASS, HOLD, MAPS, TURN, actors, observe_until


def box_mask(origin, scene):
    # The anchor is on a metric grid line. Floor would shift the stationary
    # object a cell when subtraction gives 79.999999 instead of 80.
    indices = (np.array([4.0, 0.0]) - origin) / CELL_SIZE_M
    if not np.allclose(indices, np.rint(indices), atol=1e-7, rtol=0):
        raise ValueError("scene origin is not aligned with the map")
    x, y = np.rint(indices).astype(int)
    a, b, w = INDOOR_BOXES[scene]
    box = np.zeros(LOCAL_SHAPE, dtype=bool)
    box[max(0, y + a) : max(0, y + b), max(0, x) : max(0, x + w)] = True
    return box


def response(**data):
    payload = json.dumps(data, allow_nan=False, separators=(",", ":")).encode()
    sys.stdout.buffer.write(str(len(payload)).encode() + b"\n" + payload)
    sys.stdout.buffer.flush()


def readback(fixture, name, expected):
    from rclpy.parameter import parameter_value_to_python

    service = fixture.node.create_client(GetParameters, f"/{name}/get_parameters")
    try:
        fixture.until(name + " parameters", service.service_is_ready)
        pending = service.call_async(GetParameters.Request(names=list(expected)))
        fixture.until(name + " readback", pending.done)
        values = dict(zip(expected, map(parameter_value_to_python, pending.result().values), strict=True))
        mismatches = [k for k in expected if values[k] != expected[k]]
        if mismatches:
            raise ValueError(f"unexpected {name} settings: {mismatches}")
        return values
    finally:
        fixture.node.destroy_client(service)


def controller(fixture, window, tuning):
    radius = 15 if window == "stock" else int(window)
    return readback(fixture, "controller", dict(
        curvature_smoothing_num_traj=radius, curvature_smoothing_num_ref_steer=radius,
        input_delay=.24, vehicle_model_steer_tau=.27, delay_compensation_time=.17,
        traj_resample_dist=.1, **tuning))


def check_historical(fixture, route, live):
    """Compare ROS consumers to the archived effective settings, including gate limits."""
    from autoracer_rc_adapter.indoor_contract import HALF_EXTENT_M, PLANNING_HORIZON_M

    version = next(k for k in field.EPISODES if MAPS[k] == route)
    session = (ROOT / field.directory(version)).parent
    result = {}
    for filename in field.READBACK:
        ((node, params),) = yaml.safe_load((session / filename).read_text()).items()
        params = params["ros__parameters"]
        if node == "/controller":
            keys = ("ctrl_period", "mpc_prediction_horizon", "mpc_min_prediction_length",
                    "lateral_controller_mode", "longitudinal_controller_mode", "mpc_weight_lat_error",
                    "mpc_weight_terminal_lat_error", "max_acc", "min_acc", "max_jerk", "min_jerk",
                    "enable_overshoot_emergency", "enable_large_tracking_error_emergency")
            settings = {k: params[k] for k in keys}
            if any(params[k] != value for k, value in live.items() if not k.startswith("curvature_smoothing_")):
                raise ValueError("controller differs from the historical session")
        else:
            settings = {k: params[k] for k in ("update_rate", "use_emergency_handling",
                        "enable_cmd_limit_filter", "emergency_acceleration")}
            for group in ("nominal", "on_transition"):
                settings.update({f"{group}.{k}": v for k, v in params[group].items()})
        result[node] = readback(fixture, node.lstrip("/"), settings)
    settings = dict(max_speed_mps=field.MAX_SPEED, max_accel_mps2=2., max_decel_mps2=-1.,
                    departure_speed_mps=.3, command_latency_sec=.2)
    result["planning"] = readback(fixture, "local_trajectory_planner", dict(
        **settings, stopping_margin_m=5., lookahead_distance_m=HALF_EXTENT_M,
        arrived_distance_m=2., boundary_check_enabled=True))
    result["avoidance"] = readback(fixture, "rc_obstacle_avoidance", dict(
        **settings, obstacle_stop_reserve_m=field.RESERVE, max_lateral_accel_mps2=1.,
        steering_rate_radps=.85, horizon_m=PLANNING_HORIZON_M,
        input_max_age_sec=.2, planning_budget_sec=.045))
    return result


@contextmanager
def report_exception():
    # ROS shutdown can outlast the transport deadline. Identify an exception
    # before unwinding both launch groups so it survives an interrupted run.
    try:
        yield
    except Exception:
        traceback.print_exc(file=sys.stderr)
        raise


def experiment(f, profile, route, scene, window, distance, variant, seed=None):
    historical = variant in field.VARIANTS
    limit = field.MAX_SPEED if historical else 0.5
    assets = (
        IndoorAssets(ROOT / "maps" / route, profile / "course")
        if route in (MAPS["v2"], MAPS["v2_1"])
        else None
    )
    points = np.loadtxt(profile / "course" / "course.csv", delimiter=",", skiprows=1)
    terrain = Terrain(ROOT / "maps" / route, points, distance)
    scoring = None
    if historical:
        from .outdoor import CourseObstacles, observed_cells, station_and_offset

        version = next(k for k in field.EPISODES if MAPS[k] == route)
        if abs(points[-1, 0] - distance) > 1e-6 or not field.valid_selection(version, variant, window):
            raise ValueError("historical session requires the entire original route")
        if scene == "random":
            source, original = points, terrain
            if variant == "field-width":
                # Do not give the proposed corridor an easier set of objects.
                source = np.loadtxt(ROOT / field.directory(version) / "course/course.csv",
                                    delimiter=",", skiprows=1)
                original = Terrain(ROOT / "maps" / route, source, distance)
            scoring = CourseObstacles(source, original, route, seed)
        elif scene != "clear":
            raise ValueError("invalid field scene")
    layout = scoring.layout if scoring else []
    sense = Perception(Path(get_package_prefix("autoracer_rc_adapter")) / "lib/libindoor_geometry.so")
    cfg = profile / "controller.param.yaml"
    tuning = (
        {
            "mpc_min_prediction_length": 2.0,
            "mpc_weight_lat_error": 20.0,
            "mpc_weight_terminal_lat_error": 20.0,
        }
        if variant == "tracking"
        else {}
    )
    if window != "stock" or tuning:
        params = yaml.safe_load(cfg.read_text())
        target = params["/**"]["ros__parameters"]
        target.update(tuning)
        if window != "stock":
            target.update(
                curvature_smoothing_num_traj=int(window),
                curvature_smoothing_num_ref_steer=int(window),
            )
        cfg.write_text(yaml.safe_dump(params))
    grid = OccupancyGrid()
    grid.header.frame_id = "map"
    grid.info.resolution = CELL_SIZE_M
    grid.info.height, grid.info.width = LOCAL_SHAPE
    grid.info.origin.orientation.w = 1.0
    pair = [grid, deepcopy(grid)]
    for topic, msg in zip(GRIDS, pair):
        f.add(topic, msg)
    odom = f.writers[ODOM][1]
    pose = odom.pose.pose
    # At the origin of the indoor map a wall occludes the swept margin.
    # Use a declared surveyed station, keeping the original global course.
    initial_index = int(np.searchsorted(points[:, 0], 7.5 if scene in TURN else (0.8 if assets else 0)))
    start_point = points[initial_index, 1:3]
    start_yaw = points[initial_index, 4]
    pose.position.x, pose.position.y = map(float, start_point)
    pose.orientation.z, pose.orientation.w = math.sin(start_yaw / 2), math.cos(start_yaw / 2)
    f.writers[f.ndt_topic][1].pose.pose = pose
    turn = np.array(
        [[math.cos(start_yaw), -math.sin(start_yaw)], [math.sin(start_yaw), math.cos(start_yaw)]]
    )

    def observe(at, theta, t, objects, k, station=0.):
        origin = local_origin(assets.origin if assets else terrain.origin, at)
        corridor, background, floor = terrain.tile(origin)
        if assets:
            corridor, boundary = assets.tile(origin)
        else:
            boundary = background > 0
        truth = raster(origin, objects)
        groups = [] if scoring else None
        xyz, T = terrain.scan_tile(origin, objects, at, theta, k, score_returns=groups)
        cells, observations, lidar = sense.update(xyz, T, origin, corridor, 1 + t, (*at, theta))
        # Registered background returns stay in collision costs, not dynamic tracks.
        tracks = observations.copy()
        tracks[background > 0] = -1
        for obj, layer in zip(pair, (cells, tracks)):
            obj.info.origin.position.x, obj.info.origin.position.y = map(float, origin)
            obj.data = array.array("b", layer.tobytes())
        # Only the evaluator can inspect ground truth after perception.
        hits = contacts(origin, at, theta, boundary | ~corridor, truth > 0)
        if scoring:
            counts = observed_cells(groups, sense.projector, lidar["plane"], T, origin, observations)
            scoring.observe(at, theta, t, station, counts)
            detected = sum(counts)
        else:
            detected = int(np.count_nonzero((observations == 100) & (truth > 0)))
        info = dict(
            returns=len(xyz),
            floor=lidar["status"],
            quality=round(lidar["quality"], 4),
            occupied=int(np.sum(observations == 100)),
            free=int(np.sum(cells == 0)),
            matching_cells=detected,
        )
        # Decimate the display copy only. Highlight measured occupied cells.
        sample = xyz[::5]
        xy = sample[:, :2] @ T[:2, :2].T + T[:2, 3]
        i, j = np.floor((xy - origin) / CELL_SIZE_M).astype(int).T
        valid = (i >= 0) & (i < LOCAL_SHAPE[1]) & (j >= 0) & (j < LOCAL_SHAPE[0])
        cloud = np.rint(sample * 1000).astype("<i2")
        cloud[valid, 2] += np.where(observations[j[valid], i[valid]] == 100, 10000, 0).astype("i2")
        info["cloud"] = base64.b64encode(zlib.compress(cloud.tobytes(), 1)).decode()
        return hits, info

    initial_objects = list(actors(points, scene, 0)) if scene in TURN else []
    if scoring:
        initial_objects = scoring.nearby(start_point)
    _, initial = observe(start_point, start_yaw, -0.05, initial_objects, 0)
    if initial["floor"] != "OBSERVED":
        raise ValueError("C32 departure scan has no supported ground")
    if historical:
        from std_msgs.msg import String
        from tier4_vehicle_msgs.msg import VehicleEmergencyStamped
        f.follow_gear()
        emergency = dict(last=None, active=False, count=0, armed=False, latched=False, max_gap=0.)

        def on_timing(msg):
            f.last[TRIAL_TIMING] = json.loads(msg.data)

        if variant != "field":
            f.node.create_subscription(String, TRIAL_TIMING, on_timing, 1)

        def on_emergency(msg):
            now = time.monotonic()
            if emergency["armed"]:
                gap = now - emergency["last"]
                emergency["max_gap"] = max(gap, emergency["max_gap"])
                emergency["latched"] |= msg.emergency or gap > .250
            emergency.update(last=now, active=msg.emergency, count=emergency["count"]+1)

        f.node.create_subscription(VehicleEmergencyStamped, "/control/command/emergency_cmd",
                                   on_emergency, 10)

        def clear():
            return (emergency["last"] is not None and not emergency["active"]
                    and not emergency["latched"] and time.monotonic()-emergency["last"] <= .250)

    with launch(profile, "safety", f.localization), launch(profile, "control"), report_exception():
        try:
            f.until("ready", lambda: f.ready() and (not historical or clear()), 15)
        except AssertionError:
            status = f.last.get(STATUS, {})
            response(
                layout=layout,
                result=dict(
                    outcome="not_ready",
                    first_error=status.get("reason", "ROS_STARTUP"),
                    start_s_m=float(points[initial_index, 0]),
                    startup_scan={k: v for k, v in initial.items() if k != "cloud"},
                )
            )
            return
        f.check_graph(REFERENCE, "local_trajectory_planner", "rc_obstacle_avoidance")
        f.check_graph(PLAN, "rc_obstacle_avoidance", "controller", "race_runtime_manager")
        f.check_graph(FINAL, "vehicle_cmd_gate")
        if historical:
            f.check_graph(GEAR_CMD, "vehicle_cmd_gate", "chain_fixture")
        live = controller(f, window, tuning)
        consumers = check_historical(f, route, live) if historical else {}
        try:
            f.until(
                "departure trajectory",
                lambda: (
                    f.ready()
                    and (f.last[STATUS]["state"] == "FOLLOW"
                         or (variant in ("restart", "tracking", *field.VARIANTS)
                             and f.last[STATUS]["state"] == "BYPASS"
                             and f.last[STATUS]["reason"] == "VERIFIED"))
                    and f.last[PLAN].points
                    and f.last[PLAN].points[0].longitudinal_velocity_mps > 0.0
                ),
            )
        except AssertionError:
            response(
                layout=layout,
                result=dict(
                    outcome="no_departure",
                    first_error="NO_POSITIVE_FOLLOW",
                    start_s_m=float(points[initial_index, 0]),
                    planner=f.last[STATUS],
                    controller=live,
                    consumers=consumers,
                    reference_mps=[q.longitudinal_velocity_mps for q in f.last[REFERENCE].points],
                    proposed_mps=[q.longitudinal_velocity_mps for q in f.last[PLAN].points],
                    startup_scan={k: v for k, v in initial.items() if k != "cloud"},
                )
            )
            return
        f.trigger("start")
        f.until(
            "active",
            lambda: f.last[STATE]["state"] == "ACTIVE" and f.last[STATE]["control_enabled"],
        )
        if historical:
            emergency["armed"] = True
        index, peak, error, peak_dt = initial_index, 0.0, 0.0, 0.0
        loss = reason = None
        stopped = None
        held_at = None
        events = {}
        inserted_at = 0.0 if scene in TURN or scoring else None
        bypass = False
        rejoined = False
        min_gap = None
        detections = 0
        invalid_scans = 0
        arrived = False
        f.publish_timer.cancel()
        last = time.monotonic()
        start = last
        for k in range(20 * field.TIMEOUT + 2 if historical else 2500):
            while not select.select([sys.stdin], [], [], 0)[0]:
                f.executor.spin_once(timeout_sec=0.002)
            row = sys.stdin.readline()
            if not row:
                return
            t, x, y, yaw, v, rate, steer, physics_peak, above = json.loads(row)
            received = time.monotonic()
            # CM Fr1 is at the rear face. ROS base_link is the rear axle.
            rear = [x + Limits.rear * math.cos(yaw), y + Limits.rear * math.sin(yaw)]
            if not k:
                first = np.array(rear)
            at = start_point + turn @ (rear - first)
            theta = start_yaw + yaw
            # Progress for scoring only. Keep nearby end and start branches separate.
            j = np.searchsorted(points[:, 0], points[index, 0] + (0.60 if historical else 0.30))
            index += int(np.argmin(np.linalg.norm(points[index:j, 1:3] - at, axis=1)))
            if historical:
                progress, offset = station_and_offset(points, index, at)
            else:
                progress = float(points[index, 0])
                dx, dy = at - points[index, 1:3]
                offset = -math.sin(points[index, 4]) * dx + math.cos(points[index, 4]) * dy
            peak, error = max(peak, physics_peak), max(error, abs(offset))
            pose.position.x, pose.position.y = map(float, at)
            pose.orientation.z, pose.orientation.w = math.sin(theta / 2), math.cos(theta / 2)
            odom.twist.twist.linear.x, odom.twist.twist.angular.z = round(v, 3), rate
            f.writers[f.ndt_topic][1].pose.pose = pose
            f.writers["/vehicle/status/velocity_status"][1].longitudinal_velocity = round(v, 3)
            f.writers["/vehicle/status/steering_status"][1].steering_tire_angle = steer
            if scene != "clear" and progress >= points[initial_index, 0] + 0.5 and inserted_at is None:
                inserted_at = t
            if scoring:
                objects = scoring.nearby(at)
            else:
                objects = [] if inserted_at is None else list(actors(points, scene, t - inserted_at))
            scan_start = time.monotonic()
            hits, info = observe(at, theta, t, objects, k, progress)
            scan_end = time.monotonic()
            detections += int(info["matching_cells"] > 0)
            invalid_scans += int(info["floor"] != "OBSERVED")
            if objects and not historical:
                along = []
                for bx, by, a, length, width, *_ in objects:
                    along.append((bx - at[0]) * math.cos(a) + (by - at[1]) * math.sin(a) - length / 2)
                if scene in HOLD:
                    gap = min(along) - Limits.front
                    min_gap = gap if min_gap is None else min(gap, min_gap)
                elif bypass and max(along) < -Limits.rear - max(obj[3] for obj in objects):
                    rejoined |= bool(abs(offset) <= 0.10)
            for kind, hit in hits.items():
                if hit:
                    events.setdefault(kind, t)
            f.publish()
            due = start + (k + 1) * 0.05
            if historical:
                # During catch-up, one callback per frame starves subscriptions
                # late in the ready list (notably the command heartbeat).
                # Drain a bounded batch without waiting or relaxing expiry.
                for _ in range(16):
                    f.executor.spin_once(timeout_sec=0.)
            f.executor.spin_once(timeout_sec=0.001)
            while time.monotonic() < due:
                f.executor.spin_once(timeout_sec=min(0.005, max(0.0, due - time.monotonic())))
            now = time.monotonic()
            dt = now - last
            peak_dt = max(peak_dt, dt)
            input_wait = received - last
            last = now
            state, status, command = f.last[STATE], f.last[STATUS], f.last[FINAL]
            if historical and ROUTE_STATE in f.last:
                arrived |= f.last[ROUTE_STATE].state == RouteState.ARRIVED
            finishing = historical and arrived and state["state"] in ("STOPPING", "FINISHED")
            if historical and not clear() and loss is None:
                loss, reason = t, ("EMERGENCY_COMMAND" if emergency["active"] else "EMERGENCY_STATUS_LOST")
            if historical:
                gear = f.writers[GEAR][1].report
                request = f.last[GEAR_CMD].command if GEAR_CMD in f.last else None
                if (loss is None and not finishing
                        and (request != GearCommand.DRIVE or gear != GearReport.DRIVE)):
                    loss, reason = t, "DRIVE_NOT_CONFIRMED"
            if scoring:
                scoring.update(progress, offset, t, status["state"], at, theta)
                rejoined = all(obj["rejoined"] for obj in scoring.summary)
            bypass |= inserted_at is not None and status["state"] == "BYPASS"
            if loss is None and (
                (not finishing and (state["state"] != "ACTIVE" or not state["control_enabled"]))
                or status["state"] == "UNAVAILABLE"
            ):
                loss = t
                reason = status["reason"] if status["state"] == "UNAVAILABLE" else state["reason"]
            if abs(v) > 0.01:
                stopped = None
            elif stopped is None:
                stopped = t
                stopped_tick = k
            done = None
            if hits["boundary"] or hits["obstacle"]:
                done = "contact"
            elif not (
                0 <= command.longitudinal.velocity <= float(np.float32(limit))
                and abs(command.lateral.steering_tire_angle) <= 0.34900001
            ):
                # Never send out-of-range commands to the plant. Preserve the
                # first fault even if a later stop command leaves the domain.
                if loss is None:
                    loss, reason = t, "COMMAND_RANGE"
                done = "command_range"
            elif dt > 0.2 or now - due > 0.2:
                done = "timing"
            elif loss is not None:
                # No RC serial/firmware is present in CarMaker. End field
                # scoring at the first loss instead of feeding stale commands
                # after a software stop would have disabled the chassis.
                if historical or stopped is not None and t - stopped > 1 or t - loss > 6:
                    done = "fault"
            elif held_at is not None:
                if t >= observe_until(scene) or progress >= distance:
                    done = "held"
            elif historical and finishing and state["state"] == "FINISHED":
                done = "finished"
            elif not historical and progress >= distance:
                done = (
                    "reached"
                    if scene not in HOLD and (scene not in BYPASS or (bypass and rejoined))
                    else "unexpected_progress"
                )
            # For a planned stop require more than 100 complete 50 ms
            # intervals. A float difference of 5.000000000000001 s can
            # otherwise end the recording one tick early. Keep every
            # existing timeout for the drive-through cases.
            elif stopped is not None and t - stopped > 5 and (scene not in HOLD or k - stopped_tick > 100):
                done = (
                    "planned_stop"
                    if (
                        inserted_at is not None
                        and stopped > inserted_at
                        and scene in HOLD
                        and status["state"] == "STOP"
                        and command.longitudinal.velocity == 0.0
                    )
                    else "held"
                )
                if done == "held":
                    held_at = t
                    if t < observe_until(scene):
                        done = None
            elif t > (field.TIMEOUT if historical else 110):
                done = "timeout"
            record = {
                "command": [command.longitudinal.velocity, command.lateral.steering_tire_angle],
                "scan": info,
                "yaw": theta,
                "path": [
                    [round(q.pose.position.x, 3), round(q.pose.position.y, 3)]
                    for q in f.last[PLAN].points
                ],
                "dt": round(dt, 5),
                "s": progress,
                "at": at.tolist(),
                "offset": offset,
                "mode": state["state"],
                "plan": status["state"],
                "reason": status["reason"],
                "plan_ms": status["planning_ms"],
                "first_target": f.last[PLAN].points[0].longitudinal_velocity_mps
                if f.last[PLAN].points
                else None,
                "gate": state["reason"],
                "contacts": hits,
            }
            if not k:
                record["controller"] = live
                if historical:
                    record["layout"] = layout
                    record["consumers"] = consumers
            if historical:
                raw = f.last[RAW]
                timing = f.last.get(TRIAL_TIMING)
                if timing is not None:
                    # Match this observation to actual planner updates by
                    # source time, never by arrival order or wall-clock lag.
                    stamp = grid.header.stamp
                    timing = dict(timing, sent_ns=stamp.sec*1_000_000_000+stamp.nanosec)
                record.update(raw=[raw.longitudinal.velocity, raw.lateral.steering_tire_angle],
                              arrived=arrived, reference_points=len(f.last[REFERENCE].points),
                              gear_command=request, gear_report=gear, gear_readback=state["gear"],
                              engaged=state["engaged"], control_mode=state["control_mode"],
                              timing=timing,
                              input_wait_ms=round(input_wait*1000, 3),
                              scan_ms=round((scan_end-scan_start)*1000, 3),
                              lag_ms=round((now-due)*1000, 3),
                              emergency=emergency["active"], emergency_latched=emergency["latched"],
                              emergency_age_ms=round((now-emergency["last"])*1000, 3),
                              plan_speeds=[round(q.longitudinal_velocity_mps, 3) for q in f.last[PLAN].points])
                # The ROS command is float32. 4.3 rounds to 4.3000001907.
                if command.longitudinal.velocity == float(np.float32(limit)):
                    record["command"][0] = limit
            if done:
                record["result"] = {
                    "outcome": done,
                    "held_at": held_at,
                    "start_s_m": float(points[initial_index, 0]),
                    "terrain": terrain.quality,
                    "detections": detections,
                    "invalid_scans": invalid_scans,
                    "first_error": reason,
                    "fault_t": loss,
                    "first_contact_s": events,
                    "inserted_s": inserted_at,
                    "bypass_seen": bypass,
                    "rejoined": rejoined,
                    "min_stop_gap_m": min_gap,
                    "max_overspeed_mps": max(0.0, peak - limit),
                    "overspeed_s": above,
                    "end_s_m": progress,
                    "peak_speed_mps": peak,
                    "max_abs_error_m": round(error, 4),
                    "end_speed_mps": v,
                    "max_step_s": round(peak_dt, 4),
                    "sim_time_s": t,
                }
                if historical:
                    record["result"].update(
                        terminal=state["reason"], arrived=arrived,
                        parked=(request == GearCommand.PARK and gear == state["gear"] == GearReport.PARK
                                and not state["engaged"] and not state["control_enabled"]),
                        emergency_status_messages=emergency["count"], emergency_clear=clear(),
                        max_emergency_gap_ms=round(emergency["max_gap"]*1000, 3),
                        fault_station_m=progress if loss is not None else None,
                        goal_error_m=float(np.linalg.norm(at - points[-1, 1:3])),
                        objects=scoring.summary if scoring else [],
                    )
            response(**record)
            if done:
                return
        raise RuntimeError("test duration exceeded")


if __name__ == "__main__":
    version, scene, window, distance, variant, *extra = sys.argv[1:]
    if variant in field.VARIANTS and (version not in field.EPISODES or len(extra) != 1):
        raise ValueError("expected a historical outdoor session and seed")

    def run(fixture, profile, route):
        experiment(fixture, profile, route, scene, window, float(distance), variant,
                   int(extra[0]) if extra else None)

    verify(
        "enabled",
        "ndt_only",
        experiment=run,
        indoor_map=MAPS[version],
        variant="restart" if variant == "tracking" else variant,
    )
