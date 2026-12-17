#!/usr/bin/env python3

import argparse
import hashlib
import json
import math
import time
from pathlib import Path

import rclpy
from autoware_localization_msgs.srv import InitializeLocalization
from fixposition_driver_msgs.msg import FpaOdomstatus
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.node import Node
from rclpy.parameter import Parameter


def validate_gnss_pose(
    msg: PoseWithCovarianceStamped,
    now_sec: float,
    max_age_sec: float,
    max_xy_std_m: float,
    max_yaw_std_deg: float,
) -> dict:
    pose = msg.pose.pose
    covariance = msg.pose.covariance
    stamp_sec = float(msg.header.stamp.sec) + float(msg.header.stamp.nanosec) * 1e-9
    values = (
        pose.position.x,
        pose.position.y,
        pose.position.z,
        pose.orientation.x,
        pose.orientation.y,
        pose.orientation.z,
        pose.orientation.w,
        covariance[0],
        covariance[7],
        covariance[35],
    )
    reasons = []
    if msg.header.frame_id != "map":
        reasons.append(f"frame_id={msg.header.frame_id!r}")
    if not all(math.isfinite(value) for value in values):
        reasons.append("non_finite_pose_or_covariance")
    age_sec = now_sec - stamp_sec
    if age_sec < -0.05 or age_sec > max_age_sec:
        reasons.append(f"age_sec={age_sec:.6f}")
    if covariance[0] < 0.0 or covariance[7] < 0.0 or covariance[35] < 0.0:
        reasons.append("negative_covariance")
    xy_std_m = math.sqrt(max(covariance[0], covariance[7], 0.0))
    yaw_std_deg = math.degrees(math.sqrt(max(covariance[35], 0.0)))
    if xy_std_m > max_xy_std_m:
        reasons.append(f"xy_std_m={xy_std_m:.6f}")
    if yaw_std_deg > max_yaw_std_deg:
        reasons.append(f"yaw_std_deg={yaw_std_deg:.6f}")
    quaternion_norm = math.sqrt(
        pose.orientation.x * pose.orientation.x
        + pose.orientation.y * pose.orientation.y
        + pose.orientation.z * pose.orientation.z
        + pose.orientation.w * pose.orientation.w
    )
    if not 0.99 <= quaternion_norm <= 1.01:
        reasons.append(f"quaternion_norm={quaternion_norm:.6f}")
    return {
        "accepted": not reasons,
        "reasons": reasons,
        "stamp_sec": stamp_sec,
        "age_sec": age_sec,
        "xy_std_m": xy_std_m,
        "yaw_std_deg": yaw_std_deg,
        "quaternion_norm": quaternion_norm,
    }


def gnss_status_name(msg: FpaOdomstatus) -> str:
    value = int(msg.gnss1_status)
    mapping = {
        int(msg.consts.GNSS_STATUS_RTK_FIXED): "FIX",
        int(msg.consts.GNSS_STATUS_RTK_FLOAT): "FLOAT",
        int(msg.consts.GNSS_STATUS_SPP): "PSRDIFF",
        int(msg.consts.GNSS_STATUS_NO_FIX): "NO_FIX",
    }
    return mapping.get(value, f"UNKNOWN_{value}")


def validate_gnss_status(
    msg: FpaOdomstatus | None,
    now_sec: float,
    max_age_sec: float,
    required_status: str,
) -> dict:
    reasons = []
    if msg is None:
        return {"accepted": False, "reasons": ["missing_solution_status"]}
    stamp_sec = float(msg.header.stamp.sec) + float(msg.header.stamp.nanosec) * 1e-9
    age_sec = now_sec - stamp_sec
    status = gnss_status_name(msg)
    if age_sec < -0.05 or age_sec > max_age_sec:
        reasons.append(f"status_age_sec={age_sec:.6f}")
    if status != required_status:
        reasons.append(f"solution_status={status}")
    return {
        "accepted": not reasons,
        "reasons": reasons,
        "stamp_sec": stamp_sec,
        "age_sec": age_sec,
        "solution_status": status,
        "required_status": required_status,
    }


def _atomic_json(path: Path, payload: dict) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_name(f".{path.name}.tmp")
    temporary.write_text(json.dumps(payload, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    temporary.replace(path)


def main() -> None:
    parser = argparse.ArgumentParser(
        description=(
            "Initialize the existing single Autoware localization chain once from a "
            "fresh, covariance-qualified GNSS pose; no ground truth is consumed"
        )
    )
    parser.add_argument("--gnss-topic", default="/sensing/gnss/pose_with_covariance")
    parser.add_argument("--status-topic", default="/fixposition/fpa/odomstatus")
    parser.add_argument("--required-status", default="FIX", choices=("FIX",))
    parser.add_argument("--service", default="/localization/initialize")
    parser.add_argument("--min-stamp-sec", type=float, default=16.0)
    parser.add_argument("--max-age-sec", type=float, default=0.35)
    parser.add_argument("--max-xy-std-m", type=float, default=0.5)
    parser.add_argument("--max-yaw-std-deg", type=float, default=5.0)
    parser.add_argument("--wall-timeout-sec", type=float, default=120.0)
    parser.add_argument("--service-timeout-sec", type=float, default=15.0)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()

    rclpy.init()
    node = Node(
        "trusted_gnss_direct_initializer",
        parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, True)],
    )
    latest = {"message": None, "status": None}
    node.create_subscription(
        PoseWithCovarianceStamped,
        args.gnss_topic,
        lambda msg: latest.__setitem__("message", msg),
        10,
    )
    node.create_subscription(
        FpaOdomstatus,
        args.status_topic,
        lambda msg: latest.__setitem__("status", msg),
        10,
    )
    client = node.create_client(InitializeLocalization, args.service)
    deadline = time.monotonic() + args.wall_timeout_sec
    result = {
        "schema": "trusted_gnss_direct_initialization_v1",
        "status": "FAIL",
        "uses_ground_truth": False,
        "gnss_topic": args.gnss_topic,
        "status_topic": args.status_topic,
        "service": args.service,
        "gates": {
            "min_stamp_sec": args.min_stamp_sec,
            "max_age_sec": args.max_age_sec,
            "max_xy_std_m": args.max_xy_std_m,
            "max_yaw_std_deg": args.max_yaw_std_deg,
            "required_status": args.required_status,
        },
    }
    exit_code = 2
    try:
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
            msg = latest["message"]
            if msg is None:
                continue
            stamp_sec = float(msg.header.stamp.sec) + float(msg.header.stamp.nanosec) * 1e-9
            if stamp_sec < args.min_stamp_sec:
                continue
            check = validate_gnss_pose(
                msg,
                node.get_clock().now().nanoseconds * 1e-9,
                args.max_age_sec,
                args.max_xy_std_m,
                args.max_yaw_std_deg,
            )
            result["input_check"] = check
            status_check = validate_gnss_status(
                latest["status"],
                node.get_clock().now().nanoseconds * 1e-9,
                args.max_age_sec,
                args.required_status,
            )
            result["status_check"] = status_check
            if not check["accepted"] or not status_check["accepted"]:
                continue
            if not client.wait_for_service(timeout_sec=1.0):
                continue
            request = InitializeLocalization.Request()
            request.method = InitializeLocalization.Request.DIRECT
            request.pose_with_covariance = [msg]
            future = client.call_async(request)
            rclpy.spin_until_future_complete(node, future, timeout_sec=args.service_timeout_sec)
            response = future.result()
            if response is None:
                result["failure"] = "direct initialization service timed out"
                break
            result["service_response"] = {
                "success": bool(response.status.success),
                "code": int(response.status.code),
                "message": response.status.message,
            }
            if response.status.success:
                serialized = (
                    f"{check['stamp_sec']:.9f}|{msg.pose.pose.position.x:.9f}|"
                    f"{msg.pose.pose.position.y:.9f}|{msg.pose.pose.position.z:.9f}|"
                    f"{msg.pose.pose.orientation.x:.12f}|{msg.pose.pose.orientation.y:.12f}|"
                    f"{msg.pose.pose.orientation.z:.12f}|{msg.pose.pose.orientation.w:.12f}"
                )
                result["input_pose_sha256"] = hashlib.sha256(serialized.encode()).hexdigest()
                result["status"] = "PASS"
                exit_code = 0
            break
        else:
            result["failure"] = "no fresh covariance-qualified GNSS pose before wall timeout"
    finally:
        _atomic_json(args.output, result)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    raise SystemExit(exit_code)


if __name__ == "__main__":
    main()
