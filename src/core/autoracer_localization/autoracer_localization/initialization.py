"""Check a ROS map-frame GNSS seed using normalized solution status."""

import math


def validate_gnss_pose(
    msg,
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
    if not all(math.isfinite(v) for v in (now_sec, stamp_sec, max_age_sec,
                                           max_xy_std_m, max_yaw_std_deg)):
        reasons.append("non_finite_timing_or_limits")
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


def validate_solution(status: str | None, stamp_sec: float | None, now_sec: float,
                      max_age_sec: float, required_status: str) -> dict:
    """Check the solution status using its own acquisition timestamp."""
    reasons = []
    if status is None or stamp_sec is None:
        return {"accepted": False, "reasons": ["missing_solution_status"]}
    if not all(math.isfinite(v) for v in (now_sec, stamp_sec, max_age_sec)):
        return {"accepted": False, "reasons": ["non_finite_timing_or_limits"]}
    age_sec = now_sec - stamp_sec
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
