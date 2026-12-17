#!/usr/bin/env python3
"""Pinned LIO-SAM preparation and offline replay for Autoracer RC."""

from __future__ import annotations

import hashlib
import json
import math
import os
from pathlib import Path
import shutil
import signal
import subprocess
import time

from geometry_msgs.msg import Point, Pose, PoseWithCovariance, Quaternion
from geometry_msgs.msg import Twist, TwistWithCovariance, Vector3
from nav_msgs.msg import Odometry
import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message, serialize_message
from rosidl_runtime_py.utilities import get_message

from mapping_core import (
    BASE_TO_LIDAR,
    IMU_TOPIC,
    LIDAR_TOPIC,
    MappingDataset,
    NMEA_TOPIC,
    atomic_json,
    parse_gga,
    quaternion_to_rpy,
    read_binary_pcd,
    rotation_matrix,
    rpy_to_quaternion_values,
    sha256_file,
    stamp_ns,
    structured_pcd_to_xyzi,
    voxel_center_nearest,
)


LIO_SAM_REMOTE = "https://github.com/TixiaoShan/LIO-SAM.git"
LIO_SAM_BRANCH = "ros2"
LIO_SAM_COMMIT = "08af3f32f01725372d4269838dc44c19c6d9e76b"
LIO_HEADING_STDDEV_DEG = 10.0
LIO_EXECUTABLES = (
    "lio_sam_featureExtraction",
    "lio_sam_imageProjection",
    "lio_sam_imuPreintegration",
    "lio_sam_mapOptimization",
)


def run_checked(command: list[str], **kwargs) -> subprocess.CompletedProcess:
    return subprocess.run(command, check=True, text=True, **kwargs)


def prepare_lio_sam(
    *,
    cache_root: Path,
    patch_path: Path,
) -> dict:
    workspace = cache_root / "lio_sam_ws"
    source = workspace / "src" / "LIO-SAM"
    build = workspace / "build"
    install = workspace / "install"
    log = workspace / "log"
    source.parent.mkdir(parents=True, exist_ok=True)

    if not source.exists():
        run_checked(
            [
                "git",
                "clone",
                "--branch",
                LIO_SAM_BRANCH,
                "--no-checkout",
                LIO_SAM_REMOTE,
                str(source),
            ]
        )
        run_checked(
            [
                "git",
                "-C",
                str(source),
                "checkout",
                "--detach",
                LIO_SAM_COMMIT,
            ]
        )
    if not (source / ".git").is_dir():
        raise ValueError(f"LIO-SAM source is not a Git checkout: {source}")
    actual_commit = run_checked(
        ["git", "-C", str(source), "rev-parse", "HEAD"],
        capture_output=True,
    ).stdout.strip()
    if actual_commit != LIO_SAM_COMMIT:
        raise ValueError(
            f"unexpected LIO-SAM commit: expected={LIO_SAM_COMMIT} actual={actual_commit}"
        )

    expected_patch = patch_path.read_text(encoding="utf-8")
    current_patch = run_checked(
        [
            "git",
            "-C",
            str(source),
            "diff",
            "--no-ext-diff",
            "--src-prefix=a/",
            "--dst-prefix=b/",
            "--",
            "src/mapOptmization.cpp",
        ],
        capture_output=True,
    ).stdout
    if not current_patch:
        run_checked(["git", "-C", str(source), "apply", "--check", str(patch_path)])
        run_checked(["git", "-C", str(source), "apply", str(patch_path)])
        current_patch = run_checked(
            [
                "git",
                "-C",
                str(source),
                "diff",
                "--no-ext-diff",
                "--src-prefix=a/",
                "--dst-prefix=b/",
                "--",
                "src/mapOptmization.cpp",
            ],
            capture_output=True,
        ).stdout
    if current_patch != expected_patch:
        raise ValueError(
            "cached LIO-SAM source does not exactly match lio_sam_rtk.patch"
        )
    run_checked(["git", "-C", str(source), "diff", "--check"])

    build_command = [
        "colcon",
        "--log-base",
        str(log),
        "build",
        "--base-paths",
        str(source),
        "--build-base",
        str(build),
        "--install-base",
        str(install),
        "--cmake-args",
        "-DCMAKE_BUILD_TYPE=Release",
    ]
    run_checked(build_command)
    executable_root = install / "lio_sam" / "lib" / "lio_sam"
    executables = {
        name: executable_root / name for name in LIO_EXECUTABLES
    }
    missing = [
        str(path)
        for path in executables.values()
        if not path.is_file() or not os.access(path, os.X_OK)
    ]
    if missing:
        raise FileNotFoundError(f"LIO-SAM build outputs are missing: {missing}")
    result = {
        "status": "PASS",
        "remote": LIO_SAM_REMOTE,
        "branch": LIO_SAM_BRANCH,
        "commit": LIO_SAM_COMMIT,
        "source": str(source),
        "install": str(install),
        "patch_sha256": sha256_file(patch_path),
        "executables": {
            name: sha256_file(path) for name, path in executables.items()
        },
        "build_command": build_command,
    }
    atomic_json(workspace / "build_manifest.json", result)
    return result


def lio_install_ready(cache_root: Path) -> bool:
    workspace = cache_root / "lio_sam_ws"
    manifest_path = workspace / "build_manifest.json"
    if not manifest_path.is_file():
        return False
    try:
        manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
    except (json.JSONDecodeError, OSError):
        return False
    patch_path = Path(__file__).resolve().parent / "lio_sam_rtk.patch"
    if (
        manifest.get("status") != "PASS"
        or manifest.get("commit") != LIO_SAM_COMMIT
        or manifest.get("patch_sha256") != sha256_file(patch_path)
    ):
        return False
    executable_root = workspace / "install" / "lio_sam" / "lib" / "lio_sam"
    return all(
        (executable_root / name).is_file()
        and os.access(executable_root / name, os.X_OK)
        for name in LIO_EXECUTABLES
    )


def qos_profile(*, reliability: int, depth: int) -> str:
    return (
        "- history: 1\n"
        f"  depth: {depth}\n"
        f"  reliability: {reliability}\n"
        "  durability: 2\n"
        "  deadline:\n"
        "    sec: 9223372036\n"
        "    nsec: 854775807\n"
        "  lifespan:\n"
        "    sec: 9223372036\n"
        "    nsec: 854775807\n"
        "  liveliness: 1\n"
        "  liveliness_lease_duration:\n"
        "    sec: 9223372036\n"
        "    nsec: 854775807\n"
        "  avoid_ros_namespace_conventions: false"
    )


def make_gps_odometry(
    dataset: MappingDataset,
    index: int,
) -> Odometry:
    message = Odometry()
    stamp = int(dataset.stamp_ns[index])
    message.header.stamp.sec = stamp // 1_000_000_000
    message.header.stamp.nanosec = stamp % 1_000_000_000
    message.header.frame_id = "map"
    message.child_frame_id = "lidar_top"
    # LIO-SAM works in an origin-relative z frame. Absolute ellipsoid height is
    # restored only when packaging the final Autoware PCD and course.
    message.pose.pose.position.x = float(dataset.lidar_xyz_m[index, 0])
    message.pose.pose.position.y = float(dataset.lidar_xyz_m[index, 1])
    message.pose.pose.position.z = float(
        dataset.lidar_xyz_m[index, 2] - dataset.origin_altitude_m
    )
    quaternion = rpy_to_quaternion_values(
        float(dataset.roll_rad[index]),
        float(dataset.pitch_rad[index]),
        float(dataset.yaw_rad[index]),
    )
    message.pose.pose.orientation = Quaternion(
        x=quaternion[0], y=quaternion[1], z=quaternion[2], w=quaternion[3]
    )
    message.pose.covariance[0] = float(dataset.east_stddev_m[index] ** 2)
    message.pose.covariance[7] = float(dataset.north_stddev_m[index] ** 2)
    message.pose.covariance[14] = float(dataset.up_stddev_m[index] ** 2)
    message.pose.covariance[21] = math.pi**2
    message.pose.covariance[28] = math.pi**2
    message.pose.covariance[35] = math.radians(LIO_HEADING_STDDEV_DEG) ** 2
    return message


def write_lio_derived_bag(
    *,
    dataset: MappingDataset,
    output_bag: Path,
) -> dict:
    if output_bag.exists():
        raise FileExistsError(f"refusing to replace derived bag: {output_bag}")
    output_bag.parent.mkdir(parents=True, exist_ok=True)

    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=str(dataset.bag_dir), storage_id="sqlite3"),
        rosbag2_py.ConverterOptions(
            input_serialization_format="cdr", output_serialization_format="cdr"
        ),
    )
    source_metadata = {
        item.name: item for item in reader.get_all_topics_and_types()
    }
    message_types = {
        topic: get_message(metadata.type)
        for topic, metadata in source_metadata.items()
    }
    writer = rosbag2_py.SequentialWriter()
    writer.open(
        rosbag2_py.StorageOptions(uri=str(output_bag), storage_id="sqlite3"),
        rosbag2_py.ConverterOptions(
            input_serialization_format="cdr", output_serialization_format="cdr"
        ),
    )
    writer.create_topic(
        rosbag2_py.TopicMetadata(
            name=LIDAR_TOPIC,
            type="sensor_msgs/msg/PointCloud2",
            serialization_format="cdr",
            offered_qos_profiles=qos_profile(reliability=2, depth=5),
        )
    )
    writer.create_topic(
        rosbag2_py.TopicMetadata(
            name="/mapping/imu",
            type="sensor_msgs/msg/Imu",
            serialization_format="cdr",
            offered_qos_profiles=qos_profile(reliability=2, depth=2000),
        )
    )
    writer.create_topic(
        rosbag2_py.TopicMetadata(
            name="/odometry/gps",
            type="nav_msgs/msg/Odometry",
            serialization_format="cdr",
            offered_qos_profiles=qos_profile(reliability=1, depth=200),
        )
    )

    epoch_index = {
        int(value): index for index, value in enumerate(dataset.stamp_ns.tolist())
    }
    source_s = dataset.stamp_ns.astype(np.float64) * 1e-9
    source_yaw = np.unwrap(dataset.yaw_rad)
    audited_nmea_rejections = {
        (
            int(item["header_stamp_ns"]),
            str(item["sentence_sha256"]),
        )
        for item in dataset.nmea_rejections
    }
    counts = {"lidar": 0, "imu": 0, "gps": 0, "nmea_rejected": 0}
    while reader.has_next():
        topic, serialized, storage_stamp = reader.read_next()
        if topic == LIDAR_TOPIC:
            writer.write(LIDAR_TOPIC, serialized, storage_stamp)
            counts["lidar"] += 1
        elif topic == IMU_TOPIC:
            message = deserialize_message(serialized, message_types[topic])
            roll, pitch, _ = (
                float(value) for value in quaternion_to_rpy(message.orientation)
            )
            yaw = float(
                np.interp(stamp_ns(message.header) * 1e-9, source_s, source_yaw)
            )
            quaternion = rpy_to_quaternion_values(roll, pitch, yaw)
            message.orientation.x = quaternion[0]
            message.orientation.y = quaternion[1]
            message.orientation.z = quaternion[2]
            message.orientation.w = quaternion[3]
            writer.write("/mapping/imu", serialize_message(message), storage_stamp)
            counts["imu"] += 1
        elif topic == NMEA_TOPIC:
            message = deserialize_message(serialized, message_types[topic])
            try:
                gga = parse_gga(message, storage_stamp)
            except ValueError:
                encoded = message.sentence.encode("utf-8", errors="replace")
                rejection_key = (
                    stamp_ns(message.header),
                    hashlib.sha256(encoded).hexdigest(),
                )
                if rejection_key not in audited_nmea_rejections:
                    raise
                counts["nmea_rejected"] += 1
                continue
            if gga is None:
                continue
            index = epoch_index.get(gga.stamp_ns)
            if index is None:
                raise ValueError("derived GPS epoch is absent from the paired dataset")
            writer.write(
                "/odometry/gps",
                serialize_message(make_gps_odometry(dataset, index)),
                storage_stamp,
            )
            counts["gps"] += 1
    if counts["nmea_rejected"] != len(audited_nmea_rejections):
        raise ValueError("derived LIO bag did not consume every audited NMEA rejection")
    del writer

    metadata = output_bag / "metadata.yaml"
    database_files = sorted(output_bag.glob("*.db3"))
    if not metadata.is_file() or not database_files:
        raise ValueError("derived LIO bag did not seal correctly")
    return {
        "status": "PASS",
        "counts": counts,
        "nmea_rejections": dataset.nmea_rejections,
        "files": {
            path.name: {
                "size_bytes": path.stat().st_size,
                "sha256": sha256_file(path),
            }
            for path in [metadata, *database_files]
        },
        "imu_heading": (
            "original IMU roll/pitch and angular/linear measurements; "
            "yaw replaced by interpolated G90 THS vehicle heading"
        ),
        "gps": (
            "LocalCartesianUTM origin-relative lidar position with GST covariance"
        ),
    }


def _start_process(
    command: list[str],
    *,
    log_path: Path,
    environment: dict[str, str],
) -> tuple[subprocess.Popen, object]:
    stream = log_path.open("wb")
    process = subprocess.Popen(
        command,
        stdout=stream,
        stderr=subprocess.STDOUT,
        env=environment,
        start_new_session=True,
    )
    return process, stream


def _stop_processes(processes: list[tuple[str, subprocess.Popen, object]]) -> None:
    for _, process, _ in reversed(processes):
        if process.poll() is None:
            try:
                os.killpg(process.pid, signal.SIGINT)
            except ProcessLookupError:
                pass
    deadline = time.monotonic() + 15.0
    for _, process, _ in reversed(processes):
        remaining = max(0.0, deadline - time.monotonic())
        try:
            process.wait(timeout=remaining)
        except subprocess.TimeoutExpired:
            try:
                os.killpg(process.pid, signal.SIGTERM)
            except ProcessLookupError:
                pass
            try:
                process.wait(timeout=5.0)
            except subprocess.TimeoutExpired:
                # The process belongs to this invocation, and SIGKILL is the
                # final bounded cleanup only after SIGINT and SIGTERM.
                try:
                    os.killpg(process.pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass
                process.wait(timeout=5.0)
    for _, _, stream in processes:
        stream.close()


def run_lio_sam(
    *,
    derived_bag: Path,
    work_root: Path,
    parameter_file: Path,
    ros_domain_id: int,
) -> dict:
    if work_root.exists():
        raise FileExistsError(f"refusing to replace LIO work output: {work_root}")
    logs = work_root / "logs"
    logs.mkdir(parents=True)
    ros_logs = logs / "ros"
    ros_logs.mkdir()
    environment = os.environ.copy()
    environment.update(
        {
            "ROS_DOMAIN_ID": str(ros_domain_id),
            "ROS_LOG_DIR": str(ros_logs),
            "RCUTILS_COLORIZED_OUTPUT": "0",
            "RCUTILS_CONSOLE_OUTPUT_FORMAT": "[{severity}] [{name}]: {message}",
            # LIO-SAM concatenates HOME and the save service destination.
            "HOME": str(work_root),
        }
    )
    commands = [
        (
            "imu_preintegration",
            [
                "ros2",
                "run",
                "lio_sam",
                "lio_sam_imuPreintegration",
                "--ros-args",
                "--params-file",
                str(parameter_file),
            ],
        ),
        (
            "image_projection",
            [
                "ros2",
                "run",
                "lio_sam",
                "lio_sam_imageProjection",
                "--ros-args",
                "--params-file",
                str(parameter_file),
            ],
        ),
        (
            "feature_extraction",
            [
                "ros2",
                "run",
                "lio_sam",
                "lio_sam_featureExtraction",
                "--ros-args",
                "--params-file",
                str(parameter_file),
            ],
        ),
        (
            "map_optimization",
            [
                "ros2",
                "run",
                "lio_sam",
                "lio_sam_mapOptimization",
                "--ros-args",
                "--params-file",
                str(parameter_file),
            ],
        ),
        (
            "static_tf",
            [
                "ros2",
                "run",
                "tf2_ros",
                "static_transform_publisher",
                "--x",
                "0.280",
                "--y",
                "0.0",
                "--z",
                "0.3465",
                "--roll",
                "0.0",
                "--pitch",
                "0.0",
                "--yaw",
                "0.0",
                "--frame-id",
                "base_link",
                "--child-frame-id",
                "lidar_top",
            ],
        ),
    ]
    owned: list[tuple[str, subprocess.Popen, object]] = []
    run_record = {"commands": {name: command for name, command in commands}}
    try:
        for name, command in commands:
            process, stream = _start_process(
                command,
                log_path=logs / f"{name}.log",
                environment=environment,
            )
            owned.append((name, process, stream))
        time.sleep(5.0)
        early = {
            name: process.returncode
            for name, process, _ in owned[:4]
            if process.poll() is not None
        }
        if early:
            raise RuntimeError(f"LIO-SAM processing node exited early: {early}")

        playback_command = [
            "ros2",
            "bag",
            "play",
            str(derived_bag),
            "--clock",
            "100",
            "--rate",
            "0.5",
            "--read-ahead-queue-size",
            "10000",
        ]
        run_record["playback_command"] = playback_command
        with (logs / "bag_play.log").open("wb") as stream:
            playback = subprocess.run(
                playback_command,
                stdout=stream,
                stderr=subprocess.STDOUT,
                env=environment,
            )
        if playback.returncode != 0:
            raise RuntimeError(f"ros2 bag play failed: {playback.returncode}")
        time.sleep(12.0)
        early = {
            name: process.returncode
            for name, process, _ in owned[:4]
            if process.poll() is not None
        }
        if early:
            raise RuntimeError(f"LIO-SAM node exited after playback: {early}")

        service_command = [
            "ros2",
            "service",
            "call",
            "/lio_sam/save_map",
            "lio_sam/srv/SaveMap",
            "{resolution: 0.2, destination: '/saved_map'}",
        ]
        run_record["save_command"] = service_command
        with (logs / "save_map.log").open("wb") as stream:
            service = subprocess.run(
                service_command,
                stdout=stream,
                stderr=subprocess.STDOUT,
                env=environment,
                timeout=180,
            )
        if service.returncode != 0:
            raise RuntimeError(f"LIO-SAM save service failed: {service.returncode}")
        saved_map = work_root / "saved_map"
        required = [
            saved_map / "GlobalMap.pcd",
            saved_map / "transformations.pcd",
        ]
        if any(not path.is_file() or path.stat().st_size == 0 for path in required):
            raise RuntimeError("LIO-SAM did not produce GlobalMap/transformations PCD")
        run_record.update(
            {
                "status": "PASS",
                "saved_map": str(saved_map),
                "outputs": {
                    path.name: {
                        "size_bytes": path.stat().st_size,
                        "sha256": sha256_file(path),
                    }
                    for path in required
                },
            }
        )
    except Exception as error:
        run_record.update({"status": "FAIL", "error": str(error)})
        raise
    finally:
        _stop_processes(owned)
        atomic_json(work_root / "run_manifest.json", run_record)
    return run_record


def load_lio_result(
    *,
    dataset: MappingDataset,
    saved_map: Path,
    voxel_m: float,
) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray, dict]:
    global_structured = read_binary_pcd(saved_map / "GlobalMap.pcd")
    points = structured_pcd_to_xyzi(global_structured)
    points[:, 2] += dataset.origin_altitude_m
    points = voxel_center_nearest(points, voxel_m)

    transforms = read_binary_pcd(saved_map / "transformations.pcd")
    required = {"x", "y", "z", "roll", "pitch", "yaw", "time"}
    if not required.issubset(set(transforms.dtype.names or ())):
        raise ValueError(
            f"LIO transformations PCD fields are incomplete: {transforms.dtype.names}"
        )
    time_seconds = np.asarray(transforms["time"], dtype=np.float64)
    if float(np.median(time_seconds)) > 1e8:
        stamps_ns = np.rint(time_seconds * 1e9).astype(np.int64)
    else:
        stamps_ns = (
            int(dataset.stamp_ns[0])
            + np.rint(time_seconds * 1e9).astype(np.int64)
        )
    lidar_xyz = np.column_stack(
        (
            np.asarray(transforms["x"], dtype=np.float64),
            np.asarray(transforms["y"], dtype=np.float64),
            np.asarray(transforms["z"], dtype=np.float64),
        )
    )
    rpy = np.column_stack(
        (
            np.asarray(transforms["roll"], dtype=np.float64),
            np.asarray(transforms["pitch"], dtype=np.float64),
            np.asarray(transforms["yaw"], dtype=np.float64),
        )
    )
    base_xyz = np.empty_like(lidar_xyz)
    for index in range(len(lidar_xyz)):
        base_xyz[index] = (
            lidar_xyz[index]
            - rotation_matrix(*rpy[index]) @ BASE_TO_LIDAR
        )
    base_xyz[:, 2] += dataset.origin_altitude_m
    finite = (
        np.isfinite(base_xyz).all(axis=1)
        & np.isfinite(rpy).all(axis=1)
        & (stamps_ns >= dataset.stamp_ns[0])
        & (stamps_ns <= dataset.stamp_ns[-1] + 1_000_000_000)
    )
    stamps_ns = stamps_ns[finite]
    base_xyz = base_xyz[finite]
    rpy = rpy[finite]
    if len(base_xyz) < 2:
        raise ValueError("LIO-SAM produced fewer than two finite keyframe poses")
    metrics = {
        "global_map_input_points": int(len(global_structured)),
        "global_map_output_points": int(len(points)),
        "keyframes": int(len(base_xyz)),
        "voxel_m": voxel_m,
        "absolute_z_restoration_m": dataset.origin_altitude_m,
        "source": "LIO-SAM GlobalMap.pcd and transformations.pcd",
    }
    return points, stamps_ns, base_xyz, rpy, metrics
