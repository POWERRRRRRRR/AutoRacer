#!/usr/bin/env python3
"""Shared offline map production primitives for Autoracer RC."""

from __future__ import annotations

import collections
import csv
from dataclasses import dataclass
import hashlib
import json
import math
from pathlib import Path
import re
import struct
from typing import Iterable, Sequence

import numpy as np
from pointcloud_boundaries import extract_boundaries, write_boundary_evidence
from PIL import Image, ImageDraw
from pyproj import CRS, Transformer
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from scipy.spatial import cKDTree
import yaml


LIDAR_TOPIC = "/sensing/lidar/raw/pointcloud"
IMU_TOPIC = "/sensing/imu/raw/imu_data"
NMEA_TOPIC = "/g90/raw/nmea_sentence"
TF_STATIC_TOPIC = "/tf_static"
REQUIRED_TOPICS = {
    LIDAR_TOPIC: "sensor_msgs/msg/PointCloud2",
    IMU_TOPIC: "sensor_msgs/msg/Imu",
    NMEA_TOPIC: "nmea_msgs/msg/Sentence",
    TF_STATIC_TOPIC: "tf2_msgs/msg/TFMessage",
}

USABLE_GGA_QUALITIES = {4, 5}
MAX_EPOCH_MISMATCH_S = 0.05

# Approved geometry in base_link: x forward, y left, z up.
BASE_TO_LIDAR = np.array([0.280, 0.000, 0.3465], dtype=np.float64)
BASE_TO_IMU = np.array([0.200, 0.000, 0.240], dtype=np.float64)
BASE_TO_GNSS = np.array([0.280, 0.140, 0.240], dtype=np.float64)

COURSE_COLUMNS = (
    "s",
    "x",
    "y",
    "z",
    "yaw",
    "curvature",
    "left_offset",
    "right_offset",
    "target_velocity",
    "target_acceleration",
)


@dataclass(frozen=True)
class Gga:
    stamp_ns: int
    storage_stamp_ns: int
    utc: str
    latitude_deg: float
    longitude_deg: float
    altitude_ellipsoid_m: float
    quality: int
    satellites: int
    hdop: float
    differential_age_s: float
    station_id: str


@dataclass(frozen=True)
class Gst:
    stamp_ns: int
    utc: str
    north_stddev_m: float
    east_stddev_m: float
    up_stddev_m: float


@dataclass(frozen=True)
class Ths:
    stamp_ns: int
    heading_true_deg: float
    mode: str


@dataclass
class MappingDataset:
    bag_dir: Path
    session_dir: Path
    source_hashes: dict[str, str]
    topic_types: dict[str, str]
    topic_counts: dict[str, int]
    nmea_rejections: list[dict]
    tf_static: list[dict]
    stamp_ns: np.ndarray
    storage_stamp_ns: np.ndarray
    latitude_deg: np.ndarray
    longitude_deg: np.ndarray
    altitude_ellipsoid_m: np.ndarray
    quality: np.ndarray
    satellites: np.ndarray
    hdop: np.ndarray
    differential_age_s: np.ndarray
    station_id: list[str]
    north_stddev_m: np.ndarray
    east_stddev_m: np.ndarray
    up_stddev_m: np.ndarray
    heading_true_deg: np.ndarray
    roll_rad: np.ndarray
    pitch_rad: np.ndarray
    yaw_rad: np.ndarray
    gnss_xyz_m: np.ndarray
    base_xyz_m: np.ndarray
    lidar_xyz_m: np.ndarray
    imu_stamp_ns: np.ndarray
    imu_roll_rad: np.ndarray
    imu_pitch_rad: np.ndarray
    projector: dict

    @property
    def origin_altitude_m(self) -> float:
        return float(self.projector["map_origin"]["altitude_ellipsoid_m"])

    def interpolate_pose(self, target_stamp_ns: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        target_s = np.asarray(target_stamp_ns, dtype=np.float64) * 1e-9
        source_s = self.stamp_ns.astype(np.float64) * 1e-9
        positions = np.column_stack(
            [
                np.interp(target_s, source_s, self.base_xyz_m[:, axis])
                for axis in range(3)
            ]
        )
        roll = np.interp(
            target_s,
            self.imu_stamp_ns.astype(np.float64) * 1e-9,
            self.imu_roll_rad,
        )
        pitch = np.interp(
            target_s,
            self.imu_stamp_ns.astype(np.float64) * 1e-9,
            self.imu_pitch_rad,
        )
        yaw = np.interp(target_s, source_s, np.unwrap(self.yaw_rad))
        return positions, np.column_stack((roll, pitch, yaw))


def sha256_file(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def atomic_json(path: Path, value: object) -> None:
    temporary = path.with_name(path.name + ".tmp")
    temporary.write_text(
        json.dumps(value, ensure_ascii=False, indent=2, sort_keys=True) + "\n",
        encoding="utf-8",
    )
    temporary.replace(path)


def atomic_text(path: Path, value: str) -> None:
    temporary = path.with_name(path.name + ".tmp")
    temporary.write_text(value, encoding="utf-8")
    temporary.replace(path)


def wrap_angle(value):
    return (value + math.pi) % (2.0 * math.pi) - math.pi


def stamp_ns(header) -> int:
    return int(header.stamp.sec) * 1_000_000_000 + int(header.stamp.nanosec)


def quaternion_to_rpy(quaternion) -> tuple[float, float, float]:
    x = float(quaternion.x)
    y = float(quaternion.y)
    z = float(quaternion.z)
    w = float(quaternion.w)
    norm = math.sqrt(x * x + y * y + z * z + w * w)
    if norm <= 0.0 or not math.isfinite(norm):
        raise ValueError("invalid zero or non-finite IMU quaternion")
    x, y, z, w = x / norm, y / norm, z / norm, w / norm
    sin_roll = 2.0 * (w * x + y * z)
    cos_roll = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sin_roll, cos_roll)
    sin_pitch = 2.0 * (w * y - z * x)
    pitch = math.asin(max(-1.0, min(1.0, sin_pitch)))
    sin_yaw = 2.0 * (w * z + x * y)
    cos_yaw = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(sin_yaw, cos_yaw)
    return roll, pitch, yaw


def rpy_to_quaternion_values(roll: float, pitch: float, yaw: float) -> tuple[float, ...]:
    cr = math.cos(roll / 2.0)
    sr = math.sin(roll / 2.0)
    cp = math.cos(pitch / 2.0)
    sp = math.sin(pitch / 2.0)
    cy = math.cos(yaw / 2.0)
    sy = math.sin(yaw / 2.0)
    return (
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
        cr * cp * cy + sr * sp * sy,
    )


def rotation_matrix(roll: float, pitch: float, yaw: float) -> np.ndarray:
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return np.array(
        [
            [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr],
        ],
        dtype=np.float64,
    )


def apply_rpy_batch(vectors: np.ndarray, rpy: np.ndarray) -> np.ndarray:
    roll = rpy[:, 0]
    pitch = rpy[:, 1]
    yaw = rpy[:, 2]
    cr, sr = np.cos(roll), np.sin(roll)
    cp, sp = np.cos(pitch), np.sin(pitch)
    cy, sy = np.cos(yaw), np.sin(yaw)
    x, y, z = vectors[:, 0], vectors[:, 1], vectors[:, 2]
    output = np.empty_like(vectors, dtype=np.float64)
    output[:, 0] = (
        cy * cp * x
        + (cy * sp * sr - sy * cr) * y
        + (cy * sp * cr + sy * sr) * z
    )
    output[:, 1] = (
        sy * cp * x
        + (sy * sp * sr + cy * cr) * y
        + (sy * sp * cr - cy * sr) * z
    )
    output[:, 2] = -sp * x + cp * sr * y + cp * cr * z
    return output


def parse_coordinate(value: str, hemisphere: str, degree_digits: int) -> float:
    if not value:
        raise ValueError("empty NMEA coordinate")
    degrees = int(value[:degree_digits])
    minutes = float(value[degree_digits:])
    output = degrees + minutes / 60.0
    if hemisphere in {"S", "W"}:
        output = -output
    return output


def sentence_fields(sentence: str) -> list[str]:
    payload = sentence.strip()
    if not payload.startswith("$") or "*" not in payload:
        raise ValueError(f"invalid NMEA framing: {sentence!r}")
    body, checksum_text = payload[1:].split("*", 1)
    checksum = 0
    for byte in body.encode("ascii"):
        checksum ^= byte
    if checksum != int(checksum_text[:2], 16):
        raise ValueError("NMEA checksum mismatch")
    return body.split(",")


def parse_gga(message, storage_stamp_ns: int) -> Gga | None:
    fields = sentence_fields(message.sentence)
    if len(fields[0]) < 5 or fields[0][2:] != "GGA":
        return None
    if len(fields) < 15:
        raise ValueError("short GGA sentence")
    quality = int(fields[6] or 0)
    if quality not in USABLE_GGA_QUALITIES:
        return None
    if any(not fields[index] for index in (1, 2, 3, 4, 5, 9, 11, 13, 14)):
        raise ValueError("incomplete usable GGA sentence")
    return Gga(
        stamp_ns=stamp_ns(message.header),
        storage_stamp_ns=int(storage_stamp_ns),
        utc=fields[1],
        latitude_deg=parse_coordinate(fields[2], fields[3], 2),
        longitude_deg=parse_coordinate(fields[4], fields[5], 3),
        altitude_ellipsoid_m=float(fields[9]) + float(fields[11]),
        quality=quality,
        satellites=int(fields[7] or 0),
        hdop=float(fields[8]) if fields[8] else math.nan,
        differential_age_s=float(fields[13]),
        station_id=fields[14],
    )


def parse_gst(message) -> Gst | None:
    fields = sentence_fields(message.sentence)
    if len(fields[0]) < 5 or fields[0][2:] != "GST":
        return None
    if len(fields) < 9 or any(not fields[index] for index in (1, 6, 7, 8)):
        return None
    return Gst(
        stamp_ns=stamp_ns(message.header),
        utc=fields[1],
        north_stddev_m=float(fields[6]),
        east_stddev_m=float(fields[7]),
        up_stddev_m=float(fields[8]),
    )


def parse_ths(message) -> Ths | None:
    fields = sentence_fields(message.sentence)
    if len(fields[0]) < 5 or fields[0][2:] != "THS":
        return None
    if len(fields) < 3 or not fields[1] or fields[2] != "A":
        return None
    return Ths(
        stamp_ns=stamp_ns(message.header),
        heading_true_deg=float(fields[1]) % 360.0,
        mode=fields[2],
    )


def vehicle_yaw_enu_rad(
    heading_true_deg: float, heading_mount_offset_deg: float
) -> float:
    # Navigation heading is clockwise from north. The mount offset is the
    # approved effective correction from the reported THS direction to vehicle
    # +X; it is explicit so offline production cannot drift from product config.
    return wrap_angle(
        math.pi / 2.0
        - math.radians(heading_true_deg)
        + math.radians(heading_mount_offset_deg)
    )


def nearest_timestamp_item(items: Sequence, target_ns: int, maximum_ns: int):
    stamps = np.fromiter((item.stamp_ns for item in items), dtype=np.int64)
    index = int(np.searchsorted(stamps, target_ns))
    candidates = []
    if index < len(items):
        candidates.append(items[index])
    if index > 0:
        candidates.append(items[index - 1])
    if not candidates:
        raise ValueError("empty timestamp sequence")
    result = min(candidates, key=lambda item: abs(item.stamp_ns - target_ns))
    mismatch = abs(result.stamp_ns - target_ns)
    if mismatch > maximum_ns:
        raise ValueError(f"epoch mismatch {mismatch / 1e9:.6f}s")
    return result


def _source_hashes(bag_dir: Path) -> dict[str, str]:
    paths = [bag_dir / "metadata.yaml", *sorted(bag_dir.glob("*.db3"))]
    if any(not path.is_file() for path in paths) or len(paths) < 2:
        raise ValueError(f"incomplete rosbag2 directory: {bag_dir}")
    return {
        str(path.relative_to(bag_dir.parent.parent)): sha256_file(path)
        for path in paths
    }


def load_mapping_dataset(
    bag_dir: Path, *, heading_mount_offset_deg: float
) -> MappingDataset:
    bag_dir = bag_dir.resolve()
    if (
        not math.isfinite(heading_mount_offset_deg)
        or not -180.0 <= heading_mount_offset_deg <= 180.0
    ):
        raise ValueError(
            "heading_mount_offset_deg must be finite and within [-180, 180]"
        )
    metadata_path = bag_dir / "metadata.yaml"
    if not metadata_path.is_file():
        raise FileNotFoundError(f"rosbag metadata is missing: {metadata_path}")

    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=str(bag_dir), storage_id="sqlite3"),
        rosbag2_py.ConverterOptions(
            input_serialization_format="cdr", output_serialization_format="cdr"
        ),
    )
    topic_types = {
        item.name: item.type for item in reader.get_all_topics_and_types()
    }
    for topic, expected_type in REQUIRED_TOPICS.items():
        if topic_types.get(topic) != expected_type:
            raise ValueError(
                f"required topic/type mismatch: {topic} "
                f"expected={expected_type} actual={topic_types.get(topic)}"
            )
    message_types = {
        topic: get_message(type_name) for topic, type_name in topic_types.items()
    }

    ggas: list[Gga] = []
    gsts: list[Gst] = []
    ths_samples: list[Ths] = []
    imu_stamps: list[int] = []
    imu_roll: list[float] = []
    imu_pitch: list[float] = []
    tf_static: list[dict] = []
    nmea_rejections: list[dict] = []
    counts = collections.Counter()

    while reader.has_next():
        topic, serialized, storage_stamp = reader.read_next()
        counts[topic] += 1
        if topic not in {NMEA_TOPIC, IMU_TOPIC, TF_STATIC_TOPIC}:
            continue
        message = deserialize_message(serialized, message_types[topic])
        if topic == NMEA_TOPIC:
            try:
                sentence_fields(message.sentence)
            except ValueError:
                # The serial line reader can publish an isolated mid-sentence
                # fragment. It has no NMEA identity and cannot contribute an
                # epoch, so retain an auditable rejection instead of inventing
                # the missing prefix or failing otherwise valid adjacent data.
                if message.sentence.strip().startswith("$"):
                    raise
                encoded = message.sentence.encode("utf-8", errors="replace")
                nmea_rejections.append(
                    {
                        "header_stamp_ns": stamp_ns(message.header),
                        "storage_stamp_ns": int(storage_stamp),
                        "reason": "missing_nmea_start_delimiter",
                        "sentence_length": len(message.sentence),
                        "sentence_sha256": hashlib.sha256(encoded).hexdigest(),
                    }
                )
                continue
            for parser, output in (
                (parse_gga, ggas),
                (parse_gst, gsts),
                (parse_ths, ths_samples),
            ):
                parsed = (
                    parser(message, storage_stamp)
                    if parser is parse_gga
                    else parser(message)
                )
                if parsed is not None:
                    output.append(parsed)
        elif topic == IMU_TOPIC:
            roll, pitch, _ = quaternion_to_rpy(message.orientation)
            imu_stamps.append(stamp_ns(message.header))
            imu_roll.append(roll)
            imu_pitch.append(pitch)
        else:
            for transform in message.transforms:
                tf_static.append(
                    {
                        "parent": transform.header.frame_id,
                        "child": transform.child_frame_id,
                        "translation": [
                            transform.transform.translation.x,
                            transform.transform.translation.y,
                            transform.transform.translation.z,
                        ],
                        "rotation": [
                            transform.transform.rotation.x,
                            transform.transform.rotation.y,
                            transform.transform.rotation.z,
                            transform.transform.rotation.w,
                        ],
                    }
                )

    if len(ggas) < 2 or len(gsts) < 2 or len(ths_samples) < 2:
        raise ValueError("bag lacks usable GGA/GST/THS epochs")
    if len(imu_stamps) < 2:
        raise ValueError("bag lacks usable IMU orientation samples")
    ggas.sort(key=lambda item: item.stamp_ns)
    gsts.sort(key=lambda item: item.stamp_ns)
    ths_samples.sort(key=lambda item: item.stamp_ns)
    maximum_ns = round(MAX_EPOCH_MISMATCH_S * 1e9)

    origin = ggas[0]
    zone = int((origin.longitude_deg + 180.0) // 6.0) + 1
    epsg = 32600 + zone if origin.latitude_deg >= 0.0 else 32700 + zone
    transformer = Transformer.from_crs(
        CRS.from_epsg(4326), CRS.from_epsg(epsg), always_xy=True
    )
    origin_east, origin_north = transformer.transform(
        origin.longitude_deg, origin.latitude_deg
    )

    imu_stamps_array = np.asarray(imu_stamps, dtype=np.int64)
    imu_order = np.argsort(imu_stamps_array)
    imu_stamps_array = imu_stamps_array[imu_order]
    imu_roll_array = np.unwrap(np.asarray(imu_roll, dtype=np.float64)[imu_order])
    imu_pitch_array = np.unwrap(np.asarray(imu_pitch, dtype=np.float64)[imu_order])
    imu_s = imu_stamps_array.astype(np.float64) * 1e-9

    rows = []
    for gga in ggas:
        gst = nearest_timestamp_item(gsts, gga.stamp_ns, maximum_ns)
        ths = nearest_timestamp_item(ths_samples, gga.stamp_ns, maximum_ns)
        sample_s = gga.stamp_ns * 1e-9
        roll = float(np.interp(sample_s, imu_s, imu_roll_array))
        pitch = float(np.interp(sample_s, imu_s, imu_pitch_array))
        yaw = vehicle_yaw_enu_rad(
            ths.heading_true_deg, heading_mount_offset_deg
        )
        rotation = rotation_matrix(roll, pitch, yaw)
        east, north = transformer.transform(gga.longitude_deg, gga.latitude_deg)
        gnss = np.array(
            [east - origin_east, north - origin_north, gga.altitude_ellipsoid_m],
            dtype=np.float64,
        )
        base = gnss - rotation @ BASE_TO_GNSS
        lidar = base + rotation @ BASE_TO_LIDAR
        rows.append((gga, gst, ths, roll, pitch, yaw, gnss, base, lidar))

    def array_of(getter, dtype=np.float64):
        return np.asarray([getter(row) for row in rows], dtype=dtype)

    session_dir = (
        bag_dir.parent.parent
        if bag_dir.parent.name == "raw"
        else bag_dir.parent
    )
    return MappingDataset(
        bag_dir=bag_dir,
        session_dir=session_dir,
        source_hashes=_source_hashes(bag_dir),
        topic_types=topic_types,
        topic_counts={topic: int(counts[topic]) for topic in sorted(counts)},
        nmea_rejections=nmea_rejections,
        tf_static=tf_static,
        stamp_ns=array_of(lambda row: row[0].stamp_ns, np.int64),
        storage_stamp_ns=array_of(lambda row: row[0].storage_stamp_ns, np.int64),
        latitude_deg=array_of(lambda row: row[0].latitude_deg),
        longitude_deg=array_of(lambda row: row[0].longitude_deg),
        altitude_ellipsoid_m=array_of(lambda row: row[0].altitude_ellipsoid_m),
        quality=array_of(lambda row: row[0].quality, np.int64),
        satellites=array_of(lambda row: row[0].satellites, np.int64),
        hdop=array_of(lambda row: row[0].hdop),
        differential_age_s=array_of(lambda row: row[0].differential_age_s),
        station_id=[row[0].station_id for row in rows],
        north_stddev_m=array_of(lambda row: row[1].north_stddev_m),
        east_stddev_m=array_of(lambda row: row[1].east_stddev_m),
        up_stddev_m=array_of(lambda row: row[1].up_stddev_m),
        heading_true_deg=array_of(lambda row: row[2].heading_true_deg),
        roll_rad=array_of(lambda row: row[3]),
        pitch_rad=array_of(lambda row: row[4]),
        yaw_rad=array_of(lambda row: row[5]),
        gnss_xyz_m=np.vstack([row[6] for row in rows]),
        base_xyz_m=np.vstack([row[7] for row in rows]),
        lidar_xyz_m=np.vstack([row[8] for row in rows]),
        imu_stamp_ns=imu_stamps_array,
        imu_roll_rad=imu_roll_array,
        imu_pitch_rad=imu_pitch_array,
        projector={
            "projector_type": "LocalCartesianUTM",
            "vertical_datum": "WGS84",
            "utm_epsg": epsg,
            "utm_zone": zone,
            "map_origin": {
                "latitude": origin.latitude_deg,
                "longitude": origin.longitude_deg,
                "altitude_ellipsoid_m": origin.altitude_ellipsoid_m,
            },
            "heading": {
                "source": "G90 THS ANT1-to-ANT2 baseline",
                "mount_offset_deg": heading_mount_offset_deg,
                "formula": (
                    "yaw_enu=wrap(90deg-THS"
                    f"{heading_mount_offset_deg:+.1f}deg)"
                ),
            },
            "lever_arms_base_link_m": {
                "lidar_top": BASE_TO_LIDAR.tolist(),
                "imu_link": BASE_TO_IMU.tolist(),
                "gnss_link": BASE_TO_GNSS.tolist(),
            },
        },
    )


def write_dataset_evidence(dataset: MappingDataset, output_dir: Path) -> None:
    output_dir.mkdir(parents=True, exist_ok=True)
    projection = dict(dataset.projector)
    projection.update(
        {
            "status": "PASS",
            "source_session": dataset.session_dir.name,
            "source_hashes": dataset.source_hashes,
            "input_counts": {
                "gga": int(len(dataset.stamp_ns)),
                "gst": int(len(dataset.stamp_ns)),
                "ths": int(len(dataset.stamp_ns)),
                "imu": int(len(dataset.imu_stamp_ns)),
                "lidar": int(dataset.topic_counts.get(LIDAR_TOPIC, 0)),
            },
            "nmea_rejections": dataset.nmea_rejections,
            "quality_distribution": {
                str(value): int(np.sum(dataset.quality == value))
                for value in sorted(set(dataset.quality.tolist()))
            },
        }
    )
    atomic_json(output_dir / "projection_contract.json", projection)
    columns = (
        "stamp_ns",
        "quality",
        "satellites",
        "hdop",
        "differential_age_s",
        "station_id",
        "latitude_deg",
        "longitude_deg",
        "altitude_ellipsoid_m",
        "base_x",
        "base_y",
        "base_z",
        "roll_rad",
        "pitch_rad",
        "vehicle_yaw_enu_rad",
        "north_stddev_m",
        "east_stddev_m",
        "up_stddev_m",
    )
    path = output_dir / "rtk_ths_base_trajectory.csv"
    with path.open("w", newline="", encoding="ascii") as stream:
        writer = csv.DictWriter(stream, fieldnames=columns)
        writer.writeheader()
        for index in range(len(dataset.stamp_ns)):
            writer.writerow(
                {
                    "stamp_ns": int(dataset.stamp_ns[index]),
                    "quality": int(dataset.quality[index]),
                    "satellites": int(dataset.satellites[index]),
                    "hdop": f"{dataset.hdop[index]:.3f}",
                    "differential_age_s": (
                        f"{dataset.differential_age_s[index]:.3f}"
                    ),
                    "station_id": dataset.station_id[index],
                    "latitude_deg": f"{dataset.latitude_deg[index]:.10f}",
                    "longitude_deg": f"{dataset.longitude_deg[index]:.10f}",
                    "altitude_ellipsoid_m": (
                        f"{dataset.altitude_ellipsoid_m[index]:.4f}"
                    ),
                    "base_x": f"{dataset.base_xyz_m[index, 0]:.6f}",
                    "base_y": f"{dataset.base_xyz_m[index, 1]:.6f}",
                    "base_z": f"{dataset.base_xyz_m[index, 2]:.6f}",
                    "roll_rad": f"{dataset.roll_rad[index]:.9f}",
                    "pitch_rad": f"{dataset.pitch_rad[index]:.9f}",
                    "vehicle_yaw_enu_rad": f"{dataset.yaw_rad[index]:.9f}",
                    "north_stddev_m": f"{dataset.north_stddev_m[index]:.4f}",
                    "east_stddev_m": f"{dataset.east_stddev_m[index]:.4f}",
                    "up_stddev_m": f"{dataset.up_stddev_m[index]:.4f}",
                }
            )


def pointcloud_numpy(message) -> np.ndarray:
    fields = {field.name: field for field in message.fields}
    required = {
        "x": 7,
        "y": 7,
        "z": 7,
        "intensity": 7,
        "ring": 4,
        "time": 7,
    }
    for name, datatype in required.items():
        field = fields.get(name)
        if field is None or int(field.datatype) != datatype or int(field.count) != 1:
            raise ValueError(f"unsupported C32 PointCloud2 field: {name}")
    endian = ">" if message.is_bigendian else "<"
    scalar = {4: "u2", 7: "f4"}
    dtype = np.dtype(
        {
            "names": list(required),
            "formats": [endian + scalar[required[name]] for name in required],
            "offsets": [int(fields[name].offset) for name in required],
            "itemsize": int(message.point_step),
        }
    )
    count = int(message.width) * int(message.height)
    return np.frombuffer(message.data, dtype=dtype, count=count)


def voxel_center_nearest(points: np.ndarray, voxel_m: float) -> np.ndarray:
    if len(points) == 0:
        return np.empty((0, 4), dtype=np.float32)
    finite = np.isfinite(points).all(axis=1)
    points = np.asarray(points[finite], dtype=np.float32)
    if len(points) == 0:
        return points
    keys = np.floor(points[:, :3].astype(np.float64) / voxel_m).astype(np.int32)
    centers = (keys.astype(np.float64) + 0.5) * voxel_m
    distance_sq = np.sum((points[:, :3] - centers) ** 2, axis=1)
    order = np.lexsort(
        (distance_sq, keys[:, 2], keys[:, 1], keys[:, 0])
    )
    sorted_keys = keys[order]
    keep = np.ones(len(order), dtype=bool)
    keep[1:] = np.any(sorted_keys[1:] != sorted_keys[:-1], axis=1)
    return np.ascontiguousarray(points[order[keep]], dtype=np.float32)


def build_direct_map(
    dataset: MappingDataset,
    *,
    voxel_m: float,
    minimum_range_m: float,
    maximum_range_m: float,
) -> tuple[np.ndarray, dict]:
    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=str(dataset.bag_dir), storage_id="sqlite3"),
        rosbag2_py.ConverterOptions(
            input_serialization_format="cdr", output_serialization_format="cdr"
        ),
    )
    message_type = get_message(REQUIRED_TOPICS[LIDAR_TOPIC])
    chunks: list[np.ndarray] = []
    accumulator = np.empty((0, 4), dtype=np.float32)
    input_points = 0
    accepted_points = 0
    excluded_time_points = 0
    frames = 0
    first_stamp = int(dataset.stamp_ns[0])
    last_stamp = int(dataset.stamp_ns[-1])

    while reader.has_next():
        topic, serialized, _ = reader.read_next()
        if topic != LIDAR_TOPIC:
            continue
        message = deserialize_message(serialized, message_type)
        raw = pointcloud_numpy(message)
        input_points += len(raw)
        xyz = np.column_stack((raw["x"], raw["y"], raw["z"])).astype(
            np.float64, copy=False
        )
        ranges = np.linalg.norm(xyz, axis=1)
        point_stamps = (
            stamp_ns(message.header)
            + np.rint(raw["time"].astype(np.float64) * 1e9).astype(np.int64)
        )
        mask = (
            np.isfinite(xyz).all(axis=1)
            & np.isfinite(raw["intensity"])
            & np.isfinite(raw["time"])
            & (ranges >= minimum_range_m)
            & (ranges <= maximum_range_m)
            & (point_stamps >= first_stamp)
            & (point_stamps <= last_stamp)
        )
        excluded_time_points += int(
            np.sum((point_stamps < first_stamp) | (point_stamps > last_stamp))
        )
        if not np.any(mask):
            frames += 1
            continue
        xyz = xyz[mask]
        target_stamps = point_stamps[mask]
        positions, rpy = dataset.interpolate_pose(target_stamps)
        in_base = xyz + BASE_TO_LIDAR
        transformed = positions + apply_rpy_batch(in_base, rpy)
        points = np.column_stack(
            (transformed, raw["intensity"][mask].astype(np.float64))
        ).astype(np.float32)
        chunks.append(points)
        accepted_points += len(points)
        frames += 1
        if len(chunks) >= 64:
            merged = np.concatenate([accumulator, *chunks], axis=0)
            accumulator = voxel_center_nearest(merged, voxel_m)
            chunks.clear()

    if chunks:
        accumulator = voxel_center_nearest(
            np.concatenate([accumulator, *chunks], axis=0), voxel_m
        )
    if len(accumulator) == 0:
        raise ValueError("direct RTK/THS map contains no points")
    return accumulator, {
        "input_frames": frames,
        "input_points": input_points,
        "accepted_points_before_voxel": accepted_points,
        "excluded_outside_pose_time": excluded_time_points,
        "output_points": int(len(accumulator)),
        "voxel_m": voxel_m,
        "minimum_range_m": minimum_range_m,
        "maximum_range_m": maximum_range_m,
        "deskew": "per-point time with interpolated RTK/THS/IMU pose",
    }


def pcd_numpy_dtype(
    fields: list[str], sizes: list[int], types: list[str], counts: list[int]
) -> np.dtype:
    names: list[str] = []
    formats: list[object] = []
    for name, size, kind, count in zip(fields, sizes, types, counts):
        scalar = {
            ("F", 4): "<f4",
            ("F", 8): "<f8",
            ("I", 1): "<i1",
            ("I", 2): "<i2",
            ("I", 4): "<i4",
            ("U", 1): "<u1",
            ("U", 2): "<u2",
            ("U", 4): "<u4",
        }.get((kind, size))
        if scalar is None:
            raise ValueError(f"unsupported PCD scalar: type={kind} size={size}")
        names.append(name)
        formats.append(scalar if count == 1 else (scalar, (count,)))
    return np.dtype({"names": names, "formats": formats}, align=False)


def read_binary_pcd(path: Path) -> np.ndarray:
    content = path.read_bytes()
    marker = b"DATA binary\n"
    offset = content.find(marker)
    if offset < 0:
        marker = b"DATA binary\r\n"
        offset = content.find(marker)
    if offset < 0:
        raise ValueError(f"only binary PCD is supported: {path}")
    payload_offset = offset + len(marker)
    header = content[:payload_offset].decode("ascii")
    values: dict[str, list[str]] = {}
    for line in header.splitlines():
        parts = line.strip().split()
        if len(parts) >= 2:
            values[parts[0].upper()] = parts[1:]
    fields = values["FIELDS"]
    sizes = [int(value) for value in values["SIZE"]]
    types = values["TYPE"]
    counts = [int(value) for value in values.get("COUNT", ["1"] * len(fields))]
    points = int(values["POINTS"][0])
    dtype = pcd_numpy_dtype(fields, sizes, types, counts)
    expected = points * dtype.itemsize
    payload = content[payload_offset:]
    if len(payload) < expected:
        raise ValueError(
            f"PCD payload mismatch: expected={expected}, actual={len(payload)}"
        )
    return np.frombuffer(payload[:expected], dtype=dtype, count=points).copy()


def structured_pcd_to_xyzi(points: np.ndarray) -> np.ndarray:
    for name in ("x", "y", "z"):
        if name not in (points.dtype.names or ()):
            raise ValueError(f"PCD field is missing: {name}")
    output = np.empty((len(points), 4), dtype=np.float32)
    output[:, 0] = points["x"]
    output[:, 1] = points["y"]
    output[:, 2] = points["z"]
    output[:, 3] = points["intensity"] if "intensity" in points.dtype.names else 0.0
    return output[np.isfinite(output).all(axis=1)]


def write_xyzi_pcd(path: Path, points: np.ndarray) -> None:
    points = np.asarray(points, dtype=np.float32)
    if points.ndim != 2 or points.shape[1] != 4:
        raise ValueError("XYZI PCD input must have shape Nx4")
    xyzi = np.empty(
        len(points),
        dtype=np.dtype(
            [("x", "<f4"), ("y", "<f4"), ("z", "<f4"), ("intensity", "<f4")]
        ),
    )
    xyzi["x"] = points[:, 0]
    xyzi["y"] = points[:, 1]
    xyzi["z"] = points[:, 2]
    xyzi["intensity"] = points[:, 3]
    header = (
        "# .PCD v0.7 - Point Cloud Data file format\n"
        "VERSION 0.7\n"
        "FIELDS x y z intensity\n"
        "SIZE 4 4 4 4\n"
        "TYPE F F F F\n"
        "COUNT 1 1 1 1\n"
        f"WIDTH {len(xyzi)}\n"
        "HEIGHT 1\n"
        "VIEWPOINT 0 0 0 1 0 0 0\n"
        f"POINTS {len(xyzi)}\n"
        "DATA binary\n"
    ).encode("ascii")
    with path.open("wb") as stream:
        stream.write(header)
        stream.write(xyzi.tobytes())


def moving_start_index(stamps_ns: np.ndarray, xyz: np.ndarray) -> int:
    seconds = stamps_ns.astype(np.float64) * 1e-9
    moving = np.zeros(len(seconds), dtype=bool)
    for index in range(len(seconds)):
        after = int(np.searchsorted(seconds, seconds[index] + 1.0))
        if after >= len(seconds):
            break
        duration = seconds[after] - seconds[index]
        distance = np.linalg.norm(xyz[after, :2] - xyz[index, :2])
        moving[index] = duration > 0.0 and distance / duration >= 0.20
    for index in range(max(0, len(moving) - 2)):
        if moving[index] and moving[index + 1] and moving[index + 2]:
            return index
    # A LIO keyframe sequence may begin only after motion starts.
    if len(xyz) >= 2 and np.linalg.norm(xyz[-1, :2] - xyz[0, :2]) >= 1.0:
        return 0
    raise ValueError("selected trajectory has no sustained movement")


def bounded_smooth(
    points: np.ndarray, radius: int = 2, maximum_offset_m: float = 0.05
) -> np.ndarray:
    result = points.astype(np.float64, copy=True)
    if len(points) < radius * 2 + 1:
        return result
    for index in range(radius, len(points) - radius):
        average = np.mean(points[index - radius : index + radius + 1], axis=0)
        delta = average - points[index]
        magnitude = float(np.linalg.norm(delta))
        if magnitude > maximum_offset_m:
            delta *= maximum_offset_m / magnitude
        result[index] = points[index] + delta
    return result


def build_course(
    stamps_ns: np.ndarray,
    base_xyz: np.ndarray,
    *,
    interval_m: float = 0.20,
    preview_speed_mps: float = 1.0,
) -> tuple[np.ndarray, dict]:
    start = moving_start_index(stamps_ns, base_xyz)
    path = base_xyz[start:].astype(np.float64)
    distances = np.zeros(len(path), dtype=np.float64)
    distances[1:] = np.cumsum(np.linalg.norm(np.diff(path[:, :2], axis=0), axis=1))
    keep = np.concatenate(([True], np.diff(distances) > 1e-4))
    path = path[keep]
    distances = distances[keep]
    if len(path) < 2 or distances[-1] < interval_m:
        raise ValueError("moving trajectory is too short for a course")
    targets = np.arange(0.0, distances[-1], interval_m)
    if not len(targets) or distances[-1] - targets[-1] > 0.05:
        targets = np.append(targets, distances[-1])
    else:
        targets[-1] = distances[-1]
    resampled = np.column_stack(
        [np.interp(targets, distances, path[:, axis]) for axis in range(3)]
    )
    smoothed = bounded_smooth(resampled)
    s = np.zeros(len(smoothed), dtype=np.float64)
    s[1:] = np.cumsum(np.linalg.norm(np.diff(smoothed[:, :2], axis=0), axis=1))
    yaw = np.empty(len(s), dtype=np.float64)
    for index in range(len(s)):
        before = max(0, index - 1)
        after = min(len(s) - 1, index + 1)
        yaw[index] = math.atan2(
            smoothed[after, 1] - smoothed[before, 1],
            smoothed[after, 0] - smoothed[before, 0],
        )
    yaw_unwrapped = np.unwrap(yaw)
    curvature = np.zeros(len(s), dtype=np.float64)
    for index in range(1, len(s) - 1):
        ds = s[index + 1] - s[index - 1]
        if ds > 0.0:
            curvature[index] = (
                yaw_unwrapped[index + 1] - yaw_unwrapped[index - 1]
            ) / ds
    if len(s) > 2:
        curvature[0] = curvature[1]
        curvature[-1] = curvature[-2]

    lateral_limit = np.full(len(s), preview_speed_mps, dtype=np.float64)
    curved = np.abs(curvature) > 1e-6
    lateral_limit[curved] = np.minimum(
        lateral_limit[curved], np.sqrt(0.5 / np.abs(curvature[curved]))
    )
    velocity = lateral_limit.copy()
    velocity[0] = 0.0
    for index in range(1, len(velocity)):
        ds = max(0.0, s[index] - s[index - 1])
        velocity[index] = min(
            velocity[index],
            math.sqrt(max(0.0, velocity[index - 1] ** 2 + 2.0 * 0.5 * ds)),
        )
    velocity[-1] = 0.0
    for index in range(len(velocity) - 2, -1, -1):
        ds = max(0.0, s[index + 1] - s[index])
        velocity[index] = min(
            velocity[index],
            math.sqrt(max(0.0, velocity[index + 1] ** 2 + 2.0 * 0.8 * ds)),
        )
    acceleration = np.zeros(len(s), dtype=np.float64)
    for index in range(len(s) - 1):
        ds = s[index + 1] - s[index]
        if ds > 0.0:
            acceleration[index] = (
                velocity[index + 1] ** 2 - velocity[index] ** 2
            ) / (2.0 * ds)

    course = np.column_stack(
        (
            s,
            smoothed,
            np.vectorize(wrap_angle)(yaw_unwrapped),
            curvature,
            np.full(len(s), np.nan),
            np.full(len(s), np.nan),
            velocity,
            acceleration,
        )
    )
    return course, {
        "source_start_index": int(start),
        "source_points": int(len(base_xyz)),
        "course_points": int(len(course)),
        "raw_length_m": float(distances[-1]),
        "course_length_m": float(course[-1, 0]),
        "sample_interval_m": interval_m,
        "preview_max_speed_mps": preview_speed_mps,
        "preview_profile_status": "INSPECTION_ONLY_NOT_APPROVED_FOR_DRIVING",
    }


def write_course_csv(path: Path, course: np.ndarray) -> None:
    with path.open("w", newline="", encoding="ascii") as stream:
        writer = csv.writer(stream)
        writer.writerow(COURSE_COLUMNS)
        for row in course:
            writer.writerow([f"{float(value):.9f}" for value in row])


def write_selected_trajectory(
    path: Path,
    stamps_ns: np.ndarray,
    base_xyz: np.ndarray,
    rpy: np.ndarray,
    source: str,
) -> None:
    with path.open("w", newline="", encoding="ascii") as stream:
        writer = csv.writer(stream)
        writer.writerow(
            ("stamp_ns", "x", "y", "z", "roll", "pitch", "yaw", "source")
        )
        for stamp, xyz, angles in zip(stamps_ns, base_xyz, rpy):
            writer.writerow(
                (
                    int(stamp),
                    f"{xyz[0]:.9f}",
                    f"{xyz[1]:.9f}",
                    f"{xyz[2]:.9f}",
                    f"{angles[0]:.9f}",
                    f"{angles[1]:.9f}",
                    f"{wrap_angle(angles[2]):.9f}",
                    source,
                )
            )


def trajectory_consistency(
    dataset: MappingDataset,
    stamps_ns: np.ndarray,
    base_xyz: np.ndarray,
    rpy: np.ndarray,
    heading_stddev_deg: float = 10.0,
) -> dict:
    expected_xyz, expected_rpy = dataset.interpolate_pose(stamps_ns)
    position_error = np.linalg.norm(base_xyz - expected_xyz, axis=1)
    yaw_error = np.abs(
        np.vectorize(wrap_angle)(rpy[:, 2] - expected_rpy[:, 2])
    )
    epoch_seconds = (
        dataset.stamp_ns - int(dataset.stamp_ns[0])
    ).astype(np.float64) / 1e9
    selected_seconds = (
        stamps_ns - int(dataset.stamp_ns[0])
    ).astype(np.float64) / 1e9
    east_stddev = np.interp(
        selected_seconds, epoch_seconds, dataset.east_stddev_m
    )
    north_stddev = np.interp(
        selected_seconds, epoch_seconds, dataset.north_stddev_m
    )
    horizontal_stddev = np.hypot(east_stddev, north_stddev)
    position_median = float(np.median(position_error))
    position_p95 = float(np.percentile(position_error, 95.0))
    yaw_median_deg = math.degrees(float(np.median(yaw_error)))
    yaw_p95_deg = math.degrees(float(np.percentile(yaw_error, 95.0)))
    median_limit = max(1.0, 3.0 * float(np.median(horizontal_stddev)))
    p95_limit = max(2.0, 5.0 * float(np.percentile(horizontal_stddev, 95.0)))
    global_alignment_checks = {
        "median_position_error_within_gst_envelope": (
            position_median <= median_limit
        ),
        "p95_position_error_within_gst_envelope": position_p95 <= p95_limit,
        "median_yaw_error_within_ths_envelope": (
            yaw_median_deg <= heading_stddev_deg
        ),
        "p95_yaw_error_within_ths_envelope": (
            yaw_p95_deg <= 2.0 * heading_stddev_deg
        ),
    }
    return {
        "selected_points": int(len(stamps_ns)),
        "selected_path_length_m": float(
            np.sum(np.linalg.norm(np.diff(base_xyz[:, :2], axis=0), axis=1))
        ),
        "rtk_position_error_m": {
            "median": position_median,
            "p95": position_p95,
            "max": float(np.max(position_error)),
        },
        "global_alignment_gate": {
            "status": (
                "PASS" if all(global_alignment_checks.values()) else "FAIL"
            ),
            "checks": global_alignment_checks,
            "limits_m": {
                "median": median_limit,
                "p95": p95_limit,
            },
            "limits_deg": {
                "median": heading_stddev_deg,
                "p95": 2.0 * heading_stddev_deg,
            },
            "basis": (
                "selected trajectory residuals must remain within conservative "
                "envelopes derived from recorded GST horizontal uncertainty "
                "and the approved THS heading uncertainty"
            ),
        },
        "ths_yaw_error_deg": {
            "median": yaw_median_deg,
            "p95": yaw_p95_deg,
            "max": math.degrees(float(np.max(yaw_error))),
        },
        "position_tangent_heading_cross_check": (
            position_tangent_heading_cross_check(stamps_ns, base_xyz, rpy)
        ),
    }


def position_tangent_heading_cross_check(
    stamps_ns: np.ndarray,
    base_xyz: np.ndarray,
    rpy: np.ndarray,
    *,
    baseline_m: float = 1.0,
) -> dict:
    start = moving_start_index(stamps_ns, base_xyz)
    xyz = base_xyz[start:].astype(np.float64)
    yaw = np.unwrap(rpy[start:, 2].astype(np.float64))
    distance = np.zeros(len(xyz), dtype=np.float64)
    distance[1:] = np.cumsum(
        np.linalg.norm(np.diff(xyz[:, :2], axis=0), axis=1)
    )
    errors = []
    for index in range(len(xyz)):
        after = int(np.searchsorted(distance, distance[index] + baseline_m))
        if after >= len(xyz):
            break
        delta = xyz[after, :2] - xyz[index, :2]
        if float(np.linalg.norm(delta)) < baseline_m * 0.5:
            continue
        tangent = math.atan2(float(delta[1]), float(delta[0]))
        midpoint_distance = 0.5 * (distance[index] + distance[after])
        heading = float(np.interp(midpoint_distance, distance, yaw))
        errors.append(wrap_angle(heading - tangent))
    if not errors:
        raise ValueError("trajectory is too short for heading/tangent cross-check")
    error = np.asarray(errors, dtype=np.float64)
    absolute = np.abs(error)
    return {
        "baseline_m": baseline_m,
        "samples": int(len(error)),
        "median_signed_error_deg": math.degrees(float(np.median(error))),
        "median_absolute_error_deg": math.degrees(float(np.median(absolute))),
        "p95_absolute_error_deg": math.degrees(
            float(np.percentile(absolute, 95.0))
        ),
        "interpretation": (
            "Cross-check only; interpreting this as a mounting error assumes "
            "the recorded motion was forward with negligible sideslip."
        ),
    }


def map_geometry_metrics(points: np.ndarray, route_xyz: np.ndarray) -> dict:
    bounds = {
        axis: [
            float(np.min(points[:, index])),
            float(np.max(points[:, index])),
        ]
        for index, axis in enumerate(("x", "y", "z"))
    }
    path_tree = cKDTree(route_xyz[:, :2])
    path_distance, _ = path_tree.query(points[:, :2], k=1, workers=-1)
    corridor_mask = path_distance <= 20.0
    corridor = points[corridor_mask]
    if len(corridor) > 30000:
        indices = np.linspace(0, len(corridor) - 1, 30000, dtype=np.int64)
        corridor = corridor[indices]
    surface = {}
    if len(corridor) >= 20:
        tree = cKDTree(corridor[:, :3])
        sample_count = min(10000, len(corridor))
        sample_indices = np.linspace(
            0, len(corridor) - 1, sample_count, dtype=np.int64
        )
        _, neighbors = tree.query(
            corridor[sample_indices, :3], k=min(8, len(corridor)), workers=-1
        )
        local = corridor[neighbors, :3]
        centered = local - np.mean(local, axis=1, keepdims=True)
        covariance = np.einsum("nki,nkj->nij", centered, centered) / max(
            1, local.shape[1] - 1
        )
        eigenvalues = np.linalg.eigvalsh(covariance)
        residual = np.sqrt(np.maximum(0.0, eigenvalues[:, 0]))
        surface = {
            "local_surface_residual_m": {
                "median": float(np.median(residual)),
                "p95": float(np.percentile(residual, 95.0)),
            },
            "samples": int(sample_count),
        }
    return {
        "point_count": int(len(points)),
        "bounds_m": bounds,
        "within_20m_of_route_fraction": float(np.mean(corridor_mask)),
        **surface,
    }


def _metadata_record(path: Path) -> dict:
    return {
        "path": path.name,
        "size_bytes": path.stat().st_size,
        "sha256": sha256_file(path),
    }


def validate_map_id(value: str) -> str:
    if not re.fullmatch(r"[a-z0-9][a-z0-9_.-]*", value):
        raise ValueError(
            "map_id must match [a-z0-9][a-z0-9_.-]*"
        )
    return value


def package_method_result(
    *,
    method_root: Path,
    map_id: str,
    method: str,
    algorithm: dict,
    dataset: MappingDataset,
    points: np.ndarray,
    selected_stamp_ns: np.ndarray,
    selected_base_xyz: np.ndarray,
    selected_rpy: np.ndarray,
    production_metrics: dict,
    limitations: list[str],
    voxel_m: float,
    tile_resolution_m: int = 20,
) -> dict:
    validate_map_id(map_id)
    if method_root.exists():
        raise FileExistsError(f"refusing to replace method output: {method_root}")
    map_dir = method_root / "map" / map_id
    course_dir = method_root / "courses" / map_id
    evidence_dir = method_root / "evidence"
    map_dir.mkdir(parents=True)
    course_dir.mkdir(parents=True)
    evidence_dir.mkdir(parents=True)

    points = voxel_center_nearest(points, voxel_m)
    course, course_metrics = build_course(selected_stamp_ns, selected_base_xyz)
    boundaries = extract_boundaries(points, course)
    course[:, 6:8] = boundaries[1]
    boundary_path = evidence_dir / "boundary_samples.csv"
    boundary = write_boundary_evidence(boundary_path, course, boundaries)
    boundary["sha256"] = sha256_file(boundary_path)
    complete = boundary["status"] == "COMPLETE"
    selected_path = evidence_dir / "selected_base_trajectory.csv"
    write_selected_trajectory(
        selected_path,
        selected_stamp_ns,
        selected_base_xyz,
        selected_rpy,
        method,
    )
    whole_map = evidence_dir / "pointcloud_map.pcd"
    write_xyzi_pcd(whole_map, points)

    tile_x = (
        np.floor(points[:, 0] / tile_resolution_m).astype(np.int64)
        * tile_resolution_m
    )
    tile_y = (
        np.floor(points[:, 1] / tile_resolution_m).astype(np.int64)
        * tile_resolution_m
    )
    tile_keys = sorted(set(zip(tile_x.tolist(), tile_y.tolist())))
    metadata_lines = [
        f"x_resolution: {tile_resolution_m}",
        f"y_resolution: {tile_resolution_m}",
    ]
    tile_records = []
    for x_origin, y_origin in tile_keys:
        mask = (tile_x == x_origin) & (tile_y == y_origin)
        filename = f"{map_id}_{x_origin}_{y_origin}.pcd"
        path = map_dir / filename
        write_xyzi_pcd(path, points[mask])
        metadata_lines.append(f"{filename}: [{x_origin}, {y_origin}]")
        tile_records.append(
            {
                **_metadata_record(path),
                "points": int(np.sum(mask)),
                "origin": [int(x_origin), int(y_origin)],
            }
        )
    metadata_path = map_dir / "pointcloud_map_metadata.yaml"
    atomic_text(metadata_path, "\n".join(metadata_lines) + "\n")
    origin = dataset.projector["map_origin"]
    projector_path = map_dir / "map_projector_info.yaml"
    atomic_text(
        projector_path,
        "\n".join(
            (
                "projector_type: LocalCartesianUTM",
                "vertical_datum: WGS84",
                "map_origin:",
                f"  latitude: {float(origin['latitude']):.10f}",
                f"  longitude: {float(origin['longitude']):.10f}",
                "  altitude: 0.0",
                "",
            )
        ),
    )
    input_contract = {
        "schema_version": 1,
        "map_id": map_id,
        "frame_id": "map",
        "publication_status": "NOT_PUBLISHED",
        "source_session": dataset.session_dir.name,
        "source_hashes": dataset.source_hashes,
        "method": method,
        "algorithm": algorithm,
        "projector": dataset.projector,
        "selected_trajectory": (
            "the same T_map_base(t) supplies both point-cloud placement and course geometry"
        ),
        "pointcloud": {
            "format": "PCD v0.7 binary",
            "fields": ["x", "y", "z", "intensity"],
            "voxel_m": voxel_m,
            "tile_resolution_m": tile_resolution_m,
        },
        "course": {
            "schema": list(COURSE_COLUMNS),
            "profile": "inspection-only 1.0 m/s preview; not approved for driving",
        },
    }
    input_contract_path = map_dir / "input_contract.json"
    atomic_json(input_contract_path, input_contract)
    release = {
        "schema_version": 1,
        "status": "PASS",
        "scope": "offline tiled PCD structure, hashes and spatial partition",
        "map_id": map_id,
        "publication_status": "NOT_PUBLISHED",
        "tiled_map": {
            "point_count": int(len(points)),
            "tile_count": len(tile_records),
            "tile_resolution_m": tile_resolution_m,
            "metadata": _metadata_record(metadata_path),
            "tiles": tile_records,
        },
    }
    release_path = map_dir / "release_manifest.json"
    atomic_json(release_path, release)

    course_path = course_dir / "course.csv" if complete else evidence_dir / "course_for_review.csv"
    write_course_csv(course_path, course)
    reference_finite = bool(np.isfinite(course[:, [0, 1, 2, 3, 4, 5, 8, 9]]).all())
    finite = bool(np.isfinite(course).all())
    increasing = bool(np.all(np.diff(course[:, 0]) > 0.0))
    positive_offsets = bool(np.all(course[:, 6:8] > 0.0))
    speed_bounded = bool(
        np.all(course[:, 8] >= -1e-9) and np.all(course[:, 8] <= 1.0 + 1e-6)
    )
    terminal_stop = abs(float(course[-1, 8])) <= 1e-9
    common_checks = {
        "finite": finite,
        "s_strictly_increasing": increasing,
        "positive_offsets": positive_offsets,
        "speed_bounded": speed_bounded,
        "terminal_stop": terminal_stop,
    }
    course_status = "PASS" if all(common_checks.values()) else "FAIL"
    if not complete and reference_finite and increasing and speed_bounded and terminal_stop:
        course_status = "REVIEW_REQUIRED"
    course_manifest = {
        "schema_version": 2,
        "version": "rc_mapping_pcd_boundary_v1",
        "map_id": map_id,
        "frame_id": "map",
        "publication_status": "NOT_PUBLISHED",
        "assets": {
            course_path.name: {
                "rows": int(len(course)),
                "sha256": sha256_file(course_path),
            }
        },
        "map": {
            "id": map_id,
            "input_contract_sha256": sha256_file(input_contract_path),
            "pointcloud_map_metadata_sha256": sha256_file(metadata_path),
            "release_manifest_sha256": sha256_file(release_path),
            "map_projector_info_sha256": sha256_file(projector_path),
        },
        "geometry": {
            "course_length_m": float(course[-1, 0]),
            "sample_interval_m": course_metrics["sample_interval_m"],
            "boundaries": boundary,
            "source": "selected method T_map_base(t)",
        },
        "speed_profile": {
            "max_speed_mps": 1.0,
            "status": "INSPECTION_ONLY_NOT_APPROVED_FOR_DRIVING",
        },
        "validation": {
            "runtime_contract": "fixed_route_v1",
            "status": course_status,
            "checks": common_checks,
            "metrics": {
                "point_count": int(len(course)),
                "course_length_m": float(course[-1, 0]),
            },
        },
        "limitations": [
            "The recording is a short comparison run, not a complete route release.",
            "Point-cloud height changes are candidate edges requiring offline review.",
            *limitations,
        ],
    }
    course_manifest_path = course_dir / "manifest.json"
    atomic_json(course_manifest_path, course_manifest)

    consistency = trajectory_consistency(
        dataset,
        selected_stamp_ns,
        selected_base_xyz,
        selected_rpy,
        heading_stddev_deg=float(
            algorithm.get("candidate_heading_stddev_deg", 10.0)
        ),
    )
    geometry = map_geometry_metrics(points, selected_base_xyz)
    method_manifest = {
        "schema_version": 1,
        "status": (
            "FAIL" if consistency["global_alignment_gate"]["status"] != "PASS"
            else course_manifest["validation"]["status"]
        ),
        "publication_status": "NOT_PUBLISHED",
        "map_id": map_id,
        "method": method,
        "algorithm": algorithm,
        "source_session": dataset.session_dir.name,
        "outputs": {
            "map": str(map_dir.relative_to(method_root)),
            "course": str(course_dir.relative_to(method_root)),
            "boundary_evidence": str(boundary_path.relative_to(method_root)),
            "course_samples": str(course_path.relative_to(method_root)),
            "whole_map_for_inspection": str(whole_map.relative_to(method_root)),
            "selected_trajectory": str(selected_path.relative_to(method_root)),
        },
        "metrics": {
            "production": production_metrics,
            "course": course_metrics,
            "trajectory": consistency,
            "map": geometry,
        },
        "limitations": limitations,
    }
    render_map_overview(
        points=points,
        selected_xyz=selected_base_xyz,
        rtk_xyz=dataset.base_xyz_m,
        title=f"{method}: {map_id}",
        output=evidence_dir / "overview.png",
    )
    manifest_path = method_root / "method_manifest.json"
    atomic_json(manifest_path, method_manifest)
    hash_lines = []
    for path in sorted(method_root.rglob("*")):
        if path.is_file() and path.name != "all_files.sha256":
            hash_lines.append(
                f"{sha256_file(path)}  {path.relative_to(method_root)}"
            )
    atomic_text(method_root / "all_files.sha256", "\n".join(hash_lines) + "\n")
    return method_manifest


def color_for_height(value: float, low: float, high: float) -> tuple[int, int, int]:
    ratio = 0.5 if high <= low else min(1.0, max(0.0, (value - low) / (high - low)))
    if ratio < 0.5:
        blend = ratio * 2.0
        return (
            int(20 + 20 * blend),
            int(60 + 170 * blend),
            int(130 + 100 * blend),
        )
    blend = (ratio - 0.5) * 2.0
    return (
        int(40 + 215 * blend),
        int(230 + 20 * blend),
        int(230 - 180 * blend),
    )


def render_map_overview(
    *,
    points: np.ndarray,
    selected_xyz: np.ndarray,
    rtk_xyz: np.ndarray,
    title: str,
    output: Path,
) -> None:
    width, height = 1800, 900
    image = Image.new("RGB", (width, height), (8, 12, 18))
    draw = ImageDraw.Draw(image)
    if len(points) > 1_500_000:
        indices = np.linspace(0, len(points) - 1, 1_500_000, dtype=np.int64)
        points = points[indices]
    full_bounds = (
        float(np.min(points[:, 0])),
        float(np.max(points[:, 0])),
        float(np.min(points[:, 1])),
        float(np.max(points[:, 1])),
    )
    corridor_bounds = (
        float(np.min(rtk_xyz[:, 0]) - 15.0),
        float(np.max(rtk_xyz[:, 0]) + 15.0),
        float(np.min(rtk_xyz[:, 1]) - 15.0),
        float(np.max(rtk_xyz[:, 1]) + 15.0),
    )

    def draw_panel(bounds, origin_x, panel_title):
        x_min, x_max, y_min, y_max = bounds
        panel_w, panel_h = 880, 800
        scale = min(
            (panel_w - 60) / max(1e-6, x_max - x_min),
            (panel_h - 60) / max(1e-6, y_max - y_min),
        )
        x_pad = (panel_w - (x_max - x_min) * scale) / 2.0
        y_pad = (panel_h - (y_max - y_min) * scale) / 2.0

        def project(x, y):
            return (
                int(origin_x + x_pad + (x - x_min) * scale),
                int(50 + panel_h - y_pad - (y - y_min) * scale),
            )

        mask = (
            (points[:, 0] >= x_min)
            & (points[:, 0] <= x_max)
            & (points[:, 1] >= y_min)
            & (points[:, 1] <= y_max)
        )
        selected = points[mask]
        if len(selected):
            low, high = np.percentile(selected[:, 2], [2.0, 98.0])
            for point in selected:
                image.putpixel(
                    project(float(point[0]), float(point[1])),
                    color_for_height(float(point[2]), float(low), float(high)),
                )
        draw.line(
            [project(float(x), float(y)) for x, y in rtk_xyz[:, :2]],
            fill=(30, 255, 80),
            width=3,
        )
        draw.line(
            [project(float(x), float(y)) for x, y in selected_xyz[:, :2]],
            fill=(255, 50, 50),
            width=3,
        )
        draw.rectangle(
            (origin_x, 50, origin_x + panel_w - 1, 50 + panel_h - 1),
            outline=(180, 180, 180),
        )
        draw.text((origin_x + 12, 60), panel_title, fill=(255, 255, 255))
        draw.text(
            (origin_x + 12, 78),
            f"x=[{x_min:.1f},{x_max:.1f}] y=[{y_min:.1f},{y_max:.1f}] m",
            fill=(200, 200, 200),
        )

    draw.text((20, 15), title, fill=(230, 230, 230))
    draw.line((620, 22, 665, 22), fill=(30, 255, 80), width=4)
    draw.text((672, 15), "RTK/THS base path", fill=(220, 220, 220))
    draw.line((830, 22, 875, 22), fill=(255, 50, 50), width=4)
    draw.text((882, 15), "selected path", fill=(220, 220, 220))
    draw_panel(full_bounds, 10, "Full map")
    draw_panel(corridor_bounds, 910, "Trajectory corridor")
    image.save(output)


def load_selected_trajectory(path: Path) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    rows = list(csv.DictReader(path.open(newline="", encoding="ascii")))
    stamps = np.asarray([int(row["stamp_ns"]) for row in rows], dtype=np.int64)
    xyz = np.asarray(
        [[float(row[name]) for name in ("x", "y", "z")] for row in rows],
        dtype=np.float64,
    )
    rpy = np.asarray(
        [[float(row[name]) for name in ("roll", "pitch", "yaw")] for row in rows],
        dtype=np.float64,
    )
    return stamps, xyz, rpy


def compare_method_results(
    production_root: Path, *, lio_method_root: Path | None = None
) -> dict:
    direct_root = production_root / "direct_rtk_ths"
    lio_root = (
        production_root / "lio_rtk_ths"
        if lio_method_root is None
        else lio_method_root.resolve()
    )
    direct_manifest = json.loads(
        (direct_root / "method_manifest.json").read_text(encoding="utf-8")
    )
    lio_manifest = json.loads(
        (lio_root / "method_manifest.json").read_text(encoding="utf-8")
    )
    direct_map_path = (
        direct_root / direct_manifest["outputs"]["whole_map_for_inspection"]
    )
    lio_map_path = (
        lio_root / lio_manifest["outputs"]["whole_map_for_inspection"]
    )
    direct_trajectory_path = (
        direct_root / direct_manifest["outputs"]["selected_trajectory"]
    )
    lio_trajectory_path = (
        lio_root / lio_manifest["outputs"]["selected_trajectory"]
    )
    direct_overview_path = direct_root / "evidence" / "overview.png"
    lio_overview_path = lio_root / "evidence" / "overview.png"
    direct_contract_path = (
        direct_root
        / direct_manifest["outputs"]["map"]
        / "input_contract.json"
    )
    lio_contract_path = (
        lio_root / lio_manifest["outputs"]["map"] / "input_contract.json"
    )
    direct_contract = json.loads(
        direct_contract_path.read_text(encoding="utf-8")
    )
    lio_contract = json.loads(lio_contract_path.read_text(encoding="utf-8"))
    if direct_contract["source_hashes"] != lio_contract["source_hashes"]:
        raise ValueError("direct and LIO reference do not share source bag hashes")
    if (
        direct_contract["projector"]["map_origin"]
        != lio_contract["projector"]["map_origin"]
    ):
        raise ValueError("direct and LIO reference do not share map origin")

    direct_map = read_binary_pcd(direct_map_path)
    lio_map = read_binary_pcd(lio_map_path)
    direct_points = structured_pcd_to_xyzi(direct_map)
    lio_points = structured_pcd_to_xyzi(lio_map)
    direct_stamps, direct_xyz, direct_rpy = load_selected_trajectory(
        direct_trajectory_path
    )
    lio_stamps, lio_xyz, lio_rpy = load_selected_trajectory(
        lio_trajectory_path
    )

    def sample(points, maximum=100000):
        if len(points) <= maximum:
            return points
        index = np.linspace(0, len(points) - 1, maximum, dtype=np.int64)
        return points[index]

    direct_sample = sample(direct_points[:, :3])
    lio_sample = sample(lio_points[:, :3])
    direct_tree = cKDTree(direct_sample)
    lio_tree = cKDTree(lio_sample)
    direct_to_lio, _ = lio_tree.query(direct_sample, k=1, workers=-1)
    lio_to_direct, _ = direct_tree.query(lio_sample, k=1, workers=-1)

    result = {
        "status": "PASS",
        "scope": (
            "offline fixed-reference comparison only; no method is "
            "automatically selected or published"
            if lio_method_root is not None
            else "offline comparison only; no method is automatically "
            "selected or published"
        ),
        "registration": "none; compared directly in the shared map coordinates",
        "lio_reference_frozen": lio_method_root is not None,
        "shared_input_contract": {
            "source_hashes": direct_contract["source_hashes"],
            "map_origin": direct_contract["projector"]["map_origin"],
        },
        "heading_mount_offset_deg": {
            "direct": direct_contract["projector"]["heading"][
                "mount_offset_deg"
            ],
            "lio_reference": lio_contract["projector"]["heading"][
                "mount_offset_deg"
            ],
        },
        "method_sources": {
            "direct": {
                "root": str(direct_root.resolve()),
                "files": {
                    "method_manifest.json": sha256_file(
                        direct_root / "method_manifest.json"
                    ),
                    "input_contract.json": sha256_file(direct_contract_path),
                    "pointcloud_map.pcd": sha256_file(direct_map_path),
                    "selected_base_trajectory.csv": sha256_file(
                        direct_trajectory_path
                    ),
                    "overview.png": sha256_file(direct_overview_path),
                },
            },
            "lio": {
                "root": str(lio_root),
                "files": {
                    "method_manifest.json": sha256_file(
                        lio_root / "method_manifest.json"
                    ),
                    "input_contract.json": sha256_file(lio_contract_path),
                    "pointcloud_map.pcd": sha256_file(lio_map_path),
                    "selected_base_trajectory.csv": sha256_file(
                        lio_trajectory_path
                    ),
                    "overview.png": sha256_file(lio_overview_path),
                },
            },
        },
        "direct_map_id": direct_manifest["map_id"],
        "lio_map_id": lio_manifest["map_id"],
        "metrics": {
            "direct": direct_manifest["metrics"],
            "lio": lio_manifest["metrics"],
            "map_nearest_neighbor_distance_m": {
                "direct_to_lio": {
                    "median": float(np.median(direct_to_lio)),
                    "p95": float(np.percentile(direct_to_lio, 95.0)),
                },
                "lio_to_direct": {
                    "median": float(np.median(lio_to_direct)),
                    "p95": float(np.percentile(lio_to_direct, 95.0)),
                },
            },
            "selected_path_endpoint_difference_m": float(
                np.linalg.norm(direct_xyz[-1] - lio_xyz[-1])
            ),
            "position_tangent_heading_cross_check": {
                "direct": position_tangent_heading_cross_check(
                    direct_stamps, direct_xyz, direct_rpy
                ),
                "lio": position_tangent_heading_cross_check(
                    lio_stamps, lio_xyz, lio_rpy
                ),
            },
        },
        "decision": "USER_VISUAL_AND_METRIC_REVIEW_REQUIRED",
    }
    comparison_dir = production_root / "comparison"
    comparison_dir.mkdir(exist_ok=True)
    atomic_json(comparison_dir / "comparison.json", result)
    direct_image = Image.open(direct_overview_path)
    lio_image = Image.open(lio_overview_path)
    canvas = Image.new(
        "RGB",
        (max(direct_image.width, lio_image.width), direct_image.height + lio_image.height),
        (8, 12, 18),
    )
    canvas.paste(direct_image, (0, 0))
    canvas.paste(lio_image, (0, direct_image.height))
    canvas.save(comparison_dir / "direct_vs_lio.png")
    return result


def verify_method_result(method_root: Path) -> dict:
    manifest = json.loads(
        (method_root / "method_manifest.json").read_text(encoding="utf-8")
    )
    map_dir = method_root / manifest["outputs"]["map"]
    course_dir = method_root / manifest["outputs"]["course"]
    release = json.loads(
        (map_dir / "release_manifest.json").read_text(encoding="utf-8")
    )
    metadata = yaml.safe_load(
        (map_dir / "pointcloud_map_metadata.yaml").read_text(encoding="utf-8")
    )
    tile_records = release["tiled_map"]["tiles"]
    checks = {
        "method_manifest_pass": manifest.get("status") == "PASS",
        "not_published": manifest.get("publication_status") == "NOT_PUBLISHED",
        "tile_count": len(tile_records)
        == int(release["tiled_map"]["tile_count"]),
        "metadata_tile_set": {
            key for key in metadata if str(key).endswith(".pcd")
        }
        == {record["path"] for record in tile_records},
        "course_files": (course_dir / "course.csv").is_file()
        and (course_dir / "manifest.json").is_file(),
    }
    boundary_output = manifest["outputs"].get("boundary_evidence")
    review = False
    if boundary_output:
        course_manifest = json.loads((course_dir / "manifest.json").read_text())
        boundary = course_manifest["geometry"]["boundaries"]
        review = boundary["status"] == "REVIEW_REQUIRED"
        expected = "REVIEW_REQUIRED" if review else "PASS"
        sample_path = method_root / manifest["outputs"]["course_samples"]
        checks["method_manifest_pass"] = manifest["status"] == expected
        checks["boundary_status"] = boundary["status"] in {"COMPLETE", "REVIEW_REQUIRED"}
        checks["course_files"] = (
            course_manifest["validation"]["status"] == expected
            and (course_dir / "course.csv").is_file() == (not review)
            and sha256_file(sample_path) == course_manifest["assets"][sample_path.name]["sha256"]
        )
        checks["boundary_evidence"] = sha256_file(method_root / boundary_output) == boundary["sha256"]
    point_count = 0
    for record in tile_records:
        path = map_dir / record["path"]
        points = read_binary_pcd(path)
        point_count += len(points)
        checks[f"tile:{path.name}"] = (
            path.stat().st_size == int(record["size_bytes"])
            and sha256_file(path) == record["sha256"]
            and len(points) == int(record["points"])
        )
    checks["point_count"] = point_count == int(
        release["tiled_map"]["point_count"]
    )
    return {
        "status": ("REVIEW_REQUIRED" if review else "PASS") if all(checks.values()) else "FAIL",
        "checks": checks,
        "point_count": point_count,
    }
