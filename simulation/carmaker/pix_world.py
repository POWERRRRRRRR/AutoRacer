"""Simulator side only. Generate Hooke sensor frames from the current 3-D scene and plant."""

import ctypes as ct
import json
from pathlib import Path
import struct
import subprocess
import tempfile

import numpy as np
from scipy.spatial.transform import Rotation, Slerp

from . import pix, pix_gnss
from .pix_cloud import check, digest

CONTRACT = pix.HERE.parent / "plan5/project/config/tm99_hooke2_pandar40_runtime_sensor_v1.json"
TRACK = "b399ebd77e3ec67f7aa9802cc68dfc9cefdb07e35d3b1b52139db750bd1c1ae7"
PROFILE = "7adfb3bb53babeba3743f3f7ea28d3de0064f53d8cc9ef3285ae620916c08d0b"
BEAMS = pix.ARCHIVE / ("Pandar40P-" + PROFILE[:12] + ".beams")
XYZIRC = np.dtype(
    [("xyz", "<f4", 3), ("intensity", "u1"), ("return_type", "u1"), ("channel", "<u2")]
)
TIMED = np.dtype(XYZIRC.descr + [("offset_ns", "<i4")])
COLUMNS = np.rint((np.arange(1200) - 1199) * (1e8 / 1200)).astype("<i4")


def assets():
    root = pix.ARCHIVE / "tm99-track-v1.0"
    check(digest(root / "baseline.json") == TRACK, "TM99-Track-v1.0 manifest")
    track = json.loads((root / "baseline.json").read_text())["track"]
    paths = {}
    for key in ("scene", "road", "pointcloud"):
        path = root / track[key]["path"]
        check(not path.is_symlink() and digest(path) == track[key]["sha256"], "track asset " + key)
        paths[key] = path
    return paths


def geometry(path):
    # Read the exact frozen ENU buffers, before glTF's viewer-only axis rotation.
    with path.open("rb") as f:
        magic, version, total, size, kind = struct.unpack("<4sIII4s", f.read(20))
        check(
            (magic, version, total, kind) == (b"glTF", 2, path.stat().st_size, b"JSON")
            and size < 100000,
            "TM99 GLB",
        )
        info = json.loads(f.read(size))
        n, header = struct.unpack("<I4s", f.read(8))
        start = f.tell()
        check(header == b"BIN\0" and start + n == total, "scene payload")
    parts = info["meshes"][0]["primitives"]
    check([p["mode"] for p in parts] == [4, 0], "missing road or static scenery")

    def vertices(part):
        attr = info["accessors"][part["attributes"]["POSITION"]]
        view = info["bufferViews"][attr["bufferView"]]
        check(
            attr["componentType"] == 5126
            and attr["type"] == "VEC3"
            and view["byteLength"] == attr["count"] * 12,
            "GLB geometry",
        )
        return np.memmap(
            path, "<f4", "r", offset=start + view["byteOffset"], shape=(attr["count"], 3)
        )

    return tuple(map(vertices, parts))


def ensure_beams():
    """Fetch the calibrated directions once, only for a connected simulation."""
    from .transport import pandar_profile

    check(not BEAMS.is_symlink(), "Pandar40P 线束不能是软链接")
    if not BEAMS.exists():
        check(pix.SOCKET.is_socket(), pix.MESSAGE)
        with tempfile.TemporaryDirectory(dir=BEAMS.parent) as tmp:
            new = Path(tmp) / "Pandar40P"
            with new.open("xb") as stream:
                subprocess.run(
                    pandar_profile(),
                    stdin=subprocess.DEVNULL,
                    stdout=stream,
                    check=True,
                    timeout=30,
                )
            check(digest(new) == PROFILE, "B1 Pandar40P 线束摘要不符")
            new.replace(BEAMS)
    check(BEAMS.is_file() and digest(BEAMS) == PROFILE, "已缓存的 Pandar40P 线束摘要不符")


def profile():
    check(
        digest(CONTRACT) == "b6cd2948e37b7ca9c56178b9639224d8f481a3f11a5fa3877e80cf4f5183ef3f",
        "Plan 5 contract",
    )
    contract = json.loads(CONTRACT.read_text())
    check(
        BEAMS.is_file()
        and not BEAMS.is_symlink()
        and digest(BEAMS) == contract["lidar_profile_sha256"] == PROFILE,
        "缺少已核验的 Plan 5 Pandar40P 线束",
    )
    body = BEAMS.read_text().split("\nBeams:\n")[1]
    angles = np.loadtxt(body.splitlines())
    check(
        angles.shape == (48000, 6) and np.array_equal(angles[:, 0], np.arange(48000)),
        "Plan 5 beams",
    )
    az, el = np.deg2rad(angles[:, 4:6]).T
    ray = np.stack([np.cos(az) * np.cos(el), np.sin(az) * np.cos(el), np.sin(el)], axis=1)
    rot = Rotation.from_euler(
        "xyz", np.fromstring(contract["cm_lidar_rpy_base_deg"], sep=" "), degrees=True
    )
    # Hooke base_link uses rear axle, PIX state and tracking use the axle midpoint.
    offset = np.fromstring(contract["cm_lidar_pos_base_m"], sep=" ")
    offset[0] -= pix.car.BASE / 2
    return np.ascontiguousarray(rot.apply(ray), np.float32), offset


def build(out, source, includes=()):
    path = out / (source + ".so")
    subprocess.run(
        [
            "g++",
            "-std=c++17",
            "-O3",
            "-ffp-contract=off",
            "-Wall",
            "-Wextra",
            "-Werror",
            "-fopenmp",
            "-shared",
            "-fPIC",
            "-I" + str(out),
            "-I" + str(pix.FILTER.parent),
            *includes,
            str(pix.HERE / (source + ".cpp")),
            "-o",
            str(path),
        ],
        check=True,
    )
    return path


def bind(lib, name, result, *args):
    f = getattr(lib, name)
    f.restype = result
    f.argtypes = list(args)
    return f


class World:
    def __init__(self, out, scene, axis, cfg, *, rolling=False, fog=False, loss=None, gnss_cut=None):
        self.dirs, self.mount = profile()
        (out / "gnss_config.h").write_bytes(pix_gnss.config(axis, cfg))
        lib = ct.CDLL(str(build(out, "pix_world")))
        ptr, i = ct.c_void_p, ct.c_int
        self.free = bind(lib, "free_scene", None, ptr)
        self.scan = bind(lib, "ranges", None, ptr, ptr, ptr, i, ptr)
        self.sweep = bind(lib, "rotating_ranges", None, ptr, ptr, ptr, ptr)
        self.fix = bind(lib, "receive_fix", None, ptr, i, ptr, ptr)
        self.release = bind(lib, "free_receiver", None, ptr)
        mesh, pts = geometry(scene)
        check(
            len(mesh) % 3 == 0 and len(pts) > 0 and len(pts) + len(mesh) < 10000000,
            "bad scene size",
        )
        self.scene = bind(lib, "build_scene", ptr, ptr, i, ptr, i)(
            mesh.ctypes.data, len(mesh) // 3, pts.ctypes.data, len(pts)
        )
        self.receiver = bind(lib, "new_receiver", ptr)()
        self.rng, self.laser = [np.random.default_rng([cfg["seed"], k]) for k in (1, 2)]
        self.previous = None
        self.navigation = {}
        self.history = []
        self.rolling, self.fog, self.loss = rolling, fog, loss
        self.gnss_cut = gnss_cut
        self.weather = np.random.default_rng([cfg["seed"], 3])
        self.tick = 0

    def close(self):
        self.free(self.scene)
        self.release(self.receiver)
        self.scene = self.receiver = None

    def lidar(self, xyz, rpy):
        rotation = Rotation.from_euler("xyz", rpy).as_matrix()
        origin = np.asarray(xyz + rotation @ self.mount, np.float32)
        rays = np.ascontiguousarray(self.dirs @ rotation.T, np.float32)
        depths = np.empty(len(rays), np.float32)
        rotating = self.rolling and len(self.history) == 6
        if rotating:
            times = np.arange(-5, 1) * .02
            pos, angles = map(np.array, zip(*self.history))
            offsets = COLUMNS * 1e-9
            rot = Slerp(times, Rotation.from_euler("xyz", angles))(offsets)
            centers = np.column_stack([np.interp(offsets, times, v) for v in pos.T])
            origins = np.ascontiguousarray(centers + rot.apply(self.mount), np.float32)
            rays = np.ascontiguousarray(
                np.einsum("ijk,lik->lij", rot.as_matrix(), self.dirs.reshape(40,1200,3)),
                np.float32,
            )
            self.sweep(self.scene, origins.ctypes.data, rays.ctypes.data, depths.ctypes.data)
        else:
            self.scan(self.scene, origin.ctypes.data, rays.ctypes.data, len(rays), depths.ctypes.data)
        if self.fog:
            # Synthetic visibility stress, no photometric calibration.
            depths[self.weather.random(len(depths)) > np.exp(-depths / 32.)] = 0
            near = self.weather.random(len(depths)) < .012
            depths[near] = self.weather.uniform(.4, 6., near.sum())
        idx = np.flatnonzero(depths > 0)
        d = depths[idx] + self.laser.normal(0, 0.018, len(idx))
        pts = np.empty(len(idx), TIMED if self.rolling else XYZIRC)
        if self.rolling:
            pts["offset_ns"] = COLUMNS[idx % 1200] if rotating else 0
        pts["xyz"] = self.mount + self.dirs[idx] * d[:, None]
        pts["channel"] = idx // 1200
        pts["return_type"] = 1
        pts["intensity"] = 0  # unknown reflectivity, XYZ-only matching
        return pts

    def sense(self, tick, state):
        # Plant-only record: ENU midpoint, roll/pitch/yaw, longitudinal speed,
        # yaw rate, four wheel angular speeds, four steering angles.
        check(
            tick == self.tick and len(state) == 16 and np.isfinite(state).all(),
            "plant time or state",
        )
        self.tick += 1
        x, y, z, roll, pitch, yaw, v, rate = state[:8]
        motion = np.array([x, y, yaw, v, rate], dtype="d")
        result = np.empty(4)
        self.fix(self.receiver, tick, motion.ctypes.data, result.ctypes.data)
        stamp, quality, gx, gy = result
        # Dual antenna heading and height are used only for coarse initialization.
        self.navigation[tick] = (z + self.rng.normal(0, 0.15), yaw + self.rng.normal(0, 0.015))
        self.navigation.pop(tick - 32, None)
        fix = (
            None if stamp < 0 else [int(stamp), int(quality), gx, gy, *self.navigation[int(stamp)]]
        )
        rates = np.array([roll, pitch, yaw])
        rot = Rotation.from_euler("xyz", rates)
        vel = np.array([x, y, z])
        if self.previous is None:
            omega = np.zeros(3)
            speed = accel = np.zeros(3)
        else:
            r0, x0, v0 = self.previous
            omega = (r0.inv() * rot).as_rotvec() / 0.02
            speed = (vel - x0) / 0.02
            accel = (speed - v0) / 0.02 if tick > 1 else np.zeros(3)
        self.previous = (rot, vel, speed)
        gyro = omega + self.rng.normal(0, 0.001, 3) + np.array([0.0001, -0.0002, 0.00045])
        acc = rot.inv().apply(accel + [0, 0, 9.80665]) + self.rng.normal(0, 0.025, 3)
        tilt = rates[:2] + self.rng.normal(0, 0.0015, 2)
        wheels = np.round(
            np.asarray(state[8:12]) * pix.car.RADIUS * 1.001 + self.rng.normal(0, 0.008, 4), 2
        )
        steer = np.round(np.asarray(state[12:]) + self.rng.normal(0, 0.0005, 4), 4)
        self.history = (self.history + [(vel, rates)])[-6:]
        cloud = self.lidar(vel, rates) if tick % 5 == 0 else np.empty(0, XYZIRC)
        # Cut the entire packet at the simulator boundary, including delayed
        # messages, height and dual-antenna yaw. Preserve all other RNG streams.
        if self.gnss_cut is not None and tick >= self.gnss_cut:
            fix = None
        if self.loss is not None and tick >= self.loss:
            fix = None
            cloud = cloud[:0]
        return dict(
            tick=tick,
            imu=[*gyro, *acc] if self.rolling else [*tilt, *gyro, *acc],
            wheels=wheels.tolist(),
            steer=steer.tolist(),
            fix=fix,
            n=len(cloud),
        ), cloud
