"""TM99 离线建图。只读两向原始 ROS 2 数据库，不读取现场或旧工程。"""

import ctypes
import hashlib
import json
from pathlib import Path
import sqlite3
import struct
import subprocess

import numpy as np
from scipy.integrate import cumulative_trapezoid
from scipy.ndimage import gaussian_filter1d
from scipy.spatial.transform import Rotation

from .pix_course import ROOT

DATA = ROOT / "HitchOpen/TM99"
BAGS = {
    "uphill": (
        DATA / "data/TM99_uphill/raw.db3",
        96008151040,
        174150,
        18599,
        "9410632570a61ba1d5b3c33985720af9a20ffd1d66012beb31ba1a5bdc5fa100",
    ),
    "downhill": (
        DATA / "data/TM99_downhill/data_2_de/data_2_de_0.db3",
        72243916800,
        133947,
        14290,
        "6730dcd5f658b1aeca0c9735e9fad532ffc7a96c313909b4d1ce9814f8cc414e",
    ),
}
PCDS = {
    "official": (
        DATA / "map/TM99_uphill/pointcloud_map.pcd",
        "e0f77ab1646ba57f4bc632f76a855bf87b4161f21fd2cafbee34542d4b338387",
    ),
    "current": (
        ROOT
        / "TM99-b450b1ad5fd98106/TM99_uphill_axes_corrected_propagated_candidate_20260716/pointcloud_map.pcd",
        "6c6adbfe5e0b667952b5516421e71811d748ea60389f7d91bc747beb119fda51",
    ),
}


def check(ok, reason):
    if not ok:
        raise ValueError(reason)


def digest(path):
    sha = hashlib.sha256()
    with path.open("rb") as stream:
        for buf in iter(lambda: stream.read(8 << 20), b""):
            sha.update(buf)
    return sha.hexdigest()


def save(path, value):
    tmp = path.with_suffix(path.suffix + ".part")
    tmp.write_text(json.dumps(value, ensure_ascii=False, indent=2, allow_nan=False) + "\n")
    tmp.replace(path)


def database(key):
    path, size, *_ = BAGS[key]
    check(path.stat().st_size == size, "录包截断")
    db = sqlite3.connect(path.resolve().as_uri() + "?mode=ro&immutable=1", uri=True)
    for opt in (
        "query_only=ON",
        "mmap_size=0",
        "cache_size=-32768",
        "temp_store=MEMORY",
        "hard_heap_limit=268435456",
    ):
        db.execute("PRAGMA " + opt)
    return db


def msg_string(d, j):
    (n,) = struct.unpack_from("<I", d, j)
    check(1 <= n < 128 and d[j + 3 + n] == 0, "CDR 字符串无效")
    return d[j + 4 : j + 3 + n].decode(), (j + 4 + n + 3) // 4 * 4


def corrected(t, xyz, velocity, fixed, sigma=20.0):
    check(np.diff(t).min() > 0 and np.diff(t).max() < 0.1, "导航时间间隔超限")
    check(fixed.sum() > 1 and np.isfinite(np.c_[xyz, velocity]).all(), "缺定位锚点")
    travel = cumulative_trapezoid(np.linalg.norm(velocity[:, :2], axis=1), t, initial=0)
    integrated = cumulative_trapezoid(velocity, t, axis=0, initial=0)
    grid = np.arange(0, travel[-1] + 0.5, 0.5)
    # Only filter the difference to fixed solutions, never the turns or road height itself.
    offset = [np.interp(grid, travel[fixed], v[fixed]) for v in (xyz - integrated).T]
    bias = gaussian_filter1d(offset, sigma / 0.5, axis=1, mode="nearest")
    return integrated + np.column_stack([np.interp(travel, grid, v) for v in bias]), travel


def navigation(out, key):
    import pyproj
    import yaml

    cfg = yaml.safe_load((DATA / "map/TM99_uphill/map_origin.yaml").read_text())["origin"]
    tr = pyproj.Transformer.from_pipeline(
        "+proj=pipeline +step +proj=cart +ellps=WGS84 +step +proj=topocentric +ellps=WGS84 "
        "+lat_0={latitude} +lon_0={longitude} +h_0={altitude}".format(**cfg)
    )
    db = database(key)
    topic, typ = db.execute("select id,type from topics where name='/pp7/inspvax'").fetchone()
    check(typ == "starneto_gps_msgs/msg/Inspvax", "导航类型")
    samples = []
    for (d,) in db.execute("select data from messages not indexed where topic_id=?", (topic,)):
        sec, ns = struct.unpack_from("<iI", d, 4)
        check(d[:2] == b"\x00\x01" and d[16:20] == b"imu\0" and d[24:32] == b"INSPVAX\0", "导航头")
        _, j = msg_string(d, 32)
        _, j = msg_string(d, j + 8)
        _, j = msg_string(d, 4 + ((j + 7) // 8) * 8 + 8 + 32)
        quality, j = msg_string(d, j)
        o = 4 + ((j - 4 + 7) // 8) * 8
        lat, lon, alt = struct.unpack_from("<ddd", d, o)
        n, e, h, roll, pitch, az = struct.unpack_from("<6d", d, o + 32)
        samples.append(
            (sec + ns * 1e-9, lon, lat, alt, e, n, h, roll, pitch, az, quality == "INS_RTKFIXED")
        )
    db.close()
    check(len(samples) == BAGS[key][2], "导航数量")
    a = np.array(samples)
    enu = np.array(tr.transform(*a[:, 1:4].T)).T
    fixed = a[:, 10] == 1
    pos, travel = corrected(a[:, 0] - a[0, 0], enu, a[:, 4:7], fixed)
    R = Rotation.from_euler("ZYX", np.c_[90 - a[:, 9], -a[:, 8], a[:, 7]], degrees=True).as_matrix()
    ext = DATA / "db3_to_mcap_converter/sensor_tf_no_camera.yaml"
    check(
        digest(ext) == "0e038c5592bcd10376594aaa35702615b155414a49aa4f1121790130f18bd34b",
        "雷达外参不匹配",
    )
    mount = yaml.safe_load(ext.read_text())["sensors"]["lidar_primary"]
    m = np.array(mount["rotation_R"]) @ np.array([[0, 1, 0], [-1, 0, 0], [0, 0, 1]])
    rot = R @ m
    trans = pos + R @ np.array(mount["translation_m"])
    np.savez(
        out / (key + "-poses.npz"),
        time=a[:, 0],
        raw=enu,
        pos=pos,
        fixed=fixed,
        travel=travel,
        transforms=np.ascontiguousarray(np.c_[a[:, 0], trans, rot.reshape(-1, 9)]),
    )
    print(
        key,
        len(a),
        "positions",
        travel[-1],
        np.percentile(np.linalg.norm(pos - enu, axis=1), [50, 95, 100]),
        flush=True,
    )


def scan_code(out):
    src = Path(__file__).with_name("pix_scan.cpp")
    so = out / "tmp" / ("scan-" + digest(src)[:16] + ".so")
    subprocess.run(
        ["/usr/bin/g++", "-std=c++17", "-O3", "-fPIC", "-shared", str(src), "-o", str(so)], check=True
    )
    process = ctypes.CDLL(str(so)).project_scan
    process.argtypes = [
        ctypes.c_char_p,
        ctypes.c_int,
        ctypes.c_void_p,
        ctypes.c_int,
        ctypes.c_double,
        ctypes.c_void_p,
    ]
    process.restype = ctypes.c_int
    return process


def layout(d):
    check(d[:2] == b"\0\1", "雷达 CDR")
    frame, j = msg_string(d, 12)
    h, w, num = struct.unpack_from("<III", d, j)
    check(frame == "hesai_lidar" and h == 1 and 0 < w <= 180000 and num == 6, "雷达规格")
    j += 12
    fields = []
    for _ in range(num):
        name, j = msg_string(d, j)
        fields.append((name, *struct.unpack_from("<IB3xI", d, j)))
        j += 12
    check(
        fields
        == [
            ("x", 0, 7, 1),
            ("y", 4, 7, 1),
            ("z", 8, 7, 1),
            ("intensity", 12, 7, 1),
            ("ring", 16, 4, 1),
            ("timestamp", 18, 8, 1),
        ],
        "点格式变化",
    )
    big, step, row, n = struct.unpack_from("<B3xIII", d, j)
    check(not big and step == 26 and row == w * 26 == n and len(d) == j + 17 + n, "点云载荷长度")
    sec, ns = struct.unpack_from("<iI", d, 4)
    return sec + ns * 1.0e-9, w, d[j + 16 : -1]


def invalid_intervals(times):
    # A 10 Hz stream may jump forward and then catch up. Reject the whole
    # ambiguous interval, not just the scan with out-of-order individual rays.
    dt = np.diff(times)
    gaps = np.flatnonzero((dt < 0.085) | (dt > 0.115))
    bad = np.zeros(len(times), bool)
    for group in np.split(gaps, np.flatnonzero(np.diff(gaps) > 600) + 1):
        if len(group):
            bad[max(0, group[0] - 3) : group[-1] + 5] = True
    check(bad.mean() <= 0.05, "雷达时间异常过多")
    return bad


def scans(out, key, process):
    poses = np.load(out / (key + "-poses.npz"))["transforms"]
    ts = poses[:, 0].copy()
    db = database(key)
    topic, typ = db.execute(
        "select id,type from topics where name='/lidar_points_compressed'"
    ).fetchone()
    check(typ == "sensor_msgs/msg/PointCloud2", "点云话题")
    ids, ns = zip(
        *db.execute("select id,timestamp from messages not indexed where topic_id=?", (topic,))
    )
    check(len(ids) == BAGS[key][3], "缺主雷达消息")
    bad = invalid_intervals(np.array(ns) / 1e9)
    save(out / (key + "-excluded.json"), [ids[k] for k in np.flatnonzero(bad)])
    rows = []
    points = np.empty((180000, 4), np.float32)
    path = out / (key + ".f32")
    offset = 0
    with path.with_suffix(".part").open("wb") as f:
        for i in range(0, len(ids), 3):
            if bad[i]:
                continue
            (data,) = db.execute("select data from messages where id=?", (ids[i],)).fetchone()
            stamp, n, raw = layout(data)
            lo = max(0, ts.searchsorted(stamp - 0.16) - 1)
            hi = min(len(ts), ts.searchsorted(stamp + 0.16) + 1)
            if hi - lo < 2:
                check(i < 6 or i >= len(ids) - 6, "无对应姿态")
                continue
            m = process(raw, n, poses[lo:].ctypes.data, hi - lo, stamp, points.ctypes.data)
            check(0 <= m <= n, f"{key} 点时间异常 {ids[i]} {m}")
            if m == 0:
                continue
            rows.append([stamp, ids[i], offset, m, int(i % 15 == 6)])
            f.write(points[:m].data)
            offset += m
            if i % 1500 == 0:
                print(key, i, len(ids), offset, flush=True)
    db.close()
    path.with_suffix(".part").replace(path)
    np.save(out / (key + "-scans.npy"), rows)
    print(key, len(rows), offset, "points", flush=True)
