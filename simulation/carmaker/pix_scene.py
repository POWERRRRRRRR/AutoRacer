"""A portable metric scene with independent visual and contact layers."""

import base64
import json
from pathlib import Path
import struct

import numpy as np
from scipy.spatial import cKDTree

from .pix_cloud import check, save
from .pix_validation import cloud


def scenery(out, xyz, tangent, limits=None, bank=None):
    pc = cloud(out / "localization/pointcloud_map.pcd")
    votes = np.memmap(out / "support.bin", "u2", mode="r")
    check(len(pc) == len(votes), "scene support size")
    # Deterministic thinning. Prefer surfaces seen from both directions.
    indices = np.arange(0, len(pc), 6)
    mask = votes[indices]
    indices = indices[((mask & 3) == 3) | ((mask >> 2) >= 4)]
    p = pc[indices]
    nearest = cKDTree(xyz[::6]).query(p[:, :3], workers=5)[1] * 6
    offset = p[:, :3] - xyz[nearest]
    y = offset[:, 1] * tangent[nearest, 0] - offset[:, 0] * tangent[nearest, 1]
    dz = offset[:, 2]
    # Keep the mesh visible. Exclude only near-road returns inside the ribbon.
    left, right = (5.25, 1.75) if limits is None else limits[nearest].T
    if bank is not None:
        dz = dz - bank[nearest] * y
    keep = ~((y >= -right) & (y <= left) & (abs(dz) < 0.32))
    keep &= np.linalg.norm(offset, axis=1) < 35
    idx = np.flatnonzero(keep)
    idx = idx[nearest[idx].argsort()]
    factor = np.clip((dz[idx] - 0.5) / 7, 0, 1)[:, None]
    value = 0.66 + 0.63 * np.clip(p[idx, 3:4] / 30, 0, 1)
    colors = ((1 - factor) * [142, 174, 185] + factor * [86, 174, 143]) * value
    return p[idx, :3], np.clip(colors, 0, 255).astype("u1"), nearest[idx]


def pavement(xyz, tangent, bank, limits=None, codes=None, paint=None):
    # IPGRoad's lane center offset is +1.75 m, each lane is 3.50 m wide.
    xy = np.c_[-tangent[:, 1], tangent[:, 0], bank]
    offsets = np.array([-1.75, -1.63, 1.69, 1.81, 5.13, 5.25])
    palette = np.array([[224, 235, 235], [68, 82, 95], [246, 186, 84], [68, 82, 95], [224, 235, 235]])
    if limits is None:
        corners = xyz[:, None, :] + xy[:, None, :] * offsets[None, :, None]
    else:
        # Blue indicates agreement of both traversals. Gold denotes
        # interpolation or lower confidence, never a simulated yellow centreline.
        l, r = limits.T
        mark = np.where(np.isfinite(paint), np.clip(paint, -r + 0.18, l - 0.18), 0.0)
        offsets = np.c_[-r, -r + 0.10, mark - 0.055, mark + 0.055, l - 0.10, l]
        check(np.all(np.diff(offsets, axis=1) > 0), "invalid strip ordering")
        corners = xyz[:, None, :] + xy[:, None, :] * offsets[:, :, None]
    j = np.arange(5)
    strips = np.stack(
        [
            corners[:-1, j],
            corners[1:, j],
            corners[1:, j + 1],
            corners[:-1, j],
            corners[1:, j + 1],
            corners[:-1, j + 1],
        ],
        axis=2,
    )
    color = np.broadcast_to(palette[None, :, None, :], strips.shape)
    if limits is not None:
        color = color.copy()
        for col, side in ((0, 1), (4, 0)):
            color[:, col] = np.where(
                (codes[:-1, side] == 3)[:, None, None], [113, 196, 239], [255, 166, 61]
            )
        valid = (abs(np.diff(paint)) < 0.25) & np.isfinite(paint[:-1])
        color[:, 2] = np.where(valid[:, None, None], [235, 239, 222], palette[1])
    return strips.reshape(-1, 3), color.reshape(-1, 3)


def build(out, *, source=None):
    src = out if source is None else source
    geom = np.load(src / "surface.npz")
    xyz = np.c_[geom["xy"], geom["z"]][::2]
    tangent = np.gradient(xyz[:, :2], axis=0)
    tangent /= np.linalg.norm(tangent, axis=1)[:, None]
    limits = codes = mark = None
    bank = geom["bank"][::2]
    if source is not None:
        data = np.load(out / "checks.npz")
        limits = data["bounds"][::2]
        codes = np.repeat(np.load(out / "edges.npz")["code"], 2, axis=0)
        signal = np.where(abs(data["stripes"] - data["repeat"]) <= 0.2, data["stripes"], np.nan)
        mark = np.repeat(signal, 2)
        check(len(limits) == len(mark) == len(xyz), "ribbon layout")
    points, colors, station = scenery(src, xyz, tangent, limits, bank if source is not None else None)
    plane, paint = pavement(xyz, tangent, bank, limits, codes, mark)
    check(len(points) > 0 and np.isfinite(points).all(), "empty scene")
    binary = bytearray()
    views, attrs, groups = [], [], []

    def put(array, rgba):
        component = 5121 if rgba else 5126
        block = np.ascontiguousarray(array, dtype="u1" if rgba else "<f4")
        if rgba:
            block = np.column_stack((block, np.full(len(block), 255, "u1")))
        views.append(dict(buffer=0, byteOffset=len(binary), byteLength=block.nbytes, target=34962))
        accessor = dict(
            bufferView=len(views) - 1,
            componentType=component,
            count=len(block),
            type="VEC4" if rgba else "VEC3",
        )
        if rgba:
            accessor["normalized"] = True
        else:
            accessor.update(min=block.min(axis=0).tolist(), max=block.max(axis=0).tolist())
        attrs.append(accessor)
        binary.extend(block.tobytes())
        return len(attrs) - 1

    for pos, rgb, mode in ((plane, paint, 4), (points, colors, 0)):
        attrs_idx = dict(POSITION=put(pos, False), COLOR_0=put(rgb, True))
        groups.append(dict(attributes=attrs_idx, mode=mode, material=0))
    nodes = [dict(name="TM99 ENU", mesh=0, rotation=[-(2**-0.5), 0, 0, 2**-0.5])]
    gltf = dict(
        asset=dict(version="2.0", generator="AutoRacer TM99"),
        extensionsUsed=["KHR_materials_unlit"],
        scene=0,
        scenes=[dict(nodes=[0])],
        nodes=nodes,
        materials=[dict(doubleSided=True, extensions={"KHR_materials_unlit": {}})],
        meshes=[dict(primitives=groups)],
        buffers=[dict(byteLength=len(binary))],
        accessors=attrs,
        bufferViews=views,
    )
    header = json.dumps(gltf, separators=(",", ":")).encode()
    header += b" " * (-len(header) % 4)
    with (out / "scene.glb").open("wb") as f:
        f.write(
            struct.pack("<4sIII4s", b"glTF", 2, 28 + len(header) + len(binary), len(header), b"JSON")
        )
        f.write(header)
        f.write(struct.pack("<I4s", len(binary), b"BIN\0"))
        f.write(binary)
    info = dict(
        points=len(points),
        triangles=len(plane) // 3,
        sections=len(xyz),
        blocks=np.searchsorted(station, np.arange(0, len(xyz) + 100, 100)).tolist(),
    )
    if limits is not None:
        info["variable"] = True
        info["confirmed_marks"] = int(np.isfinite(mark[::2]).sum())
    save(out / "scene.json", info)
    print("scene", len(points), "points", len(plane) // 3, "triangles", flush=True)


def study_tracks(series, plan, summary):
    from .pix_score import load

    labels = [
        "",
        "常规",
        "卫星中断",
        "低附着与稀疏杂点",
        "降频与延迟",
        "定位跳变",
        "组合扰动",
        "两路中断",
        "持续过期",
    ]
    runs = []
    parts = []
    size = 0
    for row in summary["results"]:
        if row["key"].startswith("repeat"):
            continue
        run = series.parent / row["run"]
        q = load(run, row["variant"], plan["profiles"][row["key"]], allow_abort=True)
        trace = np.loadtxt(run / "metrics.csv", skiprows=1, delimiter=",")
        check(len(trace) == len(q) and np.allclose(trace[:, 0], q[:, 0]), "mismatched scene telemetry")
        mode = row["mode"]
        if "candidate" in row:
            label = ("新线" if row["candidate"] else "原线") + " · " + labels[mode]
        else:
            label = ("保护" if row["protected"] else "对照") + " · " + labels[mode]
        if row["key"] == "replicate":
            label += "（第二组扰动）"
        result = "通过" if row["passed"] else "未通过"
        runs.append(
            dict(
                start=size,
                count=len(q),
                name=row.get("label", label) + " · " + result,
                mode=mode,
                stop=row["observer"]["first_stop"],
                loss=row.get("loss_intervals"),
                displaced=row.get("tuning", {}).get("displaced"),
            )
        )
        parts.append(
            np.c_[q[:, :6], trace[:, 1], q[:, 19:23].min(1), q[:, 24], trace[:, 4:6]].astype("<f4")
        )
        size += len(q)
    return runs, np.concatenate(parts)


def replay(assets, series, summary):
    """Bundle a standalone viewer of the measured nominal trajectory in the new scene."""
    from .pix_score import load

    plan = json.loads((series / "plan.json").read_text())
    if plan["mode"] == "robust":
        runs, data = study_tracks(series, plan, summary)
        return write_viewer(assets, series, data, runs)
    samples = []
    for key in ("original", "joint"):
        record = next(
            row for row in summary["results"] if row["profile"] == key and row["variant"] == "nominal"
        )
        if not record["finished"]:
            return None
        run = series.parent / record["run"]
        q = load(run, "nominal", plan["profiles"][key])
        trace = np.loadtxt(run / "metrics.csv", skiprows=1, delimiter=",")
        check(len(trace) == len(q), "mismatched scene telemetry")
        samples.append((q, trace))
    (old, base), (q, log) = samples
    # Display the prior run at the same course station, not elapsed time.
    src = np.maximum.accumulate(base[:, 1])
    at = np.searchsorted(src, log[:, 1]).clip(0, len(src) - 1)
    data = np.c_[q[:, :6], log[:, 1], q[:, 19:23].min(1), q[:, 24], old[at, 19:23].min(1), old[at, 24]]
    return write_viewer(assets, series, data)


def overlays(assets, series, course=None):
    """Plot the two planned paths at their own stations on the exported banked surface."""
    from .pix_course import inputs, checked, recorded_csv, decode
    from .pix_score import project, read_surface
    from .pix_surface import ROAD

    if course is None:
        plan = json.loads((series / "plan.json").read_text())
        keys = dict(line.split() for line in (series / "runs.txt").read_text().splitlines())
        profiles = [recorded_csv(series.parent / keys[k], plan, plan["profiles"][k])
                    for k in ("clean_control", "clean_protected")]
        road = series / ROAD
    else:
        from .pix_gnss import ARCHIVED, frozen_route

        plan = course
        record = json.loads((series / "plan.json").read_text())
        profile = record["conditions"].get("speed_profile", "shadow_protected")
        ref_sha = record.get("active_reference") or plan["profiles"][profile]
        profiles = [frozen_route(series.parent / ARCHIVED, plan, "race_rain"),
                    recorded_csv(series / "agent", record, ref_sha)]
        road = assets / ROAD
    a = inputs()[0]
    center, limits = read_surface(checked(road, plan["joint_sha256"]), variable=True)
    axis = np.fromfile(assets / "ribbon.bin", dtype="<f8").reshape(-1, 7)
    check(np.allclose(axis[:, :3], center, rtol=0, atol=0.0001), "different road for overlay")
    codes = np.load(assets / "edges.npz")["code"]
    i = np.arange(len(center))
    u = project(a[:, 1:4], center)
    level = np.min(codes[np.clip(np.rint((u - 1.5) / 4).astype(int), 0, len(codes) - 1)], axis=1)
    columns = [a[:, 0], np.interp(u, i, limits.sum(1)), level]
    for data in profiles:
        x, y = decode(data)[:, :2].T
        v = project(np.c_[x, y, a[:, 3]], center)
        cx, cy, z, tx, ty, bank = [np.interp(v, i, k) for k in axis.T[:6]]
        columns.extend([x, y, z + bank * ((y - cy) * tx - (x - cx) * ty)])
    return base64.b64encode(np.column_stack(columns).astype("<f4").tobytes()).decode()


def write_viewer(assets, series, data, runs=None, *, sensors=None, course=None):
    info = json.loads((assets / "scene.json").read_text())
    if runs:
        info["runs"] = runs
    if info.get("variable"):
        info["limits"] = overlays(assets, series, course)
    if sensors:
        info["sensors"] = sensors
    html = Path(__file__).with_name("pix_view.html").read_text()
    html = html.replace("__META__", json.dumps(info, separators=(",", ":")))
    html = html.replace("__POSES__", base64.b64encode(data.astype("<f4").tobytes()).decode())
    html = html.replace("__GLB__", base64.b64encode((assets / "scene.glb").read_bytes()).decode())
    path = series / "TM99-3D.html"
    path.write_text(html)
    return path

def sample_echoes(points, state):
    """Compact display copy. The matcher consumes the full input before any display sampling."""
    from scipy.spatial.transform import Rotation

    sample = np.zeros((384, 3), "<i2")
    if len(points):
        picked = points["xyz"][np.arange(len(sample)) * len(points) // len(sample)]
        world = Rotation.from_euler("xyz", state[3:6]).apply(picked)
        sample[:] = np.rint(world * 100)
    return sample.tobytes()


def sensor_view(assets, series, plan, rows, q, trace, result):
    """Display the actual measurements and decisions, never a synthetic outage schedule."""
    echoes = (series / "returns.bin").read_bytes()
    check(len(echoes) == ((len(rows) + 4) // 5) * 384 * 6, "incomplete return display")
    telemetry = []
    trial = json.loads((series / "plan.json").read_text())["conditions"]
    code = -1
    for row in rows:
        sensor = row["sensor"]
        if sensor["fix"] is not None:
            code = sensor["fix"][1]
        elif (("gnss_cut" in trial and row["tick"] >= trial["gnss_cut"])
              or (trial.get("probe", {}).get("kind") in ("dual", "gnss")
                  and row["tick"] >= trial["probe"]["onset"])
              or (trial.get("loss") is not None and row["tick"] >= trial["loss"])):
            code = 7
        if row["tick"] % 5 == 0:
            n = sensor["n"]
            accepted = int(row["decisions"]["scan"] if "decisions" in row else
                           row["ndt"] is not None and row["output"][9] == row["tick"])
        x, y, _, active = row["output"][:4]
        pos = q[row["tick"]]
        error = abs((y - pos[2]) * np.cos(pos[4]) - (x - pos[1]) * np.sin(pos[4]))
        telemetry.append([n, accepted, code, error if active else -1])
    meta = dict(
        returns=base64.b64encode(echoes).decode(),
        samples=base64.b64encode(np.asarray(telemetry, "<f4").tobytes()).decode(),
    )
    stop = result["sensors"]["stop_tick"]
    label = "标称" if trial["variant"] == "nominal" else "重载低附着"
    if result.get("aborted"):
        outcome = "驶出道路中止"
    elif "probe" in trial:
        probe = trial["probe"]
        outcome = f"{probe['onset'] / 50:g}–{probe['end'] / 50:g} s 故障对照片段"
    elif result["passed"]:
        outcome = "通过"
    else:
        outcome = "行驶通过，用时超限" if result.get("driving_passed") else "未通过"
    runs = [
        dict(
            start=0,
            count=len(q),
            mode=0,
            name=f"PIX {label} · {trial['name']} · 限速 {trial.get('max_kmh', 54)} km/h · {outcome}",
            stop=-1 if stop is None else stop,
        )
    ]
    if "probe" in trial:
        runs[0]["probe"] = dict(
            **trial["probe"], aborted=bool(result.get("aborted")),
            control=[[r["speed"], *r["output"][6:8]] for r in rows],
        )
    data = np.c_[q[:, :6], trace[:, 1], q[:, 19:23].min(1), q[:, 24], trace[:, 4:6]]
    return write_viewer(assets, series, data, runs, sensors=meta, course=plan)
