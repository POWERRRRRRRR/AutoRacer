"""Isolated C32 simulation. Terrain is flattened for the flat CarMaker test road."""

import hashlib
import json
import math

import cv2
import numpy as np
from autoracer_rc_adapter.avoidance import Limits
from autoracer_rc_adapter.indoor_contract import CELL_SIZE_M as RES
from autoracer_rc_adapter.indoor_contract import LOCAL_SHAPE
from autoracer_rc_adapter.indoor_contract import SIM_C32_COLUMNS as COLUMNS
from autoracer_rc_adapter.indoor_perception import (
    CausalLocalMap,
    GeometryConfig,
    NativeProjector,
    lidar_visibility,
)
from scipy.spatial import cKDTree

HEIGHT = 0.3465
OFFSET = 0.28
RANGE = 8.0
SCAN_GEOMETRY = GeometryConfig(max_range=RANGE, resolution=RES)
SLOPE = np.tan(np.deg2rad(np.arange(-16, 16, dtype="f")))
BEARINGS = np.arange(COLUMNS, dtype="f") * (2 * np.pi / COLUMNS)
RANGES = np.arange(0.15, RANGE, 0.035, dtype="f")


def read_points(root, bounds):
    release = json.loads((root / "release_manifest.json").read_text())
    if release["map_id"] != root.name or release["status"] != "PASS":
        raise ValueError("unverified map")
    parts = []
    for tile in release["tiled_map"]["tiles"]:
        path = root / tile["path"]
        if path.parent != root or path.is_symlink() or path.suffix != ".pcd":
            raise ValueError("invalid PCD path")
        if "origin" in tile:
            delta = np.array(tile["origin"])
            if (delta > bounds[1]).any() or (delta + 20 < bounds[0]).any():
                continue
        data = path.read_bytes()
        if hashlib.sha256(data).hexdigest() != tile["sha256"]:
            raise ValueError("PCD hash mismatch")
        header, sep, body = data.partition(b"DATA binary\n")
        if not sep or b"FIELDS x y z intensity\n" not in header or len(body) != tile["points"] * 16:
            raise ValueError("expected binary XYZI tiles")
        cloud = np.frombuffer(body, "<f4").reshape(-1, 4)[:, :3]
        parts.append(cloud[((cloud[:, :2] >= bounds[0]) & (cloud[:, :2] < bounds[1])).all(1)])
    points = np.vstack(parts)
    if not np.isfinite(points).all():
        raise ValueError("nonfinite PCD")
    return points


def contacts(origin, at, theta, boundary, box):
    """Separating-axis test on measured poses, independent of the planned path."""
    c, s = math.cos(theta), math.sin(theta)
    half_length = (Limits.front + Limits.rear) / 2
    half_width = Limits.width / 2
    center = at + np.array([c, s]) * (Limits.front - Limits.rear) / 2
    radius = math.hypot(half_width + Limits.clearance, half_length + Limits.clearance) + RES
    x0, y0 = np.floor((center - origin - radius) / RES).astype(int)
    x1, y1 = np.ceil((center - origin + radius) / RES).astype(int)
    if x0 < 0 or y0 < 0 or x1 > boundary.shape[1] or y1 > boundary.shape[0]:
        raise ValueError("body outside the scoring grid")
    y, x = np.mgrid[y0:y1, x0:x1]
    dx = (x + 0.5) * RES + origin[0] - center[0]
    dy = (y + 0.5) * RES + origin[1] - center[1]
    cell = RES / 2
    projected = cell * (abs(c) + abs(s))

    def occupied(margin):
        length, width = half_length + margin, half_width + margin
        return (
            (abs(dx) <= abs(c) * length + abs(s) * width + cell)
            & (abs(dy) <= abs(s) * length + abs(c) * width + cell)
            & (abs(c * dx + s * dy) <= length + projected)
            & (abs(c * dy - s * dx) <= width + projected)
        )

    wall = boundary[y0:y1, x0:x1]
    objects = box[y0:y1, x0:x1]
    body = occupied(0.0)
    return {
        "boundary": bool(np.any(wall & body)),
        "obstacle": bool(np.any(objects & body)),
        "margin": bool(np.any((wall | objects) & occupied(Limits.clearance))),
    }


def raster(origin, objects):
    """Extruded object geometry, for ray intersections and independent scoring only."""
    h = np.zeros(LOCAL_SHAPE, np.float32)
    for x, y, yaw, l, w, height, kind in objects:
        a, b = np.floor((np.array([x, y]) - origin) / RES).astype(int)
        r = math.ceil(math.hypot(l, w) / RES / 2) + 1
        xs, ys = slice(max(0, a - r), max(0, a + r)), slice(max(0, b - r), max(0, b + r))
        block = h[ys, xs]
        if not block.size:
            continue
        dy, dx = np.ogrid[: block.shape[0], : block.shape[1]]
        dx = origin[0] + (dx + xs.start + 0.5) * RES - x
        dy = origin[1] + (dy + ys.start + 0.5) * RES - y
        c, s = math.cos(yaw), math.sin(yaw)
        u, v = (dx * c + dy * s) * 2 / l, (dy * c - dx * s) * 2 / w
        if kind == "cone":
            top = height * np.clip(1.15 - np.hypot(u, v), 0, 1)
        elif kind == "person":
            top = height * np.where(u * u + v * v < 1, np.where(abs(v) < 0.45, 1, 0.8), 0)
        else:
            top = height * ((abs(u) <= 1) & (abs(v) <= 1))
        np.maximum(block, top, out=block)
    return h


class Terrain:
    """Derive road support and upright columns from nearby, verified PCD tiles."""

    def __init__(self, root, route, limit):
        cv2.setNumThreads(1)
        road = route[route[:, 0] <= limit + 10]
        lo = np.floor(road[:, 1:3].min(0)) - 11
        hi = np.ceil(road[:, 1:3].max(0)) + 11
        self.origin = lo
        points = read_points(root, (lo, hi))
        xy = points[:, :2]
        tree = cKDTree(xy)
        stations = road[:: max(1, round(0.75 / road[1, 0]))]
        # Estimate the local floor from the lower surface along the measured line.
        base = []
        for row in stations:
            heights = points[tree.query_ball_point(row[1:3], 0.95), 2]
            if len(heights) < 12:
                raise ValueError("insufficient map support near station %.2f" % row[0])
            base.append(np.percentile(heights, 10))
        _, idx = cKDTree(stations[:, 1:3]).query(xy)
        z = points[:, 2] - np.asarray(base)[idx]
        shape = tuple(np.rint((hi - lo)[::-1] / RES).astype(int))

        def layer(mask, scale=1):
            cells = np.zeros(tuple((n + scale - 1) // scale for n in shape), np.float32)
            j, i = np.floor((xy[mask] - lo) / (RES * scale)).astype(int).T
            return cells, (i, j)

        support, ij = layer(abs(z) < 0.09)
        support[ij] = 1
        self.floor = cv2.dilate(support, np.ones((13, 13), "u1"))
        # Reject isolated registration noise and overhead points. Keep supported
        # vertical spans only, with their measured tops and no object identity.
        valid = (z > 0.10) & (z < 2.1)
        top, ij = layer(valid, 2)
        np.maximum.at(top, ij, z[valid])
        # Two returns on different decks cannot establish a solid wall.
        # Require vertically connected surface evidence in adjacent 10 cm bins.
        bits = np.zeros_like(top, dtype=np.uint32)
        np.bitwise_or.at(bits, ij, np.left_shift(np.uint32(1), (z[valid] * 10).astype(np.uint32)))
        chain = bits & (bits >> 1) & (bits >> 2)
        top[(chain & 0x3E) == 0] = 0
        self.height = top.repeat(2, 0).repeat(2, 1)
        # Retain only 5 cm cells with a measured return inside a supported column.
        hits, ix = layer(valid)
        hits[ix] = 1
        self.height *= hits
        # Avoid a 33-million-point nearest-neighbour query for Site2. A
        # full route only needs the band reachable inside its offsets, with
        # an extra two metres at the ends for overhang and finite sampling.
        complete = limit >= route[-1, 0] - 1e-6
        band = np.ones(shape, np.uint8)
        if complete:
            band.fill(0)
            line = np.rint((road[:, 1:3] - lo) / RES - 0.5).astype("i4")
            radius = math.ceil((road[:, 6:8].max() + 2) / RES)
            cv2.polylines(band, [line], False, 1, radius * 2)
        self.corridor = np.zeros(shape, bool)
        centerline = cKDTree(road[:, 1:3])
        for first in range(0, shape[0], 128):
            yy, xx = np.nonzero(band[first:first + 128])
            yy += first
            p = lo + (np.column_stack((xx, yy)) + 0.5) * RES
            _, k = centerline.query(p)
            offsets = p - road[k, 1:3]
            lateral = offsets[:, 1] * np.cos(road[k, 4]) - offsets[:, 0] * np.sin(road[k, 4])
            self.corridor[yy, xx] = (lateral <= road[k, 6]) & (lateral >= -road[k, 7])
        self.quality = dict(
            points=len(points), support_stations=len(base), height_span=float(np.ptp(base))
        )

    def tile(self, origin):
        x, y = np.rint((origin - self.origin) / RES).astype(int)
        crop = np.s_[y : y + LOCAL_SHAPE[0], x : x + LOCAL_SHAPE[1]]
        if x < 0 or y < 0 or self.floor[crop].shape != LOCAL_SHAPE:
            raise ValueError("outside simulated terrain")
        return self.corridor[crop], self.height[crop], self.floor[crop]

    def scan_tile(self, origin, objects, at, yaw, k, *, score_returns=None):
        # The 6.6 m ground ring supports visibility inside the 6 m planner tile.
        x, y = np.rint((origin - self.origin) / RES).astype(int)
        margin = 60
        crop = np.s_[y - margin : y + LOCAL_SHAPE[0] + margin, x - margin : x + LOCAL_SHAPE[1] + margin]
        return scan(self.height[crop], self.floor[crop], origin - margin * RES, at, yaw, k,
                    objects, score_returns=score_returns)


def intersect(depth, dx, dy, sensor, actor, *, sources=None, index=None):
    """Intersect rays in the actor's local frame without snapping motion to grid cells."""
    x, y, yaw, length, width, height, kind = actor
    c, s = math.cos(yaw), math.sin(yaw)
    rx, ry = sensor[0] - x, sensor[1] - y
    a, b = c * rx + s * ry, c * ry - s * rx
    u, v = c * dx + s * dy, c * dy - s * dx
    take = np.flatnonzero((np.abs(a * v - b * u) < 0.5 * math.hypot(length, width)) & (a * u + b * v < 0))
    if not len(take):
        return
    u, v = u[take, None], v[take, None]
    z = SLOPE[None, :]
    if kind == "box":

        def slab(p, d, w):
            d = np.where(abs(d) < 1e-9, 1e-9, d)
            r1, r2 = (-w * 0.5 - p) / d, (w * 0.5 - p) / d
            return np.minimum(r1, r2), np.maximum(r1, r2)

        l, r = slab(a, u, length)
        f, g = slab(b, v, width)
        lo, hi = slab(HEIGHT - height * 0.5, z, height)
        start = np.maximum(np.maximum(l, f), lo)
        end = np.minimum(np.minimum(r, g), hi)
        hit = np.where((start <= end) & (start >= 0.15), start, np.inf)
    elif kind == "cone":
        slope = width * 0.5 / height
        radius = (height - HEIGHT) * slope
        aa = 1 - (z * slope) ** 2
        bb = a * u + b * v + radius * slope * z
        det = bb * bb - aa * (a * a + b * b - radius * radius)
        t = (-bb - np.sqrt(np.maximum(0, det))) / aa
        h = HEIGHT + t * z
        hit = np.where((det >= 0) & (h >= 0) & (h <= height), t, np.inf)
    else:
        # Head, torso, arms and legs stay inside the scored footprint.
        hit = np.full((len(take), 32), np.inf, dtype="f")
        parts = [(0, 1.625, 0.11, 0.105, 0.125), (0, 1.16, 0.15, 0.19, 0.4)]
        for sign in (-1, 1):
            parts.extend(
                [(sign * 0.204, 1.12, 0.08, 0.046, 0.33), (sign * 0.095, 0.45, 0.1, 0.077, 0.45)]
            )
        for off, h, w, d, r in parts:
            aa = (u / w) ** 2 + (v / d) ** 2 + (z / r) ** 2
            bb = a * u / w**2 + (b - off) * v / d**2 + (HEIGHT - h) * z / r**2
            det = bb * bb - aa * ((a / w) ** 2 + ((b - off) / d) ** 2 + ((HEIGHT - h) / r) ** 2 - 1)
            t = (-bb - np.sqrt(np.maximum(0, det))) / aa
            np.minimum(hit, np.where((det >= 0) & (t >= 0.15), t, np.inf), out=hit)
    previous = depth[take]
    if sources is not None:
        # Scoring only. A closer surface replaces a prior hit. Ties
        # cannot identify a unique source, even between adjacent boxes.
        sources[take] = np.where(hit < previous, index, np.where(hit == previous, -1, sources[take]))
    depth[take] = np.minimum(previous, hit)


def scan(height, floor, origin, at, yaw, k, objects=(), *, score_returns=None):
    """One return per azimuth and ring. No map coordinates or labels in the scan."""
    c, s = math.cos(yaw), math.sin(yaw)
    T = np.array(
        [[c, -s, 0, at[0] + OFFSET * c], [s, c, 0, at[1] + OFFSET * s], [0, 0, 1, HEIGHT], [0, 0, 0, 1]]
    )
    angles = BEARINGS + (k * 0.137 % 1) * (2 * np.pi / COLUMNS)
    dx, dy = np.cos(angles + yaw), np.sin(angles + yaw)
    px, py = (T[:2, 3] - origin) / RES - 0.5
    x = px + dx[:, None] * (RANGES / RES)
    y = py + dy[:, None] * (RANGES / RES)
    sampled = cv2.remap(height, x, y, cv2.INTER_NEAREST)
    # First intersected vertical column. A low foreground return never
    # establishes visibility behind the column.
    hit = sampled > 0
    first = hit.argmax(axis=1)
    high = sampled[np.arange(COLUMNS), first]
    dist = np.where(high > 0, RANGES[first], np.inf)
    floor_d = HEIGHT / np.maximum(-SLOPE, 1e-6)
    ground = cv2.remap(
        floor, px + dx[:, None] * (floor_d / RES), py + dy[:, None] * (floor_d / RES), cv2.INTER_NEAREST
    )
    wall = HEIGHT + np.minimum(dist[:, None], RANGE) * SLOPE <= high[:, None]
    depth = np.where(
        floor_d < dist[:, None],
        np.where(ground > 0, floor_d, np.inf),
        np.where(wall, dist[:, None], np.inf),
    )
    sources = np.full(depth.shape, -1, np.int32) if score_returns is not None and objects else None
    for index, actor in enumerate(objects):
        intersect(depth, dx, dy, T[:2, 3], actor, sources=sources, index=index)
    i, j = np.nonzero(depth * np.sqrt(1 + SLOPE**2) <= RANGE)
    r = depth[i, j]
    xyz = np.column_stack((r * np.cos(angles[i]), r * np.sin(angles[i]), r * SLOPE[j])).astype("f")
    # INTER_NEAREST chooses at pixel centres; perception floors world metres.
    # Keep a simulated column return within its own cell across float32
    # rotation. Never move a foreground object, widen a wall or mask a track.
    rays = np.flatnonzero(high > 0)
    if len(rays):
        sample = (rays, first[rays])
        cell = np.rint(np.column_stack((x[sample], y[sample])))
        lo = origin + cell * RES
        world = T[:2, 3] + dist[rays, None] * np.column_stack((dx[rays], dy[rays]))
        inside = np.clip(world, lo + 0.000003, lo + RES - 0.000003)
        if np.max(np.abs(inside - world)) > 0.00001:
            raise ValueError("column return outside sampled cell")
        adjust = np.zeros((COLUMNS, 2), bool)
        adjust[rays] = inside != world
        edge = (r == dist[i]) & adjust.any(axis=1)[i]
        if edge.any():
            local = (inside - T[:2, 3]) @ T[:2, :2]
            xyz[edge, :2] = local[np.searchsorted(rays, i[edge])]
    if score_returns is not None:
        # Separate copies of the final, in-range returns. Neither labels
        # nor ground truth enter the XYZ stream, occupancy or tracker.
        score_returns.clear()
        if sources is not None:
            owners = sources[i, j]
            score_returns.extend(xyz[owners == n] for n in range(len(objects)))
    return xyz, T


class Perception:
    """Only cloud, pose, time and the permitted road corridor enter this stage."""

    def __init__(self, library):
        self.projector = NativeProjector(library)
        self.history = None
        self.absent = np.full(LOCAL_SHAPE, -1, "i1")
        self.static = np.zeros(LOCAL_SHAPE, bool)

    def update(self, xyz, T, origin, corridor, stamp, pose):
        lidar = lidar_visibility(
            xyz, T, origin, LOCAL_SHAPE, cfg=SCAN_GEOMETRY, projector=self.projector
        )
        if lidar["status"] == "OBSERVED":
            near_rays(lidar["cells"], xyz, T, origin)
        if self.history is None:
            self.history = CausalLocalMap(origin, LOCAL_SHAPE)
        self.history.recenter(origin)
        cells = self.history.update(
            self.absent,
            lidar["cells"],
            corridor,
            self.static,
            stamp,
            pose,
            camera_stamp=stamp,
            lidar_stamp=stamp,
        )
        return cells, self.history.observations, lidar


def near_rays(cells, xyz, T, origin):
    """Flat-road simulation only. An unobstructed descending beam to a
    measured surface supports the short segment before that return for
    ground-connected objects at least as tall as the sensor. Never clear
    measured hits, missing sectors or the last 5 cm before a return.
    """
    d = np.hypot(xyz[:, 0], xyz[:, 1])
    down = (xyz[:, 2] < -0.20 * d) & (d < 1.65)
    xy = xyz[down, :2] @ T[:2, :2].T
    radius = np.zeros(720)
    idx = ((np.arctan2(xy[:, 1], xy[:, 0]) + np.pi) * (720 / (2 * np.pi))).astype(int) % 720
    np.maximum.at(radius, idx, d[down])
    radius = np.minimum(radius, np.minimum(np.roll(radius, 1), np.roll(radius, -1)))
    y, x = np.ogrid[-31:32, -31:32]
    ix, iy = np.floor((T[:2, 3] - origin) / RES).astype(int)
    dx = (ix + x + 0.5) * RES + origin[0] - T[0, 3]
    dy = (iy + y + 0.5) * RES + origin[1] - T[1, 3]
    j = ((np.arctan2(dy, dx) + np.pi) * (720 / (2 * np.pi))).astype(int) % 720
    area = cells[iy - 31 : iy + 32, ix - 31 : ix + 32]
    area[(area == -1) & (np.hypot(dx, dy) < radius[j] - 0.05)] = 0
