"""RC test fixtures for the installed perception and local planner interfaces.

All input samples are synthetic and use the body geometry of the installed RC
adapter. No simulator module, map, device or running ROS node is required.
"""

import math

import numpy as np
from autoracer_rc_adapter.avoidance import Limits
from autoracer_rc_adapter.indoor_contract import CELL_SIZE_M
from autoracer_rc_adapter.indoor_contract import LOCAL_SHAPE
from autoracer_rc_adapter.indoor_contract import SIM_C32_COLUMNS as COLUMNS
from autoracer_rc_adapter.indoor_perception import (
    CausalLocalMap,
    GeometryConfig,
    NativeProjector,
    lidar_visibility,
)

INDOOR_BOXES = {"side": (1, 5, 5), "center": (-6, 0, 6), "wall": (-24, 14, 6)}
HEIGHT = 0.3465
OFFSET = 0.28
RANGE = 8.0
SCAN_GEOMETRY = GeometryConfig(max_range=RANGE, resolution=CELL_SIZE_M)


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


def contacts(origin, at, theta, boundary, box):
    """Separating-axis test on measured poses, independent of the planned path."""
    c, s = math.cos(theta), math.sin(theta)
    half_length = (Limits.front + Limits.rear) / 2
    half_width = Limits.width / 2
    center = at + np.array([c, s]) * (Limits.front - Limits.rear) / 2
    radius = math.hypot(half_width + Limits.clearance, half_length + Limits.clearance) + CELL_SIZE_M
    x0, y0 = np.floor((center - origin - radius) / CELL_SIZE_M).astype(int)
    x1, y1 = np.ceil((center - origin + radius) / CELL_SIZE_M).astype(int)
    if x0 < 0 or y0 < 0 or x1 > boundary.shape[1] or y1 > boundary.shape[0]:
        raise ValueError("body outside the scoring grid")
    y, x = np.mgrid[y0:y1, x0:x1]
    dx = (x + 0.5) * CELL_SIZE_M + origin[0] - center[0]
    dy = (y + 0.5) * CELL_SIZE_M + origin[1] - center[1]
    cell = CELL_SIZE_M / 2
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


def station_and_offset(points, index, at):
    """Project onto one of the two segments at the selected route station.

    Using the closest sample alone gives a +/-10 cm station error on
    these routes. Do not let a nearby branch or a coincident goal give
    the evaluator credit for untravelled distance.
    """
    best = None
    for j in range(max(0, index - 1), min(index + 1, len(points) - 1)):
        start, end = points[j], points[j + 1]
        dx, dy = end[1] - start[1], end[2] - start[2]
        length2 = dx*dx + dy*dy
        if length2 <= 1e-12:
            raise ValueError("zero length segment")
        x, y = at[0] - start[1], at[1] - start[2]
        fraction = max(0., min(1., (x*dx + y*dy) / length2))
        gap2 = (x - dx*fraction)**2 + (y - dy*fraction)**2
        if best is None or gap2 < best[0]:
            station = start[0] + fraction * (end[0] - start[0])
            best = gap2, float(station), float((y*dx - x*dy) / math.sqrt(length2))
    if best is None:
        raise ValueError("missing local route")
    return best[1:]


def separation(at, yaw, actor):
    """Lower bound on edge distance, by separating axes of the two rectangles.

    Use the full bounding square of the cone, including the unseen foot.
    Positive means separation, negative means overlap.
    """
    x, y, angle, length, width, *_ = actor
    c, s = math.cos(yaw), math.sin(yaw)
    u, v = math.cos(angle), math.sin(angle)
    delta = (Limits.front - Limits.rear) / 2
    dx, dy = x - at[0] - delta * c, y - at[1] - delta * s
    a, b = (Limits.front + Limits.rear) / 2, Limits.width / 2
    f, g = abs(c * u + s * v), abs(s * u - c * v)
    return float(max(
        abs(dx * c + dy * s) - a - (f * length + g * width) / 2,
        abs(dy * c - dx * s) - b - (g * length + f * width) / 2,
        abs(dx * u + dy * v) - length / 2 - (f * a + g * b),
        abs(dy * u - dx * v) - width / 2 - (g * a + f * b),
    ))


def observed_cells(groups, projector, plane, transform, origin, observations):
    """Count only cells supported by the actor's own foreground returns.

    A box face can lie entirely in cells whose centres are outside the
    box. Reproject its visible rays with the actual floor and the same
    height, range, body and two-return checks as the full scan. Require
    the resulting cell in this frame's observations, never map memory.
    """
    counts = []
    for points in groups:
        if plane is None or not len(points):
            counts.append(0)
            continue
        cells, _, _ = projector.project_lidar(points, plane, transform, origin, observations.shape, SCAN_GEOMETRY)
        counts.append(int(np.count_nonzero((cells == 100) & (observations == 100))))
    return counts


def preview_speed(limits):
    """Advisory pace for the isolated 4.5 m local horizon.

    Budget two opposite arcs to shift a protected half-width, using half
    the steering curvature. Keep the remaining distance for one delayed
    stop. Actual footprint, trajectory timing and brake checks still apply.
    """
    k = math.tan(limits.steering) / (2 * limits.wheelbase)
    shift = limits.width / 2 + limits.clearance
    transition = math.sqrt(4 * shift / k - shift**2)
    remaining = limits.horizon - limits.front - limits.stopping_margin - transition
    if remaining <= 0.:
        raise ValueError("No room for a local maneuver")
    lag = limits.latency + limits.max_age + limits.budget
    a = limits.decel
    return min(limits.speed, math.sqrt((a * lag) ** 2 + 2 * a * remaining) - a * lag)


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
    ix, iy = np.floor((T[:2, 3] - origin) / CELL_SIZE_M).astype(int)
    dx = (ix + x + 0.5) * CELL_SIZE_M + origin[0] - T[0, 3]
    dy = (iy + y + 0.5) * CELL_SIZE_M + origin[1] - T[1, 3]
    j = ((np.arctan2(dy, dx) + np.pi) * (720 / (2 * np.pi))).astype(int) % 720
    area = cells[iy - 31 : iy + 32, ix - 31 : ix + 32]
    area[(area == -1) & (np.hypot(dx, dy) < radius[j] - 0.05)] = 0


def reference_scan(columns, floor, origin, at, yaw, k, objects=(), *, score_returns=None):
    """Fixed projector inputs for an empty floor and axis-aligned test faces.

    Use analytic planes, independent of a renderer, PCD tiles and scene assets.
    The high front target is a rectangular test card. Labels stay separate from
    measured XYZ so an occluded target can never count as an observation.
    """
    if yaw or at[0] or not np.all(floor):
        raise ValueError("expected the fixed level test pose")
    transform = np.eye(4)
    transform[:3, 3] = [OFFSET, at[1], HEIGHT]
    bearings = (np.arange(COLUMNS) + (.137*k % 1)) * (2*np.pi / COLUMNS)
    slope = np.tan(np.deg2rad(np.arange(-16, 16)))
    dx, dy = np.cos(bearings), np.sin(bearings)
    ground = HEIGHT / np.maximum(-slope, 1e-6)
    depths = np.broadcast_to(ground, (COLUMNS, len(slope))).copy()
    owner = np.full(depths.shape, -1, dtype=int)
    faces = list(objects)
    if columns.any():
        # A face in the first occupied cell immediately above y=0.
        rows, cols = np.nonzero(columns)
        if not (len(set(cols)) == 1 and not objects):
            raise ValueError("expected one column for the grazing fixture")
        x = origin[0] + cols[0] * CELL_SIZE_M
        lower_edge = origin[1] + rows[0] * CELL_SIZE_M
        faces.append((x, lower_edge + .5, 0., 0., 1., 1., "box"))
    for i, (x, y, theta, length, width, height, _) in enumerate(faces):
        if theta:
            raise ValueError("expected a perpendicular test face")
        face = x - OFFSET - math.copysign(length / 2, x)
        radius = np.divide(face, dx, out=np.zeros_like(dx), where=abs(dx) > 1e-12)
        lateral = at[1] + radius*dy
        inside = (radius > 0) & (abs(lateral-y) <= width/2 + 1e-6)
        z = HEIGHT + radius[:, None] * slope
        hit = inside[:, None] & (z >= 0.) & (z <= height)
        owner[hit & (radius[:, None] == depths)] = -1
        closer = hit & (radius[:, None] < depths)
        depths[closer] = np.broadcast_to(radius[:, None], depths.shape)[closer]
        owner[closer] = i
    a, b = np.nonzero(depths * np.hypot(1., slope) <= RANGE)
    r = depths[a, b]
    xyz = np.column_stack((r*dx[a], r*dy[a], r*slope[b])).astype("f")
    if columns.any():
        edge = owner[a, b] == 0
        xyz[edge, 1] = np.maximum(xyz[edge, 1], lower_edge-at[1] + 3.e-6)
    if score_returns is not None:
        score_returns[:] = [xyz[owner[a, b] == i] for i in range(len(objects))]
    return xyz, transform
