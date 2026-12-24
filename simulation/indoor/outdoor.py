"""Seeded full-course geometry. Only the C32 renderer and independent scorer use it."""

import math
import random
from itertools import product

import numpy as np
from autoracer_rc_adapter.avoidance import Limits
from autoracer_rc_adapter.indoor_contract import CELL_SIZE_M, local_origin

from .field_course import COUNT
from .lidar import RANGE, SCAN_GEOMETRY, contacts, raster
from .scenes import MAPS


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


def passable(points, terrain, station, offset, actor, narrow):
    """Offline placement filter only. Never send the witness path to ROS.

    Look for a smooth side step past the object. A later return can be
    necessary if there is a mapped obstacle immediately after it. Check
    curvature, the occupied grid with the same body margin as the scorer,
    and the full base of a cone independently of its raster shape.
    """
    origin = local_origin(terrain.origin, np.array(actor[:2]))
    corridor, wall, _ = terrain.tile(origin)
    boundary = (wall > 0) | ~corridor
    obstacle = raster(origin, [actor]) > 0
    shifts = np.arange(.035, .068, .001) if narrow else np.arange(.4, .66, .05)
    for reach, hold in ((4.55, 5.), (3.8, .7)):
        x = np.arange(-reach-1, reach+1, .04)
        line = np.array([np.interp(x+station, points[:, 0], points[:, k]) for k in [1, 2]]).T
        heading = np.interp(x+station, points[:, 0], np.unwrap(points[:, 4]))
        u = np.clip(1-np.maximum(-x-1.25, x-hold)/(reach-1.25), 0., 1.)
        lateral = -np.sign(offset)*u**3*(10.-15.*u+6.*u**2)
        normal = np.column_stack((-np.sin(heading), np.cos(heading)))
        # Test the pinch first, then the rest of the approach and exit.
        order = np.argsort(abs(x))
        order = order[abs(x[order]) < reach]
        for shift in shifts:
            path = line + (shift*lateral)[:, None]*normal
            tangent = np.gradient(path, axis=0)
            angles = np.unwrap(np.arctan2(tangent[:, 1], tangent[:, 0]))
            curvature = abs(np.gradient(angles) / np.linalg.norm(tangent, axis=1))
            if np.max(curvature) >= math.tan(Limits.steering)/Limits.wheelbase:
                continue
            if all(separation(path[j], angles[j], actor) > Limits.clearance
                   and not contacts(origin, path[j], angles[j], boundary, obstacle)["margin"]
                   for j in order):
                return True
    return False


def placement(points, terrain, route, seed):
    """Stratify over the entire traversal, before seeing any controller output.

    Screen static geometry, spare width for the body with margin, terrain and
    adjacent branches. This screen cannot guarantee detection or steering.
    """
    name = next(k for k in COUNT if MAPS[k] == route)
    n = COUNT[name]
    rng = random.Random(f"{name}/{seed}")
    total = points[-1, 0]
    sides = [-1, 1] * (n // 2)
    rng.shuffle(sides)
    kinds = ["cone", "box"] * (n // 2)
    rng.shuffle(kinds)
    last = -10.
    for i, (side, kind) in enumerate(zip(sides, kinds)):
        lo = max(10., (i + .18) * total / n)
        hi = min(total - 10., (i + .82) * total / n)
        candidates = np.flatnonzero((points[:, 0] >= lo) & (points[:, 0] <= hi)).tolist()
        rng.shuffle(candidates)
        # Try the edges of the same sector if every central site is on a
        # bend or lacks ground support. Never use a preceding run's outcome.
        edge = np.flatnonzero((points[:, 0] >= max(10., i * total / n))
                              & (points[:, 0] < min(total - 10., (i + 1) * total / n))
                              & ((points[:, 0] < lo) | (points[:, 0] > hi))).tolist()
        candidates.extend(edge)
        # The preferred side can leave no room before a mapped obstacle
        # (Site2, sector 25). Exhaust that side first, then try its mirror
        # with exactly the same physical checks. Never skip a sector.
        for chosen, j in product((side, -side), candidates):
            row = points[j]
            station, x, y, _, yaw = row[:5]
            if station - last < 12.:
                continue
            # Do not put objects at a hairpin, near an existing surface or
            # where a different leg of the same course also encounters them.
            near = np.abs(points[:, 0] - station) <= 4.0
            narrow = min(row[6:8]) < 1.
            if np.max(np.abs(points[near, 5])) > (.018 if narrow else .08):
                continue
            if np.min(np.linalg.norm(points[~near, 1:3] - row[1:3], axis=1)) < 3.8:
                continue
            length, width, height = ((.30, .30, .70) if kind == "cone"
                                     else (rng.choice([.25, .38, .5]), .20, .48))
            inner = rng.uniform(.381, .397) if narrow else rng.uniform(.12, .27)
            offset = chosen * (inner + width / 2)
            actor = (x - math.sin(yaw) * offset, y + math.cos(yaw) * offset, yaw,
                     length, width, height, kind)
            # Keep the simulated obstacle on supported ground. Allow it to
            # straddle an unmeasured route offset, never block both sides.
            origin = local_origin(terrain.origin, row[1:3])
            _, obstacles, floor = terrain.tile(origin)
            yy, xx = np.indices(obstacles.shape)
            dx, dy = origin[0] + (xx + .5) * CELL_SIZE_M - x, origin[1] + (yy + .5) * CELL_SIZE_M - y
            along, left = dx * math.cos(yaw) + dy * math.sin(yaw), dy * math.cos(yaw) - dx * math.sin(yaw)
            zone = (np.abs(along) < 3.) & (np.abs(left) < (0.85 if narrow else 1.2))
            if np.any(obstacles[zone] > 0.) or not np.all(floor[zone]):
                continue
            spare = (row[7] if chosen > 0 else row[6]) + inner - Limits.width - 2 * Limits.clearance
            if spare < .075 or not passable(points, terrain, station, offset, actor, narrow):
                continue
            if chosen != side and chosen in sides[i + 1:]:
                sides[sides.index(chosen, i + 1)] = side
            last = station
            yield dict(id=i + 1, s_m=float(station), offset_m=float(offset), kind=kind,
                       spare_width_m=float(spare), actor=actor)
            break
        else:
            raise ValueError(f"No passable static placement in sector {i+1} of {name}")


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


class CourseObstacles:
    def __init__(self, points, terrain, route, seed):
        self.layout = list(placement(points, terrain, route, seed))
        self.summary = [
            dict(id=item["id"], s_m=item["s_m"], seen=0, first_seen_s=None,
                 gap_m=None, passed=False, rejoined=False, bypass_seen=False,
                 pass_s=None, rejoin_s=None, offset_at_pass_m=None, offset_at_object_m=None)
            for item in self.layout
        ]
        self.items = [(item["actor"], stats) for item, stats in zip(self.layout, self.summary)]
        self.active = []

    def nearby(self, at):
        # All objects exist before t=0. Cull only shapes outside the farthest
        # possible ray from the lidar, including sensor offset and their size.
        self.active = [(a, r) for a, r in self.items
                       if math.hypot(a[0] - at[0], a[1] - at[1]) <= RANGE + 1.]
        return [actor for actor, _ in self.active]

    def observe(self, at, yaw, t, progress, counts):
        if t < 0:
            return
        for (actor, stats), count in zip(self.active, counts, strict=True):
            gap = separation(at, yaw, actor)
            if stats["gap_m"] is None or stats["gap_m"] > gap:
                stats["gap_m"] = gap
            # Another leg of Site2 can pass within lidar range hundreds of
            # metres earlier. Count detections only on the actual approach.
            # Keep clearance checks on every leg, including the earlier one.
            if not 0. <= stats["s_m"] - progress <= RANGE + 1.:
                continue
            dx, dy = actor[0]-at[0], actor[1]-at[1]
            ahead = dx*math.cos(actor[2]) + dy*math.sin(actor[2])
            if ahead > Limits.front and count > 0:
                stats["seen"] += 1
                if stats["first_seen_s"] is None:
                    stats["first_seen_s"] = t

    def update(self, progress, offset, t, mode, at, yaw):
        for actor, stats in self.items:
            delta = progress - stats["s_m"]
            if -6 <= delta <= 1 and mode == "BYPASS":
                stats["bypass_seen"] = True
            if delta >= 0. and stats["offset_at_object_m"] is None:
                stats["offset_at_object_m"] = round(float(offset), 4)
            if not stats["passed"] and actor[3] / 2 < delta <= 9.:
                along = ((at[0]-actor[0])*math.cos(actor[2]) + (at[1]-actor[1])*math.sin(actor[2]))
                c, s = math.cos(yaw-actor[2]), math.sin(yaw-actor[2])
                rear = along + min(-Limits.rear*c, Limits.front*c) - abs(s)*Limits.width/2
                if rear > actor[3]/2:
                    stats.update(passed=True, pass_s=t, offset_at_pass_m=round(float(offset), 4))
            if stats["passed"] and not stats["rejoined"] and delta <= 9. and abs(offset) <= .10:
                stats.update(rejoined=True, rejoin_s=t)
