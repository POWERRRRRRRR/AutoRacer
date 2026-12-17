"""Optional empirical GGV model, shared by offline and online speed planning.

Simultaneous observations bound a convex envelope in (ay/v², ax) per speed band.
This avoids treating low-speed turning ay as a speed-independent ay limit.
Convex interpolation and constant curvature capability within a speed band are
model assumptions, not proof of a physical tyre-friction limit.
"""
from dataclasses import dataclass
from functools import lru_cache
import hashlib
import json
import math
from pathlib import Path


def _number(value):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise ValueError("GGV contains a non-finite or non-numeric value")
    return float(value)


def _hull(points):
    points = sorted(set(points))
    def cross(a, b, c):
        return (b[0]-a[0])*(c[1]-a[1]) - (b[1]-a[1])*(c[0]-a[0])
    def half(values):
        result = []
        for point in values:
            while len(result) >= 2 and cross(result[-2], result[-1], point) <= 0:
                result.pop()
            result.append(point)
        return result
    result = half(points)[:-1] + half(reversed(points))[:-1]
    if len(result) < 3:
        raise ValueError("GGV observations do not enclose an envelope")
    return tuple(result)


@lru_cache(maxsize=8192)
def _slice(polygon, x):
    intersections = []
    for a, b in zip(polygon, polygon[1:] + polygon[:1]):
        if min(a[0], b[0])-1e-12 <= x <= max(a[0], b[0])+1e-12:
            if abs(a[0]-b[0]) < 1e-12:
                intersections.extend((a[1], b[1]))
            else:
                fraction = max(0.0, min(1.0, (x-a[0])/(b[0]-a[0])))
                intersections.append(a[1] + fraction*(b[1]-a[1]))
    return (min(intersections), max(intersections)) if intersections else (0.0, 0.0)


@dataclass(frozen=True)
class MeasuredDynamics:
    bins: tuple
    max_speed: float

    @classmethod
    def from_course(cls, course_path):
        if not course_path:
            return None
        root = Path(course_path)
        path = root / "vehicle_capabilities.json"
        manifest_path = root / "manifest.json"
        manifest = json.loads(manifest_path.read_text()) if manifest_path.is_file() else {}
        contract = manifest.get("assets", {}).get(path.name)
        if contract is None:
            if path.exists() or path.is_symlink():
                raise ValueError("GGV file is not bound to the course manifest")
            return None
        if not isinstance(contract, dict) or not path.is_file():
            raise ValueError("course GGV file is missing")
        content = path.read_bytes()
        if hashlib.sha256(content).hexdigest() != contract.get("sha256"):
            raise ValueError("course GGV file has changed")
        return cls.from_document(json.loads(content))

    @classmethod
    def load(cls, path):
        return cls.from_document(json.loads(Path(path).read_bytes()))

    @classmethod
    def from_document(cls, document):
        if (not isinstance(document, dict) or document.get("schema_version") != 2
                or document.get("kind") != "measured_ggv"
                or document.get("status") != "USABLE_WITHIN_COVERAGE"):
            raise ValueError("unsupported or unusable GGV file; inspect measurement coverage")
        fraction = _number(document.get("planning_fraction"))
        if not 0 < fraction < 1:
            raise ValueError("GGV planning_fraction must be between zero and one")
        rows = document.get("speed_bins")
        if not isinstance(rows, list) or not 1 <= len(rows) <= 1000:
            raise ValueError("GGV needs speed bins")
        bins, previous, ceiling, contiguous = [], 0.0, 0.0, True
        for row in rows:
            if not isinstance(row, dict):
                raise ValueError("GGV speed bin must be an object")
            low, high = _number(row.get("speed_min_mps")), _number(row.get("speed_max_mps"))
            if low != previous or high <= low:
                raise ValueError("GGV speed bins must be contiguous from zero")
            previous = high
            if row.get("complete") is not True:
                contiguous = False
                continue
            points = row.get("points")
            if not isinstance(points, list) or not 6 <= len(points) <= 100000:
                raise ValueError("complete GGV bin needs simultaneous observations")
            observations = []
            for point in points:
                if not isinstance(point, (list, tuple)) or len(point) != 3:
                    raise ValueError("GGV point must be [speed, ax, ay]")
                v, ax, ay = map(_number, point)
                if v <= 0 or not low <= v <= high:
                    raise ValueError("GGV observation is outside its speed band")
                observations.append((v, ax, ay))
            if not all(any(ax*sx > 0 and ay*sy > 0 for _, ax, ay in observations)
                       for sx in (-1, 1) for sy in (-1, 1)):
                raise ValueError("GGV lacks measured combined loads in both turns")
            lateral = _hull([(ay*fraction, ax*fraction) for v, ax, ay in observations])
            turning = _hull([(ay/v**2*fraction, ax*fraction) for v, ax, ay in observations])
            if any(not (_slice(poly, 0)[0] < 0 < _slice(poly, 0)[1]) for poly in (lateral, turning)):
                raise ValueError("GGV must enclose zero demand")
            if contiguous:
                bins.append((low, high, lateral, turning))
                ceiling = high
        if ceiling <= 0:
            raise ValueError("GGV lacks complete starting coverage")
        if abs(_number(document.get("planning_max_speed_mps"))-ceiling) > 1e-8:
            raise ValueError("GGV declared coverage differs from observations")
        return cls(tuple(bins), ceiling)

    def _rows_between(self, low, high):
        low, high = sorted((_number(low), _number(high)))
        if low < 0 or high > self.max_speed + 1e-8:
            raise ValueError("speed exceeds GGV coverage")
        if low == high:
            return [row for row in self.bins if row[0] <= low < row[1]
                    or low == self.max_speed == row[1]]
        return [row for row in self.bins if row[0] < high and row[1] > low]

    def longitudinal_limit(self, low, high, curvature, acceleration, scalar_limit):
        limit = max(0.0, _number(scalar_limit))
        curvature = _number(curvature)
        for _, _, lateral, turning in self._rows_between(low, high):
            lower, upper = _slice(turning, curvature)
            limit = min(limit, max(0.0, upper if acceleration else -lower))
        return limit

    def curvature_speed(self, curvature, ceiling):
        ceiling = min(max(0.0, _number(ceiling)), self.max_speed)
        curvature = _number(curvature)
        for low, high, _, _ in self.bins:
            if low >= ceiling:
                break
            if not all(self.longitudinal_limit(low, min(high, ceiling), curvature, a, 1.0) > 1e-6
                       for a in (True, False)):
                return low
        return ceiling

    def reachable_speed(self, start, upper, distance, curvature, acceleration, scalar_limit):
        if upper <= start:
            return upper
        limit = self.longitudinal_limit(start, upper, curvature, acceleration, scalar_limit)
        if upper**2-start**2 <= 2*distance*limit:
            return upper
        lo, hi = start, upper
        for _ in range(40):
            mid = (lo+hi)*0.5
            limit = self.longitudinal_limit(start, mid, curvature, acceleration, scalar_limit)
            if mid**2-start**2 <= 2*distance*limit:
                lo = mid
            else:
                hi = mid
        return lo

    @lru_cache(maxsize=8)
    def braking_bound(self, curvatures, scalar_limit):
        """Worst braking at any feasible route curvature and covered speed band."""
        limit = scalar_limit
        for curvature in set(curvatures):
            for _, _, _, polygon in self.bins:
                lower, upper = _slice(polygon, curvature)
                if lower < -1e-6 and upper > 1e-6:
                    limit = min(limit, -lower)
        if not math.isfinite(limit) or limit <= 0:
            raise ValueError("GGV has no usable braking bound")
        return limit

    def constrain(self, speeds, distances, curvatures, max_accel, braking):
        if (len(speeds) < 2 or len(curvatures) != len(speeds)
                or len(distances) != len(speeds)-1
                or any(not math.isfinite(v) for v in [*speeds, *curvatures, *distances])
                or any(ds <= 0 for ds in distances) or max_accel <= 0 or braking <= 0):
            raise ValueError("invalid trajectory for GGV")
        result = [self.curvature_speed(k, max(0.0, v)) for v, k in zip(speeds, curvatures)]
        for _ in range(len(result)+1):
            previous = list(result)
            for indices, acceleration, bound in (
                (range(1, len(result)), True, max_accel),
                (range(len(result)-2, -1, -1), False, braking),
            ):
                for i in indices:
                    j = i-1 if acceleration else i+1
                    result[i] = min(self.reachable_speed(
                        result[j], result[i], distances[min(i, j)], k, acceleration, bound
                    ) for k in (curvatures[i], curvatures[j]))
            if max(abs(a-b) for a, b in zip(result, previous)) < 1e-9:
                return result
        raise ValueError("GGV speed profile did not converge")
