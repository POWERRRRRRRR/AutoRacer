"""Bound indoor perception assets and acquisition-time pose interpolation."""
import csv
import ctypes as c
import hashlib
import json
from collections import deque
from functools import lru_cache
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation, Slerp


NS = 1_000_000_000
MAX_PAIR_NS = 100_000_000
MAX_AGE_NS = 200_000_000


def ros_stamp_ns(stamp):
    if stamp.sec < 0 or not 0 <= stamp.nanosec < NS:
        raise ValueError('invalid ROS stamp')
    return stamp.sec * NS + stamp.nanosec


def fresh_ns(now, stamp):
    return 0 < stamp <= now and now - stamp <= MAX_AGE_NS


def paired_scan(scans, camera_ns, now_ns):
    """Input is ordered by acquisition, never by executor arrival."""
    if not fresh_ns(now_ns, camera_ns):
        raise ValueError('CAMERA_CLOCK_OR_FRAME_AGE')
    scan = next((s for s in reversed(scans) if s[0] <= camera_ns), None)
    if (scan is None or camera_ns - scan[0] > MAX_PAIR_NS
            or not fresh_ns(now_ns, scan[0])):
        raise ValueError('WAITING_SYNCHRONIZED_LIDAR')
    return scan


LOCAL_SHAPE = (240, 240)
CELL_SIZE_M = .05
SIM_C32_COLUMNS = 1440
HALF_EXTENT_M = min(LOCAL_SHAPE) * CELL_SIZE_M / 2
# Keep 1.5 m to the tile edge for the expanded RC footprint, pose and raster
# alignment. This range is fixed by geometry, never by the nearest obstacle.
PLANNING_HORIZON_M = HALF_EXTENT_M - 1.5


@lru_cache(maxsize=1)
def native_algorithms():
    """Bind only the RC package in the active ROS install, with no runtime build."""
    from ament_index_python.packages import get_package_prefix
    path = Path(get_package_prefix('autoracer_rc_adapter'))/'lib/libindoor_geometry.so'
    try:
        lib = c.CDLL(str(path))
        for symbol in ('indoor_qp_create', 'indoor_qp_solve', 'indoor_qp_free', 'indoor_floor',
                       'indoor_project', 'indoor_lidar_project', 'indoor_footprints'):
            getattr(lib, symbol)
    except (AttributeError, OSError) as error:
        raise RuntimeError(f'RC indoor geometry unavailable, rebuild with OSQP and PCL: {error}') from error
    doubles = np.ctypeslib.ndpointer(dtype=np.float64, ndim=1, flags='C_CONTIGUOUS')
    lib.indoor_qp_create.argtypes = [c.c_int, c.c_double]
    lib.indoor_qp_create.restype = c.c_void_p
    lib.indoor_qp_free.argtypes = [c.c_void_p]
    lib.indoor_qp_free.restype = None
    lib.indoor_qp_solve.argtypes = [c.c_void_p, c.c_int, c.c_double] + [doubles]*4
    lib.indoor_qp_solve.restype = c.c_int
    points = np.ctypeslib.ndpointer(dtype=np.float32, ndim=2, flags='C_CONTIGUOUS')
    lib.indoor_floor.argtypes = [points, c.c_int, doubles]
    lib.indoor_floor.restype = c.c_int
    return lib


def local_origin(map_origin, position):
    return map_origin + np.floor((position - HALF_EXTENT_M - map_origin) / CELL_SIZE_M) * CELL_SIZE_M


def sha256(path):
    h = hashlib.sha256()
    with Path(path).open('rb') as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b''):
            h.update(block)
    return h.hexdigest()


def geometry_hash(course):
    """Session speed generation may change only velocity and acceleration."""
    path = Path(course)
    if path.is_dir():
        path /= 'course.csv'
    with path.open(newline='') as stream:
        reader = csv.DictReader(stream)
        fields = [k for k in reader.fieldnames
                  if k not in ('target_velocity', 'target_acceleration')]
        rows = [[row[k] for k in fields] for row in reader]
    if len(rows) < 4:
        raise ValueError('course needs at least four points')
    return hashlib.sha256(json.dumps([fields, rows], separators=(',', ':')).encode()).hexdigest()


def rigid(value):
    t = np.asarray(value, dtype=float)
    if (t.shape != (4, 4) or not np.isfinite(t).all()
            or not np.allclose(t[3], [0, 0, 0, 1], atol=1e-8)
            or not np.allclose(t[:3, :3].T @ t[:3, :3], np.eye(3), atol=1e-6)
            or not np.isclose(np.linalg.det(t[:3, :3]), 1., atol=1e-6)):
        raise ValueError('invalid rigid transform')
    return t


class IndoorAssets:
    """Only published map-local sidecars, never a production candidate path."""
    def __init__(self, map_path, course):
        root = Path(map_path).resolve()
        if root.is_file():
            root = root.parent
        # Official entry additionally checks the existing map release contract.
        product = next((p for p in Path(__file__).resolve().parents
                        if (p / 'dependencies/versions.lock.yaml').is_file()
                        and (p / 'src/core/autoracer_bringup/package.xml').is_file()), None)
        if product is None or root.parent != product / 'maps':
            raise ValueError('indoor perception requires a formal product map directory')
        contract = root / 'indoor_perception.json'
        release_path = root / 'release_manifest.json'
        if contract.is_symlink() or release_path.is_symlink():
            raise ValueError('linked perception asset')
        raw = contract.read_bytes()
        release = json.loads(release_path.read_bytes())
        if (release.get('map_id') != root.name or release.get('status') != 'PASS'
                or release.get('publication_status') != 'PUBLISHED'
                or hashlib.sha256(raw).hexdigest() != release.get('perception_contract_sha256')):
            raise ValueError('perception contract differs from published map')
        data = json.loads(raw)
        if (data.get('schema') != 'rc.indoor_perception.v1' or data.get('frame') != 'map'
                or data.get('map_id') != root.name or data.get('approved_for_driving') is not True):
            raise ValueError('indoor map/calibration contract is not approved')
        if data.get('course_geometry_sha256') != geometry_hash(course):
            raise ValueError('indoor corridor does not match the selected course geometry')
        calibration = data['calibration']
        if calibration.get('approved') is not True or not calibration.get('evidence'):
            raise ValueError('camera optical calibration has not been reviewed')
        if calibration.get('camera_frame') != 'zed_left_flu':
            raise ValueError('ZED depth is left-camera FLU, not binocular midpoint or housing bottom')
        self.camera_to_base = rigid(calibration['T_base_camera'])
        self.lidar_to_base = rigid(calibration['T_base_lidar'])
        nominal = np.eye(4)
        nominal[:3, 3] = [.28, 0., .3465]
        if not np.allclose(self.lidar_to_base, nominal, atol=1e-8):
            raise ValueError('LiDAR extrinsic differs from the approved vehicle contract')
        self.offset = float(calibration['camera_time_to_ros_sec'])
        if not np.isfinite(self.offset) or abs(self.offset) > .5:
            raise ValueError('invalid camera clock alignment')
        self.serial = int(calibration['serial_number'])
        if self.serial != 42256159:
            raise ValueError('camera identity differs from this vehicle')
        name = data['grid_file']
        grid_path = (root / name).resolve()
        if name != grid_path.name or grid_path.parent != root or grid_path.suffix != '.npz':
            raise ValueError('grid sidecar must be inside the selected formal map')
        if sha256(grid_path) != data['grid_sha256']:
            raise ValueError('indoor grid hash mismatch')
        with np.load(grid_path, allow_pickle=False) as arrays:
            self.corridor = arrays['corridor'].copy()
            self.static = arrays['static'].copy()
            self.origin = np.array(arrays['origin'], float)
            self.resolution = float(arrays['resolution'])
        if (self.corridor.dtype != bool or self.static.dtype != bool
                or self.corridor.ndim != 2 or self.corridor.shape != self.static.shape
                or min(self.corridor.shape) < 3 or self.corridor.size > 4000000
                or self.origin.shape != (2,) or not np.isfinite(self.origin).all()
                or not np.isclose(self.resolution, CELL_SIZE_M)):
            raise ValueError('invalid indoor raster')
        self.corridor.setflags(write=False)
        self.static.setflags(write=False)

    def tile(self, origin, shape=LOCAL_SHAPE):
        def crop(source):
            out = np.zeros(shape, dtype=bool)
            lo = np.rint((origin - self.origin) / self.resolution).astype(int)
            end = lo + np.array(shape)[::-1]
            src0, src1 = np.maximum(lo, 0), np.minimum(end, np.array(source.shape)[::-1])
            dst0, dst1 = src0 - lo, src1 - lo
            if np.all(src1 > src0):
                out[dst0[1]:dst1[1], dst0[0]:dst1[0]] = source[src0[1]:src1[1], src0[0]:src1[0]]
            return out
        return crop(self.corridor), crop(self.static)


class PoseBuffer:
    """Bounded interpolation; never clip or extrapolate a missing pose."""
    def __init__(self):
        self.samples = deque(maxlen=200)

    def clear(self):
        self.samples.clear()

    def add(self, stamp, matrix):
        matrix = rigid(matrix)
        if not np.isfinite(stamp) or (self.samples and stamp <= self.samples[-1][0]):
            raise ValueError('non-monotonic pose')
        self.samples.append((stamp, matrix.copy()))

    def at(self, stamp):
        if not self.samples or not self.samples[0][0] <= stamp <= self.samples[-1][0]:
            raise ValueError('capture-time pose not available')
        times = np.array([s[0] for s in self.samples])
        j = int(np.searchsorted(times, stamp))
        if times[j] == stamp:
            return self.samples[j][1].copy()
        a, b = self.samples[j-1], self.samples[j]
        if round((b[0] - a[0])*NS) > MAX_PAIR_NS:
            raise ValueError('pose interpolation gap')
        ratio = (stamp-a[0])/(b[0]-a[0])
        out = np.eye(4)
        out[:3, 3] = (1-ratio)*a[1][:3, 3] + ratio*b[1][:3, 3]
        out[:3, :3] = Slerp([a[0], b[0]], Rotation.from_matrix([a[1][:3, :3], b[1][:3, :3]]))([stamp]).as_matrix()[0]
        return out


def main():
    import argparse
    parser = argparse.ArgumentParser(description='Validate indoor sidecars without opening any device')
    parser.add_argument('--map', required=True)
    parser.add_argument('--course', required=True)
    args = parser.parse_args()
    try:
        IndoorAssets(args.map, args.course)
    except (ValueError, KeyError, TypeError, OSError) as error:
        parser.exit(2, 'Indoor perception not ready: ' + str(error) + '\n')
    print('Indoor perception map, course, camera identity and optical calibration: PASS')


if __name__ == '__main__':
    main()
