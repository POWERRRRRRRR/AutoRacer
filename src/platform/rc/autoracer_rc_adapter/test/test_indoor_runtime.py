"""Permanent indoor contracts; synthetic sensors, no hardware/control access."""
import json
import os
from pathlib import Path
import time

os.environ.setdefault('ROS_DOMAIN_ID', '164')
os.environ.setdefault('ROS_LOCALHOST_ONLY', '1')
import numpy as np
import pytest
import rclpy
from rclpy.context import Context
from rclpy.parameter import Parameter
from sensor_msgs.msg import PointCloud2, PointField
from nav_msgs.msg import OccupancyGrid

from autoracer_rc_adapter.indoor_contract import IndoorAssets, PoseBuffer, geometry_hash, sha256
from autoracer_rc_adapter.indoor_perception import CausalLocalMap, fuse_local
from autoracer_rc_adapter.indoor_perception_node import decode_cloud, grid_message, IndoorPerceptionNode
from autoracer_rc_adapter.avoidance_node import AvoidanceNode, decode_grid


def publish_contract(root, data):
    contract = root / 'indoor_perception.json'
    contract.write_text(json.dumps(data))
    (root / 'release_manifest.json').write_text(json.dumps(dict(
        map_id=root.name, status='PASS', publication_status='PUBLISHED',
        perception_contract_sha256=sha256(contract))))


@pytest.fixture
def asset(tmp_path, monkeypatch):
    product = tmp_path / 'renamed-product'
    (product / 'dependencies').mkdir(parents=True)
    (product / 'dependencies/versions.lock.yaml').touch()
    (product / 'src/core/autoracer_bringup').mkdir(parents=True)
    (product / 'src/core/autoracer_bringup/package.xml').touch()
    monkeypatch.setattr('autoracer_rc_adapter.indoor_contract.__file__', str(product / 'indoor_contract.py'))
    root = product / 'maps/fixture'
    root.mkdir(parents=True)
    course = tmp_path/'course.csv'
    course.write_text('s,x,y,z,yaw,curvature,left_offset,right_offset,target_velocity,target_acceleration\n' +
        ''.join(f'{i},{i},0,0,0,0,3,3,0.6,0\n' for i in range(10)))
    corridor = np.ones((400, 400), bool)
    static = np.zeros_like(corridor)
    static[100:104] = True
    np.savez_compressed(root/'indoor_grid.npz', corridor=corridor, static=static,
                        origin=[-10., -10.], resolution=.05)
    lidar = np.eye(4)
    lidar[:3, 3] = [.28, 0., .3465]
    camera = np.eye(4)
    camera[:3, 3] = [.4, 0., .35]
    data = dict(schema='rc.indoor_perception.v1', frame='map', map_id='fixture',
                approved_for_driving=True, course_geometry_sha256=geometry_hash(course),
                grid_file='indoor_grid.npz', grid_sha256=sha256(root/'indoor_grid.npz'),
                calibration=dict(approved=True, evidence='SYNTHETIC TEST ONLY',
                    camera_frame='zed_left_flu', T_base_camera=camera.tolist(),
                    T_base_lidar=lidar.tolist(), serial_number=42256159, camera_time_to_ros_sec=0.))
    publish_contract(root, data)
    return root, course, data


def test_foreign_product_map_rejected(asset, tmp_path):
    root, course, _ = asset
    foreign = tmp_path / 'other' / 'maps' / root.name
    foreign.parent.mkdir(parents=True)
    root.rename(foreign)
    root.symlink_to(foreign, target_is_directory=True)
    for path in (foreign, root):
        with pytest.raises(ValueError, match='formal product map'):
            IndoorAssets(path, course)


def test_reject_replaced_calibration_even_when_still_well_formed(asset):
    root, course, data = asset
    data['calibration']['camera_time_to_ros_sec'] = .001
    (root / 'indoor_perception.json').write_text(json.dumps(data))
    with pytest.raises(ValueError, match='differs from published map'):
        IndoorAssets(root, course)


def test_assets_bound_to_geometry_not_speed(asset):
    root, course, _ = asset
    a = IndoorAssets(root, course)
    course.write_text(course.read_text().replace(',0.6,0', ',0.3,0'))
    IndoorAssets(root, course)
    assert not a.static.flags.writeable
    course.write_text(course.read_text().replace(',3,3,', ',2,3,'))
    with pytest.raises(ValueError, match='geometry'):
        IndoorAssets(root, course)


@pytest.mark.parametrize('change', ['approval', 'calibration', 'camera_frame', 'transform', 'hash', 'serial', 'escape'])
def test_reject_invalid_or_unapproved_assets(asset, change):
    root, course, data = asset
    if change == 'approval': data['approved_for_driving'] = False
    if change == 'calibration': data['calibration']['approved'] = False
    if change == 'camera_frame': data['calibration']['camera_frame'] = 'housing_bottom'
    if change == 'transform': data['calibration']['T_base_camera'][0][0] = 2.
    if change == 'hash': data['grid_sha256'] = '0'*64
    if change == 'serial': data['calibration']['serial_number'] = 1
    if change == 'escape': data['grid_file'] = '../indoor_grid.npz'
    publish_contract(root, data)
    with pytest.raises(ValueError): IndoorAssets(root, course)


def test_pose_capture_time_no_extrapolation():
    b = PoseBuffer()
    a = np.eye(4)
    b.add(10., a)
    a[0, 3] = .04
    b.add(10.04, a)
    assert b.at(10.02)[0, 3] == pytest.approx(.02)
    for t in (9.99, 10.041):
        with pytest.raises(ValueError): b.at(t)
    with pytest.raises(ValueError): b.add(10.04, a)
    b.add(11., a)
    with pytest.raises(ValueError, match='gap'): b.at(10.5)


def test_memory_recenter_preserves_age_and_unknown():
    m = CausalLocalMap((0., 0.), (10, 10))
    m.last_free[4, 5] = 10.
    m.last_occupied[3, 2] = 9.
    m.recenter(np.array([.10, -.05]))
    assert m.last_free[5, 3] == 10.
    assert m.last_occupied[4, 0] == 9.
    assert np.isneginf(m.last_free[0]).all()
    assert np.isneginf(m.last_free[:, -2:]).all()
    m.recenter(np.array([20., 20.]))
    assert np.isneginf(m.last_free).all()


def test_occupancy_veto_and_missing_input_cannot_renew_free():
    shape = (20, 20)
    free = np.zeros(shape, np.int8)
    unknown = np.full(shape, -1, np.int8)
    lidar = free.copy()
    lidar[10, 10] = 100
    corridor = np.ones(shape, bool)
    corridor[:, :3] = False
    static = np.zeros(shape, bool)
    m = CausalLocalMap((0., 0.), shape)
    cells = m.update(free, lidar, corridor, static, 10., (0., 0., 0.), camera_stamp=10., lidar_stamp=10.)
    assert cells[10, 10] == 100
    assert np.all(cells[:, :3] == -1)
    cells = m.update(unknown, unknown, corridor, static, 10.1, (0., 0., 0.), camera_stamp=10.1, lidar_stamp=10.1)
    assert np.all(cells == -1)
    assert np.all(fuse_local(free, free, corridor, static, 10.3, camera_stamp=10., lidar_stamp=10.) == -1)


def test_padded_cloud_rows_and_grid_roundtrip():
    msg = PointCloud2()
    msg.header.frame_id = 'lidar_top'
    msg.height, msg.width, msg.point_step, msg.row_step = 2, 2, 12, 32
    msg.fields = [PointField(name=k, offset=i*4, datatype=7, count=1) for i, k in enumerate(('x', 'y', 'z'))]
    raw = bytearray(64)
    view = np.ndarray((2, 2, 3), np.float32, buffer=raw, strides=(32, 12, 4))
    view[:] = np.arange(12).reshape(2, 2, 3)
    msg.data = bytes(raw)
    assert np.array_equal(decode_cloud(msg), np.arange(12).reshape(4, 3))
    msg.header.frame_id = 'base_link'
    with pytest.raises(ValueError): decode_cloud(msg)
    cells = np.zeros((10, 10), np.int8)
    cells[3, 4] = 100
    decoded = decode_grid(grid_message(cells, (-1., -2.), 10.25))
    assert np.array_equal(decoded.cells, cells) and decoded.stamp == 10.25


@pytest.fixture
def context():
    c = Context()
    rclpy.init(context=c)
    yield c
    c.shutdown()


def library():
    if 'INDOOR_GEOMETRY_LIBRARY' in os.environ:
        return os.environ['INDOOR_GEOMETRY_LIBRARY']
    from ament_index_python.packages import get_package_prefix
    return str(Path(get_package_prefix('autoracer_rc_adapter'))/'lib/libindoor_geometry.so')


def test_full_resolution_geometry_and_fixed_wall_separation(asset, context):
    import queue
    class FakeStream:
        def __init__(self, serial):
            self.frames = queue.Queue()
            self.buffers = np.zeros((2, 2, 600, 960), np.float32)
            self.fault = None
            self.closed = False
        def close(self): self.closed = True
    root, course, _ = asset
    node = IndoorPerceptionNode(context=context, stream_factory=FakeStream,
        parameter_overrides=[Parameter('map_path', value=str(root)), Parameter('course_path', value=str(course))])
    try:
        node.library = library()
        rows = np.arange(600)[:, None]
        with np.errstate(divide='ignore', invalid='ignore'):
            depth = np.broadcast_to(.35*626./(rows-300.), (600, 960)).copy()
        depth[rows[:, 0] <= 300] = np.inf
        node.stream.buffers[0, 0] = depth
        xs, ys = np.meshgrid(np.linspace(-5., 5., 130), np.linspace(-5., 5., 130))
        cloud = np.c_[xs.ravel(), ys.ravel(), np.full(xs.size, -.3465)].astype(np.float32)
        box = np.array([[x, y, z] for x in np.arange(2., 2.3, .03)
                        for y in np.arange(-.2, .2, .03) for z in [-.2, -.1, 0.]])
        cloud = np.r_[cloud, box]
        packet = dict(stamp=10., slot=0, intrinsics=[626., 626., 480., 300.])
        cells, objects, origin, stamp, _ = node.process(packet, (10., cloud), np.eye(4), np.eye(4))
        assert stamp == 10. and cells.shape == (240, 240)
        corridor, static = node.assets.tile(origin)
        assert np.all(cells[static] == 100)
        assert np.all(objects[static] == -1)
        assert (objects == 100).sum() > 5
        assert (cells == 0).sum() > 1000
        assert np.array_equal(node.assets.static, np.load(root/'indoor_grid.npz')['static'])
        assert all('/control/' not in p.topic_name for p in node.publishers)
    finally:
        stream = node.stream
        node.destroy_node()
        assert stream.closed


def test_fused_node_rejects_unpaired_and_expired_grid(context):
    values = dict(avoidance_mode='enabled', perception_input='indoor_fused', max_speed_mps=.6,
                  max_accel_mps2=.5, max_decel_mps2=-.8, max_lateral_accel_mps2=.7,
                  obstacle_stop_reserve_m=.15)
    n = AvoidanceNode(context=context, parameter_overrides=[Parameter(k, value=v) for k, v in values.items()])
    try:
        from test_avoidance_node import inputs, captures
        captures(n)
        data = inputs(n)
        for key in ('odom', 'steer', 'reference'): n.receive(key, data[key])
        n.receive('fused', data['camera'])
        n.tick()
        assert n.output.messages[-1].points == []
        assert json.loads(n.status.messages[-1].data)['reason'] == 'MISSING_FUSED'
        other = data['lidar']
        other.info.origin.position.x += .1
        n.receive('objects', other)
        n.tick()
        assert json.loads(n.status.messages[-1].data)['reason'] == 'FUSED_GRID_PAIR_MISMATCH'
        # A half-received new frame must not replace the preceding complete pair.
        old = n.inputs['fused']
        data['camera'].header.stamp.nanosec += 1
        n.receive('fused', data['camera'])
        assert n.inputs['fused'] is old
        n.receive('fused', OccupancyGrid())
        assert 'fused' not in n.inputs
        assert all('/control/' not in p.topic_name for p in n.publishers)
    finally: n.destroy_node()


def test_owned_sdk_process_cleanup_without_hardware(monkeypatch):
    import subprocess
    from multiprocessing import shared_memory
    from autoracer_rc_adapter import indoor_perception_node as module
    original = subprocess.Popen
    launched = []
    def fake_sdk(command, **kwargs):
        launched.append(command)
        return original(['/usr/bin/python3', '-c',
            'import time; time.sleep(30)'], **kwargs)
    monkeypatch.setattr(module.subprocess, 'Popen', fake_sdk)
    stream = module.DepthStream(42256159)
    name = stream.shm.name
    stream.close()
    stream.close()  # Idempotent cleanup; never global process killing.
    assert stream.process.poll() is not None
    assert not stream.thread.is_alive()
    assert '--serial' in launched[0] and '42256159' in launched[0]
    with pytest.raises(FileNotFoundError): shared_memory.SharedMemory(name=name)


def test_indoor_departure_requires_full_clear_window_and_stopping_reserve(context):
    from autoracer_rc_adapter.avoidance import Grid, Obstacle
    from autoracer_rc_adapter.indoor_contract import LOCAL_SHAPE, CELL_SIZE_M, local_origin

    values = dict(avoidance_mode='enabled', perception_input='indoor_fused', max_speed_mps=.5,
                  max_accel_mps2=2., max_decel_mps2=-1., max_lateral_accel_mps2=1.,
                  obstacle_stop_reserve_m=.3, departure_speed_mps=.3)
    node = AvoidanceNode(context=context, parameter_overrides=[Parameter(k, value=v) for k, v in values.items()])
    try:
        assert LOCAL_SHAPE == (240, 240) and CELL_SIZE_M == .05
        assert node.limits.budget == .045 and node.limits.max_age == .2
        assert node.limits.horizon == 4.5
        origin = local_origin(np.zeros(2), np.zeros(2))
        x = np.arange(0., 16., .1)
        ref = np.column_stack((x, x*0, x*0+.5))
        ref[0, 2] = .3
        cells = np.zeros(LOCAL_SHAPE, np.int8)

        def plan(objects=(), age=.1):
            grid = Grid(cells, CELL_SIZE_M, tuple(origin), 10.)
            return node.planner.plan(grid, ref, (0., 0., 0.), 0., 0., 10. + age, objects)

        clear = plan()
        assert clear.state == 'FOLLOW' and clear.speed[0] == .3
        assert max(clear.speed) <= .5 and clear.speed[-1] == 0.
        assert plan(age=.21).reason == 'STALE_GRID'
        tracked = plan(objects=(Obstacle((0., 5.), (0., 0.), .1),))
        assert tracked.speed.size and tracked.speed[0] == 0.
        for obstacle in (100, -1):
            cells[:, 176:] = obstacle  # Only 2.8 m of verified road remains.
            held = plan()
            assert held.speed.size and held.speed[0] == held.speed[-1] == 0.
        cells[:, :] = 0
        cells[0, 0] = 1  # Invalid even outside the cropped planning corridor.
        assert plan().reason == 'INVALID_INPUT'
    finally:
        node.destroy_node()


@pytest.mark.parametrize('speed', [.3, .5])
def test_new_track_requires_verified_braking_volume(context, speed):
    from autoracer_rc_adapter.avoidance import Grid, GridTracker, Obstacle

    values = dict(avoidance_mode='enabled', perception_input='indoor_fused', max_speed_mps=.5,
                  max_accel_mps2=2., max_decel_mps2=-1., max_lateral_accel_mps2=1.,
                  obstacle_stop_reserve_m=.3, departure_speed_mps=.3)
    node = AvoidanceNode(context=context, parameter_overrides=[Parameter(k, value=v) for k, v in values.items()])
    try:
        x = np.arange(0., 16., .1)
        ref = np.column_stack((x, x*0, x*0+.5))
        cells = np.zeros((240, 240), np.int8)
        cells[121:125, 200:205] = 100
        grid = Grid(cells, .05, (-6., -6.), 10.)
        objects = GridTracker().update(grid)
        assert len(objects) == 1 and objects[0].growth == .5

        def plan(tracks=objects, age=.05):
            return node.planner.plan(grid, ref, (0., 0., 0.), speed, 0., 10.+age, tracks)

        stop = plan()
        assert (stop.state, stop.reason) == ('STOP', 'VERIFIED_BRAKING_FALLBACK')
        assert len(stop.xy) >= 4 and stop.speed[0] == speed and stop.speed[-1] == 0.
        first = np.flatnonzero(stop.speed == 0.)[0]
        assert np.all(np.diff(stop.speed[:first+1]) < 0) and np.all(np.diff(stop.times) > 0)
        assert stop.xy[first, 0] == pytest.approx(speed**2 / (2*node.limits.decel))
        assert np.allclose(stop.acceleration[:first], -node.limits.decel)
        assert np.all(stop.speed[first:] == 0.) and np.all(stop.acceleration[first:] == 0.)
        assert np.all(np.diff(stop.xy[:, 0]) > 0) and stop.xy[-1, 0] >= .30
        assert not len(plan(age=.201).xy)
        # An approaching object can reach the car in the stopped dwell.
        assert not len(plan([Obstacle((3., 0.), (-1.6, 0.), .2)]).xy)
        # This crossing is over by the nominal first sample at age + latency.
        # Only checking the nominal braking points and dwell would miss it.
        crossing = Obstacle((.5, .9), (0., -8.), .1)
        assert not len(plan((*objects, crossing)).xy)
        if speed == .5:
            # Unknown from x=1.45 m. The end of the reserve overlaps it
            # when accounting for time spent planning the stop.
            cells[:, 149:] = -1
            assert not len(plan(age=.1).xy)
        # Stop point is clear, but the additional delay/reserve is unknown.
        cells[:, 140:150] = -1
        assert not len(plan().xy)
    finally:
        node.destroy_node()


@pytest.mark.parametrize('scene,expected', [('clear', 'FOLLOW'), ('box', 'BYPASS'), ('blocked', 'STOP')])
def test_fused_ros_messages_to_actual_planner_and_expiry(context, monkeypatch, scene, expected):
    from types import SimpleNamespace
    from rclpy.time import Time
    from test_avoidance_node import inputs, captures
    values = dict(avoidance_mode='enabled', perception_input='indoor_fused', max_speed_mps=.6,
                  max_accel_mps2=.5, max_decel_mps2=-.8, max_lateral_accel_mps2=.7,
                  obstacle_stop_reserve_m=.15, planning_budget_sec=.5)
    n = AvoidanceNode(context=context, parameter_overrides=[Parameter(k, value=v) for k, v in values.items()])
    current = [10.]
    monkeypatch.setattr(n, 'get_clock', lambda: SimpleNamespace(now=lambda: Time(nanoseconds=int(current[0]*1e9))))
    try:
        captures(n)
        data = inputs(n)
        cells = np.zeros((100, 200), np.int8)
        if scene == 'box': cells[45:49, 60:63] = 100
        if scene == 'blocked': cells[:, 60:63] = 100
        # Supply repeated stationary-object observations before the final assertion.
        # This is observed history, not a manually forced static label.
        for step in range(8):
            current[0] = 10.+step*.1
            stamp = n.get_clock().now().to_msg()
            for key in ('odom', 'reference'):
                data[key].header.stamp = stamp
                n.receive(key, data[key])
            data['steer'].stamp = stamp
            n.receive('steer', data['steer'])
            grid = grid_message(cells, (-2., -5.), current[0])
            grid.info.resolution = .1
            n.receive('fused', grid)
            n.receive('objects', grid)
            n.tick()
        result = json.loads(n.status.messages[-1].data)
        assert result['state'] == expected, result
        points = n.output.messages[-1].points
        assert len(points) >= 4
        if expected == 'STOP': assert points[-1].longitudinal_velocity_mps == 0.
        if expected == 'BYPASS': assert max(abs(p.pose.position.y) for p in points) > .3
        # Losing live input must retract even the previously successful trajectory.
        current[0] += .21
        n.tick()
        assert n.output.messages[-1].points == []
        assert json.loads(n.status.messages[-1].data)['state'] == 'UNAVAILABLE'
    finally: n.destroy_node()
