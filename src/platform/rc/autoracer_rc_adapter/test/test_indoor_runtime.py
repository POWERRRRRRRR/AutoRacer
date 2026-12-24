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
    decoded = decode_grid(grid_message(cells, (-1., -2.), 10_250_000_000))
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
        node.epoch_ns = 0
        packet = dict(stamp_ns=10_000_000_000, slot=0, intrinsics=[626., 626., 480., 300.],
                      started_ns=1, grabbed_ns=2, ready_ns=3, received_ns=4,
                      frame_gap_ns=None, sdk_drops=0)
        cells, objects, origin, stamp, _ = node.process(packet, (10_000_000_000, cloud, {}), np.eye(4), np.eye(4))
        assert stamp == 10_000_000_000 and cells.shape == (240, 240)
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
        assert tracked.speed.size and tracked.speed[0] == clear.speed[0]
        crossing = plan(objects=(Obstacle((2., 1.), (0., -.25), .2),))
        assert not crossing.speed.size or crossing.speed[0] == 0.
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
        # A smaller uncertainty estimate on the next observation must not
        # replace an immediate brake with a rolling, truncated trajectory.
        confirmed = Obstacle(objects[0].xy, (0., 0.), objects[0].radius, .10, .15)
        again = plan((confirmed,))
        assert again.reason == 'VERIFIED_BRAKING_FALLBACK'
        assert again.speed[1] < speed and again.speed[-1] == 0.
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
            grid = grid_message(cells, (-2., -5.), n.get_clock().now().nanoseconds)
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


def test_exact_causal_pair_with_delayed_callback_and_epoch():
    from autoracer_rc_adapter.indoor_contract import paired_scan, ros_stamp_ns
    epoch = 1_800_000_000_000_000_001
    # The two nearest scans are indistinguishable in floating-point epoch seconds.
    scans = [(epoch-2, 'old'), (epoch, 'good'), (epoch+1, 'future')]
    assert paired_scan(scans, epoch, epoch+200_000_000)[1] == 'good'
    assert paired_scan(scans[:2], epoch+100_000_000, epoch+200_000_000)[1] == 'good'
    for cam, now in ((epoch+100_000_001, epoch+150_000_000),
                     (epoch, epoch+200_000_001), (epoch, epoch-1)):
        with pytest.raises(ValueError):
            paired_scan(scans[:2], cam, now)
    with pytest.raises(ValueError):
        paired_scan(scans[2:], epoch, epoch+1)
    grid = grid_message(np.zeros((3, 3), np.int8), (0., 0.), epoch)
    assert ros_stamp_ns(grid.header.stamp) == epoch


def test_pcl_plane_sloped_with_outliers_rejects_wall_and_line():
    from autoracer_rc_adapter.indoor_perception import fit_floor
    rng = np.random.default_rng(732)
    x = rng.uniform(.6, 3., 2400)
    y = rng.uniform(-1., 1., len(x))
    z = .04*x-.03*y-.43+rng.normal(0, .002, len(x))
    z[:600] += .135
    plane, support = fit_floor(np.c_[x, y, z])
    assert np.max(abs(plane-[.04, -.03, -.43])) <= .01
    assert .70 < support < .80
    assert fit_floor(np.c_[np.full_like(x, 1.5), y, z])[0] is None
    assert fit_floor(np.c_[x, x*0, z])[0] is None
    assert fit_floor(np.c_[x, y, z][:100])[0] is None


def test_history_cannot_create_hits_or_resurrect_old_free():
    shape = (12, 12)
    m = CausalLocalMap((0., 0.), shape)
    corridor = np.ones(shape, bool)
    static = np.zeros(shape, bool)
    static[5, 6] = True
    camera = np.full(shape, -1, np.int8)
    camera[0, 0] = 0
    laser = np.full_like(camera, -1)

    def update(t, scan):
        return m.update(camera, laser, corridor, static, t, (3., 3., 0.),
                        camera_stamp=t, lidar_stamp=scan)

    laser[5, 3:6] = 0
    update(1., 1.)
    laser[5, 3] = 100
    camera[5, 3] = 0
    cells = update(1.125, 1.05)
    assert cells[5, 3] == 100 and m.observations[5, 3] == 100
    assert m.last_free[5, 4] == 1.05
    assert m.last_occupied[5, 3] == 1.05
    camera[5, 3] = -1
    laser.fill(-1)
    assert update(1.3, 1.3)[5, 3] == 100
    assert np.all(m.observations[5, 3:7] == -1)
    assert update(1.46, 1.46)[5, 3] == -1
    assert update(1.56, 1.56)[5, 4] == -1
    assert update(1.66, 1.66)[5, 6] == 100


def _frame(seq=0):
    return dict(type='frame', seq=seq, slot=seq % 2, serial=42256159,
                stamp_ns=10_000_000_000 + seq*33_333_333, fps=30,
                sdk_drops=0, intrinsics=[626., 626., 480., 300.],
                started_ns=10*seq+1, grabbed_ns=10*seq+2, ready_ns=10*seq+3)


def _stream_with_packets(*packets):
    import queue
    from types import SimpleNamespace
    from autoracer_rc_adapter.indoor_perception_node import DepthStream
    s = DepthStream.__new__(DepthStream)
    s.serial, s.frames, s.closed, s.fault = 42256159, queue.Queue(2), True, None
    s.process = SimpleNamespace(stdout=[json.dumps(p) for p in packets])
    s.read()
    return s


@pytest.mark.parametrize('change', [
    dict(serial=1), dict(seq=3), dict(slot=0), dict(fps=15),
    dict(stamp_ns=10_000_000_000), dict(intrinsics=[626., 626., 484., 300.]),
    dict(ready_ns=8), dict(sdk_drops=-1),
])
def test_bad_zed_frame_rejected_before_buffer_access(change):
    s = _stream_with_packets(_frame(), dict(_frame(1), **change))
    assert s.frames.qsize() == 1 and s.fault


def test_image_gap_is_not_an_sdk_drop_and_queue_is_bounded():
    second = dict(_frame(1), stamp_ns=10_150_000_000)
    stream = _stream_with_packets(_frame(), second)
    assert not stream.fault
    stream.frames.get_nowait()
    packet = stream.frames.get_nowait()
    assert packet['frame_gap_ns'] == 150_000_000 and packet['sdk_drops'] == 0
    stream = _stream_with_packets(_frame(), _frame(1), _frame(2))
    assert stream.fault and stream.frames.qsize() == 2


def test_installed_indoor_side_box_budget():
    """Same 4 m side box and fixed inputs as the original Orin comparison."""
    from autoracer_rc_adapter.avoidance import Grid, Limits
    from autoracer_rc_adapter.indoor_planning import IndoorPlanner
    planner = IndoorPlanner(Limits(.5, 2., 1., 1., .2, .3, departure_speed=.3, horizon=4.5), library())
    x = np.arange(0., 16., .1)
    ref = np.column_stack((x, x*0, x*0+.5))
    cells = np.zeros((240, 240), np.int8)
    cells[121:125, 200:205] = 100
    grid = Grid(cells, .05, (-6., -6.), 10.)
    durations = []
    for i in range(-4, 50):
        planner.previous, planner.side = None, 0
        start = time.perf_counter_ns()
        result = planner.plan(grid, ref, (0., 0., 0.), .5, 0., 10.05)
        ms = (time.perf_counter_ns()-start)/1e6
        assert result.state == 'BYPASS', result.reason
        assert result.speed[-1] == 0.
        if i >= 0:
            durations.append(ms)
    p50, p95 = np.percentile(durations, [50, 95])
    print(f'Indoor side box n=50 P50={p50:.3f} ms P95={p95:.3f} ms')
    # The comparative threshold belongs to the Orin experiment, not other hosts.
    assert p95 < planner.limits.budget*1000


def test_pair_reaches_worker_once_and_late_result_invalidates(asset, context, monkeypatch):
    from concurrent.futures import Future
    from types import SimpleNamespace
    from test_avoidance_node import Capture
    from autoracer_rc_adapter.indoor_contract import ros_stamp_ns
    root, course, data = asset
    data['calibration']['camera_time_to_ros_sec'] = .025
    publish_contract(root, data)
    stream = _stream_with_packets()
    stream.acks = 0
    stream.acknowledge = lambda: setattr(stream, 'acks', stream.acks+1)
    stream.close = lambda: None
    n = IndoorPerceptionNode(context=context, stream_factory=lambda _: stream,
        parameter_overrides=[Parameter('map_path', value=str(root)), Parameter('course_path', value=str(course))])
    try:
        n.grid_pub, n.objects_pub, n.status_pub = Capture(), Capture(), Capture()
        epoch = 1_800_000_000_000_000_001
        n.epoch_ns = epoch
        now = SimpleNamespace(nanoseconds=epoch+100_000_000)
        monkeypatch.setattr(n, 'get_clock', lambda: SimpleNamespace(now=lambda: now))
        calls = []
        def submit(fn, *args):
            calls.append(args)
            return Future()
        monkeypatch.setattr(n.pool, 'submit', submit)
        for t in (0., .1, .2):
            pose = np.eye(4)
            pose[0, 3] = t
            n.poses.add(t, pose)
        cells = np.zeros((3, 3), np.int8)
        n.scans.extend([(epoch, None, {}), (epoch+100_000_001, None, {})])
        stream.frames.put(dict(_frame(), stamp_ns=epoch+75_000_000))
        n.tick()
        assert len(calls) == 1
        _, selected, camera_pose, lidar_pose = calls[0]
        assert selected[0] == epoch and lidar_pose[0, 3] == 0.
        assert camera_pose[0, 3] == pytest.approx(.1)
        n.future.set_result((cells, cells, (0., 0.), epoch, {}))
        stream.frames.put(dict(_frame(1), stamp_ns=epoch+75_000_001))
        now.nanoseconds += 1
        n.tick()
        assert ros_stamp_ns(n.grid_pub.messages[-1].header.stamp) == epoch
        assert n.grid_pub.messages[-1].header == n.objects_pub.messages[-1].header
        assert len(calls) == 2 and stream.acks == 1
        n.future.set_result((cells, cells, (0., 0.), epoch+100_000_001, {}))
        now.nanoseconds = epoch+300_000_002
        n.tick()
        assert stream.acks == 2 and n.last_stamp == epoch
        assert not n.grid_pub.messages[-1].data and not n.objects_pub.messages[-1].data
        assert any('expired during computation' in m.data for m in n.status_pub.messages)
    finally:
        n.destroy_node()


def test_zed_rejects_wrong_device_config_before_acquisition():
    from types import SimpleNamespace
    from autoracer_rc_adapter.zed_depth_worker import checked_intrinsics
    left = SimpleNamespace(fx=626., fy=626., cx=480., cy=300.)
    config = SimpleNamespace(fps=30, resolution=SimpleNamespace(width=960, height=600),
                             calibration_parameters=SimpleNamespace(left_cam=left))
    info = SimpleNamespace(serial_number=42256159, camera_configuration=config)
    assert checked_intrinsics(info, 42256159) == [626., 626., 480., 300.]
    for obj, key, wrong in ((info, 'serial_number', 0), (config, 'fps', 15),
                            (config.resolution, 'height', 720), (config.resolution, 'width', 1280)):
        before = getattr(obj, key)
        setattr(obj, key, wrong)
        with pytest.raises(RuntimeError):
            checked_intrinsics(info, 42256159)
        setattr(obj, key, before)


def test_missing_native_dependencies_prevent_camera_open(asset, context, monkeypatch):
    from autoracer_rc_adapter import indoor_perception_node as module
    root, course, _ = asset
    def unavailable():
        raise RuntimeError('native components missing')
    monkeypatch.setattr(module, 'native_algorithms', unavailable)
    with pytest.raises(RuntimeError, match='native components missing'):
        IndoorPerceptionNode(context=context, stream_factory=lambda _: pytest.fail('opened camera'),
            parameter_overrides=[Parameter('map_path', value=str(root)), Parameter('course_path', value=str(course))])


def test_faster_camera_does_not_reuse_lidar_or_hide_failure(asset, context, monkeypatch):
    from types import SimpleNamespace
    from test_avoidance_node import Capture
    root, course, _ = asset
    stream = _stream_with_packets(_frame())
    acks = []
    stream.acknowledge = lambda: acks.append(True)
    stream.close = lambda: None
    n = IndoorPerceptionNode(context=context, stream_factory=lambda _: stream,
        parameter_overrides=[Parameter('map_path', value=str(root)), Parameter('course_path', value=str(course))])
    try:
        n.grid_pub, n.objects_pub, n.status_pub = Capture(), Capture(), Capture()
        now = SimpleNamespace(nanoseconds=10_000_000_001)
        monkeypatch.setattr(n, 'get_clock', lambda: SimpleNamespace(now=lambda: now))
        n.scans.append((9_950_000_000, None, {}))
        n.last_submitted_ns = n.last_stamp = n.scans[-1][0]
        n.tick()
        assert acks == [True] and not n.grid_pub.messages and n.future is None
        assert n.skipped_images == 1 and n.last_stamp == 9_950_000_000
        stream.fault = 'SDK disconnected'
        with pytest.raises(RuntimeError, match='SDK disconnected'):
            n.tick()
        assert not n.grid_pub.messages[-1].data and not n.objects_pub.messages[-1].data
    finally:
        n.destroy_node()


def test_grid_pair_one_nanosecond_apart_cannot_join(context, monkeypatch):
    from types import SimpleNamespace
    values = dict(avoidance_mode='enabled', perception_input='indoor_fused', max_speed_mps=.5,
                  max_accel_mps2=2., max_decel_mps2=-1., max_lateral_accel_mps2=1.,
                  obstacle_stop_reserve_m=.3)
    node = AvoidanceNode(context=context, parameter_overrides=[Parameter(k, value=v) for k, v in values.items()])
    try:
        epoch = 1_800_000_000_000_000_000
        monkeypatch.setattr(node, 'get_clock', lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=epoch+2)))
        cells = np.zeros((3, 3), np.int8)
        node.receive('fused', grid_message(cells, (0., 0.), epoch))
        node.receive('objects', grid_message(cells, (0., 0.), epoch+1))
        assert not node.inputs
        node.receive('fused', grid_message(cells, (0., 0.), epoch+1))
        assert node.inputs['fused'][0] == node.inputs['objects'][0] == epoch+1
    finally:
        node.destroy_node()


def test_duplicate_notice_never_consumes_a_slot_or_hides_counter_reset():
    frame = _frame()
    notice = dict(type='duplicate', seq=1, stamp_ns=frame['stamp_ns'], sdk_drops=2, grab_ns=5330000)
    ok = _stream_with_packets(frame, notice, dict(_frame(1), sdk_drops=2))
    assert not ok.fault and ok.duplicate[:3] == (1, 1, frame['stamp_ns'])
    assert [ok.frames.get_nowait()['slot'] for _ in range(2)] == [0, 1]
    for invalid in [dict(notice, seq=0), dict(notice, stamp_ns=3), dict(notice, sdk_drops=-1),
                    dict(notice, grab_ns=-1), dict(notice, seq=True)]:
        assert _stream_with_packets(frame, invalid).fault
    assert _stream_with_packets(frame, notice, notice).fault
    assert _stream_with_packets(frame, notice, _frame(1)).fault


def test_duplicate_invalidates_inflight_grid_until_new_pair(asset, context, monkeypatch):
    from concurrent.futures import Future
    from types import SimpleNamespace
    from test_avoidance_node import Capture
    root, course, data = asset
    stream = _stream_with_packets()
    acks = []
    stream.acknowledge = lambda: acks.append(True)
    stream.close = lambda: None
    n = IndoorPerceptionNode(context=context, stream_factory=lambda _: stream,
        parameter_overrides=[Parameter('map_path', value=str(root)), Parameter('course_path', value=str(course))])
    try:
        n.grid_pub, n.objects_pub, n.status_pub = Capture(), Capture(), Capture()
        epoch = n.epoch_ns
        now = SimpleNamespace(nanoseconds=epoch+150_000_000)
        monkeypatch.setattr(n, 'get_clock', lambda: SimpleNamespace(now=lambda: now))
        monkeypatch.setattr(n.pool, 'submit', lambda *args: Future())
        for t in (0., .1, .2):
            n.poses.add(t, np.eye(4))
        n.scans.append((epoch, None, {}))
        raw = epoch+50_000_000-n.offset_ns
        stream.frames.put(dict(_frame(), stamp_ns=raw))
        n.tick()
        assert n.future is not None
        cells = np.zeros((3, 3), np.int8)
        n.future.set_result((cells, cells, (0., 0.), epoch, {}))
        stream.duplicate = (1, 1, raw, 'first')
        n.tick()
        assert not n.grid_pub.messages[-1].data and n.last_stamp is None
        n.tick()
        assert len(acks) == 1 and n.future is None and n.memory is None
        stream.frames.put(dict(_frame(1), stamp_ns=raw+30_000_000))
        n.tick()
        assert len(acks) == 2 and n.future is None
        assert all(not g.data for g in n.grid_pub.messages + n.objects_pub.messages)
        scan = epoch+100_000_000
        n.scans.append((scan, None, {}))
        stream.frames.put(dict(_frame(2), stamp_ns=raw+60_000_000))
        n.tick()
        n.future.set_result((cells, cells, (0., 0.), scan, {}))
        n.tick()
        assert len(acks) == 3 and n.last_stamp == scan and n.grid_pub.messages[-1].data
        stream.duplicate = (2, 3, raw+60_000_000, 'second')
        n.tick()
        assert n.last_stamp is None and not n.objects_pub.messages[-1].data
        assert n.duplicate_count == 2 and not n.fault
    finally:
        n.destroy_node()


def test_lidar_floor_dense_vertical_returns_preserve_occupancy():
    from autoracer_rc_adapter.indoor_perception import lidar_grid

    x, y = np.meshgrid(np.linspace(.9, 2.5, 26), np.linspace(-1., 1., 31))
    floor = np.c_[x.ravel(), y.ravel(), np.full(x.size, -.35)]
    y, z = np.meshgrid(np.linspace(-1., 1., 80), np.linspace(-.33, -.11, 60))
    wall = np.c_[np.full(y.size, 2.7), y.ravel(), z.ravel()]

    def project(cloud):
        return lidar_grid(cloud, np.eye(4), np.array([-6., -6.]), (240, 240))

    assert project(wall)['status'] == 'NO_FLOOR'
    out = project(np.vstack((floor, wall)))
    assert out['status'] == 'OBSERVED' and out['quality'] >= .35
    assert np.count_nonzero(out['cells'] == 100) >= 35
    assert np.count_nonzero(out['cells'] == 0) >= 500


def test_verified_hold_rejects_reverse_motion_and_a_crossing_during_dwell():
    from autoracer_rc_adapter.avoidance import Grid, Limits, Obstacle
    from autoracer_rc_adapter.indoor_planning import IndoorPlanner
    planner = IndoorPlanner(Limits(.5, 2., 1., 1., .2, .3, departure_speed=.3,
                                   budget=.045, horizon=4.5), library())
    x = np.arange(0., 8., .1)
    ref = np.column_stack((x, x*0, x*0+.5))
    cells = np.zeros((240, 240), np.int8)
    g = Grid(cells, .05, (-6., -6.), 10.)

    def solve(v, objects=()):
        return planner.plan(g, ref, (0., 0., 0.), v, 0., 10.05, objects)

    assert solve(-.002).state == 'UNAVAILABLE'
    stopped = solve(-.001)
    assert stopped.state == 'STOP' and not np.any(stopped.speed)
    cells[:, 151:] = 100
    approaching = Obstacle((2.65, 0.), (-.28, 0.), .17, .10, .22)
    assert solve(0., (approaching,)).state == 'STOP'
    for o in (Obstacle((2.65, 0.), (-1., 0.), .17), Obstacle((.4, 1.), (0., -10.), .1)):
        assert solve(0., (o,)).state == 'UNAVAILABLE'
    cells[120, 120] = -1
    assert solve(-.001).state == 'UNAVAILABLE'


def test_braking_reserve_ends_at_exact_checked_arc_length():
    from autoracer_rc_adapter.avoidance import Grid, Limits, Obstacle
    from autoracer_rc_adapter.indoor_planning import IndoorPlanner
    limits = Limits(.5, 2., 1., 1., .2, .3, departure_speed=.3, horizon=4.5)
    planner = IndoorPlanner(limits, library())
    x = np.arange(0., 8., .1)
    ref = np.column_stack((x, x*0, x*0+.5))
    cells = np.zeros((240, 240), np.int8)
    cells[:, 166:] = 100
    g = Grid(cells, .05, (-6., -6.), 10.)
    speed = .478
    lag = .05 + limits.latency + limits.budget
    end = speed*lag + speed**2/(2*limits.decel) + limits.stopping_margin
    envelope = .19 + .10 + .5*(lag + speed/limits.decel + 1.)

    def solve(gap):
        centre = end + limits.front + limits.clearance + envelope + gap
        obj = Obstacle((centre, 0.), (0., 0.), .19, .10, .5)
        return planner.plan(g, ref, (0., 0., 0.), speed, 0., 10.05, (obj,))

    # First case has room for the entire sweep and the numerical guard.
    # The second intersects the expanded obstacle only in the reserve.
    assert solve(.007).reason == 'VERIFIED_BRAKING_FALLBACK'
    assert solve(-.001).state == 'UNAVAILABLE'


@pytest.mark.parametrize("value", [-1, 100])
def test_tight_brake_arc_resolves_sampling_uncertainty_only(value):
    from autoracer_rc_adapter.avoidance import Grid, Limits, Obstacle
    from autoracer_rc_adapter.indoor_planning import IndoorPlanner
    limits = Limits(4.3, 2., 1., 1., .2, .3, departure_speed=.3, horizon=4.5)
    x = np.arange(0., 8., .1)
    ref = np.column_stack((x, x*0, x*0+4.3))

    def solve(gap, steer=0., intrusion=False, objects=(), preview=True):
        pl = IndoorPlanner(limits, library())
        if preview:
            pl._preview_target = 1.155
            pl._correction_band = 1.2
        cells = np.zeros((240, 240), np.int8)
        cells[128:] = value
        if intrusion:
            cells[127, 144] = value
        grid = Grid(cells, .05, (-6., -6.), 10.)
        return pl.plan(grid, ref, (0., -gap, 0.), 1.155, steer, 10.05, objects)

    result = solve(.005)
    assert result.reason == 'VERIFIED_BRAKING_FALLBACK'
    assert result.speed[-1] == 0. and result.xy[-1, 0] < .68
    assert solve(.005, preview=False).state == 'UNAVAILABLE'
    assert solve(-.001).state == 'UNAVAILABLE'
    assert solve(.005, .01).state == 'UNAVAILABLE'
    assert solve(.005, intrusion=True).state == 'UNAVAILABLE'
    assert solve(.005, objects=(Obstacle((2., 0.), (0., 0.), .15),)).state == 'UNAVAILABLE'


def test_corner_candidate_screen_matches_nonuniform_curvature():
    from autoracer_rc_adapter.avoidance import _geometry
    from autoracer_rc_adapter.indoor_planning import _steerable
    rng = np.random.default_rng(5812)
    # Unequal spacings and a reverse heading exercise the arc metric and pi wrap.
    steps = rng.uniform(.12, .35, (96, 15))
    angle = np.pi + np.cumsum(steps * rng.uniform(-1., 1., (96, 1)), axis=1)
    xy = np.stack((np.cos(angle), np.sin(angle)), axis=2)
    paths = np.cumsum(xy * steps[:, :, None], axis=1)
    bound = np.tan(.349)/.60
    expected = np.array([max(abs(_geometry(p)[2])) <= bound for p in paths])
    assert expected.any() and not expected.all()
    np.testing.assert_array_equal(_steerable(paths, bound), expected)
    paths[0, 1] = paths[0, 0]
    assert not _steerable(paths, bound)[0]


def test_lidar_crop_keeps_full_precision_at_body_edges():
    from autoracer_rc_adapter.indoor_perception import _lidar_returns

    rng = np.random.default_rng(239)
    for scalar in (np.float32, np.float64):
        bounds = np.array([[-.410, -.300, -.4615], [.470, .300, .0535]])
        edges = np.array(bounds, dtype=scalar)
        points = np.vstack((rng.normal(size=(5000, 3)).astype(scalar),
                            edges, np.nextafter(edges, 0.),
                            np.nextafter(edges, edges*2),
                            np.diag(edges[1]), np.diag(edges[0]),
                            np.array([[np.inf, 0., 0.], [0., -np.inf, 0.],
                                      [0., 0., np.nan]], dtype=scalar)))
        body = ((points >= bounds[0]) & (points <= bounds[1])).all(1)
        expected = points[np.isfinite(points).all(1) & ~body]
        cropped = _lidar_returns(points)
        assert cropped.dtype == points.dtype
        np.testing.assert_array_equal(cropped, expected)
        assert _lidar_returns(points[:0]).shape == (0, 3)
