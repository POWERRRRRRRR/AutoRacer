#!/usr/bin/env python3
"""Independent, offline LiDAR/IMU reference; never a calibrated ground truth.

CLI: python3 manual_model_lio.py --episode EPISODE --config manual_model.yaml
Only the lio configuration section is consumed. Raw input: raw/rosbag2.
Output status PASS means extraction/declared quality gates passed, not accuracy.
"""
from __future__ import annotations

import argparse
import csv
import hashlib
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

SOURCE = Path(__file__).resolve()
WORKSPACE = SOURCE.parents[2]
NATIVE_DIR = WORKSPACE / 'data/mapping/.cache/lio_sam_ws'
DEFAULTS = dict(
    lidar_topic='/sensing/lidar/raw/pointcloud', imu_topic='/sensing/imu/raw/imu_data',
    replay_rate=0.5, startup_timeout_sec=30.0, drain_timeout_sec=60.0,
    drain_quiet_sec=3.0, minimum_reference_samples=20,
    minimum_span_coverage=0.75, minimum_valid_fraction=0.80,
    maximum_reference_gap_sec=0.30, maximum_reference_speed_mps=30.0,
    maximum_point_time_sec=0.20, maximum_imu_gap_sec=0.05,
)
COLUMNS = ['timestamp_ns', 'x_m', 'y_m', 'z_m', 'qx', 'qy', 'qz', 'qw',
           'velocity_x_mps', 'velocity_y_mps', 'velocity_z_mps',
           'speed_mps', 'derivative_start_ns', 'derivative_end_ns',
           'valid', 'degenerate', 'reason']


def digest(path):
    h = hashlib.sha256()
    with Path(path).open('rb') as f:
        for b in iter(lambda: f.read(1024 * 1024), b''):
            h.update(b)
    return h.hexdigest()


def write_json(path, data):
    path = Path(path)
    tmp = path.with_name(path.name + '.tmp')
    tmp.write_text(json.dumps(data, indent=2, ensure_ascii=False, allow_nan=False) + '\n')
    tmp.replace(path)


def configuration(path):
    import yaml
    document = yaml.safe_load(Path(path).read_text()) or {}
    section = document.get('lio', {})
    if not isinstance(section, dict):
        raise ValueError('config.lio must be a mapping')
    unknown = set(section) - set(DEFAULTS)
    if unknown:
        raise ValueError(f'Unknown lio configuration keys: {sorted(unknown)}')
    cfg = {**DEFAULTS, **section}
    for k, v in cfg.items():
        if k.endswith('_topic'):
            if not isinstance(v, str) or not v.startswith('/'):
                raise ValueError(f'{k}: absolute raw sensor topic required')
            # Explicit raw sensor boundary; no wheel/fusion substitutions.
            if v != DEFAULTS[k]:
                raise ValueError(f'{k}: this reviewed adapter requires {DEFAULTS[k]}')
        elif isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) or v <= 0:
            raise ValueError(f'{k}: finite positive number required')
    if not 0 < cfg['replay_rate'] <= 1:
        raise ValueError('replay_rate must be in (0,1]')
    for k in ('minimum_span_coverage', 'minimum_valid_fraction'):
        if cfg[k] > 1:
            raise ValueError(f'{k} must not exceed 1')
    if cfg['minimum_reference_samples'] < 3:
        raise ValueError('minimum_reference_samples must be >=3')
    return cfg


def local_file(path):
    """The product and the native cache must not delegate files to another checkout."""
    if not path.is_relative_to(WORKSPACE) or path.resolve() != path or not path.is_file():
        raise RuntimeError(f'Missing or linked product file: {path}')
    return path


def ros_environment():
    """Use installed dependencies only; re-exec once when invoked from plain Python."""
    if (SOURCE != WORKSPACE / 'tools/dynamics/manual_model_lio.py'
            or Path(os.environ.get('AUTORACER_PRODUCT_ROOT', WORKSPACE)).resolve() != WORKSPACE):
        raise RuntimeError('LIO must run from the current AutoRacer product')
    local_file(WORKSPACE / 'AutoRacer')
    ros_env = local_file(WORKSPACE / 'scripts/ros_env.sh')
    setup = NATIVE_DIR / 'install/setup.bash'
    if not setup.is_file():
        raise RuntimeError(f'Existing LIO-SAM installation missing: {setup}; no download/build attempted')
    local_file(setup)
    if os.environ.get('_MANUAL_LIO_ENV') == str(WORKSPACE):
        return
    env = dict(os.environ, _MANUAL_LIO_ENV=str(WORKSPACE), PYTHONDONTWRITEBYTECODE='1', PYTHONNOUSERSITE='1',
               AUTORACER_PRODUCT_ROOT=str(WORKSPACE),
               AUTORACER_FILTER_CONDA='true', AUTORACER_SOURCE_VENDOR_SETUP='false',
               AUTORACER_SOURCE_PRODUCT_SETUP='false')
    # Start from ROS and the declared LIO installation only, never the recording overlay.
    for key in ('PYTHONHOME', 'PYTHONPATH', 'BASH_ENV', 'AMENT_PREFIX_PATH', 'COLCON_PREFIX_PATH',
                'CMAKE_PREFIX_PATH', 'LIBRARY_PATH', 'LD_LIBRARY_PATH', 'CPATH', 'PKG_CONFIG_PATH',
                'C_INCLUDE_PATH', 'CPLUS_INCLUDE_PATH'):
        env.pop(key, None)
    env['PATH'] = '/usr/bin:/bin'
    cmd = ('cd "$AUTORACER_PRODUCT_ROOT" && source "$1" && source "$2" && '
           'shift 2 && exec /usr/bin/python3 -B "$@"')
    os.execve('/bin/bash', ['bash', '-c', cmd, 'manual-lio', str(ros_env), str(setup),
                           str(SOURCE), *sys.argv[1:]], env)


def stamp_ns(message):
    return int(message.header.stamp.sec) * 1_000_000_000 + int(message.header.stamp.nanosec)


def rotation(q):
    import numpy as np
    q = np.asarray(q, dtype=float)
    norm = float(np.linalg.norm(q))
    if not np.isfinite(q).all() or not 0.98 <= norm <= 1.02:
        raise ValueError('Invalid/non-unit orientation quaternion')
    x, y, z, w = q / norm
    return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                     [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                     [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])


def validate_cloud(message, cfg):
    """Require genuine C32 ring and relative seconds; never invent point times."""
    import numpy as np
    fields = {f.name: f for f in message.fields}
    types = {'x': (7, 'f4'), 'y': (7, 'f4'), 'z': (7, 'f4'),
             'intensity': (7, 'f4'), 'ring': (4, 'u2'), 'time': (7, 'f4')}
    if message.header.frame_id != 'lidar_top' or message.is_bigendian:
        raise ValueError('Expected little-endian raw C32 frame lidar_top')
    if not message.width or not message.height or not message.is_dense:
        raise ValueError('Raw cloud must be nonempty and dense')
    for name, (datatype, _) in types.items():
        if name not in fields or fields[name].datatype != datatype or fields[name].count != 1:
            raise ValueError(f'Raw point field {name} missing/wrong type; high-fidelity C32 required')
        if fields[name].offset + np.dtype(types[name][1]).itemsize > message.point_step:
            raise ValueError('Point field extends beyond point_step')
    if message.row_step < message.width * message.point_step or len(message.data) != message.height * message.row_step:
        raise ValueError('Invalid pointcloud data size/row layout')
    dtype = np.dtype({'names': list(types),
                      'formats': ['<' + v[1] for v in types.values()],
                      'offsets': [fields[k].offset for k in types], 'itemsize': message.point_step})
    points = np.ndarray((message.height, message.width), dtype=dtype,
                        buffer=message.data, strides=(message.row_step, message.point_step)).reshape(-1)
    for k in ('x', 'y', 'z', 'time', 'intensity'):
        if not np.isfinite(points[k]).all():
            raise ValueError(f'Nonfinite pointcloud field: {k}')
    t = points['time']
    if (points['ring'] >= 32).any() or t.min() < 0 or t.max() > cfg['maximum_point_time_sec']:
        raise ValueError('Invalid ring or per-point relative scan time')
    if t.max() <= 0 or abs(float(t[-1])-float(t.max())) > 1e-5:
        raise ValueError('Missing genuine point times / last point does not bound scan duration')
    return float(t.max())


def export_bag(raw, dest, cfg, namespace):
    import numpy as np
    import rosbag2_py as bag
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import PointCloud2, Imu
    reader = bag.SequentialReader()
    reader.open(bag.StorageOptions(uri=str(raw), storage_id='sqlite3'), bag.ConverterOptions('cdr', 'cdr'))
    types = {x.name: x.type for x in reader.get_all_topics_and_types()}
    expected = {cfg['lidar_topic']: ('sensor_msgs/msg/PointCloud2', PointCloud2, 'points'),
                cfg['imu_topic']: ('sensor_msgs/msg/Imu', Imu, 'imu')}
    for topic, (typename, _, _) in expected.items():
        if types.get(topic) != typename:
            raise ValueError(f'Missing raw sensor topic/type {topic}: {typename}')
    reader.set_filter(bag.StorageFilter(topics=list(expected)))
    writer = bag.SequentialWriter()
    writer.open(bag.StorageOptions(uri=str(dest), storage_id='sqlite3'), bag.ConverterOptions('cdr', 'cdr'))
    for typename, _, suffix in expected.values():
        writer.create_topic(bag.TopicMetadata(name=f'{namespace}/{suffix}', type=typename,
                                             serialization_format='cdr'))
    stamps = {x: [] for x in expected}
    offsets = {x: [] for x in expected}
    cloud_ends = []
    # Copy serialized sensor payloads byte-for-byte, changing topic and bag scheduling time only.
    while reader.has_next():
        topic, payload, storage_ns = reader.read_next()
        _, cls, suffix = expected[topic]
        message = deserialize_message(payload, cls)
        ns = stamp_ns(message)
        if ns <= 0 or (stamps[topic] and ns <= stamps[topic][-1]):
            raise ValueError(f'Nonpositive/nonmonotonic sensor header timestamp: {topic}')
        if suffix == 'points':
            duration = validate_cloud(message, cfg)
            cloud_ends.append(ns + round(duration * 1e9))
        else:
            q = message.orientation
            rotation([q.x, q.y, q.z, q.w])
            values = [getattr(v, axis) for v in (message.linear_acceleration, message.angular_velocity)
                      for axis in ('x', 'y', 'z')]
            if message.header.frame_id != 'imu_link' or message.orientation_covariance[0] < 0 or not np.isfinite(values).all():
                raise ValueError('Invalid original USB IMU frame/orientation/vector')
        stamps[topic].append(ns)
        offsets[topic].append((storage_ns - ns) * 1e-9)
        writer.write(f'{namespace}/{suffix}', payload, ns)
    del writer
    del reader
    ls, ims = stamps[cfg['lidar_topic']], stamps[cfg['imu_topic']]
    if len(ls) < 5 or len(ims) < 20:
        raise ValueError('Too few original LiDAR/IMU samples')
    imu_gap = float(np.diff(np.array(ims, dtype=np.int64)).max() * 1e-9)
    if imu_gap > cfg['maximum_imu_gap_sec']:
        raise ValueError(f'Original IMU gap {imu_gap:.6f}s exceeds configured limit')
    eligible = [s for s, end in zip(ls[:-2], cloud_ends[:-2]) if ims[0] <= s and end <= ims[-1]]
    if len(eligible) < 3:
        raise ValueError('No adequate scans bracketed by original IMU')
    return dict(counts={k: len(v) for k, v in stamps.items()},
                input_topics=list(expected), derived_topics=[f'{namespace}/points', f'{namespace}/imu'],
                lidar_first_ns=ls[0], lidar_last_ns=ls[-1], imu_first_ns=ims[0], imu_last_ns=ims[-1],
                eligible_first_ns=eligible[0], eligible_last_ns=eligible[-1],
                native_unflushed_cloud_tail=2, imu_max_gap_sec=imu_gap,
                original_imu_orientation_preserved=True, serialized_payloads_unchanged=True,
                replay_schedule='original header timestamp; original payload/header unchanged',
                storage_minus_header_sec={k: [min(v), max(v)] for k, v in offsets.items()})


def reference_rows(samples, cfg, lever):
    """Scan-time pose and centered finite-difference base velocity, no resampling."""
    import numpy as np
    if len(samples) < 3:
        raise ValueError('Fewer than three native LIO output samples')
    times = np.array([x['timestamp_ns'] for x in samples], dtype=np.int64)
    if (np.diff(times) <= 0).any():
        raise ValueError('LIO output header stamps are not strictly monotonic')
    mats = [rotation(x['q']) for x in samples]
    positions = np.array([np.array(x['p']) - R @ np.array(lever) for x, R in zip(samples, mats)])
    if not np.isfinite(positions).all():
        raise ValueError('Nonfinite native LIO pose')
    rows = []
    for i, (sample, pos, R) in enumerate(zip(samples, positions, mats)):
        a, b = max(0, i-1), min(len(samples)-1, i+1)
        dt = (int(times[b]) - int(times[a])) * 1e-9
        velocity = R.T @ ((positions[b] - positions[a]) / dt)
        speed = float(np.linalg.norm(velocity))
        reasons = []
        if i in (0, len(samples)-1):
            reasons.append('endpoint_one_sided')
        if any(s['degenerate'] for s in samples[a:b+1]):
            reasons.append('native_degeneracy')
        if np.diff(times[a:b+1]).max() * 1e-9 > cfg['maximum_reference_gap_sec']:
            reasons.append('reference_gap')
        if not math.isfinite(speed) or speed > cfg['maximum_reference_speed_mps']:
            reasons.append('implausible_speed')
        rows.append(dict(zip(COLUMNS, [int(times[i]), *map(float, pos), *sample['q'],
                    *map(float, velocity), speed, int(times[a]), int(times[b]),
                    int(not reasons), int(sample['degenerate']), ';'.join(reasons)])))
    return rows


def stop_owned(owned):
    """Signal only process groups created here, including descendants after leader exit."""
    for sig, seconds in ((signal.SIGINT, 4), (signal.SIGTERM, 2), (signal.SIGKILL, 1)):
        for _, proc, _ in reversed(owned):
            try:
                os.killpg(proc.pid, sig)
            except ProcessLookupError:
                pass
        deadline = time.monotonic() + seconds
        for _, proc, _ in reversed(owned):
            try:
                proc.wait(timeout=max(0.01, deadline-time.monotonic()))
            except subprocess.TimeoutExpired:
                pass
        alive = []
        for _, proc, _ in owned:
            try:
                os.killpg(proc.pid, 0)
                alive.append(proc.pid)
            except ProcessLookupError:
                pass
        if not alive:
            break
    for _, _, stream in owned:
        stream.close()


def replay(derived, work, parameter_file, cfg, info, native, namespace):
    import rclpy
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from nav_msgs.msg import Odometry
    owned, samples = [], []
    record = {'termination': 'bag EOF + quiet drain + last eligible scan coverage', 'commands': {}}
    node = None
    def spawn(name, command):
        proc, stream = native._start_process(command, log_path=work/'logs'/f'{name}.log', environment=dict(os.environ))
        owned.append((name, proc, stream))
        record['commands'][name] = command
        return proc
    def healthy():
        dead = {name: proc.poll() for name, proc, _ in owned if name != 'playback' and proc.poll() is not None}
        if dead:
            raise RuntimeError(f'LIO native process exited: {dead}')
    try:
        rclpy.init(args=[])
        node = rclpy.create_node('manual_lio_collector', namespace=namespace)
        topic = namespace + '/lio_sam/mapping/odometry_incremental'
        last_rx = [time.monotonic()]
        def receive(msg):
            p, q = msg.pose.pose.position, msg.pose.pose.orientation
            samples.append(dict(timestamp_ns=stamp_ns(msg), p=[p.x, p.y, p.z],
                                q=[q.x, q.y, q.z, q.w], degenerate=bool(msg.pose.covariance[0])))
            last_rx[0] = time.monotonic()
        sub = node.create_subscription(Odometry, topic, receive,
                                      QoSProfile(depth=10000, reliability=ReliabilityPolicy.BEST_EFFORT))
        # Reject an already occupied domain before launching anything.
        start = time.monotonic()
        while time.monotonic() - start < 1:
            rclpy.spin_once(node, timeout_sec=0.1)
        others = [(n, ns) for n, ns in node.get_node_names_and_namespaces() if (n, ns) != (node.get_name(), node.get_namespace())]
        if others:
            raise RuntimeError(f'Offline ROS domain is occupied: {others}')
        install = NATIVE_DIR / 'install/lio_sam/lib/lio_sam'
        for executable in native.LIO_EXECUTABLES:
            spawn(executable, [str(install/executable), '--ros-args', '--params-file', str(parameter_file),
                               '-r', f'__ns:={namespace}'])
        spawn('static_tf', ['/opt/ros/humble/lib/tf2_ros/static_transform_publisher',
                           '--x', '0.280', '--y', '0', '--z', '0.3465',
                           '--roll', '0', '--pitch', '0', '--yaw', '0',
                           '--frame-id', 'base_link', '--child-frame-id', 'lidar_top'])
        start = time.monotonic()
        while True:
            rclpy.spin_once(node, timeout_sec=0.1)
            healthy()
            if (node.count_subscribers(namespace+'/points') >= 1
                    and node.count_subscribers(namespace+'/imu') >= 2
                    and node.count_subscribers(namespace+'/lio_sam/deskew/cloud_info') >= 1
                    and node.count_subscribers(namespace+'/lio_sam/feature/cloud_info') >= 1
                    and node.count_publishers(topic) >= 1):
                break
            if time.monotonic()-start > cfg['startup_timeout_sec']:
                raise RuntimeError('Native LIO subscription graph did not become ready')
        play = spawn('playback', ['ros2', 'bag', 'play', str(derived), '--clock', '100',
                                 '--rate', str(cfg['replay_rate']), '--read-ahead-queue-size', '1000'])
        duration = (max(info['lidar_last_ns'], info['imu_last_ns']) -
                    min(info['lidar_first_ns'], info['imu_first_ns'])) * 1e-9
        deadline = time.monotonic() + duration / cfg['replay_rate'] + cfg['drain_timeout_sec']
        while play.poll() is None:
            rclpy.spin_once(node, timeout_sec=0.1)
            healthy()
            if node.count_publishers(namespace+'/disabled_gps'):
                raise RuntimeError('Forbidden GPS publisher appeared in offline graph')
            if time.monotonic() > deadline:
                raise RuntimeError('Bag playback failed to reach EOF within its duration budget')
        if play.returncode != 0:
            raise RuntimeError(f'Bag playback failed: {play.returncode}')
        eof = time.monotonic()
        while True:
            rclpy.spin_once(node, timeout_sec=0.1)
            healthy()
            tail_ok = samples and (info['eligible_last_ns'] - samples[-1]['timestamp_ns']) * 1e-9 <= cfg['maximum_reference_gap_sec']
            quiet = time.monotonic()-max(eof, last_rx[0]) >= cfg['drain_quiet_sec']
            if quiet and tail_ok:
                break
            if time.monotonic()-eof > cfg['drain_timeout_sec']:
                raise RuntimeError('EOF drain incomplete: missing LIO output / last eligible scan not reached')
        record.update(status='PASS', samples=len(samples), playback_returncode=play.returncode,
                      drain_elapsed_sec=time.monotonic()-eof, two_native_cached_tail_scans_not_fabricated=True)
    except BaseException as exc:
        record.update(status='FAIL', reason=str(exc))
        raise
    finally:
        stop_owned(owned)
        record['owned_processes'] = [{'name': n, 'pid': p.pid, 'returncode_after_cleanup': p.poll()}
                                     for n, p, _ in owned]
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        write_json(work/'native_samples.json', samples)
        write_json(work/'run_manifest.json', record)
    return samples


def acquire_domain():
    import fcntl
    original = int(os.environ.get('ROS_DOMAIN_ID', '0'))
    for domain in range(170, 220):
        if domain == original:
            continue
        lock = open(f'/tmp/manual-model-lio-domain-{domain}.lock', 'a')
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            lock.close()
            continue
        return domain, lock
    raise RuntimeError('No free owned offline domain lock')


def analyze(episode, config):
    import yaml
    analysis = episode/'analysis'
    analysis.mkdir(parents=True, exist_ok=True)
    result_path = analysis/'lio_result.json'
    work = analysis/'lio'
    if work.exists() or result_path.exists() or (analysis/'lio_reference.csv').exists():
        raise FileExistsError('Existing LIO evidence retained; use a new Episode/test directory (no overwrite)')
    work.mkdir()
    (work/'logs').mkdir()
    result = dict(schema_version=1, status='FAIL', reason='analysis not completed',
                  reference_kind='independent_lidar_imu_estimate_not_calibrated_ground_truth',
                  provenance={}, quality={})
    lock = None
    raw_hashes = {}
    def interrupted(signum, frame):
        raise KeyboardInterrupt(f'Interrupted by signal {signum}')
    old_handlers = {s: signal.signal(s, interrupted) for s in (signal.SIGINT, signal.SIGTERM)}
    try:
        cfg = configuration(config)
        write_json(work/'resolved_config.json', cfg)
        raw = episode/'raw/rosbag2'
        metadata = raw/'metadata.yaml'
        if not metadata.is_file():
            raise ValueError(f'Original rosbag missing: {raw}')
        raw_files = [metadata, *sorted(raw.glob('*.db3'))]
        if len(raw_files) < 2:
            raise ValueError('Only existing sqlite3 raw bags are supported')
        raw_hashes = {str(p): digest(p) for p in raw_files}
        os.environ['PYTHONDONTWRITEBYTECODE'] = '1'
        sys.dont_write_bytecode = True
        tools = WORKSPACE/'tools/mapping'
        for name in ('lio_sam_pipeline.py', 'mapping_core.py'):
            local_file(tools / name)
        sys.path.insert(0, str(tools))
        import lio_sam_pipeline as native
        parameter_source = local_file(tools / 'lio_sam_rc.yaml')
        params = yaml.safe_load(parameter_source.read_text())['/**']['ros__parameters']
        identity = [1., 0., 0., 0., 1., 0., 0., 0., 1.]
        # Current approved zero-rotation geometry: lidar->IMU = [.20,0,.24]-[.28,0,.3465].
        for key, value in {'extrinsicTrans': [-.08, 0., -.1065],
                           'extrinsicRot': identity, 'extrinsicRPY': identity}.items():
            if len(params.get(key, [])) != len(value) or any(abs(float(a)-b) > 1e-8 for a, b in zip(params[key], value)):
                raise ValueError(f'Existing LIO {key} differs from reviewed base/LiDAR/IMU geometry')
        if params.get('N_SCAN') != 32 or params.get('sensor') != 'velodyne':
            raise ValueError('Existing LIO cloud configuration differs from reviewed C32 contract')
        domain, lock = acquire_domain()
        namespace = f'/manual_lio_{os.getpid()}'
        os.environ.update(ROS_DOMAIN_ID=str(domain), ROS_LOCALHOST_ONLY='1',
                          ROS_LOG_DIR=str(work/'logs/ros'), RCUTILS_COLORIZED_OUTPUT='0')
        (work/'logs/ros').mkdir()
        params.update(use_sim_time=True, pointCloudTopic=namespace+'/points', imuTopic=namespace+'/imu',
                      odomTopic=namespace+'/lio_sam/odometry/imu', gpsTopic=namespace+'/disabled_gps',
                      useImuHeadingInitialization=False, useGpsElevation=False,
                      loopClosureEnableFlag=False, savePCD=False)
        param_file = work/'lio_sam_no_gnss.yaml'
        param_file.write_text(yaml.safe_dump({'/**': {'ros__parameters': params}}, sort_keys=False))
        source_files = [local_file(NATIVE_DIR/'src/LIO-SAM'/p) for p in
                        ('src/mapOptmization.cpp', 'src/imageProjection.cpp', 'src/imuPreintegration.cpp', 'include/lio_sam/utility.hpp')]
        binaries = [local_file(NATIVE_DIR/'install/lio_sam/lib/lio_sam'/p) for p in native.LIO_EXECUTABLES]
        build_manifest = json.loads(local_file(NATIVE_DIR/'build_manifest.json').read_text())
        binary_hashes = {str(p): digest(p) for p in binaries}
        if build_manifest.get('status') != 'PASS' or any(
                build_manifest.get('executables', {}).get(p.name) != binary_hashes[str(p)] for p in binaries):
            raise ValueError('Installed native binary hashes do not match existing build manifest')
        result['provenance'] = dict(input_sha256=raw_hashes, script_sha256=digest(__file__),
            config_sha256=digest(config), parameter_source_sha256=digest(parameter_source),
            parameters_sha256=digest(param_file), native_source_sha256={str(p): digest(p) for p in source_files},
            native_binary_sha256=binary_hashes, native_build_manifest=build_manifest,
            ros_environment_sha256=digest(WORKSPACE/'scripts/ros_env.sh'),
            python_executable=sys.executable, python_no_user_site=sys.flags.no_user_site,
            helper_sha256=digest(native.__file__), ros_domain_id=domain,
            no_gnss=True, no_ths=True, no_esc=True, no_ekf=True, no_ndt=True,
            imu_orientation='original USB IMU quaternion, byte-for-byte; no THS substitution',
            frame='local odometry frame (not ENU/georeferenced); pose origin base_link rear axle',
            base_to_lidar_m=[0.280, 0.0, 0.3465],
            base_to_imu_m=[0.200, 0.0, 0.240], lidar_to_imu_m=[-0.08, 0.0, -0.1065],
            native_output_topic=namespace+'/lio_sam/mapping/odometry_incremental',
            velocity='centered finite difference of base positions over recorded scan timestamps, rotated into instantaneous base_link; endpoints invalid',
            csv_columns=COLUMNS, interpolation='none; native scan-time samples only')
        write_json(work/'method_manifest.json', result)
        info = export_bag(raw, work/'derived_bag', cfg, namespace)
        write_json(work/'derived_bag_manifest.json', info)
        result['provenance']['input'] = info
        result['provenance']['derived_bag_sha256'] = {p.name: digest(p) for p in (work/'derived_bag').iterdir() if p.is_file()}
        samples = replay(work/'derived_bag', work, param_file, cfg, info, native, namespace)
        rows = reference_rows(samples, cfg, [0.280, 0, 0.3465])
        with (analysis/'lio_reference.csv').open('w', newline='') as f:
            writer = csv.DictWriter(f, fieldnames=COLUMNS)
            writer.writeheader()
            writer.writerows(rows)
        valid = sum(row['valid'] for row in rows)
        elapsed = (rows[-1]['timestamp_ns'] - rows[0]['timestamp_ns']) * 1e-9
        input_elapsed = (info['eligible_last_ns']-info['eligible_first_ns']) * 1e-9
        gates = dict(sample_count=len(rows) >= cfg['minimum_reference_samples'],
                     valid_fraction=valid/len(rows) >= cfg['minimum_valid_fraction'],
                     span_coverage=elapsed/input_elapsed >= cfg['minimum_span_coverage'])
        result['quality'] = dict(samples=len(rows), valid_samples=valid, valid_fraction=valid/len(rows),
                                 span_coverage=elapsed/input_elapsed, observed_mean_rate_hz=(len(rows)-1)/elapsed,
                                 degenerate_samples=sum(r['degenerate'] for r in rows), gates=gates,
                                 calibrated_accuracy=False, global_position_or_heading=False,
                                 imu_noise_calibrated=False, drift_and_environment_degeneracy_possible=True)
        result['status'] = 'PASS' if all(gates.values()) else 'DEGRADED'
        result['reason'] = ('Independent reference extracted; accuracy uncalibrated' if all(gates.values())
                            else 'Reference quality gates failed: '+', '.join(k for k, v in gates.items() if not v))
        result['reference_csv'] = str(analysis/'lio_reference.csv')
        result['reference_sha256'] = digest(analysis/'lio_reference.csv')
    except BaseException as exc:
        result.update(status='FAIL', reason=f'{type(exc).__name__}: {exc}')
    finally:
        try:
            result['provenance']['raw_unchanged'] = all(digest(p) == h for p, h in raw_hashes.items()) if raw_hashes else None
            if result['provenance']['raw_unchanged'] is False:
                result.update(status='FAIL', reason='Original raw bag changed during analysis')
        except Exception as exc:
            result.update(status='FAIL', reason=f'Raw integrity recheck failed: {exc}')
        if lock:
            lock.close()
        for s, handler in old_handlers.items():
            signal.signal(s, handler)
        write_json(result_path, result)
        write_json(work/'method_manifest.json', result)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--episode', type=Path, required=True)
    parser.add_argument('--config', type=Path, required=True)
    args = parser.parse_args()
    try:
        ros_environment()
        result = analyze(args.episode.resolve(strict=True), args.config.resolve(strict=True))
    except Exception as exc:
        print(json.dumps({'status': 'FAIL', 'reason': str(exc)}), file=sys.stderr)
        return 1
    print(json.dumps({'status': result['status'], 'reason': result['reason']}, ensure_ascii=False))
    return {'PASS': 0, 'DEGRADED': 2}.get(result['status'], 1)


if __name__ == '__main__':
    sys.exit(main())
