"""Acquisition contracts without opening devices, creating ROS nodes or bags."""
import ast
from collections import deque
import json
import math
from pathlib import Path
import statistics
from types import SimpleNamespace

import pytest
import yaml


ROOT = next(p for p in Path(__file__).resolve().parents if (p / 'dependencies').is_dir())
PACKAGE = Path(__file__).resolve().parents[1]
CONFIG = yaml.safe_load((PACKAGE / 'config/rc/manual_model.yaml').read_text())
SOURCE = (ROOT / 'scripts/autoracer_rc_vehicle_dynamics_monitor.py').read_text()


@pytest.fixture
def monitor():
    # Exercise the actual production methods with no ROS initialization/imports.
    tree = ast.parse(SOURCE)
    cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == 'DynamicsMonitor')
    cls.bases = []
    module = ast.Module(body=[ast.ImportFrom(module='__future__', names=[ast.alias(name='annotations')], level=0), cls], type_ignores=[])
    clock = [10.0]
    namespace = dict(math=math, statistics=statistics, time=SimpleNamespace(monotonic=lambda: clock[0]),
                     _byte_value=int, _finite_or_none=lambda v: v if math.isfinite(v) else None)
    exec(compile(ast.fix_missing_locations(module), '<production-monitor>', 'exec'), namespace)
    m = namespace['DynamicsMonitor'].__new__(namespace['DynamicsMonitor'])
    m._config = CONFIG
    m._manual = True
    m._mode = 'manual_model'
    m._freshness_sec = .5
    m._gnss_freshness_sec = 1.5
    m._rate_window_sec = 3.0
    m._minimum_imu_rate_hz = 90
    m._minimum_chassis_rate_hz = 15
    m._minimum_gnss_rate_hz = 9
    m._maximum_diff_age_sec = 2
    m._maximum_gravity_error = .5
    m._maximum_accel_stddev = .2
    m._maximum_gyro_stddev = .05
    m._gravity_mps2 = 9.80665
    m._stationary_speed_mps = .05
    m._baseline_seconds = 3.0
    m._receipt = {name: 10.0 for name in ('imu', 'lidar', 'chassis_trace', 'velocity', 'steering', 'control_mode')}
    m._transport_receipt = {name: 10.0 for name in ('imu', 'lidar', 'chassis_trace')}
    m._rates = {name: deque([9.0 + i/100 for i in range(101)]) for name in ('imu','lidar','chassis_trace','velocity')}
    m._rates.update({name: deque() for name in ('gga', 'gst', 'ths')})
    m._counts = {name: 0 for name in m._rates}
    m._manual_errors = {}
    m._last_stamps = {}
    m._capture_sequence = None
    m._rx_steady_ns = None
    m._trace_valid = True
    m._trace_stopped = True
    m._trace = {}
    m._capture_gap_count = 0
    m._tx_count = 0
    m._bag_fault = None
    m._baseline_capture_active = True
    m._received_cloud_bytes = 0
    m._static_children = {'imu_link', 'lidar_top'}
    m._imu_orientation_valid = True
    m._velocity_mps = 0.0
    m._baseline = dict(gravity_magnitude_mps2=9.80665, linear_acceleration_stddev_mps2=[0,0,0], angular_velocity_stddev_radps=[0,0,0])
    m._gga = {}; m._ths = {}; m._corrections = {}
    m.get_clock = lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=int(clock[0]*1e9)))
    return m, clock


def trace(capture=1, steady=100, stamp=10_000_000_000, event='rx'):
    data = dict(schema_version='1', event=event, capture_sequence=str(capture),
                rx_read_sequence='1', rx_steady_time_ns=str(steady), sequence='10', dt_ms='50',
                status_flags='64', status_bits=str((7 << 20) | (1 << 12)), esc_pwm_us='1500',
                esc_speed_mps='0', hall_speed_mmps='0', steering_pwm_estimate_rad='0',
                yaw_kinematic_estimate_rad_s='0', esc_action='NEUTRAL', raw_frame_hex='00'*24)
    return SimpleNamespace(header=SimpleNamespace(stamp=SimpleNamespace(sec=stamp//10**9,nanosec=stamp%10**9),frame_id='base_link'),
                           status=[SimpleNamespace(name='rc_chassis_feedback', values=[SimpleNamespace(key=k,value=v) for k,v in data.items()])])


def test_manual_ready_without_any_gnss_and_legacy_still_requires_gnss(monitor):
    m,_ = monitor
    assert m._readiness(10.0) == (True, [])
    m._manual = False
    ready,reasons = m._readiness(10.0)
    assert not ready
    assert 'gga_not_rtk_fixed_or_float' in reasons
    assert 'corrections_rtcm_fresh_false' in reasons


def test_same_read_stamp_allowed_but_reverse_capture_rejected(monitor):
    m,_ = monitor
    m._on_trace(trace())
    assert m._trace_valid
    m._on_trace(trace(capture=2))
    assert m._trace_valid
    m._on_trace(trace(capture=1))
    assert not m._trace_valid


def test_rx_error_not_accepted_as_a_frame_and_does_not_end_capture(monitor):
    m,_ = monitor
    m._on_trace(trace(event='rx_error'))
    assert not m._trace_valid
    assert 'chassis_trace_invalid' in m._manual_health(10)
    assert m._manual_capture_faults(10) == []


def test_bad_values_gaps_and_low_rate_warn_while_tx_or_disconnect_stop(monitor):
    m,_ = monitor
    m._trace_valid = False
    m._manual_error('trace_capture_gap')
    m._rates['lidar'].clear()
    assert m._manual_health(10)
    assert m._manual_capture_faults(10) == []
    m._tx_count = 1
    assert 'unexpected_chassis_tx' in m._manual_capture_faults(10)
    m._tx_count = 0
    assert 'imu_transport_disconnected' in m._manual_capture_faults(13.1)


def test_raw_cloud_needs_ring_point_time_frame_and_monotonic_stamp(monitor):
    m,_ = monitor
    m._cloud_metadata = lambda _: (10_000_000_000, 'lidar_top', {'x','y','z','intensity','ring'})
    m._on_lidar(b'fixture')
    assert 'lidar_schema_invalid' in m._manual_errors
    m._cloud_metadata = lambda _: (10_000_000_000, 'lidar_top', {'x','y','z','intensity','ring','time'})
    m._on_lidar(b'fixture')
    assert m._counts['lidar'] == 1
    m._on_lidar(b'fixture')
    assert m._counts['lidar'] == 1
    assert 'lidar_stamp_or_frame_invalid' in m._manual_errors


def test_no_tx_message_required_and_qos_preserves_full_trace():
    qos = yaml.safe_load((PACKAGE / 'config/rc/manual_model_recording_qos.yaml').read_text())
    assert '/g90/raw/nmea_sentence' not in qos
    assert '/sensing/lidar/raw/pointcloud' in qos
    for topic in ('/vehicle/status/chassis_telemetry', '/vehicle/status/chassis_command_trace'):
        assert qos[topic]['depth'] == 200
        assert qos[topic]['reliability'] == 'reliable'
        assert qos[topic]['durability'] == 'volatile'
    helper = (ROOT / 'scripts/autoracer_rc_vehicle_dynamics.sh').read_text()
    assert '[[ "${MODE}" == "vehicle_dynamics" ]] || return 0' in helper
    assert helper.index('DRY RUN complete') < helper.index('source "${PRODUCT_ROOT}/scripts/ros_env.sh"')
    assert 'analysis_degraded.txt' in helper
    assert 'analysis/report.html' in helper
    assert helper.index('analysis_status="PENDING"') < helper.index('\n  run_manual_analysis\n')


@pytest.mark.parametrize('gravity,accepted', [(9.80665, True), (12.0, False)])
def test_recorded_baseline_needs_full_three_seconds_and_quality(monitor, gravity, accepted):
    m,clock = monitor
    m._recording_seen = True
    m._recorded_baseline = None
    m._baseline = None
    m._baseline_samples = deque()
    m._update_peaks = lambda: None
    for index in range(311):
        clock[0] = 10 + index / 100
        m._receipt['chassis_trace'] = clock[0]
        stamp = int(clock[0] * 1e9)
        message = SimpleNamespace(
            header=SimpleNamespace(stamp=SimpleNamespace(sec=stamp//10**9,nanosec=stamp%10**9),frame_id='imu_link'),
            linear_acceleration=SimpleNamespace(x=0.,y=0.,z=gravity),
            angular_velocity=SimpleNamespace(x=0.,y=0.,z=0.),
            orientation=SimpleNamespace(x=0.,y=0.,z=0.,w=1.),orientation_covariance=[0.]*9)
        m._on_imu(message)
        if index < 300:
            assert m._recorded_baseline is None
    assert (m._recorded_baseline is not None) == accepted


def test_recorder_cache_buffering_is_not_a_three_second_fault(monitor):
    m,_ = monitor
    m._bag_progress_time = 10.
    m._recording_started = 8.
    m._bag_progress_bytes = 0
    cache = CONFIG['recording']['cache_bytes']
    m._received_cloud_bytes = cache
    assert not m._bag_stalled(14.)
    assert not m._bag_stalled(50.)
    m._received_cloud_bytes = cache * 2 + 1
    assert not m._bag_stalled(14.)
    assert m._bag_stalled(50.)


def test_recording_seal_stays_verifiable_after_analysis_lifecycle(tmp_path, monkeypatch):
    import hashlib
    import sys
    helper = (ROOT / 'scripts/autoracer_rc_vehicle_dynamics.sh').read_text()
    start = helper.index('value.update(status="SEALED"')
    begin = helper.rfind("<<'PY'\n", 0, start) + len("<<'PY'\n")
    end = helper.index("\nPY\n", start)
    assert end < helper.index('\n  run_manual_analysis\n')
    manifests = tmp_path / 'manifests'
    manifests.mkdir()
    session = manifests / 'session_manifest.json'
    session.write_text(json.dumps(dict(status='RECORDING', mode='manual_model')))
    monkeypatch.setenv('STOP_REASON', 'operator_q')
    monkeypatch.setattr(sys, 'argv', ['seal', str(session)])
    exec(compile(helper[begin:end], '<production-recording-seal>', 'exec'), {})
    seal = manifests / 'recording_seal.json'
    before = seal.read_bytes()
    value = json.loads(before)
    assert value['status'] == 'SEALED'
    assert value['analysis_status'] == 'PENDING'
    assert value['stop_reason'] == 'operator_q'
    value['analysis_status'] = 'DEGRADED'
    session.write_text(json.dumps(value))
    assert seal.read_bytes() == before
    digest, relative = (manifests / 'recording_seal_sha256.txt').read_text().strip().split('  ')
    assert hashlib.sha256((tmp_path / relative).read_bytes()).hexdigest() == digest
    with pytest.raises(FileExistsError):
        exec(compile(helper[begin:end], '<production-recording-seal>', 'exec'), {})


def test_actual_missing_esc_feedback_counts_serial_rx_without_false_zero(monitor):
    m,clock = monitor
    m._rates['chassis_trace'].clear()
    for index in range(21):
        clock[0] = 10 + index * .05
        msg = trace(capture=index+1, steady=100+index,
                    stamp=int(clock[0]*1e9))
        for item in msg.status[0].values:
            if item.key == 'status_bits':
                item.value = '0x80480d03'
            elif item.key == 'esc_action':
                item.value = 'UNKNOWN'
        m._on_trace(msg)
    assert m._counts['chassis_trace'] == 21
    assert m._rate('chassis_trace') == pytest.approx(20.0)
    assert m._trace['esc_pwm_us'] == '1500'
    assert m._trace['esc_action'] == 'UNKNOWN'
    assert m._trace['status_bits'] == '0x80480d03'
    assert m._velocity_mps is None
    assert not m._trace_stopped and not m._trace_valid
    assert m._esc_feedback_reasons == ['esc_not_fresh', 'esc_rpm_invalid', 'esc_motion_state_invalid']
    assert 'chassis_trace_invalid' not in m._manual_errors
    reasons = m._manual_health(clock[0])
    assert 'esc_feedback_invalid' in reasons
    assert 'chassis_trace_not_fresh' not in reasons
    assert 'chassis_trace_rate_low' not in reasons
    assert not m._readiness(clock[0])[0]
    assert m._manual_capture_faults(clock[0]) == []
    # A later genuine standstill frame may establish zero again.
    m._on_trace(trace(capture=22, steady=122, stamp=int(clock[0]*1e9)))
    assert m._trace_valid and m._trace_stopped
    assert m._velocity_mps == 0.0 and not m._esc_feedback_reasons


@pytest.mark.parametrize('speed,unavailable,moving', [
    (None, True, False), (float('nan'), True, False),
    (float('inf'), True, False), (0.0, False, False), (0.1, False, True),
])
def test_manual_unknown_speed_does_not_claim_vehicle_is_moving(monitor, speed, unavailable, moving):
    m,_ = monitor
    m._velocity_mps = speed
    ready,reasons = m._readiness(10.0)
    assert ('vehicle_speed_unavailable' in reasons) == unavailable
    assert ('vehicle_not_stationary' in reasons) == moving
    assert ready == (not unavailable and not moving)
    # Preserve the original menu-8 classification for absent speed.
    m._manual = False
    m._velocity_mps = None
    _,reasons = m._readiness(10.0)
    assert 'vehicle_not_stationary' in reasons
    assert 'vehicle_speed_unavailable' not in reasons


def storage_monitor(m, tmp_path):
    m._bag_directory = tmp_path / 'raw/rosbag2'
    m._bag_directory.mkdir(parents=True)
    m._recorder_log = tmp_path / 'recorder.log'
    m._recorder_log.write_text('')
    m._bag_last_check = 0
    m._recorder_log_offset = 0
    m._recorder_log_pending = ''
    m._recorder_subscriptions = set()
    m._recorder_subscriptions_ready = False
    m._storage_signature = {}
    m._storage_bytes = 0
    m._baseline_capture_active = False
    m._baseline_samples = deque([(1., [0]*6)])
    m._bag_progress_time = None
    m._bag_progress_bytes = 0
    m._recording_started = 10.


def test_active_sqlite_exclusive_writer_is_never_opened_by_monitor(monitor, tmp_path, monkeypatch):
    import sqlite3
    m,_ = monitor
    storage_monitor(m, tmp_path)
    path = m._bag_directory / 'bag_0.db3'
    connection = sqlite3.connect(path, timeout=0)
    connection.execute('CREATE TABLE data (x INTEGER)')
    connection.commit()
    connection.execute('BEGIN EXCLUSIVE')
    connection.execute('INSERT INTO data VALUES (1)')
    # Real non-WAL writer holds a lock. Fail ANY attempted DB connection or open.
    def forbidden(*args, **kwargs):
        raise AssertionError('active database must not be opened')
    monkeypatch.setattr(sqlite3, 'connect', forbidden)
    original_open = Path.open
    def guarded_open(path, *args, **kwargs):
        if '.db3' in path.name:
            forbidden()
        return original_open(path, *args, **kwargs)
    monkeypatch.setattr(Path, 'open', guarded_open)
    try:
        m._check_bag_progress(10.)
        assert m._storage_bytes > 0
        assert not m._baseline_capture_active
        connection.commit()
        connection.execute('INSERT INTO data VALUES (2)')
        connection.commit()
        assert connection.execute('SELECT COUNT(*) FROM data').fetchone()[0] == 2
        assert 'sqlite3' not in SOURCE
    finally:
        connection.close()


def test_subscription_receipts_storage_and_cache_gates(monitor, tmp_path):
    m,_ = monitor
    storage_monitor(m, tmp_path)
    required = [CONFIG['topics'][k] for k in ('lidar', 'imu', 'chassis')] + ['/tf_static']
    m._recorder_log.write_text(''.join(
        f"[INFO] [rosbag2_recorder]: Subscribed to topic '{t}'\n" for t in required[:-1]))
    m._check_bag_progress(10.)
    assert not m._recorder_subscriptions_ready and not m._baseline_capture_active
    with m._recorder_log.open('a') as stream:
        stream.write("[INFO] [rosbag2_recorder]: Subscribed to topic '/tf_static'\n")
    m._check_bag_progress(11.)
    assert m._recorder_subscriptions_ready
    assert not m._baseline_capture_active  # subscription != storage
    (m._bag_directory / 'bag.db3').write_bytes(b'fixture-not-a-database')
    m._check_bag_progress(12.)
    assert m._baseline_capture_active
    assert not m._baseline_samples and m._baseline is None
    m._received_cloud_bytes = CONFIG['recording']['cache_bytes']
    m._check_bag_progress(30.)
    assert m._bag_fault is None
    m._received_cloud_bytes *= 3
    m._check_bag_progress(31.)
    assert m._bag_fault == 'recorder_storage_progress_stalled'
    with m._recorder_log.open('a') as stream:
        stream.write('terminate called after SqliteException\nSQLite error (5): database is locked\n')
    m._check_bag_progress(32.)
    assert m._bag_fault == 'recorder_sqlite_locked'
    assert '"bag_message_count": None' in SOURCE
    assert '"bag_persistence_status": "UNVERIFIED_UNTIL_RECORDER_CLOSED"' in SOURCE


def test_pre_subscription_samples_never_become_recorded_baseline(monitor):
    m,clock = monitor
    m._recording_seen = True
    m._recorded_baseline = None
    m._baseline = None
    m._baseline_samples = deque()
    m._baseline_capture_active = False
    m._update_peaks = lambda: None
    for index in range(711):
        clock[0] = 10 + index / 100
        m._receipt['chassis_trace'] = clock[0]
        if index == 400:
            m._baseline_capture_active = True
        stamp = int(clock[0] * 1e9)
        msg = SimpleNamespace(
            header=SimpleNamespace(stamp=SimpleNamespace(sec=stamp//10**9,nanosec=stamp%10**9),frame_id='imu_link'),
            linear_acceleration=SimpleNamespace(x=0.,y=0.,z=9.80665),
            angular_velocity=SimpleNamespace(x=0.,y=0.,z=0.),
            orientation=SimpleNamespace(x=0.,y=0.,z=0.,w=1.),orientation_covariance=[0.]*9)
        m._on_imu(msg)
        if index < 700:
            assert m._recorded_baseline is None
    assert m._recorded_baseline['duration_sec'] >= 3.0
    frozen = dict(m._recorded_baseline)
    m._baseline = None  # subsequent IMU gap clears live baseline only
    assert m._display_baseline() == frozen
    m._manual_error('imu_gap')
    assert 'imu_gap' in m._manual_health(clock[0])


def helper_python(function):
    helper = (ROOT / 'scripts/autoracer_rc_vehicle_dynamics.sh').read_text()
    start = helper.index(function + '() {')
    begin = helper.index("<<'PY'\n", start) + len("<<'PY'\n")
    end = helper.index('\nPY\n', begin)
    return compile(helper[begin:end], '<production-helper>', 'exec')


def test_recorder_failure_precedes_lidar_and_finalizes_without_metadata(tmp_path, monkeypatch, capsys):
    import hashlib
    import sys
    (tmp_path / 'logs').mkdir()
    (tmp_path / 'quality').mkdir()
    (tmp_path / 'manifests').mkdir()
    (tmp_path / 'raw/rosbag2').mkdir(parents=True)
    raw = tmp_path / 'raw/rosbag2/bag.db3'
    raw.write_bytes(b'partial sqlite evidence')
    (tmp_path / 'logs/recorder.log').write_text('SqliteException: database is locked\n')
    (tmp_path / 'quality/live_status.json').write_text(json.dumps({'capture_faults': ['lidar_transport_disconnected']}))
    session = tmp_path / 'manifests/session_manifest.json'
    session.write_text(json.dumps({'status': 'RECORDING'}))
    monkeypatch.setattr(sys, 'argv', ['reason', str(tmp_path), 'capture_health_fault'])
    exec(helper_python('manual_stop_reason'), {})
    assert capsys.readouterr().out.strip() == 'recorder_sqlite_locked'
    monkeypatch.setattr(sys, 'argv', ['interrupted', str(tmp_path), 'recorder_sqlite_locked', '1'])
    exec(helper_python('manual_recording_interrupted'), {})
    value = json.loads(session.read_text())
    assert value['status'] == 'INTERRUPTED_RECOVERY_REQUIRED'
    assert value['recovery_required'] and not value['metadata_present']
    assert value['analysis_status'] == 'SKIPPED_RECOVERY_REQUIRED'
    assert value['stop_reason'] == 'recorder_sqlite_locked'
    assert hashlib.sha256(raw.read_bytes()).hexdigest() in (tmp_path / 'manifests/raw_sha256.txt').read_text()
    assert raw.read_bytes() == b'partial sqlite evidence'
    helper = (ROOT / 'scripts/autoracer_rc_vehicle_dynamics.sh').read_text()
    assert helper.index('stop_owned recorder INT 30') < helper.index('import json,sqlite3,sys,yaml')
    assert helper.index('stop_owned monitor INT 10') < helper.index('import json,sqlite3,sys,yaml')


@pytest.mark.parametrize('analysis_code', [0, 2, 1])
def test_analysis_heartbeat_keeps_exit_code_and_cleans_only_owned_process(tmp_path, analysis_code):
    import os
    import re
    import shlex
    import subprocess
    helper = (ROOT / 'scripts/autoracer_rc_vehicle_dynamics.sh').read_text()
    def shell_function(name):
        start = helper.index(name + '() {')
        end = helper.index('\n}\n', start) + 3
        return helper[start:end]
    snapshot = tmp_path / 'manifests/config_snapshot'
    snapshot.mkdir(parents=True)
    (tmp_path / 'raw/rosbag2').mkdir(parents=True)
    (tmp_path / 'logs').mkdir()
    (tmp_path / 'raw/rosbag2/metadata.yaml').write_text(
        'rosbag2_bagfile_information:\n  duration:\n    nanoseconds: 100000000000\n')
    (snapshot / 'manual_model.yaml').write_text('lio:\n  replay_rate: 0.5\n')
    analyzer = tmp_path / 'product/tools/dynamics/manual_model.py'
    analyzer.parent.mkdir(parents=True)
    analyzer.write_text(
        f'import time\ntime.sleep(0.5)\nraise SystemExit({analysis_code})\n')
    (snapshot / 'manual_model.py').write_text('raise SystemExit(88)\n')
    functions = '\n'.join(shell_function(n) for n in
                          ('process_identity_matches', 'start_owned', 'stop_owned', 'run_manual_analysis'))
    # A separate sentinel process must survive all ownership cleanup.
    sentinel = subprocess.Popen(['sleep', '30'])
    script = '''set -uo pipefail
declare -a OWNED_ORDER=()
declare -A OWNED_PID=() OWNED_PGID=() OWNED_TICKS=()
VERBOSE=false
fail() { exit 99; }
'''+f'SESSION_DIR={shlex.quote(str(tmp_path))}\nANALYZER={shlex.quote(str(analyzer))}\n'+'''
CONFIG_BASENAME=manual_model.yaml
ANALYZER_BASENAME=manual_model.py
'''+functions+'''
trap 'stop_owned analysis_progress TERM 2' EXIT
run_manual_analysis
printf 'RESULT=%s HEARTBEAT=%s\n' "$ANALYSIS_RESULT" "${OWNED_PID[analysis_progress]}"
if process_identity_matches analysis_progress; then exit 98; fi
'''
    try:
        result = subprocess.run(['bash', '-c', script], capture_output=True, text=True, timeout=12)
        assert result.returncode == 0, result.stderr
        assert f'RESULT={analysis_code}' in result.stdout
        assert '录制已封存' in result.stdout
        assert '0.5 倍' in result.stdout and '200 秒' in result.stdout
        assert '离线分析进行中：已用' in result.stdout
        pid = int(re.search(r'HEARTBEAT=(\d+)', result.stdout).group(1))
        assert not Path(f'/proc/{pid}').exists()
        assert sentinel.poll() is None
    finally:
        sentinel.terminate()
        sentinel.wait(timeout=3)


def test_manual_lio_uses_product_from_foreign_episode(tmp_path, monkeypatch):
    """Exercise both Python entry points through setup, without ROS or LIO-SAM."""
    import importlib.util
    import shutil
    import subprocess
    import sys

    product = tmp_path / 'current product'
    episode = tmp_path / 'external episode'
    snapshot = episode / 'manifests/config_snapshot'
    tools = product / 'tools/dynamics'
    setup = product / 'data/mapping/.cache/lio_sam_ws/install/setup.bash'
    for folder in (snapshot, tools, setup.parent, product / 'scripts'):
        folder.mkdir(parents=True)
    (product / 'AutoRacer').touch()
    for name in ('manual_model.py', 'manual_model_lio.py'):
        shutil.copyfile(ROOT / 'tools/dynamics' / name, tools / name)
    config = snapshot / 'manual_model.yaml'
    config.write_text('lio: {}\n')
    (snapshot / 'manual_model_lio.py').write_text('raise SystemExit(88)\n')
    (snapshot / 'sitecustomize.py').write_text('from pathlib import Path\nPath("injected").touch()\n')
    (product / 'scripts/ros_env.sh').write_text('export PRODUCT_ROS_READY=1\n')
    setup.write_text(
        '[[ "$PWD" == "$AUTORACER_PRODUCT_ROOT" && "$PRODUCT_ROS_READY" == 1 ]] || return 39\n'
        'echo "local setup fixture"\nreturn 37\n')
    spec = importlib.util.spec_from_file_location('manual_model', tools / 'manual_model.py')
    analyzer = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(analyzer)
    monkeypatch.chdir(episode)
    monkeypatch.setenv('AUTORACER_PRODUCT_ROOT', str(product))
    monkeypatch.setenv('PYTHONPATH', str(snapshot))
    monkeypatch.setenv('_MANUAL_LIO_ENV', '1')
    with (episode / 'analysis.log').open('w+') as log:
        assert analyzer.run_lio(episode, config, log) == 37
        log.seek(0)
        assert 'local setup fixture' in log.read()
        assert not (product / 'injected').exists() and not (episode / 'injected').exists()
        # Missing native setup cannot fall back to an Episode-provided script.
        foreign = episode / setup.relative_to(product)
        foreign.parent.mkdir(parents=True)
        foreign.write_text('touch foreign-setup-ran\nreturn 38\n')
        setup.unlink()
        assert analyzer.run_lio(episode, config, log) == 1
        log.seek(0)
        assert f'Existing LIO-SAM installation missing: {setup}' in log.read()
        setup.symlink_to(foreign)
        assert analyzer.run_lio(episode, config, log) == 1
        log.seek(0)
        assert 'Missing or linked product file' in log.read()
        assert not (product / 'foreign-setup-ran').exists()
        assert not (episode / 'foreign-setup-ran').exists()
        monkeypatch.setenv('AUTORACER_PRODUCT_ROOT', str(episode))
        with pytest.raises(ValueError, match='current AutoRacer product'):
            analyzer.run_lio(episode, config, log)
    # Even a verbatim copy of the helper must reject running from config_snapshot.
    archived = snapshot / 'manual_model_lio.py'
    shutil.copyfile(tools / archived.name, archived)
    result = subprocess.run(
        [sys.executable, '-I', '-B', str(archived), '--episode', str(episode), '--config', str(config)],
        capture_output=True, text=True, timeout=10)
    assert result.returncode == 1 and 'current AutoRacer product' in result.stderr
