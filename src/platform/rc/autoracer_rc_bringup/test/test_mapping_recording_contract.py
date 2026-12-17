"""Exercise recording policies and the real sealer without ROS or devices."""
import ast
import json
import os
from pathlib import Path
import sqlite3
import struct
import subprocess
import sys
from types import SimpleNamespace as NS

import pytest
import yaml
import importlib.util

from rc_source import run_adapter


ROOT = next(p for p in Path(__file__).resolve().parents if (p / "dependencies").is_dir())
PREFLIGHT = ROOT / "scripts/autoracer_rc_recording_preflight.py"
STOP = ROOT / "scripts/autoracer_rc_recording_stop.sh"


@pytest.fixture
def zed():
    spec = importlib.util.spec_from_file_location('zed_capture', ROOT / 'scripts/autoracer_rc_recording_zed.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


@pytest.mark.parametrize('delta', [0, -1, 100_000_001])
def test_zed_rejects_timestamp_faults(zed, delta):
    continuity = zed.Continuity()
    continuity.observe(1_000_000_000)
    with pytest.raises(RuntimeError):
        continuity.observe(1_000_000_000 + delta)


def test_zed_heartbeat_fails_closed(zed, tmp_path):
    (tmp_path / 'quality').mkdir()
    assert zed.health(tmp_path, 20)[0] == 'FAULT'
    zed.atomic_json(tmp_path / 'quality/zed_status.json', dict(state='READY', monotonic=18))
    assert zed.health(tmp_path, 20)[0] == 'READY'
    assert zed.health(tmp_path, 22)[0] == 'FAULT'
    assert zed.health(tmp_path, 17)[0] == 'FAULT'


def test_zed_status_and_health_cli_support_ascii_locale(tmp_path):
    """Reproduce the field failure without camera access or global locale changes."""
    (tmp_path / 'quality').mkdir()
    module = ROOT / 'scripts/autoracer_rc_recording_zed.py'
    env = dict(os.environ, LC_ALL='C', LANG='C', PYTHONUTF8='0', PYTHONCOERCECLOCALE='0',
               PYTHONIOENCODING='ascii')
    code = '''import importlib.util, locale, sys, time
from pathlib import Path
spec = importlib.util.spec_from_file_location('zed', sys.argv[1])
zed = importlib.util.module_from_spec(spec)
spec.loader.exec_module(zed)
locale.setlocale(locale.LC_CTYPE, 'C')
session = Path(sys.argv[2])
detail = '\\u7b49\\u5f85\\u76f8\\u673a'
zed.atomic_json(session / 'quality/zed_status.json', dict(state='READY', detail=detail, monotonic=time.monotonic()))
assert zed.health(session)[1] == detail
'''
    written = subprocess.run([sys.executable, '-c', code, str(module), str(tmp_path)],
                             env=env, capture_output=True)
    assert written.returncode == 0, written.stderr
    read = subprocess.run([sys.executable, str(module), 'health', '--session', str(tmp_path)],
                          env=env, capture_output=True)
    assert read.returncode == 0, read.stderr
    assert read.stdout.decode('utf-8').strip() == 'READY\t等待相机'


@pytest.mark.parametrize('case,expected', [('live', 0), ('exit_during_ps', 1), ('reused_pid', 3)])
def test_owned_process_identity_exit_race_keeps_reuse_protection(tmp_path, case, expected):
    active = tmp_path / 'active'
    proc = tmp_path / 'proc/123'
    active.mkdir()
    proc.mkdir(parents=True)
    for name, value in [('pid', '123'), ('pgid', '123'), ('start_ticks', '999')]:
        (active / ('camera_' + name)).write_text(value)
    (proc / 'stat').write_text(' '.join(['0'] * 21 + ['999']) + '\n')
    function = shell_function(STOP.read_text(), 'identity_matches').replace('/proc/', str(tmp_path / 'proc') + '/')
    script = '''ps() {
      if [[ "$4" == 123 ]]; then
        case "$TEST_CASE" in
          live) echo 123 ;;
          reused_pid) echo 456 ;;
          exit_during_ps) rm -- "$FAKE_STAT" ;;
        esac
      else echo 888; fi
    }
''' + function + '\nidentity_matches camera\n'
    result = subprocess.run(['bash', '-c', script], env=dict(os.environ, ACTIVE_ROOT=str(active),
                            TEST_CASE=case, FAKE_STAT=str(proc / 'stat')), capture_output=True)
    assert result.returncode == expected, result.stderr


@pytest.mark.parametrize('fault', [None, 'startup_gap', 'transient_status', 'write', 'stall', 'index', 'gap', 'clock', 'cancel'])
def test_zed_worker_stereo_lifecycle_and_failures(zed, tmp_path, monkeypatch, fault):
    """Run the complete worker with SDK I/O simulated; no physical camera."""
    for folder in ('quality', 'raw'):
        (tmp_path / folder).mkdir()
    tick = [0]
    saved = []
    closed = []
    monkeypatch.setattr(zed, 'time', NS(monotonic=lambda: tick[0] / 15,
                                      time_ns=lambda: 100_000_000_000 + int(tick[0] / 15 * 1e9)
                                      + (200_000_000 if fault == 'clock' and len(saved) >= 2 else 0),
                                      monotonic_ns=lambda: int(tick[0] / 15 * 1e9)))
    monkeypatch.setattr(zed.signal, 'signal', lambda *_: None)
    monkeypatch.setattr(zed.shutil, 'which', lambda _: None)
    monkeypatch.setattr(zed.shutil, 'copy2', lambda source, dest: dest.write_text('calibration'))
    monkeypatch.delenv('ZED_SDK_SVO_VERSION', raising=False)

    class Init:
        replay = False
        def set_from_serial_number(self, serial):
            assert serial == 42256159
        def set_from_svo_file(self, path):
            self.replay = True

    class Camera:
        def __init__(self):
            self.recording = False
            self.position = 0
        def open(self, params):
            self.replay = params.replay
            assert params.depth_mode == 'NONE'
            return 0
        def get_camera_information(self):
            lens = NS(fx=1, fy=1, cx=1, cy=1, disto=[0] * 5)
            calibration = NS(left_cam=lens, right_cam=lens,
                             stereo_transform=NS(m=NS(tolist=lambda: [[1, 0, 0, 0]])))
            return NS(serial_number=42256159, camera_configuration=NS(
                resolution=NS(width=960, height=600), fps=15, calibration_parameters=calibration))
        def get_sdk_version(self):
            return 'test-only'
        def enable_recording(self, path):
            assert tick[0] >= 75
            Path(path).write_bytes(b'SIMULATED_STEREO')
            self.recording = True
            return 0
        def grab(self):
            if self.replay:
                self.stamp = saved[self.position]
                return 0
            tick[0] += 1
            if fault == 'startup_gap' and tick[0] == 2:
                tick[0] += 3
            self.stamp = 100_000_000_000 + int(tick[0] / 15 * 1e9)
            if fault == 'gap' and len(saved) == 1:
                self.stamp += 200_000_000
            if tick[0] == (90 if fault == 'startup_gap' else 80):
                if fault == 'cancel':
                    (tmp_path / 'quality/zed_stop').touch()
                else:
                    (tmp_path / 'quality/zed_start').touch()
            if self.recording:
                saved.append(self.stamp)
                if len(saved) == (100 if fault == 'stall' else 4):
                    (tmp_path / 'quality/zed_stop').touch()
            return 0
        def get_timestamp(self, reference):
            return NS(get_nanoseconds=lambda: self.stamp)
        def get_recording_status(self):
            return NS(is_recording=fault != 'write',
                      status=not (fault == 'transient_status' and len(saved) in (1, 3)))
        def disable_recording(self):
            self.recording = False
        def close(self):
            closed.append(self.replay)
        def get_svo_number_of_frames(self):
            return len(saved) - (1 if fault == 'index' else 0)
        def set_svo_position(self, position):
            self.position = position

    sdk = NS(Camera=Camera, InitParameters=Init, ERROR_CODE=NS(SUCCESS=0),
             RESOLUTION=NS(SVGA='SVGA'), DEPTH_MODE=NS(NONE='NONE'),
             TIME_REFERENCE=NS(IMAGE='IMAGE'), SVO_COMPRESSION_MODE=NS(LOSSLESS='LOSSLESS'),
             RecordingParameters=lambda path, compression: path)
    code = zed.run(tmp_path, sdk)
    report = json.loads((tmp_path / 'quality/zed_summary.json').read_text())
    assert closed
    if fault == 'cancel':
        assert code == 0 and report['status'] == 'NOT_STARTED'
        assert not (tmp_path / 'raw/zed/camera.svo2').exists()
    elif fault and fault not in ('transient_status', 'startup_gap'):
        assert code == 1 and report['status'] == 'FAIL'
        assert (tmp_path / 'raw/zed/camera.svo2').exists()
    else:
        assert code == 0 and report['status'] == 'PASS' and report['frames'] == 4
        assert report['time_alignment'] == 'UNVERIFIED'
        assert report['preparation_window_resets'] == (1 if fault == 'startup_gap' else 0)
        assert report['transient_write_status_count'] == (2 if fault == 'transient_status' else 0)
        assert len((tmp_path / 'raw/zed/timestamps.csv').read_text().splitlines()) == 5


@pytest.mark.parametrize('fault', [None, 'missing', 'failed', 'late'])
def test_sealer_requires_selected_camera_and_hashes_stereo(tmp_path, fault):
    def setup(session):
        path = session / 'manifests/session_manifest.json'
        data = json.loads(path.read_text())
        data['camera_recording'] = {'enabled': True}
        path.write_text(json.dumps(data))
        if fault == 'missing':
            return
        raw = session / 'raw/zed'
        raw.mkdir()
        for name in ('camera.svo2', 'camera.json', 'SN42256159.conf'):
            (raw / name).write_bytes(b'fixture')
        first = 102_000_000_000 if fault == 'late' else 100_000_000_000
        (raw / 'timestamps.csv').write_text(f'host_wall_ns\n{first}\n103000000000\n')
        (session / 'quality/zed_summary.json').write_text(json.dumps(
            {'status': 'FAIL' if fault == 'failed' else 'PASS'}))
    report, code = seal_fixture(tmp_path, camera_setup=setup)
    assert code == (4 if fault else 0), report['failures']
    if fault is None:
        assert 'raw/zed/camera.svo2' in {entry['path'] for entry in report['raw_files']}
        assert report['status'] == 'REVIEW_REQUIRED'


def mapping_entry(tmp_path, mode="strict", camera="off", answer=None):
    from autoracer.rc import ACTIONS

    helper = tmp_path / "helper.sh"
    helper.write_text('#!/bin/bash\nprintf "%s\\n" "$@"\n')
    helper.chmod(0o700)
    action = "record mapping" if mode == "strict" else "record mapping_degraded"
    command = ACTIONS[action].split()
    assert command[0] == "record_mapping"
    return run_adapter(r"""
MAPPING_RECORDING_HELPER=$1
RC_MAPPING_SITE=test
RC_MAPPING_LABEL=test_run
RC_MAPPING_OPERATOR=tester
RC_MAPPING_CAMERA=$2
INTERACTIVE=$3
answer=$4
shift 4
# Avoid a racing pipe writer when the non-interactive command reads no stdin.
if (( INTERACTIVE )); then
  "$@" <<< $'\n'"$answer"
else
  "$@" </dev/null
fi
""", str(helper), camera, str(int(answer is not None)), answer or "", *command)


@pytest.mark.parametrize("mode", ["strict", "gnss_degraded"])
def test_mapping_entry_camera_selection_reaches_recorder(tmp_path, mode):
    result = mapping_entry(tmp_path, mode, camera="zedx")
    assert result.returncode == 0, result.stderr
    assert "--camera\nzedx\n" in result.stdout


@pytest.mark.parametrize("answer,selected", [("", True), ("Y", True), ("n", False)])
def test_mapping_menu_camera_default_and_opt_out(tmp_path, answer, selected):
    result = mapping_entry(tmp_path, answer=answer)
    assert result.returncode == 0, result.stderr
    assert ("--camera\nzedx\n" in result.stdout) == selected


def test_mapping_menu_rejects_unknown_camera_option(tmp_path):
    result = mapping_entry(tmp_path, answer="unknown")
    assert result.returncode != 0 and "--site" not in result.stdout


@pytest.fixture
def observer():
    # Use production callbacks and policy methods, replacing only the ROS boundary.
    tree = ast.parse(PREFLIGHT.read_text())
    tree.body = [n for n in tree.body if not isinstance(n, ast.If) and not (
        isinstance(n, (ast.Import, ast.ImportFrom)) and
        (n.module if isinstance(n, ast.ImportFrom) else n.names[0].name).split(".")[0]
        in {"diagnostic_msgs", "rclpy", "nmea_msgs", "sensor_msgs", "tf2_msgs"})]

    class Node:
        def __init__(self, *args):
            pass

        def create_subscription(self, *args, **kwargs):
            return object()

    ns = dict(Node=Node, QoSProfile=lambda **kw: kw,
              HistoryPolicy=NS(KEEP_LAST=1, KEEP_ALL=2),
              ReliabilityPolicy=NS(BEST_EFFORT=1, RELIABLE=2),
              DurabilityPolicy=NS(VOLATILE=1, TRANSIENT_LOCAL=2))
    ns.update({name: object for name in ("PointCloud2", "Imu", "Sentence", "TFMessage", "DiagnosticArray")})
    exec(compile(tree, str(PREFLIGHT), "exec"), ns)
    clock = [100.0]
    ns["time"] = NS(monotonic=lambda: clock[0])
    node = ns["MappingPreflight"]("gnss_degraded")
    node.latest_seen = {key: clock[0] for key in ("lidar", "imu", "nmea", "COM2", "GGA", "GST", "THS")}
    node.latest_lidar_valid = node.latest_imu_valid = node.latest_nmea_valid = True
    node.latest_com2_values = dict(worker_alive="true", serial_open="true", caster_connected="true",
                                   rtcm_fresh="true", credential_expired="false")
    node.static_transforms = set(ns["REQUIRED_STATIC_TRANSFORMS"])
    node.latest_gga_detail = {"quality": 2}
    node.latest_ths_detail = {"mode": "V"}
    return node, ns, clock


def send_nmea(node, ns, payload, stamp=100_000_000_000):
    node.on_nmea(NS(sentence=ns["nmea_sentence"](payload),
                    header=NS(frame_id="gnss_link", stamp=NS(sec=stamp // 10**9, nanosec=stamp % 10**9))))


def test_degraded_fix_allows_capture_but_strict_gate_stays(observer):
    node, _, _ = observer
    assert node.readiness_blockers() == []
    assert node.monitor_snapshot()["start_ready"]
    assert not node.monitor_snapshot()["gnss_observation_usable"]
    node.capture_mode = "strict"
    assert node.readiness_blockers()
    assert not node.monitor_snapshot()["start_ready"]
    node.latest_gga_valid = node.latest_gst_valid = node.latest_ths_valid = True
    assert node.monitor_snapshot()["start_ready"]


def test_connected_without_rtcm_allows_menu11_start_and_recording(observer):
    node, ns, _ = observer
    node.latest_com2_values["rtcm_fresh"] = "false"
    for fresh in ("false", "true", "false"):
        node.latest_com2_values["rtcm_fresh"] = fresh
        snapshot = node.monitor_snapshot()
        assert snapshot["start_ready"] and snapshot["status"] == "OK"
        assert snapshot["rtcm_fresh"] == fresh
        for rows in (node.status_items(), ns["quality_window_status_items"](node, lidar_probe_ready=True)):
            state = next(state for label, state, detail in rows if label == "G90 COM2")
            assert state == ("正常" if fresh == "true" else "仅记录")
    node.capture_mode = "strict"
    node.latest_gga_valid = node.latest_gst_valid = node.latest_ths_valid = True
    assert any("G90 COM2" in reason for reason in node.readiness_blockers())


@pytest.mark.parametrize(("field", "value"), [
    ("worker_alive", "false"), ("serial_open", "false"), ("caster_connected", "false"),
    ("credential_expired", "true"), ("credential_expired", None), ("rtcm_fresh", None),
])
def test_rtcm_exception_still_requires_complete_healthy_link(observer, field, value):
    node, _, _ = observer
    assert node.monitor_snapshot()["start_ready"]
    node.latest_com2_values["rtcm_fresh"] = "false"
    if value is None:
        del node.latest_com2_values[field]
    else:
        node.latest_com2_values[field] = value
    assert node.readiness_blockers()
    assert node.monitor_snapshot()["status"] == "FAULT"


@pytest.mark.parametrize("payload", ["GNGGA,,,,,,0,,,,,,,,", "GPGST,,,,,,,,", "GPTHS,,V"])
def test_unavailable_gnss_is_evidence_not_transport_failure(observer, payload):
    node, ns, _ = observer
    node.monitoring = True
    send_nmea(node, ns, payload)
    assert node.latest_nmea_valid
    assert node.monitor_snapshot()["status"] == "OK"
    assert not node.monitor_snapshot()["gnss_observation_usable"]


def test_fix_recovery_preserves_float_quality(observer):
    node, ns, _ = observer
    send_nmea(node, ns, "GNGGA,092750.00,2232.1234,N,11401.5678,E,5,18,0.7,12.3,M,-2.4,M,0.8,1234")
    send_nmea(node, ns, "GPGST,092750.00,0.4,0.3,0.2,45.0,0.10,0.20,0.30")
    send_nmea(node, ns, "GPTHS,90.0,A")
    state = node.monitor_snapshot()
    assert state["gnss_observation_usable"]
    assert state["gga_quality"] == 5
    assert state["gga_quality_counts"] == {"5": 1}


@pytest.mark.parametrize("sensor", ["lidar", "imu", "nmea", "COM2"])
def test_transport_loss_latches_even_after_recovery(observer, sensor):
    node, _, clock = observer
    assert node.monitor_snapshot()["status"] == "OK"
    node.latest_seen[sensor] = clock[0] - 10
    assert node.monitor_snapshot()["status"] == "FAULT"
    node.latest_seen[sensor] = clock[0]
    assert node.monitor_snapshot()["status"] == "FAULT"


def test_invalid_imu_and_reversed_stamp_are_not_gnss_degradation(observer):
    node, _, _ = observer
    node.monitoring = True
    node.observe_transport_stamp("lidar", 200)
    node.observe_transport_stamp("lidar", 100)
    assert node.monitor_snapshot()["status"] == "FAULT"
    node.transport_faults.clear()
    node.on_imu(NS(header=NS(frame_id="imu_link", stamp=NS(sec=100, nanosec=0)),
                   orientation=NS(x=0, y=0, z=0, w=1),
                   angular_velocity=NS(x=0, y=0, z=0),
                   linear_acceleration=NS(x=float("nan"), y=0, z=9.8)))
    assert node.monitor_snapshot()["status"] == "FAULT"


def test_fixed_window_keeps_failed_gnss_checks_as_nonblocking_evidence(observer):
    node, ns, clock = observer
    node.begin_window()
    for key, hz in (("lidar", 20), ("imu", 100)):
        node.reception_times[key] = [100 + i / hz for i in range(hz * 5)]
    node.frames = {"lidar": {"lidar_top"}, "imu": {"imu_link"}, "nmea": {"gnss_link"}}
    node.lidar_probe_evidence = {"recorder_exit_code": 0, "stop_escalation": "none", "artifacts": ["probe"]}
    node.com2_window_samples = [dict(node.latest_com2_values, rtcm_fresh="false")]
    node.nmea_reception_times = [100 + i / 10 for i in range(50)]
    node.window_end_monotonic = 105.0
    clock[0] = 120.0  # Probe sealing happens after the observation window.
    report = node.result(acquisition_wait_seconds=0)
    assert report["status"] == "PASS", report["failures"]
    check = next(c for c in report["checks"] if c["name"] == "gga_solution_quality")
    assert not check["passed"] and not check["blocking"]
    correction = next(c for c in report["checks"] if c["name"] == "g90_com2_correction_stream")
    assert not correction["passed"] and not correction["blocking"]
    node.capture_mode = "strict"
    assert "g90_com2_correction_stream" in node.result(acquisition_wait_seconds=0)["failures"]
    node.capture_mode = "gnss_degraded"
    node.com2_window_samples.append(dict(node.latest_com2_values, caster_connected="false"))
    assert "g90_com2_link" in node.result(acquisition_wait_seconds=0)["failures"]
    node.com2_window_samples = []
    assert "g90_com2_link" in node.result(acquisition_wait_seconds=0)["failures"]
    node.nmea_reception_times = node.nmea_reception_times[:5]
    assert "nmea_transport_continuity" in node.result(acquisition_wait_seconds=0)["failures"]


@pytest.mark.parametrize("line", ["[FATAL] read failed: Input/output error", "process has finished cleanly [pid 123]"])
def test_child_driver_exit_is_fault_even_when_launch_parent_alive(observer, tmp_path, line):
    node, ns, _ = observer
    log = tmp_path / "sensing.log"
    log.write_text(line)
    with pytest.raises(RuntimeError, match="驱动"):
        ns["ensure_sensing_health"](log, node)


def seal_fixture(tmp_path, *, mode="gnss_degraded", missing_tail=False, runtime_log="", shutdown_log="", monitor_fault=False, lidar_step=50_000_000, camera_setup=None):
    for name in ("manifests", "quality", "logs", "raw/rosbag2"):
        (tmp_path / name).mkdir(parents=True)
    bag = tmp_path / "raw/rosbag2"
    topics = [("/sensing/lidar/raw/pointcloud", "sensor_msgs/msg/PointCloud2", lidar_step),
              ("/sensing/imu/raw/imu_data", "sensor_msgs/msg/Imu", 10_000_000),
              ("/g90/raw/nmea_sentence", "nmea_msgs/msg/Sentence", 100_000_000),
              ("/tf_static", "tf2_msgs/msg/TFMessage", 3_000_000_000)]
    meta = dict(storage_identifier="sqlite3", starting_time={"nanoseconds_since_epoch": 100_000_000_000},
                duration={"nanoseconds": 3_000_000_000}, relative_file_paths=["capture.db3"],
                topics_with_message_count=[], message_count=0)
    with sqlite3.connect(bag / "capture.db3") as db:
        db.execute("CREATE TABLE topics(id INTEGER PRIMARY KEY, name TEXT)")
        db.execute("CREATE TABLE messages(id INTEGER PRIMARY KEY, topic_id INTEGER, timestamp INTEGER, data BLOB)")
        for i, (name, kind, step) in enumerate(topics, 1):
            db.execute("INSERT INTO topics VALUES (?,?)", (i, name))
            end = 600_000_000 if missing_tail and i == 3 else 3_000_000_001
            stamps = list(range(100_000_000_000, 100_000_000_000 + end, step))
            for stamp in stamps:
                prefix = b"\x00\x01\x00\x00" + struct.pack("<iI", *divmod(stamp, 10**9))
                db.execute("INSERT INTO messages(topic_id,timestamp,data) VALUES (?,?,?)", (i, stamp, prefix))
            meta["message_count"] += len(stamps)
            meta["topics_with_message_count"].append(dict(topic_metadata=dict(name=name, type=kind, serialization_format="cdr"), message_count=len(stamps)))
    (bag / "metadata.yaml").write_text(yaml.safe_dump({"rosbag2_bagfile_information": meta}))
    (tmp_path / "manifests/required_topics.tsv").write_text("".join(f"{name}\t{kind}\n" for name, kind, _ in topics))
    (tmp_path / "manifests/session_manifest.json").write_text(json.dumps(dict(capture_mode=mode, continuity_monitor_required=True)))
    (tmp_path / "quality/preflight.json").write_text(json.dumps(dict(status="PASS", failures=[])))
    (tmp_path / "quality/continuity.json").write_text(json.dumps(dict(status="FAULT" if monitor_fault else "OK", stopped_cleanly=True)))
    (tmp_path / "logs/manual_stop_requested.txt").touch()
    (tmp_path / "logs/sensing.log").write_text(runtime_log + shutdown_log)
    (tmp_path / "manifests/sensing_log_bytes_before_shutdown.txt").write_text(str(len(runtime_log.encode())))
    if camera_setup:
        camera_setup(tmp_path)
    code = STOP.read_text().split("python3 - <<'PY'\n", 1)[1].split("\nPY\nFINALIZE_RESULT", 1)[0]
    env = dict(os.environ, SESSION_DIR=str(tmp_path), BAG_DIR=str(bag), SESSION_ID="fixture",
               RECORDING_STARTED="true", RECORDER_OUTCOME="sigint", SENSING_OUTCOME="sigint",
               CAMERA_OUTCOME="sigint", MONITOR_OUTCOME="sigint", RECORDER_EXIT_CODE="0", SENSING_EXIT_CODE="0",
               PROCESS_REMAINS="false", FAILURE_REASON="", BAG_INFO_RESULT="0")
    result = subprocess.run([sys.executable, "-c", code], env=env, capture_output=True, text=True)
    assert result.returncode in {0, 4}, result.stderr
    report = json.loads((tmp_path / "manifests/stop_manifest.json").read_text())
    return report, result.returncode


@pytest.mark.parametrize("mode,status", [("strict", "PASS"), ("gnss_degraded", "REVIEW_REQUIRED")])
def test_complete_capture_is_not_automatically_map_eligible(tmp_path, mode, status):
    report, code = seal_fixture(tmp_path, mode=mode)
    assert code == 0, report["failures"]
    assert report["status"] == status
    if mode == "gnss_degraded":
        assert report["seal_status"] == "PASS"
        assert report["mapping_eligibility"] == "NOT_EVALUATED"
    else:
        assert "seal_status" not in report
        assert report["asset_state"] == "SEALED_RAW"


def test_topic_present_but_missing_nmea_tail_fails_sealing(tmp_path):
    report, code = seal_fixture(tmp_path, missing_tail=True)
    assert code == 4
    assert "continuous:/g90/raw/nmea_sentence" in report["failures"]
    assert report["sensor_continuity"]["/g90/raw/nmea_sentence"]["tail_unobserved_sec"] > 2


@pytest.mark.parametrize("kwargs", [dict(runtime_log="[FATAL] Serial I/O error\n"), dict(monitor_fault=True)])
def test_capture_fault_cannot_seal_as_pass(tmp_path, kwargs):
    report, code = seal_fixture(tmp_path, **kwargs)
    assert code == 4 and report["status"] == "FAIL"


def test_intentional_sensor_shutdown_is_separate_from_runtime_failure(tmp_path):
    report, code = seal_fixture(tmp_path, shutdown_log="process has finished cleanly\n")
    assert code == 0, report["failures"]
    assert report["warnings"]


def test_python_callback_loss_is_not_recorder_rate_failure(observer):
    node, _, _ = observer
    node.display_reception_times["lidar"] = [97.0 + i / 12 for i in range(37)]
    node.display_reception_times["imu"] = [97.0 + i / 100 for i in range(301)]
    snapshot = node.monitor_snapshot()
    assert snapshot["observer_rate_hz"]["lidar"] == pytest.approx(12.0)
    assert snapshot["status"] == "OK" and snapshot["start_ready"]
    # Liveness protection still applies independently of this diagnostic rate.
    node.latest_seen["lidar"] = 90.0
    assert node.monitor_snapshot()["status"] == "FAULT"


def test_actual_low_rate_in_sealed_bag_still_fails(tmp_path):
    report, code = seal_fixture(tmp_path, lidar_step=100_000_000)
    assert code == 4
    assert "rate:/sensing/lidar/raw/pointcloud" in report["failures"]
    assert report["sensor_continuity"]["/sensing/lidar/raw/pointcloud"]["source_rate_hz"] == 10.0


def test_strict_sealer_does_not_inherit_menu11_gates(tmp_path):
    report, code = seal_fixture(tmp_path, mode="strict", missing_tail=True, monitor_fault=True)
    assert code == 0 and report["status"] == "PASS"
    assert not any(c["name"].startswith(("continuous", "rate:")) for c in report["checks"])
    assert "sensor_continuity" not in report


def test_strict_preflight_retains_original_fields_and_result_schema(observer):
    _, ns, _ = observer
    strict = ns["MappingPreflight"]()
    assert strict.required_lidar_fields == {"x", "y", "z", "intensity", "ring"}
    assert ns["MappingPreflight"]("gnss_degraded").required_lidar_fields == strict.required_lidar_fields | {"time"}
    strict.on_imu(NS(header=NS(frame_id="imu_link", stamp=NS(sec=100, nanosec=0))))
    assert strict.latest_imu_valid
    report = strict.result(acquisition_wait_seconds=0)
    assert "capture_mode" not in report
    assert "imu_finite_values" not in {c["name"] for c in report["checks"]}
    assert all("blocking" not in c for c in report["checks"])


def shell_function(source, name):
    begin = source.index(name + "() {")
    return source[begin:source.index("\n}\n", begin) + 3]


def test_menu6_ready_s_never_starts_or_uses_menu11_monitor(tmp_path):
    source = (ROOT / "scripts/autoracer_rc_recording.sh").read_text()
    begin = source.index('if [[ "${CAPTURE_MODE}" == "gnss_degraded" ]]; then\nMONITOR_FILE=')
    end = source.index('\nBAG_DIR=', begin)
    script = """set -eu
CAPTURE_MODE=strict
MAPPING_DASHBOARD_ACTIVE=false
PREFLIGHT_OVERRIDE_ACCEPTED=false
MONITOR_STATUS=FAULT
MONITOR_READY=false
setsid() { echo UNEXPECTED_MONITOR; exit 97; }
fail() { echo UNEXPECTED_FAILURE; exit 98; }
""" + source[begin:end] + '\nprintf "START_ACCEPTED\\n"\n'
    result = subprocess.run(["bash", "-c", script], input="S", capture_output=True, text=True, timeout=5)
    assert result.returncode == 0, result.stderr
    assert "START_ACCEPTED" in result.stdout
    assert "UNEXPECTED" not in result.stdout and "持续检查" not in result.stdout


def test_menu6_monitor_update_is_noop():
    source = (ROOT / "scripts/autoracer_rc_recording.sh").read_text()
    script = "set -eu\nCAPTURE_MODE=strict\n" + shell_function(source, "update_capture_monitor") + "\nupdate_capture_monitor\n"
    result = subprocess.run(["bash", "-c", script], capture_output=True, text=True)
    assert result.returncode == 0 and result.stdout == "" and result.stderr == ""


def test_existing_owned_monitor_is_stopped_on_old_session_cleanup(tmp_path):
    (tmp_path / "monitor_pid").write_text("123")
    source = STOP.read_text()
    start = source.index('MONITOR_OUTCOME="not_started"')
    end = source.index("# Freeze the sensing log", start)
    script = 'set -eu\nstop_named_process() { echo "$1"; LAST_OUTCOME=sigint; }\n' + source[start:end]
    result = subprocess.run(["bash", "-c", script], env=dict(os.environ, ACTIVE_ROOT=str(tmp_path)), capture_output=True, text=True)
    assert result.returncode == 0 and result.stdout.strip() == "monitor"


@pytest.mark.parametrize("mode", ["strict", "gnss_degraded"])
def test_formal_entry_keeps_strict_arguments_and_explicitly_selects_menu11(tmp_path, mode):
    result = mapping_entry(tmp_path, mode)
    assert result.returncode == 0, result.stderr
    expected = ["--site", "test", "--operator", "tester"]
    if mode == "gnss_degraded":
        expected += ["--capture-mode", "gnss_degraded"]
    assert result.stdout.splitlines() == expected + ["--label", "test_run"]


def test_menu6_ready_q_keeps_original_cancel_behavior(tmp_path):
    source = (ROOT / "scripts/autoracer_rc_recording.sh").read_text()
    begin = source.index('if [[ "${CAPTURE_MODE}" == "gnss_degraded" ]]; then\nMONITOR_FILE=')
    end = source.index('\nBAG_DIR=', begin)
    script = '''set -eu
CAPTURE_MODE=strict
MAPPING_DASHBOARD_ACTIVE=false
PREFLIGHT_OVERRIDE_ACCEPTED=false
MONITOR_STATUS=FAULT
MONITOR_READY=false
STOP_SCRIPT=/usr/bin/true
setsid() { echo UNEXPECTED_MONITOR; exit 97; }
fail() { echo UNEXPECTED_FAILURE; exit 98; }
''' + source[begin:end]
    result = subprocess.run(["bash", "-c", script], input="Q", env=dict(os.environ, ACTIVE_ROOT=str(tmp_path)),
                            capture_output=True, text=True, timeout=5)
    assert result.returncode == 0, result.stderr
    assert "已取消；正式 rosbag 未开始" in result.stdout
    assert "UNEXPECTED" not in result.stdout
    assert "operator cancelled" in (tmp_path / "failure_reason").read_text()
