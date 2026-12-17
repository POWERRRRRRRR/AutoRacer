#!/usr/bin/env python3
"""Owned ZED capture worker for the mapping entry; never opens the chassis.

The parent owns start/stop markers, admission and process cleanup. This worker
does not reconnect or run a separate service. SVO retains stereo for offline
depth; clock/extrinsic validation remains an offline requirement.
"""
import argparse
import csv
import json
import os
from pathlib import Path
import shutil
import signal
import subprocess
import sys
import time

SERIAL = 42256159
FPS = 15


def atomic_json(path, data):
    temporary = path.with_suffix('.tmp')
    temporary.write_text(json.dumps(data, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')
    temporary.replace(path)


def health(session, now=None):
    """Return state and reason, failing closed on absent/stale heartbeat."""
    try:
        data = json.loads((session / 'quality/zed_status.json').read_text(encoding='utf-8'))
        age = (time.monotonic() if now is None else now) - data['monotonic']
        if age < 0 or age > 3:
            return 'FAULT', 'ZED 图像心跳中断'
        if data['state'] not in {'ACQUIRING', 'READY', 'RECORDING', 'FAULT', 'STOPPED'}:
            return 'FAULT', 'ZED 状态无效'
        return data['state'], data.get('detail', '')
    except (OSError, ValueError, KeyError, TypeError):
        return 'FAULT', 'ZED 状态缺失或无法读取'


class Continuity:
    def __init__(self):
        self.previous = None
        self.first = None
        self.frames = 0

    def observe(self, stamp):
        if stamp <= 0:
            raise RuntimeError('invalid image timestamp')
        if self.previous is not None and not 0 < stamp - self.previous <= 100_000_000:
            raise RuntimeError(f'image timestamp reversed or gap exceeds 100 ms at 15 fps: '
                               f'previous={self.previous}, current={stamp}, delta_ns={stamp - self.previous}')
        if self.first is None:
            self.first = stamp
        self.previous = stamp
        self.frames += 1


def run(session, sl):
    status = session / 'quality/zed_status.json'
    summary = session / 'quality/zed_summary.json'
    raw = session / 'raw/zed'
    raw.mkdir(exist_ok=False)
    stop = [False]
    signal.signal(signal.SIGINT, lambda *_: stop.__setitem__(0, True))
    signal.signal(signal.SIGTERM, lambda *_: stop.__setitem__(0, True))
    camera = sl.Camera()
    recording = False
    opened = False
    stamps = None
    continuity = Continuity()
    captured = Continuity()
    report = {'status': 'NOT_STARTED', 'serial': SERIAL, 'frames': 0,
              'time_alignment': 'UNVERIFIED', 'extrinsic_status': 'UNVERIFIED',
              'hardware_synchronization': False}

    def publish(state, detail=''):
        atomic_json(status, dict(state=state, detail=detail, monotonic=time.monotonic(),
                                 frames=captured.frames))

    def check(result, action):
        if result != sl.ERROR_CODE.SUCCESS:
            raise RuntimeError(f'{action}: {result}')

    try:
        if shutil.which('systemctl'):
            old = subprocess.run(['systemctl', '--user', 'show', 'zedx-recorder.service',
                                  '--property=ActiveState', '--value'],
                                 capture_output=True, text=True, timeout=5)
            if old.stdout.strip() in {'active', 'activating', 'deactivating', 'reloading'}:
                raise RuntimeError('旧独立 ZED 录像服务仍在运行；请先用原脚本 --stop 停录')
        if os.environ.get('ZED_SDK_SVO_VERSION') == '1':
            raise RuntimeError('ZED_SDK_SVO_VERSION=1 is incompatible with SVO2 capture')
        params = sl.InitParameters()
        params.set_from_serial_number(SERIAL)
        params.camera_resolution = sl.RESOLUTION.SVGA
        params.camera_fps = FPS
        params.depth_mode = sl.DEPTH_MODE.NONE
        check(camera.open(params), 'open ZED X')
        opened = True
        info = camera.get_camera_information()
        if info.serial_number != SERIAL:
            raise RuntimeError('unexpected camera serial')
        calibration = Path('/usr/local/zed/settings') / f'SN{SERIAL}.conf'
        shutil.copy2(calibration, raw / calibration.name)
        config = info.camera_configuration
        if (config.resolution.width, config.resolution.height, config.fps) != (960, 600, FPS):
            raise RuntimeError('camera did not accept 960x600 at 15 fps')
        intrinsic = config.calibration_parameters
        def lens(c):
            return dict(fx=c.fx, fy=c.fy, cx=c.cx, cy=c.cy,
                        distortion=[float(x) for x in c.disto])
        atomic_json(raw / 'camera.json', dict(
            serial=SERIAL, sdk_version=str(camera.get_sdk_version()),
            width=config.resolution.width, height=config.resolution.height,
            fps=config.fps, compression='LOSSLESS', depth_during_capture='NONE',
            left=lens(intrinsic.left_cam), right=lens(intrinsic.right_cam),
            stereo_transform=intrinsic.stereo_transform.m.tolist(),
            image_timestamp='ZED TIME_REFERENCE.IMAGE nanoseconds',
            host_timestamp='time.time_ns after grab; ROS uses wall clock',
            hardware_synchronization=False, time_alignment='UNVERIFIED',
            camera_to_lidar_extrinsic=None, extrinsic_status='UNVERIFIED',
            mount_observation={'forward_midpoint_to_lidar_axis_m': 0.15,
                               'bottom_relative_to_lidar_bottom_m': [-0.02, 0.0],
                               'is_optical_frame_transform': False}))
        publish('ACQUIRING', '等待相机图像与 5 秒连续性窗口')
        ready_since = time.monotonic()
        writer = None
        write_warning_since = None
        write_warnings = 0
        last_file_size = 0
        last_file_progress = None
        preparation_resets = 0
        while not stop[0] and not (session / 'quality/zed_stop').exists():
            # Start recording before the next grab so every saved frame has a row.
            if not recording and (session / 'quality/zed_start').exists():
                if time.monotonic() - ready_since < 5:
                    raise RuntimeError('start requested before camera quality window')
                check(camera.enable_recording(sl.RecordingParameters(
                    str(raw / 'camera.svo2'), sl.SVO_COMPRESSION_MODE.LOSSLESS)), 'enable SVO2')
                recording = True
                continuity = Continuity()  # SVO starts a new, independently checked interval.
                last_file_progress = time.monotonic()
                stamps = (raw / 'timestamps.csv').open('x', buffering=1, encoding='utf-8', newline='')
                writer = csv.writer(stamps)
                writer.writerow(['image_timestamp_ns', 'host_wall_ns', 'host_monotonic_ns', 'sdk_write_status'])
            check(camera.grab(), 'grab')
            wall, mono = time.time_ns(), time.monotonic_ns()
            stamp = camera.get_timestamp(sl.TIME_REFERENCE.IMAGE).get_nanoseconds()
            if not recording and continuity.previous is not None and stamp - continuity.previous > 100_000_000:
                # No recording has begun. Discard the incomplete quality window,
                # keep the same camera open and await five continuous seconds.
                preparation_resets += 1
                print(f'camera preparation window reset: gap_ns={stamp - continuity.previous}', flush=True)
                continuity = Continuity()
                ready_since = time.monotonic()
            continuity.observe(stamp)
            if recording:
                state = camera.get_recording_status()
                if not state.is_recording:
                    raise RuntimeError('SDK recording became inactive')
                # SDK 5.1.1 has reported transient false even on index-complete
                # SVO2 captures. Preserve every grab and flag, then check the
                # sealed index; do not silently discard these frames.
                now = time.monotonic()
                if not state.status:
                    write_warnings += 1
                    if write_warning_since is None:
                        write_warning_since = now
                else:
                    write_warning_since = None
                captured.observe(stamp)
                writer.writerow([stamp, wall, mono, int(state.status)])
                size = (raw / 'camera.svo2').stat().st_size
                if size > last_file_size:
                    last_file_size, last_file_progress = size, now
                if now - last_file_progress > 5:
                    raise RuntimeError('SVO2 file stopped growing for over 5 seconds')
                if write_warning_since is not None and now - write_warning_since > 5:
                    raise RuntimeError('SDK write status continuously false for over 5 seconds')
                # A host wall-clock step invalidates same-host temporal association.
                if captured.frames > 1 and abs((wall - previous_wall) - (mono - previous_mono)) > 100_000_000:
                    raise RuntimeError('host wall clock stepped during capture')
                previous_wall, previous_mono = wall, mono
                publish('RECORDING', '双目原始数据录制中')
            elif time.monotonic() - ready_since >= 5 and continuity.frames >= 60:
                publish('READY', '相机图像连续；等待 S')
            else:
                publish('ACQUIRING', '等待 5 秒连续性窗口')
        if recording:
            camera.disable_recording()
            recording = False
        camera.close()
        opened = False
        if stamps:
            stamps.close()
        if captured.frames:
            # Read the completed SVO index; never repair or modify raw footage.
            replay = sl.Camera()
            replay_params = sl.InitParameters()
            replay_params.set_from_svo_file(str(raw / 'camera.svo2'))
            replay_params.depth_mode = sl.DEPTH_MODE.NONE
            replay_params.svo_real_time_mode = False
            check(replay.open(replay_params), 'open sealed SVO2')
            try:
                indexed = replay.get_svo_number_of_frames()
                endpoints = []
                for position in (0, indexed - 1):
                    replay.set_svo_position(position)
                    check(replay.grab(), 'read sealed SVO2 endpoint')
                    endpoints.append(replay.get_timestamp(sl.TIME_REFERENCE.IMAGE).get_nanoseconds())
                if indexed != captured.frames or endpoints != [captured.first, captured.previous]:
                    raise RuntimeError('SVO2 index/timestamp rows mismatch')
            finally:
                replay.close()
            report.update(status='PASS', frames=captured.frames,
                          first_image_ns=captured.first, last_image_ns=captured.previous,
                          indexed_frames=indexed, transient_write_status_count=write_warnings)
        elif (session / 'quality/zed_start').exists():
            raise RuntimeError('start requested but no stereo frames were saved')
        report['preparation_window_resets'] = preparation_resets
        atomic_json(summary, report)
        publish('STOPPED', report['status'])
        return 0
    except Exception as error:
        report.update(status='FAIL', frames=captured.frames, error=str(error))
        atomic_json(summary, report)
        publish('FAULT', str(error))
        print(str(error), file=sys.stderr, flush=True)
        return 1
    finally:
        if recording:
            camera.disable_recording()
        if opened:
            camera.close()
        if stamps:
            stamps.close()


def main():
    # SDK/native code or a terminal may use the C locale. JSON and diagnostics
    # have an explicit UTF-8 contract independent of process locale.
    for stream in (sys.stdout, sys.stderr):
        stream.reconfigure(encoding='utf-8', errors='backslashreplace')
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('action', choices=['worker', 'health'])
    parser.add_argument('--session', type=Path, required=True)
    args = parser.parse_args()
    if args.action == 'health':
        state, detail = health(args.session)
        print(state + '\t' + detail)
        return 1 if state in ('FAULT', 'STOPPED') else 0
    import pyzed.sl as sl
    return run(args.session, sl)


if __name__ == '__main__':
    raise SystemExit(main())
