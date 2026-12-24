"""Owned SDK subprocess. NumPy 2 SDK stays isolated from the ROS NumPy 1 ABI.

The parent owns/unlinks shared memory and acknowledges each consumed slot.
There is no chassis access, automatic reconnect or unbounded frame queue.
"""
import argparse
import json
import signal
import sys
import time
from multiprocessing import resource_tracker, shared_memory


def checked_intrinsics(info, serial):
    config = info.camera_configuration
    if (info.serial_number != serial or config.resolution.width != 960
            or config.resolution.height != 600 or config.fps != 30):
        raise RuntimeError('ZED serial/resolution/fps mismatch')
    left = config.calibration_parameters.left_cam
    return [float(v) for v in (left.fx, left.fy, left.cx, left.cy)]


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--shared-memory', required=True)
    parser.add_argument('--serial', required=True, type=int)
    args = parser.parse_args()
    import numpy as np
    import pyzed.sl as sl
    stop = False

    def request_stop(*_):
        nonlocal stop
        stop = True
    signal.signal(signal.SIGTERM, request_stop)
    signal.signal(signal.SIGINT, request_stop)
    shm = shared_memory.SharedMemory(name=args.shared_memory)
    resource_tracker.unregister(shm._name, 'shared_memory')
    buffers = np.ndarray((2, 2, 600, 960), np.float32, buffer=shm.buf)
    camera = sl.Camera()
    try:
        init = sl.InitParameters()
        init.set_from_serial_number(args.serial)
        init.camera_resolution = sl.RESOLUTION.SVGA
        init.camera_fps = 30
        init.depth_mode = sl.DEPTH_MODE.NEURAL
        init.coordinate_units = sl.UNIT.METER
        init.coordinate_system = sl.COORDINATE_SYSTEM.RIGHT_HANDED_Z_UP_X_FWD
        init.depth_minimum_distance = .3
        init.depth_maximum_distance = 12.
        code = camera.open(init)
        if code != sl.ERROR_CODE.SUCCESS:
            raise RuntimeError('ZED open failed: ' + str(code))
        info = camera.get_camera_information()
        intrinsics = checked_intrinsics(info, args.serial)
        runtime = sl.RuntimeParameters()
        runtime.confidence_threshold = 60
        runtime.texture_confidence_threshold = 100
        depth, confidence = sl.Mat(), sl.Mat()
        pending, seq, previous = 0, 0, None
        previous_drops = 0
        retrying = False
        while not stop:
            if pending >= 2:
                ack = sys.stdin.readline()
                if not ack or stop:
                    break
                if ack != 'ok\n':
                    raise RuntimeError('unexpected depth slot acknowledgement')
                pending -= 1
            start = time.monotonic_ns()
            code = camera.grab(runtime)
            if code != sl.ERROR_CODE.SUCCESS:
                raise RuntimeError('ZED grab failed: ' + str(code))
            grabbed = time.monotonic_ns()
            stamp = int(camera.get_timestamp(sl.TIME_REFERENCE.IMAGE).get_nanoseconds())
            dropped = int(camera.get_frame_dropped_count())
            if dropped < previous_drops:
                raise RuntimeError(f'ZED drop counter regressed: {previous_drops} -> {dropped}')
            # Reject the sample before touching shared memory. Give the 30 Hz
            # camera one frame period to advance. A frozen clock remains fatal.
            if stamp == previous and not retrying:
                retrying = True
                previous_drops = dropped
                print(json.dumps(dict(type='duplicate', stamp_ns=stamp, seq=seq,
                                      sdk_drops=dropped, grab_ns=grabbed-start)), flush=True)
                time.sleep(1. / info.camera_configuration.fps)
                continue
            if stamp <= 0 or (previous is not None and stamp <= previous):
                delta = None if previous is None else stamp - previous
                raise RuntimeError(f'non-monotonic ZED capture time: seq={seq} stamp_ns={stamp} '
                                   f'previous_ns={previous} delta_ns={delta} sdk_drops={dropped} '
                                   f'grab_ns={grabbed-start}')
            retrying = False
            previous, previous_drops = stamp, dropped
            for mat, kind in ((depth, sl.MEASURE.DEPTH), (confidence, sl.MEASURE.CONFIDENCE)):
                if camera.retrieve_measure(mat, kind, sl.MEM.CPU) != sl.ERROR_CODE.SUCCESS:
                    raise RuntimeError('ZED depth retrieval failed')
            slot = seq % 2
            for dest, mat in zip(buffers[slot], (depth, confidence)):
                pixels = mat.get_data(deep_copy=False)
                if pixels.shape != dest.shape or pixels.dtype != dest.dtype:
                    raise RuntimeError('ZED depth/confidence format mismatch')
                np.copyto(dest, pixels, casting='no')
            print(json.dumps(dict(type='frame', seq=seq, slot=slot, stamp_ns=stamp,
                                  intrinsics=intrinsics, serial=args.serial,
                                  fps=int(info.camera_configuration.fps), sdk_drops=dropped, started_ns=start,
                                  grabbed_ns=grabbed, ready_ns=time.monotonic_ns())), flush=True)
            pending += 1
            seq += 1
    finally:
        camera.close()
        shm.close()


if __name__ == '__main__':
    try:
        main()
    except Exception as error:
        print(json.dumps(dict(type='fault', reason=str(error))), flush=True)
        raise SystemExit(1)
