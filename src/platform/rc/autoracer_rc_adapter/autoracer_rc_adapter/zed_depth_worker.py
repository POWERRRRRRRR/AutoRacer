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
        config = info.camera_configuration
        if (info.serial_number != args.serial or config.resolution.width != 960
                or config.resolution.height != 600):
            raise RuntimeError('ZED serial/resolution mismatch')
        left = config.calibration_parameters.left_cam
        intrinsics = [left.fx, left.fy, left.cx, left.cy]
        runtime = sl.RuntimeParameters()
        runtime.confidence_threshold = 60
        runtime.texture_confidence_threshold = 100
        depth, confidence = sl.Mat(), sl.Mat()
        pending, seq, previous = 0, 0, None
        while not stop:
            if pending >= 2:
                if not sys.stdin.readline():
                    break
                pending -= 1
            start = time.monotonic()
            code = camera.grab(runtime)
            if code != sl.ERROR_CODE.SUCCESS:
                raise RuntimeError('ZED grab failed: ' + str(code))
            stamp = camera.get_timestamp(sl.TIME_REFERENCE.IMAGE).get_nanoseconds() * 1e-9
            if previous is not None and stamp <= previous:
                raise RuntimeError('non-monotonic ZED capture time')
            previous = stamp
            for mat, kind in ((depth, sl.MEASURE.DEPTH), (confidence, sl.MEASURE.CONFIDENCE)):
                if camera.retrieve_measure(mat, kind, sl.MEM.CPU) != sl.ERROR_CODE.SUCCESS:
                    raise RuntimeError('ZED depth retrieval failed')
            slot = seq % 2
            buffers[slot, 0] = depth.get_data(deep_copy=False)
            buffers[slot, 1] = confidence.get_data(deep_copy=False)
            print(json.dumps(dict(type='frame', seq=seq, slot=slot, stamp=stamp,
                                  intrinsics=intrinsics, serial=args.serial,
                                  started=start, ready=time.monotonic())), flush=True)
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
