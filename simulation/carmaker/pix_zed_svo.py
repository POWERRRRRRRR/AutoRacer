"""Private SVO2 decoder for PIX offline diagnostics. No ROS, vehicle or live input."""

import hashlib
from contextlib import ExitStack
import json
import math
from pathlib import Path
import site
import sys
import time


def imu_sample(imu):
    if imu.is_available:
        gyro = [math.radians(v) for v in imu.get_angular_velocity()]
        accel = list(imu.get_linear_acceleration())
        if all(map(math.isfinite, gyro + accel)):
            return dict(stamp_ns=imu.timestamp.get_nanoseconds(),
                        gyro_rad_s=gyro, acceleration_mps2=accel)
    return None


def diagnostics(camera, sl, runtime, buffers, row, files):
    """Unfused rectified stereo depth and IMU batch. No fill or temporal depth smoothing."""
    import numpy as np

    gray, depth = buffers
    batch = []
    ok = camera.get_sensors_data_batch(batch) == sl.ERROR_CODE.SUCCESS
    row["batch"] = [v for sample in batch if (v := imu_sample(sample.get_imu_data()))] if ok else []
    if (camera.retrieve_measure(depth, sl.MEASURE.DEPTH) != sl.ERROR_CODE.SUCCESS
            or camera.retrieve_image(gray, sl.VIEW.LEFT_GRAY) != sl.ERROR_CODE.SUCCESS):
        raise ValueError("missing stereo observation")
    d = depth.get_data()[::2, ::2]
    valid = np.isfinite(d) & (d >= 1.) & (d <= 35.)
    row["depth_valid"] = int(valid.sum())
    files[0].write(np.rint(np.where(valid, d, 0.)*1000).astype("<u2").tobytes())
    files[1].write(gray.get_data().tobytes())


def decode(path, sl, output, files=None):
    if path.is_symlink() or not path.is_file() or path.suffix.lower() != ".svo2":
        raise ValueError("SVO2 required")
    init = sl.InitParameters()
    init.set_from_svo_file(str(path.resolve()))
    init.svo_real_time_mode = False
    init.coordinate_system = sl.COORDINATE_SYSTEM.RIGHT_HANDED_Z_UP_X_FWD
    init.coordinate_units = sl.UNIT.METER
    init.depth_mode = sl.DEPTH_MODE.PERFORMANCE if files else sl.DEPTH_MODE.NONE
    if files:
        init.depth_minimum_distance = 1.
        init.depth_maximum_distance = 35.
        init.depth_stabilization = 0
    init.sdk_verbose = 0
    camera = sl.Camera()
    try:
        if camera.open(init) != sl.ERROR_CODE.SUCCESS:
            raise ValueError("SVO2 open failed")
        info = camera.get_camera_information()
        config = info.camera_configuration
        count = camera.get_svo_number_of_frames()
        if info.camera_model != sl.MODEL.ZED_X or count < 2:
            raise ValueError("expected indexed stereo ZED X")
        options = sl.PositionalTrackingParameters()
        options.mode = sl.POSITIONAL_TRACKING_MODE.GEN_3
        options.enable_area_memory = False
        options.enable_pose_smoothing = False
        options.enable_imu_fusion = True
        if camera.enable_positional_tracking(options) != sl.ERROR_CODE.SUCCESS:
            raise ValueError("positional tracking unavailable")
        data, pose = sl.SensorsData(), sl.Pose()
        meta = dict(sdk=sl.Camera.get_sdk_version(), model="ZED_X", count=count,
                    device_sha256=hashlib.sha256(str(info.serial_number).encode()).hexdigest(),
                    width=config.resolution.width, height=config.resolution.height,
                    fx_px=config.calibration_parameters.left_cam.fx, fps=config.fps,
                    tracking=options.mode.name, frame="zed_left_flu", area_memory=False)
        if files:
            left = config.calibration_parameters.left_cam
            meta.update(fy_px=left.fy, cx_px=left.cx, cy_px=left.cy, depth_step=2,
                        depth="PERFORMANCE", imu_to_camera=info.sensors_configuration.camera_imu_transform.m.tolist())
            runtime = sl.RuntimeParameters()
            runtime.confidence_threshold = 80
            runtime.texture_confidence_threshold = 90
            buffers = sl.Mat(), sl.Mat()
        output.write(json.dumps(meta, allow_nan=False) + "\n")
        for index in range(count):
            before = time.monotonic_ns()
            status = camera.grab(runtime) if files else camera.grab()
            if status != sl.ERROR_CODE.SUCCESS:
                raise ValueError("short SVO2")
            stamp = camera.get_timestamp(sl.TIME_REFERENCE.IMAGE).get_nanoseconds()
            state = camera.get_position(pose, sl.REFERENCE_FRAME.WORLD)
            quality = camera.get_positional_tracking_status()
            row = dict(index=index, stamp_ns=stamp, tracking=state.name,
                       odometry=quality.odometry_status.name,
                       fusion=quality.tracking_fusion_status.name,
                       confidence=pose.pose_confidence, imu=None, pose=None)
            if pose.valid and pose.timestamp.get_nanoseconds() == stamp:
                values = [*pose.get_translation().get().tolist(), *pose.get_orientation().get().tolist()]
                if all(map(math.isfinite, values)):
                    row["pose"] = values
            # IMAGE returns a nearby sample, occasionally after exposure.
            # Keep its own timestamp. Never backdate it or use it as a second vote for VIO.
            if camera.get_sensors_data(data, sl.TIME_REFERENCE.IMAGE) == sl.ERROR_CODE.SUCCESS:
                row["imu"] = imu_sample(data.get_imu_data())
            if files:
                diagnostics(camera, sl, runtime, buffers, row, files)
            row["decode_ns"] = time.monotonic_ns() - before
            output.write(json.dumps(row, allow_nan=False) + "\n")
    finally:
        camera.close()


if __name__ == "__main__":
    # The parent launcher uses -I -S. Load the SDK only in this disposable process.
    sys.path.extend(("/usr/lib/python3/dist-packages", site.getusersitepackages()))
    try:
        import pyzed.sl as sl
    except ImportError:
        sys.exit(3)
    with ExitStack() as stack:
        stream = stack.enter_context(Path("zed.jsonl").open("x"))
        files = None
        if sys.argv[2:] == ["--roles"]:
            files = [stack.enter_context(Path(name).open("xb")) for name in ("depth.u16", "left.u8")]
        decode(Path(sys.argv[1]), sl, stream, files)
