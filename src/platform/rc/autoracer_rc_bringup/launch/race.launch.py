import json
import logging
import math
import os
from pathlib import Path
import runpy
from statistics import median
import subprocess

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
    SetEnvironmentVariable,
    RegisterEventHandler,
    EmitEvent,
    OpaqueFunction,
)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    EqualsSubstitution,
    LaunchConfiguration,
    NotEqualsSubstitution,
    PathJoinSubstitution,
)
from launch_ros.actions import Node, SetRemap, SetParameter
from launch_ros.parameter_descriptions import ParameterValue


def _launch_file(package, filename):
    return PathJoinSubstitution(
        [get_package_share_directory(package), "launch", filename]
    )


def _rc_config(filename):
    return PathJoinSubstitution(
        [
            get_package_share_directory("autoracer_rc_bringup"),
            "config",
            "rc",
            filename,
        ]
    )


def _product_root():
    """Use the selected ROS installation, independent of cwd and ambient Python paths."""
    package = "autoracer_rc_bringup"
    share = Path(get_package_share_directory(package)).resolve()
    workspace = share.parents[3]
    if share != workspace / "install" / package / "share" / package:
        raise RuntimeError("Unexpected RC installation layout")
    if workspace.parts[-3:] not in ((".workspace", "rc", "product"), (".workspace", "full", "product")):
        raise RuntimeError("RC package is outside a local product build")
    root = workspace.parents[2]
    source = root / "src/platform/rc" / package / "launch/race.launch.py"
    installed = share / "launch/race.launch.py"
    if (source.resolve() != source or Path(__file__).resolve() not in (source, installed.resolve())
            or installed.read_bytes() != source.read_bytes()):
        raise RuntimeError("RC launch does not match this product installation")
    return root


def _validate_reviewed_mission(context, names):
    """Verify the effective substitutions before any node, include or environment change."""
    mission = LaunchConfiguration("reviewed_mission").perform(context)
    values = {name: LaunchConfiguration(name).perform(context) for name in names}
    arguments = [f"{name}:={value}" for name, value in values.items()]
    root = _product_root()
    result = subprocess.run(
        ["/usr/bin/python3", "-B", "-S", "-m", "autoracer.rc", "--verify-launch", mission],
        cwd=root, input=json.dumps(arguments).encode(), timeout=90,
        env={"HOME": "/tmp", "PATH": "/usr/bin:/bin", "LANG": "C.UTF-8"},
    )
    if result.returncode:
        raise RuntimeError("RC launch arguments do not match the reviewed mission")
    from autoracer_rc_adapter.map_coordinates import validate_map_coordinates
    validate_map_coordinates(values["localization_map_path"], values["localization_mode"])
    if values["localization_mode"] == "ndt_only":
        return _manual_viewer(context, root, Path(mission))
    return []


def _manual_viewer(context, root, mission):
    """Resolve RViz only for manual initialization, after the reviewed plan matches."""
    # Resolve via the verified installation, never via an ambient Python workspace.
    helper = root / "scripts/lib/rc/viewer.py"
    if helper.resolve() != helper or not helper.is_file():
        raise RuntimeError("RViz display preflight is missing")
    runpy.run_path(str(helper))["check_display"]()
    package = "autoracer_rc_visualization"
    share = Path(get_package_share_directory(package))
    install = Path(get_package_prefix("autoracer_rc_bringup")).parent
    if share != install / package / "share" / package:
        raise RuntimeError("RViz viewer does not belong to this RC installation")
    for name in ("launch/viewer.launch.py", "rviz/rc_runtime.rviz"):
        origin = root / "src/platform/rc" / package / name
        if origin.resolve() != origin or (share / name).read_bytes() != origin.read_bytes():
            raise RuntimeError("RViz viewer differs from this RC product")
    if not os.access(Path(get_package_prefix("rviz2")) / "lib/rviz2/rviz2", os.X_OK):
        raise RuntimeError("RViz executable is missing")
    source = PythonLaunchDescriptionSource(str(share / "launch/viewer.launch.py"))
    viewer, = [a for a in source.get_launch_description(context).entities if isinstance(a, Node)]
    if viewer.node_executable != "rviz2":
        raise RuntimeError("Expected a single RViz process")
    marker = mission.with_name("rviz.exited")
    if marker.exists() or marker.is_symlink():
        raise RuntimeError("RViz has already exited in this session")

    def viewer_exited(event, ctx):
        # Losing the window blocks a future start. Never tear down an active
        # controller on GUI exit: the field owner must request and verify stop.
        if not ctx.is_shutdown:
            try:
                with marker.open("x") as stream:
                    stream.write(f"{event.returncode}\n")
            except OSError:
                logging.exception("RViz exited, unable to save its exit status")

    return [
        RegisterEventHandler(OnProcessExit(target_action=viewer, on_exit=viewer_exited)),
        IncludeLaunchDescription(source, launch_arguments={
            "rviz_config": str(share / "rviz/rc_runtime.rviz"),
        }.items()),
    ]


def _fixed_course_spacing(context):
    """Keep one boundary per validated sample, even for dense RC courses."""
    from autoracer_planning.fixed_course import load_course_asset
    from autoracer_planning.local_trajectory_planner import LocalPlannerConfig

    _, samples = load_course_asset(Path(LaunchConfiguration("course_path").perform(context)))
    intervals = [b.s - a.s for a, b in zip(samples, samples[1:])]
    if not intervals or not all(math.isfinite(ds) and ds > 0 for ds in intervals):
        raise ValueError("Invalid RC course sampling")
    # The 5 cm indoor course has chords shorter than its nominal arc step.
    # Bound deduplication by half the typical step, never by a single short
    # segment. An actual duplicate or collapsed edge still invalidates the route.
    threshold = min(LocalPlannerConfig.min_point_distance_m, median(intervals) * .5)
    if not all(math.hypot(b.x - a.x, b.y - a.y) >= threshold for a, b in zip(samples, samples[1:])):
        raise ValueError("Collapsed RC course edge")
    return [SetParameter(name="min_point_distance_m", value=threshold)]


def generate_launch_description():
    localization_map_path = LaunchConfiguration("localization_map_path")
    localization_mode = LaunchConfiguration("localization_mode")
    gnss_enabled = NotEqualsSubstitution(localization_mode, "ndt_only")
    gnss_fusion_enabled = EqualsSubstitution(
        localization_mode, "ndt_gnss_fusion"
    )
    course_path = LaunchConfiguration("course_path")
    max_speed_mps = LaunchConfiguration("max_speed_mps")
    departure_speed_mps = LaunchConfiguration("departure_speed_mps")
    max_accel_mps2 = LaunchConfiguration("max_accel_mps2")
    max_decel_mps2 = LaunchConfiguration("max_decel_mps2")
    command_latency_sec = LaunchConfiguration("command_latency_sec")
    stopping_margin_m = LaunchConfiguration("stopping_margin_m")
    chassis_serial_port = LaunchConfiguration("chassis_serial_port")
    imu_device = LaunchConfiguration("imu_device")
    g90_device = LaunchConfiguration("g90_device")
    g90_com2_device = LaunchConfiguration("g90_com2_device")
    g90_ntrip_config_file = LaunchConfiguration("g90_ntrip_config_file")
    g90_param_file = LaunchConfiguration("g90_param_file")
    control_param_file = LaunchConfiguration("control_param_file")
    gate_param_file = LaunchConfiguration("gate_param_file")
    vehicle_param_file = LaunchConfiguration("vehicle_param_file")
    vehicle_info_param_file = LaunchConfiguration("vehicle_info_param_file")
    avoidance_mode = LaunchConfiguration("avoidance_mode")
    perception = Node(
        package="autoracer_rc_adapter", executable="rc_indoor_perception",
        name="rc_indoor_perception", output="screen",
        condition=IfCondition(NotEqualsSubstitution(avoidance_mode, "off")),
        parameters=[{"map_path": localization_map_path, "course_path": course_path}],
        additional_env={"OPENBLAS_NUM_THREADS": "1", "OMP_NUM_THREADS": "2"},
    )

    # Site-specific device paths are bound separately. All other inputs are mandatory
    # and forwarded from these declarations to the same verifier as the operator.
    reviewed = [
        DeclareLaunchArgument("localization_map_path"),
        DeclareLaunchArgument("avoidance_mode", choices=["off", "shadow", "enabled"]),
        DeclareLaunchArgument("max_lateral_accel_mps2"),
        DeclareLaunchArgument("steering_rate_radps"),
        DeclareLaunchArgument(
            "localization_mode", choices=["ndt_only", "ndt_gnss_init", "ndt_gnss_fusion"],
        ),
        DeclareLaunchArgument("course_path"),
        DeclareLaunchArgument("max_speed_mps"),
        DeclareLaunchArgument("departure_speed_mps"),
        DeclareLaunchArgument("max_accel_mps2"),
        DeclareLaunchArgument("max_decel_mps2"),
        DeclareLaunchArgument("command_latency_sec"),
        DeclareLaunchArgument("stopping_margin_m"),
        DeclareLaunchArgument("obstacle_stop_reserve_m"),
        DeclareLaunchArgument("g90_param_file"),
        DeclareLaunchArgument("control_param_file"),
        DeclareLaunchArgument("gate_param_file"),
        DeclareLaunchArgument("vehicle_param_file"),
        DeclareLaunchArgument("vehicle_info_param_file"),
    ]
    return LaunchDescription(
        [
            DeclareLaunchArgument("reviewed_mission"),
            *reviewed,
            DeclareLaunchArgument(
                "chassis_serial_port", default_value="/dev/autoracer_rc_chassis"
            ),
            DeclareLaunchArgument(
                "imu_device",
                default_value=(
                    "/dev/serial/by-id/"
                    "usb-Silicon_Labs_CP2102N_USB_to_UART_Bridge_Controller_"
                    "0003-if00-port0"
                ),
            ),
            DeclareLaunchArgument(
                "g90_device",
                description="Stable /dev/serial/by-id identity for the G90 receiver.",
            ),
            DeclareLaunchArgument(
                "g90_com2_device",
                default_value="/dev/autoracer_g90_com2",
                description="Stable udev alias for G90 corrections.",
            ),
            DeclareLaunchArgument(
                "g90_ntrip_config_file",
                description="Private 0600 NTRIP configuration file.",
            ),
            OpaqueFunction(function=_validate_reviewed_mission,
                           kwargs={"names": tuple(arg.name for arg in reviewed)}),
            SetEnvironmentVariable(
                name="CM_LOCALIZATION_GNSS_INITIALIZER_ENABLED",
                value=gnss_enabled,
            ),
            SetEnvironmentVariable(
                name="CM_LOCALIZATION_USE_GNSS_FUSION",
                value=gnss_fusion_enabled,
            ),
            SetEnvironmentVariable(
                name="CM_LOCALIZATION_NDT_PARAM_PATH",
                value=_rc_config("ndt_scan_matcher.param.yaml"),
            ),
            SetEnvironmentVariable(
                name="CM_LOCALIZATION_CROP_BOX_PARAM_PATH",
                value=_rc_config("crop_box_filter_measurement_range.param.yaml"),
            ),
            Node(
                package="autoracer_rc_adapter",
                executable="manual_initial_pose_bridge",
                name="manual_initial_pose_bridge",
                output="screen",
                condition=IfCondition(
                    EqualsSubstitution(localization_mode, "ndt_only")
                ),
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    _launch_file("autoracer_rc_bringup", "sensing.launch.py")
                ),
                launch_arguments={
                    "launch_static_tf": "true",
                    "launch_lidar": "true",
                    "launch_imu": "true",
                    "launch_g90": gnss_enabled,
                    "launch_g90_driver": gnss_enabled,
                    "launch_g90_corrections": gnss_enabled,
                    "imu_device": imu_device,
                    "g90_device": g90_device,
                    "g90_com2_device": g90_com2_device,
                    "g90_ntrip_config_file": g90_ntrip_config_file,
                    "g90_param_file": g90_param_file,
                }.items(),
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    _launch_file("autoracer_rc_bringup", "vehicle.launch.py")
                ),
                launch_arguments={
                    "serial_port": chassis_serial_port,
                    "telemetry_only": "false",
                    "maximum_command_speed_mps": max_speed_mps,
                    "vehicle_param_file": vehicle_param_file,
                    "use_sim_time": "false",
                }.items(),
            ),
            # The Pilot-compatible localization graph publishes the raw NDT
            # observation on the EKF input topic. Wire the Core health monitor
            # to that existing RC output without changing Core or duplicating it.
            SetRemap(
                src=(
                    "/localization/pose_estimator/ndt_scan_matcher/"
                    "pose_with_covariance"
                ),
                dst="/localization/pose_estimator/pose_with_covariance",
                condition=IfCondition(
                    NotEqualsSubstitution(
                        localization_mode, "ndt_gnss_fusion"
                    )
                ),
            ),
            GroupAction([
                OpaqueFunction(function=_fixed_course_spacing),
                # Node-specific remapping changes only the original publisher.
                # Runtime and controller still consume /planning/trajectory.
                SetRemap(
                    src="local_trajectory_planner:/planning/trajectory",
                    dst="/planning/avoidance/reference",
                    condition=IfCondition(EqualsSubstitution(avoidance_mode, "enabled")),
                ),
                # Scope opt-in initialization and request arbitration to ndt_only.
                # The existing manual bridge owns the public endpoints in this mode.
                SetParameter(
                    name="initial_pose_estimation.yaw_search_range_rad",
                    value=math.radians(30.0),
                    condition=IfCondition(EqualsSubstitution(localization_mode, "ndt_only")),
                ),
                SetRemap(
                    src="/autoracer/race/start", dst="/autoracer/race/core_start",
                    condition=IfCondition(EqualsSubstitution(localization_mode, "ndt_only")),
                ),
                SetRemap(
                    src="/system/race_runtime/state", dst="/system/race_runtime/core_state",
                    condition=IfCondition(EqualsSubstitution(localization_mode, "ndt_only")),
                ),
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(
                        _launch_file("autoracer_bringup", "race.launch.py")
                    ),
                    launch_arguments={
                        "localization_map_path": localization_map_path,
                        "course_path": course_path,
                        "max_speed_mps": max_speed_mps,
                        "max_accel_mps2": max_accel_mps2,
                        "max_decel_mps2": max_decel_mps2,
                        "departure_speed_mps": departure_speed_mps,
                        "command_latency_sec": command_latency_sec,
                        "stopping_margin_m": stopping_margin_m,
                        "vehicle_info_param_file": vehicle_info_param_file,
                        "control_param_file": control_param_file,
                        "gate_param_file": gate_param_file,
                        "runtime_param_file": _rc_config(
                            "race_runtime.param.yaml"
                        ),
                        "use_sim_time": "false",
                        "system_run_mode": "online",
                    }.items(),
                ),
            ]),
            RegisterEventHandler(OnProcessExit(target_action=perception,
                on_exit=[EmitEvent(event=Shutdown(reason="Indoor perception exited; inspect the launch log"))])),
            perception,
            Node(
                package="autoracer_rc_adapter", executable="rc_obstacle_avoidance",
                name="rc_obstacle_avoidance", output="screen",
                additional_env={"OPENBLAS_NUM_THREADS": "1", "OMP_NUM_THREADS": "2"},
                condition=IfCondition(NotEqualsSubstitution(avoidance_mode, "off")),
                parameters=[vehicle_info_param_file, {
                    "avoidance_mode": avoidance_mode,
                    "perception_input": "indoor_fused",
                    "course_path": course_path,
                    "max_speed_mps": ParameterValue(max_speed_mps, value_type=float),
                    "departure_speed_mps": ParameterValue(departure_speed_mps, value_type=float),
                    "max_accel_mps2": ParameterValue(max_accel_mps2, value_type=float),
                    "max_decel_mps2": ParameterValue(max_decel_mps2, value_type=float),
                    "max_lateral_accel_mps2": ParameterValue(LaunchConfiguration("max_lateral_accel_mps2"), value_type=float),
                    "steering_rate_radps": ParameterValue(LaunchConfiguration("steering_rate_radps"), value_type=float),
                    "command_latency_sec": ParameterValue(command_latency_sec, value_type=float),
                    "obstacle_stop_reserve_m": ParameterValue(LaunchConfiguration("obstacle_stop_reserve_m"), value_type=float),
                }],
            ),
        ]
    )
