#!/usr/bin/env python3

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    LaunchConfiguration,
    PathJoinSubstitution,
    PythonExpression,
)
from launch_ros.actions import SetParameter


def _launch_file(package, filename):
    return PathJoinSubstitution(
        [get_package_share_directory(package), "launch", filename]
    )


def _mode_condition(mode, expected):
    return IfCondition(PythonExpression(["'", mode, "' == '", expected, "'"]))


def generate_launch_description():
    autoracer_mode = LaunchConfiguration("autoracer_mode")
    sensor_input_mode = LaunchConfiguration("sensor_input_mode")
    localization_map_path = LaunchConfiguration("localization_map_path")
    course_path = LaunchConfiguration("course_path")
    use_sim_time = LaunchConfiguration("use_sim_time")
    system_run_mode = LaunchConfiguration("system_run_mode")
    max_speed_mps = LaunchConfiguration("max_speed_mps")
    max_accel_mps2 = LaunchConfiguration("max_accel_mps2")
    max_decel_mps2 = LaunchConfiguration("max_decel_mps2")
    lookahead_distance_m = LaunchConfiguration("lookahead_distance_m")
    gate_param_file = LaunchConfiguration("gate_param_file")
    control_param_file = LaunchConfiguration("control_param_file")
    vehicle_info_param_file = LaunchConfiguration("vehicle_info_param_file")
    sensor_extrinsics_file = LaunchConfiguration("sensor_extrinsics_file")
    runtime_param_file = LaunchConfiguration("runtime_param_file")

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "autoracer_mode",
                default_value="race",
                choices=["localization", "planning_shadow", "race"],
            ),
            DeclareLaunchArgument(
                "sensor_input_mode",
                default_value="hooke_normalized",
                choices=["hooke_normalized", "rc_canonical"],
            ),
            DeclareLaunchArgument("localization_map_path"),
            DeclareLaunchArgument("course_path"),
            DeclareLaunchArgument("use_sim_time", default_value="true"),
            DeclareLaunchArgument(
                "system_run_mode",
                default_value="logging_simulation",
                choices=["online", "logging_simulation"],
            ),
            DeclareLaunchArgument("max_speed_mps", default_value="100.0"),
            DeclareLaunchArgument("max_accel_mps2", default_value="0.8"),
            DeclareLaunchArgument("max_decel_mps2", default_value="-1.5"),
            DeclareLaunchArgument("lookahead_distance_m", default_value="40.0"),
            DeclareLaunchArgument(
                "gate_param_file",
                default_value=PathJoinSubstitution(
                    [
                        get_package_share_directory("autoracer_safety"),
                        "config",
                        "race",
                        "vehicle_cmd_gate.safe.param.yaml",
                    ]
                ),
            ),
            DeclareLaunchArgument(
                "control_param_file",
                default_value=PathJoinSubstitution(
                    [
                        get_package_share_directory("autoracer_control"),
                        "config",
                        "race_controller.param.yaml",
                    ]
                ),
            ),
            DeclareLaunchArgument("vehicle_info_param_file"),
            DeclareLaunchArgument(
                "sensor_extrinsics_file",
                default_value=PathJoinSubstitution(
                    [
                        get_package_share_directory("hooke2_description"),
                        "config",
                        "sensor_extrinsics.yaml",
                    ]
                ),
            ),
            DeclareLaunchArgument(
                "runtime_param_file",
                default_value=PathJoinSubstitution(
                    [
                        get_package_share_directory("autoracer_safety"),
                        "config",
                        "race",
                        "race_runtime.safe.param.yaml",
                    ]
                ),
            ),
            SetParameter(name="use_sim_time", value=True),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    _launch_file("autoracer_hooke2_bringup", "sensing.launch.py")
                ),
                launch_arguments={
                    "launch_static_tf": "false",
                    "launch_lidar": "false",
                    "launch_fixposition": "false",
                    "launch_fixposition_driver": "false",
                }.items(),
                condition=_mode_condition(sensor_input_mode, "hooke_normalized"),
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    _launch_file("hooke2_description", "static_tf.launch.py")
                ),
                launch_arguments={
                    "extrinsics_file": sensor_extrinsics_file,
                }.items(),
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    _launch_file("autoracer_localization", "localization.launch.py")
                ),
                launch_arguments={
                    "localization_map_path": localization_map_path,
                    "use_sim_time": use_sim_time,
                    "system_run_mode": system_run_mode,
                }.items(),
                condition=_mode_condition(autoracer_mode, "localization"),
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    _launch_file("autoracer_bringup", "planning.launch.py")
                ),
                launch_arguments={
                    "localization_map_path": localization_map_path,
                    "course_path": course_path,
                    "use_sim_time": use_sim_time,
                    "system_run_mode": system_run_mode,
                    "max_speed_mps": max_speed_mps,
                    "max_accel_mps2": max_accel_mps2,
                    "max_decel_mps2": max_decel_mps2,
                    "lookahead_distance_m": lookahead_distance_m,
                }.items(),
                condition=_mode_condition(autoracer_mode, "planning_shadow"),
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    _launch_file("autoracer_bringup", "race.launch.py")
                ),
                launch_arguments={
                    "localization_map_path": localization_map_path,
                    "course_path": course_path,
                    "use_sim_time": use_sim_time,
                    "system_run_mode": system_run_mode,
                    "max_speed_mps": max_speed_mps,
                    "max_accel_mps2": max_accel_mps2,
                    "max_decel_mps2": max_decel_mps2,
                    "lookahead_distance_m": lookahead_distance_m,
                    "vehicle_info_param_file": vehicle_info_param_file,
                    "gate_param_file": gate_param_file,
                    "control_param_file": control_param_file,
                    "runtime_param_file": runtime_param_file,
                }.items(),
                condition=_mode_condition(autoracer_mode, "race"),
            ),
        ]
    )
