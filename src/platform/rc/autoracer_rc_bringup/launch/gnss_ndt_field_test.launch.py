"""Stage 1: production localization with receive-only chassis telemetry."""
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution


def generate_launch_description():
    def include(package, filename, arguments):
        return IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                get_package_share_directory(package), "launch", filename])),
            launch_arguments=arguments.items())

    def config(package, *parts):
        return PathJoinSubstitution([get_package_share_directory(package), "config", *parts])

    devices = {
        "imu_device": "/dev/serial/by-id/usb-Silicon_Labs_CP2102N_USB_to_UART_Bridge_Controller_0003-if00-port0",
        "g90_device": "/dev/serial/by-id/usb-1a86_USB_Single_Serial_5AA6079369-if00",
        "g90_com2_device": "/dev/autoracer_g90_com2",
        "chassis_serial_port": "/dev/autoracer_rc_chassis",
    }
    return LaunchDescription([
        DeclareLaunchArgument("localization_map_path"),
        DeclareLaunchArgument("g90_ntrip_config_file"),
        *[DeclareLaunchArgument(name, default_value=value) for name, value in devices.items()],
        include("autoracer_rc_bringup", "sensing.launch.py", {
            "launch_static_tf": "true", "launch_lidar": "true", "launch_imu": "true",
            "launch_g90": "true", "launch_g90_driver": "true", "launch_g90_corrections": "true",
            **{name: LaunchConfiguration(name) for name in (
                "imu_device", "g90_device", "g90_com2_device", "g90_ntrip_config_file")},
            "g90_param_file": config("autoracer_rc_bringup", "rc", "g90.param.yaml"),
        }),
        include("autoracer_rc_bringup", "vehicle.launch.py", {
            "serial_port": LaunchConfiguration("chassis_serial_port"),
            "telemetry_only": "true", "publish_chassis_trace": "false", "use_sim_time": "false",
        }),
        include("autoracer_localization", "localization.launch.py", {
            "localization_map_path": LaunchConfiguration("localization_map_path"),
            "use_sim_time": "false", "system_run_mode": "online", "initial_pose": "[]",
            "input_pointcloud": "/sensing/lidar/concatenated/pointcloud",
            "gnss_initializer_enabled": "true", "use_autoware_pose_covariance_modifier": "true",
            "pose_covariance_modifier_param_path": config(
                "autoracer_localization", "pilot_compatible", "pose_covariance_modifier.param.yaml"),
            "ekf_localizer_param_path": config("autoracer_localization", "pilot_compatible", "ekf_localizer.param.yaml"),
            "ndt_scan_matcher_param_path": config("autoracer_rc_bringup", "rc", "ndt_scan_matcher.param.yaml"),
            "crop_box_filter_measurement_range_param_path": config(
                "autoracer_rc_bringup", "rc", "crop_box_filter_measurement_range.param.yaml"),
            "voxel_grid_downsample_filter_param_path": config(
                "autoracer_localization", "pilot_compatible", "ndt_scan_matcher",
                "pointcloud_preprocessor", "voxel_grid_filter.param.yaml"),
        }),
    ])
