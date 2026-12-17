from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution


def _pkg_file(package, *parts):
    return PathJoinSubstitution([get_package_share_directory(package), *parts])


def generate_launch_description():
    lidar_host_ip = LaunchConfiguration("lidar_host_ip")
    lidar_sensor_ip = LaunchConfiguration("lidar_sensor_ip")
    lidar_data_port = LaunchConfiguration("lidar_data_port")
    lidar_sensor_model = LaunchConfiguration("lidar_sensor_model")
    rviz_config = LaunchConfiguration("rviz_config")

    vehicle_info = _pkg_file(
        "autoracer_hooke2_bringup", "config", "hooke2", "vehicle_info.param.yaml"
    )
    default_rviz_config = _pkg_file(
        "autoracer_hooke2_bringup", "rviz", "lidar_vehicle.rviz"
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("lidar_host_ip", default_value="192.168.1.120"),
            DeclareLaunchArgument("lidar_sensor_ip", default_value="192.168.1.130"),
            DeclareLaunchArgument("lidar_data_port", default_value="2368"),
            DeclareLaunchArgument("lidar_sensor_model", default_value="Pandar40P"),
            DeclareLaunchArgument("rviz_config", default_value=default_rviz_config),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    _pkg_file("autoracer_hooke2_bringup", "launch", "sensing.launch.py")
                ),
                launch_arguments={
                    "launch_lidar": "true",
                    "launch_fixposition": "false",
                    "lidar_host_ip": lidar_host_ip,
                    "lidar_sensor_ip": lidar_sensor_ip,
                    "lidar_data_port": lidar_data_port,
                    "sensor_model": lidar_sensor_model,
                }.items(),
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    _pkg_file("hooke2_description", "launch", "vehicle_rviz.launch.py")
                ),
                launch_arguments={
                    "vehicle_info_param_file": vehicle_info,
                    "rviz_config": rviz_config,
                }.items(),
            ),
        ]
    )
