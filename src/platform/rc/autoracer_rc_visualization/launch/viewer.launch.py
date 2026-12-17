from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    default_config = (
        get_package_share_directory("autoracer_rc_visualization")
        + "/rviz/rc_runtime.rviz"
    )
    rviz_config = LaunchConfiguration("rviz_config")

    return LaunchDescription(
        [
            DeclareLaunchArgument("rviz_config", default_value=default_config),
            Node(
                package="rviz2",
                executable="rviz2",
                name="autoracer_rc_viewer",
                arguments=["-d", rviz_config],
                output="screen",
            ),
        ]
    )
