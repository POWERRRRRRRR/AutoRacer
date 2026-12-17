from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    vehicle_model = PathJoinSubstitution(
        [FindPackageShare("hooke2_description"), "urdf", "vehicle.xacro"]
    )
    default_rviz_config = PathJoinSubstitution(
        [FindPackageShare("hooke2_description"), "rviz", "vehicle.rviz"]
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("vehicle_info_param_file"),
            DeclareLaunchArgument("rviz_config", default_value=default_rviz_config),
            Node(
                package="robot_state_publisher",
                executable="robot_state_publisher",
                parameters=[
                    {
                        "robot_description": Command(
                            [
                                FindExecutable(name="xacro"), ' "', vehicle_model,
                                '" vehicle_info_param_file:="',
                                LaunchConfiguration("vehicle_info_param_file"), '"',
                            ]
                        ),
                    }
                ],
                output="screen",
            ),
            Node(
                package="rviz2",
                executable="rviz2",
                arguments=["-d", LaunchConfiguration("rviz_config")],
                output="screen",
            ),
        ]
    )
