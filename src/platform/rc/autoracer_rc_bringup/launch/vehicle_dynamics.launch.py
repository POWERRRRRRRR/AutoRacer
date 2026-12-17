from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression


def _launch_file(package_name, filename):
    return PythonLaunchDescriptionSource(
        PathJoinSubstitution(
            [get_package_share_directory(package_name), "launch", filename]
        )
    )


def generate_launch_description():
    chassis_serial_port = LaunchConfiguration("chassis_serial_port")
    imu_device = LaunchConfiguration("imu_device")
    g90_device = LaunchConfiguration("g90_device")
    g90_com2_device = LaunchConfiguration("g90_com2_device")
    g90_ntrip_config_file = LaunchConfiguration("g90_ntrip_config_file")
    g90_baud = LaunchConfiguration("g90_baud")
    use_sim_time = LaunchConfiguration("use_sim_time")
    mode = LaunchConfiguration("mode")
    manual = PythonExpression(["'", mode, "' == 'manual_model'"])
    dynamics = PythonExpression(["'", mode, "' == 'vehicle_dynamics'"])

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "chassis_serial_port",
                default_value="/dev/autoracer_rc_chassis",
                description="Stable RC chassis UART used in receive-only mode.",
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
                default_value=(
                    "/dev/serial/by-id/"
                    "usb-1a86_USB_Single_Serial_5AA6079369-if00"
                ),
            ),
            DeclareLaunchArgument(
                "g90_com2_device", default_value="/dev/autoracer_g90_com2"
            ),
            DeclareLaunchArgument("g90_ntrip_config_file", default_value=""),
            DeclareLaunchArgument("g90_baud", default_value="115200"),
            DeclareLaunchArgument("use_sim_time", default_value="false"),
            DeclareLaunchArgument("mode", default_value="vehicle_dynamics",
                                  choices=["vehicle_dynamics", "manual_model"]),
            IncludeLaunchDescription(
                _launch_file("autoracer_rc_bringup", "sensing.launch.py"),
                launch_arguments={
                    "launch_static_tf": "true",
                    "launch_lidar": manual,
                    "launch_imu": "true",
                    "launch_g90": "false",
                    "launch_g90_driver": dynamics,
                    "launch_g90_corrections": dynamics,
                    "imu_device": imu_device,
                    "g90_device": g90_device,
                    "g90_com2_device": g90_com2_device,
                    "g90_ntrip_config_file": g90_ntrip_config_file,
                    "g90_baud": g90_baud,
                }.items(),
            ),
            IncludeLaunchDescription(
                _launch_file("autoracer_rc_bringup", "vehicle.launch.py"),
                launch_arguments={
                    "serial_port": chassis_serial_port,
                    "telemetry_only": "true",
                    "publish_chassis_trace": manual,
                    "maximum_command_speed_mps": "0.0",
                    "use_sim_time": use_sim_time,
                }.items(),
            ),
        ]
    )
