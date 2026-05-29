from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    remote_ip = LaunchConfiguration("remote_ip")

    return LaunchDescription(
        [
            DeclareLaunchArgument("remote_ip", default_value="127.0.0.1"),
            DeclareLaunchArgument("command_port", default_value="5555"),
            DeclareLaunchArgument("observation_port", default_value="5556"),
            Node(
                package="indoory_xlerobot_bridge",
                executable="cmd_vel_zmq_bridge",
                name="xlerobot_cmd_vel_zmq_bridge",
                output="screen",
                parameters=[
                    {
                        "remote_ip": remote_ip,
                        "command_port": ParameterValue(LaunchConfiguration("command_port"), value_type=int),
                        "observation_port": ParameterValue(
                            LaunchConfiguration("observation_port"), value_type=int
                        ),
                    }
                ],
            ),
        ]
    )
