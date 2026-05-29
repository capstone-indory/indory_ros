from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    package_share = FindPackageShare("indoory_xlerobot_bridge")

    return LaunchDescription(
        [
            DeclareLaunchArgument("remote_ip", default_value="127.0.0.1"),
            DeclareLaunchArgument("command_port", default_value="5555"),
            DeclareLaunchArgument("observation_port", default_value="5556"),
            DeclareLaunchArgument("foxglove_port", default_value="8765"),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution([package_share, "launch", "bridge.launch.py"])
                ),
                launch_arguments={
                    "remote_ip": LaunchConfiguration("remote_ip"),
                    "command_port": LaunchConfiguration("command_port"),
                    "observation_port": LaunchConfiguration("observation_port"),
                }.items(),
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution([package_share, "launch", "foxglove.launch.py"])
                ),
                launch_arguments={
                    "port": LaunchConfiguration("foxglove_port"),
                }.items(),
            ),
        ]
    )
