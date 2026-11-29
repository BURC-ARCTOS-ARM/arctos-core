"""Launch the robot application with the selected execution mode."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    mode = LaunchConfiguration("mode")

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "mode",
                default_value="sim",
                choices=["sim", "hardware"],
                description="Robot execution mode",
            ),
            SetEnvironmentVariable(
                name="LAUNCHPAD_MODE",
                value=mode,
            ),
            Node(
                package="arctos_application",
                executable="heartbeat",
                output="screen",
            ),
            Node(
                package="arctos_cpp",
                executable="heartbeat_monitor",
                output="screen",
            ),
        ]
    )
