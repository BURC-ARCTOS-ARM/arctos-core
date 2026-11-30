"""Display Garrett Sylvia's ARCTOS model with manually adjustable joint states."""

from launch import LaunchDescription
from launch.substitutions import Command, FindExecutable, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    description = FindPackageShare("arctos_description")
    urdf = PathJoinSubstitution([description, "urdf", "arctos.xacro"])
    rviz_config = PathJoinSubstitution([description, "rviz", "arctos.rviz"])
    return LaunchDescription(
        [
            Node(
                package="robot_state_publisher",
                executable="robot_state_publisher",
                parameters=[
                    {
                        "robot_description": ParameterValue(
                            Command([FindExecutable(name="xacro"), " ", urdf]),
                            value_type=str,
                        )
                    }
                ],
            ),
            Node(package="joint_state_publisher_gui", executable="joint_state_publisher_gui"),
            Node(package="rviz2", executable="rviz2", arguments=["-d", rviz_config]),
        ]
    )
