"""Compose the ARCTOS stack using Garrett Sylvia's ROS 2 and MoveIt bringup."""

import socket
from pathlib import Path

from ament_index_python.packages import get_package_share_path
from launch import LaunchContext, LaunchDescription
from launch.action import Action
from launch.actions import DeclareLaunchArgument, OpaqueFunction, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder

_BACKENDS = {"sim": ("generic_system",), "hardware": ("socketcan",)}


def launch_setup(context: LaunchContext) -> list[Action]:
    """Validate the selected backend before constructing any ROS nodes."""
    mode = LaunchConfiguration("mode").perform(context)
    backend = LaunchConfiguration("backend").perform(context) or _BACKENDS[mode][0]
    can_interface = LaunchConfiguration("can_interface").perform(context)
    use_rviz = LaunchConfiguration("use_rviz").perform(context) == "true"
    scenario = LaunchConfiguration("scenario").perform(context)

    if backend not in _BACKENDS[mode]:
        raise ValueError(f"Backend {backend!r} is unavailable in {mode!r} mode")
    if mode == "sim" and can_interface:
        raise ValueError("can_interface requires hardware mode")
    if mode == "hardware":
        if scenario != "none":
            raise ValueError("Scenarios require simulation mode")
        if not can_interface:
            raise ValueError("Hardware mode requires an explicit can_interface")
        try:
            socket.if_nametoindex(can_interface)
            interface_type = (Path("/sys/class/net") / can_interface / "type").read_text().strip()
        except OSError as exc:
            raise ValueError(f"CAN interface {can_interface!r} is unavailable") from exc
        if interface_type != "280":  # Linux ARPHRD_CAN
            raise ValueError(f"Interface {can_interface!r} is not a Linux CAN interface")

    description = get_package_share_path("arctos_description")
    bringup = get_package_share_path("arctos_bringup")
    planning = get_package_share_path("arctos_moveit_config")
    controllers_yaml = str(bringup / "config" / "ros2_controllers.yaml")

    moveit = (
        MoveItConfigsBuilder("arctos", package_name="arctos_moveit_config")
        .robot_description(
            file_path=str(description / "urdf" / "arctos.xacro"),
            mappings={
                "use_mock_hardware": "true" if backend == "generic_system" else "false",
                "can_interface": can_interface or "unused",
            },
        )
        .robot_description_semantic(file_path="config/arctos.srdf")
        .robot_description_kinematics(file_path="config/kinematics.yaml")
        .joint_limits(file_path="config/joint_limits.yaml")
        .trajectory_execution(file_path="config/moveit_controllers.yaml")
        .planning_pipelines(pipelines=["ompl"], default_planning_pipeline="ompl")
        .to_moveit_configs()
    )

    actions: list[Action] = [SetEnvironmentVariable("LAUNCHPAD_MODE", mode)]
    control_parameters: list[str | dict[str, list[str]]] = [controllers_yaml]
    if mode == "sim":
        actions.extend(
            [
                SetEnvironmentVariable("ROS_DOMAIN_ID", LaunchConfiguration("sim_domain_id")),
                SetEnvironmentVariable("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST"),
                SetEnvironmentVariable("ROS_STATIC_PEERS", ""),
            ]
        )
    else:
        # The system starts unconfigured. A separate commissioning procedure owns activation.
        control_parameters.append(
            {"hardware_components_initial_state.unconfigured": ["arctos_interface"]}
        )

    actions.extend(
        [
            Node(
                package="robot_state_publisher",
                executable="robot_state_publisher",
                parameters=[moveit.robot_description],
                output="screen",
            ),
            Node(
                package="controller_manager",
                executable="ros2_control_node",
                parameters=control_parameters,
                remappings=[("robot_description", "/robot_description")],
                output="screen",
            ),
            Node(
                package="moveit_ros_move_group",
                executable="move_group",
                parameters=[moveit.to_dict()],
                output="screen",
            ),
        ]
    )

    if mode == "sim":
        actions.append(
            Node(
                package="controller_manager",
                executable="spawner",
                arguments=[
                    "joint_state_broadcaster",
                    "arctos_controller",
                    "--controller-manager",
                    "/controller_manager",
                    "--controller-manager-timeout",
                    "20",
                    "--param-file",
                    controllers_yaml,
                ],
                output="screen",
            )
        )

    if use_rviz:
        actions.append(
            Node(
                package="rviz2",
                executable="rviz2",
                arguments=["-d", str(planning / "config" / "moveit.rviz")],
                parameters=[
                    moveit.robot_description,
                    moveit.robot_description_semantic,
                    moveit.robot_description_kinematics,
                    moveit.planning_pipelines,
                    moveit.joint_limits,
                ],
                output="screen",
            )
        )
    if scenario == "joint_sweep":
        actions.append(
            Node(
                package="arctos_bringup",
                executable="joint_sweep",
                parameters=[{"wait_for_rviz": use_rviz}],
                output="screen",
            )
        )
    return actions


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription(
        [
            DeclareLaunchArgument("mode", default_value="sim", choices=["sim", "hardware"]),
            DeclareLaunchArgument("backend", default_value=""),
            DeclareLaunchArgument("can_interface", default_value=""),
            DeclareLaunchArgument("use_rviz", default_value="false", choices=["false", "true"]),
            DeclareLaunchArgument(
                "scenario", default_value="none", choices=["none", "joint_sweep"]
            ),
            DeclareLaunchArgument("sim_domain_id", default_value="67"),
            OpaqueFunction(function=launch_setup),
        ]
    )
