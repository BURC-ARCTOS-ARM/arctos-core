"""Compose GenericSystem, CAN-level SIL, or explicitly staged hardware."""

import re
import socket
import subprocess
import sys
import tempfile
from pathlib import Path

from ament_index_python.packages import get_package_share_path
from launch import LaunchContext, LaunchDescription
from launch.action import Action
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    ExecuteProcess,
    OpaqueFunction,
    RegisterEventHandler,
    SetEnvironmentVariable,
)
from launch.event_handlers import OnProcessExit, OnProcessIO, OnShutdown
from launch.events import Shutdown
from launch.events.process import ProcessExited, ProcessIO
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder

_BACKENDS = {"sim": ("mock", "can"), "hardware": ("socketcan",)}
_URDF_PATH: str | None = None


def _make_ros_actions(
    mode: str,
    backend: str,
    use_rviz: bool,
    scenario: str,
    repeat_scenario: bool,
    can_interface: str,
    sim_domain_id: str,
    broker_port: int | None,
) -> list[Action]:
    description = get_package_share_path("arctos_description")
    bringup = get_package_share_path("arctos_bringup")
    planning = get_package_share_path("arctos_moveit_config")
    controllers_yaml = str(bringup / "config" / "ros2_controllers.yaml")
    moveit = (
        MoveItConfigsBuilder("arctos", package_name="arctos_moveit_config")
        .robot_description(
            file_path=str(description / "urdf" / "arctos.xacro"),
            mappings={
                "use_mock_hardware": "true" if backend == "mock" else "false",
                "can_transport": "udp" if backend == "can" else "socketcan",
                "can_interface": can_interface or "unused",
                "can_broker_host": "127.0.0.1" if backend == "can" else "unused",
                "can_broker_port": str(broker_port) if broker_port is not None else "unused",
            },
        )
        .robot_description_semantic(file_path="config/arctos.srdf")
        .robot_description_kinematics(file_path="config/kinematics.yaml")
        .joint_limits(file_path="config/joint_limits.yaml")
        .trajectory_execution(file_path="config/moveit_controllers.yaml")
        .planning_pipelines(pipelines=["ompl"], default_planning_pipeline="ompl")
        .to_moveit_configs()
    )
    moveit_parameters = moveit.to_dict()
    if backend == "can" and scenario == "pick_and_place":
        trajectory_parameters = moveit_parameters.setdefault("trajectory_execution", {})
        trajectory_parameters["allowed_execution_duration_scaling"] = 3.0
        trajectory_parameters["allowed_goal_duration_margin"] = 1.5

    actions: list[Action] = [SetEnvironmentVariable("LAUNCHPAD_MODE", mode)]
    control_parameters: list[str | dict[str, object]] = [controllers_yaml]
    if backend == "can" and scenario == "pick_and_place":
        # The production hardware read performs twelve bounded MKS queries per
        # cycle. A 20 Hz simulation budget leaves headroom for MoveIt's planning
        # scene and UDP participants on containerized developer hosts.
        control_parameters.append({"update_rate": 20})
    if mode == "sim":
        actions.extend(
            [
                SetEnvironmentVariable("ROS_DOMAIN_ID", sim_domain_id),
                SetEnvironmentVariable("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST"),
                SetEnvironmentVariable("ROS_STATIC_PEERS", ""),
            ]
        )
    else:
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
                parameters=[moveit_parameters],
                output="screen",
            ),
        ]
    )

    if mode == "sim":
        spawner = Node(
            package="controller_manager",
            executable="spawner",
            arguments=[
                "joint_state_broadcaster",
                "arctos_controller",
                "--controller-manager",
                "/controller_manager",
                "--controller-manager-timeout",
                "30",
                "--param-file",
                controllers_yaml,
            ],
            output="screen",
        )
        actions.extend(
            [
                RegisterEventHandler(
                    OnProcessExit(
                        target_action=spawner,
                        on_exit=lambda event, _context: (
                            [EmitEvent(event=Shutdown(reason="Controller activation failed"))]
                            if event.returncode != 0
                            else []
                        ),
                    )
                ),
                spawner,
            ]
        )

    if use_rviz:
        rviz_config = "pick_and_place.rviz" if scenario == "pick_and_place" else "moveit.rviz"
        rviz_arguments = ["-d", str(planning / "config" / rviz_config)]
        if scenario == "pick_and_place":
            rviz_arguments.append("--fullscreen")
        actions.append(
            Node(
                package="rviz2",
                executable="rviz2",
                arguments=rviz_arguments,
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

    if scenario in {"joint_sweep", "multi_joint_sweep"}:
        scenario_node = Node(
            package="arctos_bringup",
            executable="joint_sweep",
            parameters=[
                {
                    "wait_for_rviz": use_rviz,
                    "expected_backend": backend,
                    "scenario": scenario,
                    "repeat_scenario": repeat_scenario,
                }
            ],
            output="screen",
        )
        actions.extend(
            [
                RegisterEventHandler(
                    OnProcessExit(
                        target_action=scenario_node,
                        on_exit=lambda event, _context: (
                            [EmitEvent(event=Shutdown(reason="Joint trajectory scenario failed"))]
                            if event.returncode != 0
                            else []
                        ),
                    )
                ),
                scenario_node,
            ]
        )
    elif scenario == "pick_and_place":
        scenario_node = Node(
            package="arctos_bringup",
            executable="pick_and_place",
            parameters=[{"wait_for_rviz": use_rviz}],
            output="screen",
        )
        actions.extend(
            [
                RegisterEventHandler(
                    OnProcessExit(
                        target_action=scenario_node,
                        on_exit=lambda event, _context: (
                            [EmitEvent(event=Shutdown(reason="Pick-and-place scenario failed"))]
                            if event.returncode != 0
                            else []
                        ),
                    )
                ),
                scenario_node,
            ]
        )
    elif scenario == "figure8":
        scenario_node = Node(
            package="arctos_bringup",
            executable="figure8",
            parameters=[{"wait_for_rviz": use_rviz, "repeat_scenario": repeat_scenario}],
            output="screen",
        )
        actions.extend(
            [
                RegisterEventHandler(
                    OnProcessExit(
                        target_action=scenario_node,
                        on_exit=lambda event, _context: (
                            [EmitEvent(event=Shutdown(reason="Figure 8 scenario failed"))]
                            if event.returncode != 0
                            else []
                        ),
                    )
                ),
                scenario_node,
            ]
        )
    elif scenario == "moveit_sweep":
        scenario_node = Node(
            package="arctos_bringup",
            executable="moveit_sweep",
            parameters=[{"wait_for_rviz": use_rviz}],
            output="screen",
        )
        actions.extend(
            [
                RegisterEventHandler(
                    OnProcessExit(
                        target_action=scenario_node,
                        on_exit=lambda event, _context: (
                            [EmitEvent(event=Shutdown(reason="MoveIt trajectory scenario failed"))]
                            if event.returncode != 0
                            else []
                        ),
                    )
                ),
                scenario_node,
            ]
        )
    return actions


def _validate(context: LaunchContext) -> tuple[str, str, bool, bool, str, str, str]:
    mode = LaunchConfiguration("mode").perform(context)
    backend = LaunchConfiguration("backend").perform(context) or _BACKENDS[mode][0]
    can_interface = LaunchConfiguration("can_interface").perform(context)
    emulator_config = LaunchConfiguration("emulator_config").perform(context)
    use_rviz = LaunchConfiguration("use_rviz").perform(context) == "true"
    repeat_scenario = LaunchConfiguration("repeat_scenario").perform(context) == "true"
    scenario = LaunchConfiguration("scenario").perform(context)
    sim_domain_id = LaunchConfiguration("sim_domain_id").perform(context)

    if backend not in _BACKENDS[mode]:
        raise ValueError(f"Backend {backend!r} is unavailable in {mode!r} mode")
    if mode == "sim" and can_interface:
        raise ValueError("can_interface requires hardware mode")
    if backend != "can" and emulator_config:
        raise ValueError("emulator_config requires simulation backend can")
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
        if interface_type != "280":
            raise ValueError(f"Interface {can_interface!r} is not a Linux CAN interface")
    if repeat_scenario and scenario not in {"joint_sweep", "multi_joint_sweep", "figure8"}:
        raise ValueError("repeat_scenario requires a joint sweep or figure8 scenario")
    return mode, backend, use_rviz, repeat_scenario, scenario, can_interface, sim_domain_id


def launch_setup(context: LaunchContext) -> list[Action]:
    """Validate mode/backend before starting infrastructure or ROS processes."""
    mode, backend, use_rviz, repeat_scenario, scenario, can_interface, sim_domain_id = _validate(
        context
    )
    if backend != "can":
        return _make_ros_actions(
            mode, backend, use_rviz, scenario, repeat_scenario, can_interface, sim_domain_id, None
        )

    global _URDF_PATH
    broker_port = LaunchConfiguration("can_broker_port").perform(context)
    emulator_config = LaunchConfiguration("emulator_config").perform(context)
    broker = ExecuteProcess(
        cmd=[
            sys.executable,
            "-m",
            "arctos_application.emulators.can_broker",
            "--host",
            "127.0.0.1",
            "--port",
            broker_port,
        ],
        output="screen",
        name="arctos_virtual_can_broker",
    )
    broker_buffer = ""
    emulator_buffer = ""
    broker_started = False
    stack_started = False

    shutting_down = False

    def cleanup(_event: Shutdown, _context: LaunchContext) -> list[Action]:
        nonlocal shutting_down
        shutting_down = True
        if _URDF_PATH:
            Path(_URDF_PATH).unlink(missing_ok=True)
        return []

    def unexpected_exit(event: ProcessExited, launch_context: LaunchContext) -> list[Action]:
        if shutting_down:
            return []
        return [EmitEvent(event=Shutdown(reason=f"CAN SIL process exited with {event.returncode}"))]

    def emulator_ready(event: ProcessIO) -> list[Action]:
        nonlocal emulator_buffer, stack_started
        if stack_started:
            return []
        payload = (
            event.text.decode(errors="replace") if isinstance(event.text, bytes) else event.text
        )
        emulator_buffer += payload
        lines = emulator_buffer.splitlines(keepends=True)
        emulator_buffer = ""
        for line in lines:
            if not line.endswith(("\n", "\r")):
                emulator_buffer = line
                continue
            if line.startswith("READY "):
                stack_started = True
                return _make_ros_actions(
                    "sim",
                    "can",
                    use_rviz,
                    scenario,
                    repeat_scenario,
                    "",
                    sim_domain_id,
                    int(broker_port_value[0]),
                )
        return []

    broker_port_value: list[int] = []

    def broker_ready(event: ProcessIO) -> list[Action]:
        global _URDF_PATH
        nonlocal broker_buffer, broker_started
        if broker_started:
            return []
        payload = (
            event.text.decode(errors="replace") if isinstance(event.text, bytes) else event.text
        )
        broker_buffer += payload
        lines = broker_buffer.splitlines(keepends=True)
        broker_buffer = ""
        for line in lines:
            if not line.endswith(("\n", "\r")):
                broker_buffer = line
                continue
            match = re.fullmatch(r"READY\s+127\.0\.0\.1\s+(\d+)\s*", line)
            if not match:
                continue
            broker_started = True
            port = int(match.group(1))
            broker_port_value.append(port)
            description = get_package_share_path("arctos_description")
            try:
                result = subprocess.run(
                    [
                        "xacro",
                        str(description / "urdf" / "arctos.xacro"),
                        "use_mock_hardware:=false",
                        "can_transport:=udp",
                        "can_broker_host:=127.0.0.1",
                        f"can_broker_port:={port}",
                    ],
                    check=True,
                    capture_output=True,
                    text=True,
                    timeout=15,
                )
            except (OSError, subprocess.SubprocessError) as error:
                return [
                    EmitEvent(event=Shutdown(reason=f"CAN SIL Xacro expansion failed: {error}"))
                ]
            with tempfile.NamedTemporaryFile(mode="w", suffix=".urdf", delete=False) as urdf:
                urdf.write(result.stdout)
                _URDF_PATH = urdf.name
            emulator_command = [
                sys.executable,
                "-m",
                "arctos_application.emulators.mks_bus",
                "--broker-host",
                "127.0.0.1",
                "--broker-port",
                str(port),
                "--urdf",
                _URDF_PATH,
            ]
            if emulator_config:
                emulator_command.extend(["--config", emulator_config])
            emulator = ExecuteProcess(
                cmd=emulator_command,
                output="screen",
                name="arctos_mks_emulator",
            )
            return [
                RegisterEventHandler(OnProcessIO(target_action=emulator, on_stdout=emulator_ready)),
                RegisterEventHandler(
                    OnProcessExit(target_action=emulator, on_exit=unexpected_exit)
                ),
                emulator,
            ]
        return []

    return [
        RegisterEventHandler(OnShutdown(on_shutdown=cleanup)),
        RegisterEventHandler(OnProcessExit(target_action=broker, on_exit=unexpected_exit)),
        RegisterEventHandler(OnProcessIO(target_action=broker, on_stdout=broker_ready)),
        broker,
    ]


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription(
        [
            DeclareLaunchArgument("mode", default_value="sim", choices=["sim", "hardware"]),
            DeclareLaunchArgument("backend", default_value=""),
            DeclareLaunchArgument("can_interface", default_value=""),
            DeclareLaunchArgument("can_broker_port", default_value="0"),
            DeclareLaunchArgument("emulator_config", default_value=""),
            DeclareLaunchArgument("use_rviz", default_value="false", choices=["false", "true"]),
            DeclareLaunchArgument(
                "repeat_scenario", default_value="false", choices=["false", "true"]
            ),
            DeclareLaunchArgument(
                "scenario",
                default_value="none",
                choices=[
                    "none",
                    "joint_sweep",
                    "multi_joint_sweep",
                    "moveit_sweep",
                    "pick_and_place",
                    "figure8",
                ],
            ),
            DeclareLaunchArgument("sim_domain_id", default_value="67"),
            OpaqueFunction(function=launch_setup),
        ]
    )
