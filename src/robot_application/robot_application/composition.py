"""
Application composition root.

Constructs application dependencies and selects external
infrastructure implementations according to execution mode.

Execution-mode decisions belong here, not in application
services or ROS nodes.
"""

from collections.abc import Callable

from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node

from robot_application.adapters.motor import MotorDriver
from robot_application.application import Application
from robot_application.emulators.motor import MotorEmulator
from robot_application.emulators.virtual_can import VirtualCanTransport
from robot_application.execution_mode import ExecutionMode
from robot_application.interfaces.can_transport import CanTransport
from robot_application.nodes.emulator import EmulatorNode
from robot_application.nodes.heartbeat import HeartbeatNode
from robot_application.nodes.motor import MotorNode
from robot_application.services.heartbeat import HeartbeatService
from robot_application.services.motor import MotorService


def compose(mode: ExecutionMode) -> Application:
    """Construct the application for the selected execution mode."""

    nodes: list[Node] = []
    cleanup_callbacks: list[Callable[[], None]] = []

    transport: CanTransport

    match mode:
        case ExecutionMode.SIM:
            driver_transport, emulator_transport = VirtualCanTransport.pair()

            transport = driver_transport

            emulator: MotorEmulator = MotorEmulator(emulator_transport)

            nodes.append(EmulatorNode(step=emulator.step))

            cleanup_callbacks.extend(
                [
                    driver_transport.close,
                    emulator_transport.close,
                ]
            )

        case ExecutionMode.HARDWARE:
            # Downstream projects must configure their actual
            # hardware transport and device-specific protocol.
            #
            # Example:
            #
            # transport = SocketCanTransport(interface="can0")
            # cleanup_callbacks.append(transport.close)
            #
            # Do not transmit the demonstration protocol to
            # physical motor controllers.
            raise NotImplementedError("Physical hardware is not configured for this project.")

    motor: MotorDriver = MotorDriver(transport)
    motor_service: MotorService = MotorService(motor)

    heartbeat_service: HeartbeatService = HeartbeatService()

    nodes.extend(
        [
            HeartbeatNode(heartbeat_service, period=1.0),
            MotorNode(motor_service),
        ]
    )

    executor: SingleThreadedExecutor = SingleThreadedExecutor()

    print(f"[INFO] Execution mode: {mode.value}", flush=True)

    return Application(
        nodes=nodes,
        executor=executor,
        cleanup_callbacks=cleanup_callbacks,
    )
