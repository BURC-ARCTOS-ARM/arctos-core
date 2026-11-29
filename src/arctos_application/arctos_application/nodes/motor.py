"""ROS integration for the motor application service."""

from rclpy.node import Node
from std_msgs.msg import Int32

from arctos_application.services.motor import MotorService


class MotorNode(Node):
    """Receives motor commands and publishes available feedback."""

    def __init__(self, service: MotorService) -> None:
        super().__init__("motor")

        self._service: MotorService = service

        self._command_subscription = self.create_subscription(
            Int32,
            "motor/command",
            self._on_command,
            10,
        )

        self._feedback_publisher = self.create_publisher(
            Int32,
            "motor/feedback",
            10,
        )

        self._feedback_timer = self.create_timer(
            0.1,
            self._publish_feedback,
        )

    def _on_command(self, message: Int32) -> None:
        self._service.command_position(message.data)

    def _publish_feedback(self) -> None:
        position: int | None = self._service.read_position()

        if position is None:
            return

        message: Int32 = Int32()
        message.data = position

        self._feedback_publisher.publish(message)
