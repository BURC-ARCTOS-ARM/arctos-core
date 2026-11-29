from rclpy.node import Node
from rclpy.publisher import Publisher
from rclpy.timer import Timer
from std_msgs.msg import UInt64

from arctos_application.services.heartbeat import HeartbeatService


class HeartbeatNode(Node):
    """Expose heartbeat behaviour through ROS 2."""

    def __init__(
        self,
        service: HeartbeatService,
        period: float = 1.0,
    ) -> None:
        super().__init__("heartbeat")

        self._service: HeartbeatService = service

        self._publisher: Publisher[UInt64] = self.create_publisher(
            UInt64,
            "heartbeat",
            10,
        )

        self._timer: Timer = self.create_timer(
            period,
            self._heartbeat,
        )

    def _heartbeat(self) -> None:
        count: int = self._service.tick()

        message: UInt64 = UInt64()
        message.data = count

        self._publisher.publish(message)

        self.get_logger().info(f"Heartbeat {count}")
