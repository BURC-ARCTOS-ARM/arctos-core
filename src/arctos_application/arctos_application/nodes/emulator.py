"""ROS scheduling adapter for the device emulator."""

from collections.abc import Callable

from rclpy.node import Node


class EmulatorNode(Node):
    """Periodically advances an injected emulator."""

    def __init__(
        self,
        step: Callable[[], None],
        period: float = 0.01,
    ) -> None:
        super().__init__("emulator")

        self._step_timer = self.create_timer(
            period,
            step,
        )
