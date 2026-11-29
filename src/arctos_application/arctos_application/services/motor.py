"""Motor application service independent of ROS and infrastructure."""

from arctos_application.interfaces.motor import Motor


class MotorService:
    """Coordinates motor commands and feedback."""

    def __init__(self, motor: Motor) -> None:
        self._motor: Motor = motor

    def command_position(self, position: int) -> None:
        self._motor.command_position(position)

    def read_position(self) -> int | None:
        return self._motor.read_position()
