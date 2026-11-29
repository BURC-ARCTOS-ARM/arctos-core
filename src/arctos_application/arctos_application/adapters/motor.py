"""
Example motor driver.

Encapsulates device-specific command encoding and feedback
decoding independently of the underlying CAN transport.
"""

from arctos_application.interfaces.can_transport import (
    CanFrame,
    CanTransport,
)


class MotorDriver:
    """Driver implementing the demonstration motor protocol."""

    def __init__(self, transport: CanTransport) -> None:
        self._transport: CanTransport = transport

    def command_position(self, position: int) -> None:
        """Transmit a position command."""

        self._transport.send(
            CanFrame(
                arbitration_id=0x101,
                data=position.to_bytes(
                    4,
                    byteorder="little",
                    signed=True,
                ),
            )
        )

    def read_position(self) -> int | None:
        """Read available position feedback."""

        frame: CanFrame | None = self._transport.receive()

        if frame is None:
            return None

        if frame.arbitration_id != 0x201 or len(frame.data) != 4:
            return None

        return int.from_bytes(
            frame.data,
            byteorder="little",
            signed=True,
        )
