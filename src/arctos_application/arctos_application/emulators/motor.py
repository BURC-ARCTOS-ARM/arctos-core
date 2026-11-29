"""
Minimal CAN device emulator.

Demonstrates how a virtual device can communicate through
the same transport interface as a physical device.

The demonstration protocol is NOT compatible with MKS,
CANopen, or any other production motor protocol.
"""

from arctos_application.interfaces.can_transport import (
    CanFrame,
    CanTransport,
)


class MotorEmulator:
    """Minimal stateful motor emulator."""

    def __init__(self, transport: CanTransport) -> None:
        self._transport: CanTransport = transport
        self._position: int = 0

    def step(self) -> None:
        """Process one pending command and transmit feedback."""

        frame: CanFrame | None = self._transport.receive()

        if frame is None:
            return

        # Demonstration position command.
        if frame.arbitration_id != 0x101 or len(frame.data) != 4:
            return

        self._position = int.from_bytes(
            frame.data,
            byteorder="little",
            signed=True,
        )

        # Demonstration position feedback.
        self._transport.send(
            CanFrame(
                arbitration_id=0x201,
                data=self._position.to_bytes(
                    4,
                    byteorder="little",
                    signed=True,
                ),
            )
        )
