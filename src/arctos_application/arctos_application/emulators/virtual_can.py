"""
In-memory virtual CAN transport.

Provides connected CAN endpoints without requiring physical
hardware, SocketCAN interfaces, or kernel-level CAN support.

The transport is independent of the devices communicating
through it.
"""

from queue import Empty, Queue
from typing import Self

from arctos_application.interfaces.can_transport import CanFrame


class VirtualCanTransport:
    """One endpoint of a bidirectional virtual CAN connection."""

    def __init__(
        self,
        incoming: Queue[CanFrame],
        outgoing: Queue[CanFrame],
    ) -> None:
        self._incoming: Queue[CanFrame] = incoming
        self._outgoing: Queue[CanFrame] = outgoing
        self._closed: bool = False

    @classmethod
    def pair(cls) -> tuple[Self, Self]:
        """Construct two mutually connected transport endpoints."""

        queue_a: Queue[CanFrame] = Queue()
        queue_b: Queue[CanFrame] = Queue()

        return (
            cls(incoming=queue_a, outgoing=queue_b),
            cls(incoming=queue_b, outgoing=queue_a),
        )

    def send(self, frame: CanFrame) -> None:
        """Transmit a frame to the connected endpoint."""

        self._ensure_open()
        self._outgoing.put_nowait(frame)

    def receive(self, timeout: float = 0.0) -> CanFrame | None:
        """Receive a frame, or return None on timeout."""

        self._ensure_open()

        try:
            return self._incoming.get(timeout=timeout)
        except Empty:
            return None

    def close(self) -> None:
        """Close this transport endpoint."""

        self._closed = True

    def _ensure_open(self) -> None:
        """Reject operations on a closed endpoint."""

        if self._closed:
            raise OSError("Virtual CAN transport is closed.")
