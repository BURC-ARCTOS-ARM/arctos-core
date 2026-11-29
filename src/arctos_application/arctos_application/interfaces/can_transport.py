"""
Protocol-independent CAN communication abstractions.

Application services and device drivers should depend on
these interfaces rather than concrete CAN implementations.

This module must remain independent of ROS, physical
hardware, device-specific protocols, and execution modes.
"""

from dataclasses import dataclass
from typing import Protocol


@dataclass(frozen=True, slots=True)
class CanFrame:
    """A classical CAN data frame."""

    arbitration_id: int
    data: bytes
    is_extended_id: bool = False

    def __post_init__(self) -> None:
        maximum_id: int = 0x1FFFFFFF if self.is_extended_id else 0x7FF

        if not 0 <= self.arbitration_id <= maximum_id:
            raise ValueError("Invalid CAN arbitration ID.")

        if len(self.data) > 8:
            raise ValueError("Classical CAN frames support at most 8 data bytes.")


class CanTransport(Protocol):
    """Abstract transport for CAN data frames."""

    def send(self, frame: CanFrame) -> None:
        """Transmit a CAN frame."""
        ...

    def receive(self, timeout: float = 0.0) -> CanFrame | None:
        """Receive a frame, or return None if the timeout expires."""
        ...

    def close(self) -> None:
        """Release transport resources."""
        ...
