"""Abstract motor interface consumed by application services."""

from typing import Protocol


class Motor(Protocol):
    """Interface for a position-controlled motor."""

    def command_position(self, position: int) -> None:
        """Command a target position."""
        ...

    def read_position(self) -> int | None:
        """Read available position feedback."""
        ...
