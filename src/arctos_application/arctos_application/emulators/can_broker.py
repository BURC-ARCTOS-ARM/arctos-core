"""Userspace virtual CAN bus broker."""


class VirtualCanBroker:
    """Distribute CAN frames among registered participants."""

    def __init__(self, address: tuple[str, int]) -> None:
        self._address = address

    @property
    def address(self) -> tuple[str, int]:
        return self._address

    def step(self, timeout: float = 0.0) -> None: ...

    def close(self) -> None: ...
