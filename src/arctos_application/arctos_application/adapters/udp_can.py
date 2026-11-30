"""Portable UDP transport for virtual CAN communication."""

import socket
import struct

from arctos_application.interfaces.can_transport import CanFrame

_CAN_FRAME: struct.Struct = struct.Struct(">IB8s")

_CAN_EFF_FLAG: int = 0x80000000
_CAN_SFF_MASK: int = 0x7FF
_CAN_EFF_MASK: int = 0x1FFFFFFF


class UdpCanTransport:
    """Transmit classical CAN frames over UDP."""

    def __init__(
        self,
        local_address: tuple[str, int],
        remote_address: tuple[str, int],
    ) -> None:
        self._socket: socket.socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

        self._socket.bind(local_address)

    def send(self, frame: CanFrame) -> None: ...

    def receive(self, timeout: float = 0.0) -> CanFrame | None: ...

    def close(self) -> None: ...
