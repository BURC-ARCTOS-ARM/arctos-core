"""
Linux SocketCAN transport adapter.

Provides access to physical CAN interfaces and kernel-level
virtual CAN interfaces through a common transport contract.

CAN interface configuration is an infrastructure responsibility
and must be performed before constructing this adapter.
"""

import socket
import struct

from arctos_application.interfaces.can_transport import CanFrame

# Linux classical CAN frame representation:
#   uint32_t can_id
#   uint8_t  len
#   3 bytes  padding/reserved
#   uint8_t  data[8]
_CAN_FRAME: struct.Struct = struct.Struct("=IB3x8s")

_CAN_EFF_FLAG: int = 0x80000000
_CAN_RTR_FLAG: int = 0x40000000
_CAN_ERR_FLAG: int = 0x20000000

_CAN_SFF_MASK: int = 0x7FF
_CAN_EFF_MASK: int = 0x1FFFFFFF


class SocketCanTransport:
    """Transport classical CAN frames through Linux SocketCAN."""

    def __init__(self, interface: str) -> None:
        self._socket: socket.socket = socket.socket(
            socket.AF_CAN,
            socket.SOCK_RAW,
            socket.CAN_RAW,
        )

        try:
            self._socket.bind((interface,))
        except BaseException:
            self._socket.close()
            raise

    def send(self, frame: CanFrame) -> None:
        """Encode and transmit a classical CAN data frame."""

        can_id: int = frame.arbitration_id

        if frame.is_extended_id:
            can_id |= _CAN_EFF_FLAG

        payload: bytes = _CAN_FRAME.pack(
            can_id,
            len(frame.data),
            frame.data.ljust(8, b"\x00"),
        )

        bytes_sent: int = self._socket.send(payload)

        if bytes_sent != _CAN_FRAME.size:
            raise OSError("Incomplete CAN frame transmission.")

    def receive(self, timeout: float = 0.0) -> CanFrame | None:
        """Receive a classical CAN data frame within the timeout."""

        self._socket.settimeout(timeout)

        try:
            payload: bytes = self._socket.recv(_CAN_FRAME.size)
        except TimeoutError, BlockingIOError:
            return None

        can_id, length, data = _CAN_FRAME.unpack(payload)

        if can_id & (_CAN_RTR_FLAG | _CAN_ERR_FLAG):
            raise ValueError("Unsupported CAN frame type.")

        is_extended_id: bool = bool(can_id & _CAN_EFF_FLAG)

        mask: int = _CAN_EFF_MASK if is_extended_id else _CAN_SFF_MASK

        return CanFrame(
            arbitration_id=can_id & mask,
            data=data[:length],
            is_extended_id=is_extended_id,
        )

    def close(self) -> None:
        """Release the underlying SocketCAN socket."""

        self._socket.close()
