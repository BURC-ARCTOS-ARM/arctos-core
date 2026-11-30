"""Portable virtual CAN wire protocol shared by broker and clients."""

import struct
from enum import IntEnum

from arctos_application.interfaces.can_transport import CanFrame


class MessageType(IntEnum):
    """Virtual bus datagram types."""

    REGISTER = 0x01
    UNREGISTER = 0x02
    FRAME = 0x03
    REGISTER_ACK = 0x04


_FRAME_STRUCT = struct.Struct(">BIB8s")
_CAN_EFF_FLAG = 0x80000000
_CAN_RESERVED_FLAGS = 0x60000000
_CAN_EFF_MASK = 0x1FFFFFFF


def encode_frame(frame: CanFrame) -> bytes:
    """Serialize a classical CAN data frame into a 14-byte datagram."""
    identifier = frame.arbitration_id
    if frame.is_extended_id:
        identifier |= _CAN_EFF_FLAG
    return _FRAME_STRUCT.pack(MessageType.FRAME, identifier, len(frame.data), frame.data)


def decode_frame(datagram: bytes) -> CanFrame:
    """Decode a frame datagram, rejecting malformed or unsupported frames."""
    if len(datagram) != _FRAME_STRUCT.size:
        raise ValueError("Invalid virtual CAN frame datagram length.")

    message_type, identifier, dlc, data = _FRAME_STRUCT.unpack(datagram)
    if message_type != MessageType.FRAME:
        raise ValueError("Expected a virtual CAN FRAME message.")
    if dlc > 8:
        raise ValueError("Invalid classical CAN payload length.")
    if identifier & _CAN_RESERVED_FLAGS:
        raise ValueError("Unsupported CAN identifier flags.")

    # Preserve all identifier bits so CanFrame can reject invalid standard IDs.
    return CanFrame(
        arbitration_id=identifier & _CAN_EFF_MASK,
        data=data[:dlc],
        is_extended_id=bool(identifier & _CAN_EFF_FLAG),
    )
