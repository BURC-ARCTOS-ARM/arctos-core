"""Device-side subset of Makerbase's V1.0.9 Classical CAN protocol."""

from dataclasses import dataclass
from enum import IntEnum

from arctos_application.interfaces.can_transport import CanFrame


class Code(IntEnum):
    POSITION = 0x31
    SPEED = 0x32
    ENABLE_STATE = 0x3A
    STALL_STATE = 0x3E
    ZERO = 0x92
    RUN_STATE = 0xF1
    ENABLE = 0xF3
    MOVE = 0xF5
    STOP = 0xF7


@dataclass(frozen=True)
class Command:
    code: Code
    enable: bool = False
    speed: int = 0
    acceleration: int = 0
    target: int = 0


def _checksum(can_id: int, data: bytes) -> int:
    return (can_id + sum(data)) & 0xFF


def decode_request(frame: CanFrame) -> Command | None:
    data = frame.data
    if (
        frame.is_extended_id
        or not 1 <= frame.arbitration_id <= 0x7FF
        or len(data) < 2
        or data[-1] != _checksum(frame.arbitration_id, data[:-1])
    ):
        return None
    try:
        code = Code(data[0])
    except ValueError:
        return None
    if code is Code.ENABLE:
        return Command(code, enable=bool(data[1])) if len(data) == 3 and data[1] in (0, 1) else None
    if code is Code.MOVE:
        if len(data) != 8:
            return None
        speed = int.from_bytes(data[1:3], "big")
        target = int.from_bytes(data[4:7], "big", signed=True)
        if speed > 3000 or target == -(1 << 23) or (speed == 0 and target != 0):
            return None
        return Command(code, speed=speed, acceleration=data[3], target=target)
    return Command(code) if len(data) == 2 else None


def encode_response(can_id: int, code: Code, value: int) -> CanFrame:
    width = 6 if code is Code.POSITION else 2 if code is Code.SPEED else 1
    data = bytes((code,)) + value.to_bytes(width, "big", signed=width > 1)
    return CanFrame(can_id, data + bytes((_checksum(can_id, data),)))
