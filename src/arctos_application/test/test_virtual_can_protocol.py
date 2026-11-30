"""Golden-vector and validation tests for the virtual CAN wire protocol."""

import pytest

from arctos_application.interfaces.can_transport import CanFrame
from arctos_application.protocols.virtual_can import decode_frame, encode_frame


@pytest.mark.parametrize(
    ("frame", "wire"),
    [
        (CanFrame(1, b"\x31\x32"), "03 00 00 00 01 02 31 32 00 00 00 00 00 00"),
        (CanFrame(0x123, b"\xab", True), "03 80 00 01 23 01 AB 00 00 00 00 00 00 00"),
        (CanFrame(0x1FFFFFFF, b"", True), "03 9F FF FF FF 00 00 00 00 00 00 00 00 00"),
        (CanFrame(0x7FF, bytes(range(8))), "03 00 00 07 FF 08 00 01 02 03 04 05 06 07"),
    ],
)
def test_encode_golden_vector(frame: CanFrame, wire: str) -> None:
    assert encode_frame(frame) == bytes.fromhex(wire)


@pytest.mark.parametrize(
    ("wire", "frame"),
    [
        ("03 00 00 00 01 02 31 32 00 00 00 00 00 00", CanFrame(1, b"\x31\x32")),
        ("03 80 00 01 23 01 AB 00 00 00 00 00 00 00", CanFrame(0x123, b"\xab", True)),
    ],
)
def test_decode_golden_vector(wire: str, frame: CanFrame) -> None:
    assert decode_frame(bytes.fromhex(wire)) == frame


@pytest.mark.parametrize("data", [b"", b"\x00", bytes(range(8))])
@pytest.mark.parametrize("extended", [False, True])
def test_round_trip(data: bytes, extended: bool) -> None:
    frame = CanFrame(0x123, data, extended)
    assert decode_frame(encode_frame(frame)) == frame


@pytest.mark.parametrize(
    "wire",
    [
        "",
        "03 00 00 00 01 00 00 00 00 00 00 00 00",
        "03 00 00 00 01 00 00 00 00 00 00 00 00 00 00",
        "01 00 00 00 01 00 00 00 00 00 00 00 00 00",
        "03 00 00 00 01 09 00 00 00 00 00 00 00 00",
        "03 20 00 00 01 00 00 00 00 00 00 00 00 00",
        "03 40 00 00 01 00 00 00 00 00 00 00 00 00",
        "03 A0 00 00 01 00 00 00 00 00 00 00 00 00",
        "03 00 00 08 00 00 00 00 00 00 00 00 00 00",
    ],
)
def test_reject_malformed_datagram(wire: str) -> None:
    with pytest.raises(ValueError):
        decode_frame(bytes.fromhex(wire))
