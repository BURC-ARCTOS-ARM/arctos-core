"""Unit tests for virtual CAN communication."""

import pytest

from arctos_application.emulators.virtual_can import VirtualCanTransport
from arctos_application.interfaces.can_transport import CanFrame


def test_frame_transmission() -> None:
    sender, receiver = VirtualCanTransport.pair()

    frame: CanFrame = CanFrame(
        arbitration_id=0x101,
        data=b"\x01\x02\x03",
    )

    sender.send(frame)

    assert receiver.receive() == frame


def test_bidirectional_communication() -> None:
    driver, device = VirtualCanTransport.pair()

    command: CanFrame = CanFrame(
        arbitration_id=0x101,
        data=b"\x01",
    )

    response: CanFrame = CanFrame(
        arbitration_id=0x201,
        data=b"\x02",
    )

    driver.send(command)
    assert device.receive() == command

    device.send(response)
    assert driver.receive() == response


def test_empty_receive() -> None:
    endpoint, _ = VirtualCanTransport.pair()

    assert endpoint.receive() is None


def test_preserves_frame_order() -> None:
    sender, receiver = VirtualCanTransport.pair()

    first: CanFrame = CanFrame(0x101, b"\x01")
    second: CanFrame = CanFrame(0x101, b"\x02")

    sender.send(first)
    sender.send(second)

    assert receiver.receive() == first
    assert receiver.receive() == second


def test_no_self_reception() -> None:
    sender, receiver = VirtualCanTransport.pair()

    frame: CanFrame = CanFrame(0x101, b"\x01")

    sender.send(frame)

    assert sender.receive() is None
    assert receiver.receive() == frame


def test_closed_transport_rejects_transmission() -> None:
    endpoint, _ = VirtualCanTransport.pair()

    endpoint.close()

    with pytest.raises(OSError):
        endpoint.send(CanFrame(0x101, b"\x01"))


def test_closed_transport_rejects_reception() -> None:
    endpoint, _ = VirtualCanTransport.pair()

    endpoint.close()

    with pytest.raises(OSError):
        endpoint.receive()
