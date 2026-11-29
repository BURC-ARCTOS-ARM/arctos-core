"""Validate motor communication without physical hardware."""

import pytest

from arctos_application.adapters.motor import MotorDriver
from arctos_application.emulators.motor import MotorEmulator
from arctos_application.emulators.virtual_can import (
    VirtualCanTransport,
)
from arctos_application.interfaces.can_transport import CanFrame


@pytest.mark.integration
def test_motor_command_and_feedback() -> None:
    driver_transport, emulator_transport = VirtualCanTransport.pair()

    driver: MotorDriver = MotorDriver(driver_transport)
    emulator: MotorEmulator = MotorEmulator(emulator_transport)

    driver.command_position(100)

    emulator.step()

    assert driver.read_position() == 100


@pytest.mark.integration
def test_motor_negative_position() -> None:
    driver_transport, emulator_transport = VirtualCanTransport.pair()

    driver: MotorDriver = MotorDriver(driver_transport)
    emulator: MotorEmulator = MotorEmulator(emulator_transport)

    driver.command_position(-100)

    emulator.step()

    assert driver.read_position() == -100


@pytest.mark.integration
def test_motor_no_feedback() -> None:
    driver_transport, _ = VirtualCanTransport.pair()

    driver: MotorDriver = MotorDriver(driver_transport)

    assert driver.read_position() is None


@pytest.mark.integration
def test_command_encoding() -> None:
    driver_transport, receiver = VirtualCanTransport.pair()

    driver: MotorDriver = MotorDriver(driver_transport)

    driver.command_position(258)

    assert receiver.receive() == CanFrame(
        arbitration_id=0x101,
        data=b"\x02\x01\x00\x00",
    )


@pytest.mark.integration
def test_emulator_protocol_response() -> None:
    sender, emulator_transport = VirtualCanTransport.pair()

    emulator: MotorEmulator = MotorEmulator(emulator_transport)

    sender.send(
        CanFrame(
            arbitration_id=0x101,
            data=b"\x02\x01\x00\x00",
        )
    )

    emulator.step()

    assert sender.receive() == CanFrame(
        arbitration_id=0x201,
        data=b"\x02\x01\x00\x00",
    )
