"""Independent vectors and deterministic motion tests for the device emulator."""

import pytest

from arctos_application.emulators.mks_motor import MksMotor, MotorConfig, MotorState
from arctos_application.interfaces.can_transport import CanFrame
from arctos_application.protocols.mks_device import Code, Command, decode_request, encode_response


@pytest.mark.parametrize(
    ("payload", "expected"),
    [
        ("31 32", Command(Code.POSITION)),
        ("32 33", Command(Code.SPEED)),
        ("3a 3b", Command(Code.ENABLE_STATE)),
        ("3e 3f", Command(Code.STALL_STATE)),
        ("92 93", Command(Code.ZERO)),
        ("f1 f2", Command(Code.RUN_STATE)),
        ("f3 00 f4", Command(Code.ENABLE)),
        ("f3 01 f5", Command(Code.ENABLE, enable=True)),
        ("f7 f8", Command(Code.STOP)),
        ("f5 02 58 02 00 40 00 92", Command(Code.MOVE, speed=600, acceleration=2, target=16384)),
        ("f5 02 58 02 ff c0 00 11", Command(Code.MOVE, speed=600, acceleration=2, target=-16384)),
        ("f5 00 00 04 00 00 00 fa", Command(Code.MOVE, acceleration=4)),
    ],
)
def test_manual_vectors(payload: str, expected: Command) -> None:
    assert decode_request(CanFrame(1, bytes.fromhex(payload))) == expected


@pytest.mark.parametrize(
    "frame",
    [
        CanFrame(1, bytes.fromhex("31 31")),
        CanFrame(1, bytes.fromhex("31 00 32")),
        CanFrame(2, bytes.fromhex("31 32")),
        CanFrame(0, bytes.fromhex("31 31")),
        CanFrame(1, bytes.fromhex("31 32"), True),
        CanFrame(1, bytes.fromhex("f3 02 f6")),
        CanFrame(1, bytes.fromhex("f7 01 f9")),
        CanFrame(1, bytes.fromhex("80 00 81")),
        CanFrame(1, bytes.fromhex("f5 0b b9 00 00 00 00 ba")),
        CanFrame(1, bytes.fromhex("f5 00 01 00 80 00 00 77")),
        CanFrame(1, bytes.fromhex("f5 00 00 00 00 00 01 f7")),
    ],
)
def test_reject_invalid_or_unsupported(frame: CanFrame) -> None:
    assert decode_request(frame) is None


@pytest.mark.parametrize(
    ("can_id", "code", "value", "payload"),
    [
        (1, Code.POSITION, -16, "31 ff ff ff ff ff f0 1d"),
        (1, Code.SPEED, -120, "32 ff 88 ba"),
        (0x7FF, Code.SPEED, 120, "32 00 78 a9"),
        (1, Code.MOVE, 2, "f5 02 f8"),
        (1, Code.ENABLE, 0, "f3 00 f4"),
    ],
)
def test_signed_response_vectors(can_id: int, code: Code, value: int, payload: str) -> None:
    assert encode_response(can_id, code, value) == CanFrame(can_id, bytes.fromhex(payload))


def test_boot_enable_and_disable_gate_motion_at_nonzero_position() -> None:
    motor = MksMotor(1, MotorConfig(initial_counts=400, startup_delay=0.5))
    enable = Command(Code.ENABLE, enable=True)
    move = Command(Code.MOVE, speed=60, target=2000)
    assert motor.state is MotorState.BOOTING
    assert motor.handle(enable) is None
    assert motor.handle(move) is None
    motor.advance(0.5)
    assert motor.state is MotorState.DISABLED
    assert motor.handle(move) == CanFrame(1, bytes.fromhex("f5 00 f6"))
    motor.advance(1)
    assert motor.shaft.position == 400
    assert motor.handle(enable) == CanFrame(1, bytes.fromhex("f3 01 f5"))
    assert motor.handle(move) == CanFrame(1, bytes.fromhex("f5 01 f7"))
    motor.advance(0.02)
    assert 400 < motor.shaft.position < 2000
    motor.handle(Command(Code.ENABLE))
    stopped = motor.shaft.position
    motor.advance(1)
    assert motor.shaft.position == stopped
    assert motor.shaft.rpm == 0


def test_acceleration_braking_retarget_and_encoder_zero() -> None:
    motor = MksMotor(1)
    motor.handle(Command(Code.ENABLE, enable=True))
    motor.handle(Command(Code.MOVE, speed=60, acceleration=236, target=16384))
    motor.advance(0.03)
    assert motor.shaft.rpm == pytest.approx(30)
    assert motor.shaft.position == pytest.approx(122.88)
    assert motor.handle(Command(Code.RUN_STATE)) == CanFrame(1, bytes.fromhex("f1 02 f4"))
    motor.handle(Command(Code.MOVE, speed=20, acceleration=236, target=-3000))
    complete = None
    for _ in range(300):
        complete = motor.advance(0.005)
        assert motor.shaft.position >= -3000
        if complete:
            break
    assert complete == CanFrame(1, bytes.fromhex("f5 02 f8"))
    assert motor.shaft.position == -3000
    assert motor.shaft.rpm == 0
    assert motor.handle(Command(Code.ZERO)) == CanFrame(1, bytes.fromhex("92 01 94"))
    assert motor.shaft.position == -3000
    assert motor.handle(Command(Code.POSITION)) == CanFrame(
        1, bytes.fromhex("31 00 00 00 00 00 00 32")
    )


def test_stall_rejected_enable_and_suppressed_responses() -> None:
    enable = Command(Code.ENABLE, enable=True)
    move = Command(Code.MOVE, speed=60, target=1000)
    stalled = MksMotor(1, MotorConfig(stall_on_move=True, initial_counts=50))
    stalled.handle(enable)
    assert stalled.handle(move) == CanFrame(1, bytes.fromhex("f5 00 f6"))
    stalled.advance(1)
    assert stalled.state is MotorState.STALLED
    assert stalled.shaft.position == 50
    assert stalled.handle(Command(Code.STALL_STATE)) == CanFrame(1, bytes.fromhex("3e 01 40"))
    assert stalled.handle(Command(Code.SPEED)) == CanFrame(1, bytes.fromhex("32 00 00 33"))

    inhibited = MksMotor(1, MotorConfig(reject_enable=True))
    assert inhibited.handle(enable) == CanFrame(1, bytes.fromhex("f3 00 f4"))
    assert inhibited.state is MotorState.DISABLED
    silent = MksMotor(1, MotorConfig(silent=True))
    assert silent.handle(enable) is None
    assert silent.handle(Command(Code.POSITION)) is None
    assert silent.state is MotorState.DISABLED


def test_lost_enable_ack_preserves_enabled_state_and_selective_motion_response_faults() -> None:
    motor = MksMotor(
        2,
        MotorConfig(
            suppress_enable_ack=True,
            drop_position_responses_after_move=1,
            silence_after_move_delay=0.05,
        ),
    )
    assert motor.handle(Command(Code.ENABLE, enable=True)) is None
    assert motor.state is MotorState.STATIONARY
    assert motor.handle(Command(Code.ENABLE_STATE)) == CanFrame(2, bytes.fromhex("3a 01 3d"))
    assert motor.handle(Command(Code.MOVE, speed=60, target=1000)) == CanFrame(
        2, bytes.fromhex("f5 01 f8")
    )
    assert motor.handle(Command(Code.POSITION)) is None
    motor.advance(0.01)
    assert motor.handle(Command(Code.POSITION)) is not None
    motor.advance(0.04)
    assert motor.handle(Command(Code.POSITION)) is None
    # Device silence leaves it mechanically moving; silence is a communication fault.
    assert motor.state is MotorState.MOVING


def test_ramped_stop_emergency_stop_and_reply_configuration() -> None:
    motor = MksMotor(1, MotorConfig(completion_replies=False))
    motor.handle(Command(Code.ENABLE, enable=True))
    motor.handle(Command(Code.MOVE, speed=120, target=16000))
    motor.advance(0.1)
    assert motor.shaft.rpm == 120
    motor.handle(Command(Code.MOVE, acceleration=236))
    motor.advance(0.03)
    assert motor.shaft.rpm == pytest.approx(90)
    assert motor.handle(Command(Code.STOP)) == CanFrame(1, bytes.fromhex("f7 01 f9"))
    assert motor.shaft.rpm == 0
    motor.handle(Command(Code.MOVE, speed=60, target=2000))
    assert motor.advance(1) is None
    assert motor.shaft.position == 2000
