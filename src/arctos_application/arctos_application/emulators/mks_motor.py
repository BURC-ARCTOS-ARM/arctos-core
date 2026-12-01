"""Commissioned MKS motor state machine, independent of a bus or clock."""

import math
from dataclasses import dataclass
from enum import Enum, auto

from arctos_application.emulators.mks_motion import MotorMotion
from arctos_application.interfaces.can_transport import CanFrame
from arctos_application.protocols.mks_device import Code, Command, encode_response


class MotorState(Enum):
    BOOTING = auto()
    DISABLED = auto()
    STATIONARY = auto()
    MOVING = auto()
    STALLED = auto()


@dataclass(frozen=True)
class MotorConfig:
    """Commissioning assumptions and deterministic fault inputs."""

    initial_counts: int = 0
    startup_delay: float = 0.0
    stall_on_move: bool = False
    reject_enable: bool = False
    silent: bool = False
    suppress_enable_ack: bool = False
    suppress_position: bool = False
    drop_position_responses_after_move: int = 0
    silence_after_move_delay: float | None = None
    command_replies: bool = True
    completion_replies: bool = True

    def __post_init__(self) -> None:
        if type(self.initial_counts) is not int or not -0x7FFFFF <= self.initial_counts <= 0x7FFFFF:
            raise ValueError("initial_counts must be an integer within the F5 coordinate range")
        if (
            isinstance(self.startup_delay, bool)
            or not isinstance(self.startup_delay, (int, float))
            or not math.isfinite(self.startup_delay)
            or self.startup_delay < 0
            or self.startup_delay > 30
        ):
            raise ValueError("startup_delay must be finite and between 0 and 30 seconds")
        flags = (
            self.stall_on_move,
            self.reject_enable,
            self.silent,
            self.suppress_enable_ack,
            self.suppress_position,
            self.command_replies,
            self.completion_replies,
        )
        if any(type(flag) is not bool for flag in flags):
            raise ValueError("Motor fault and reply flags must be booleans")
        if (
            type(self.drop_position_responses_after_move) is not int
            or not 0 <= self.drop_position_responses_after_move <= 100
        ):
            raise ValueError("drop_position_responses_after_move must be between 0 and 100")
        if self.silence_after_move_delay is not None and (
            isinstance(self.silence_after_move_delay, bool)
            or not isinstance(self.silence_after_move_delay, (int, float))
            or not math.isfinite(self.silence_after_move_delay)
            or self.silence_after_move_delay < 0
            or self.silence_after_move_delay > 30
        ):
            raise ValueError("silence_after_move_delay must be between 0 and 30 seconds")


class MksMotor:
    def __init__(self, can_id: int, config: MotorConfig | None = None) -> None:
        if type(can_id) is not int or not 1 <= can_id <= 0x7FF:
            raise ValueError("Expected a unicast standard CAN ID")
        self.can_id = can_id
        config = config if config is not None else MotorConfig()
        self.config = config
        self.shaft = MotorMotion(position=float(config.initial_counts))
        self.zero = 0.0
        self._boot_remaining = config.startup_delay
        self._enabled = False
        self._stalled = False
        self._silent = config.silent
        self._position_drops = 0
        self._silence_remaining: float | None = None

    @property
    def state(self) -> MotorState:
        if self._boot_remaining > 0:
            return MotorState.BOOTING
        if self._stalled:
            return MotorState.STALLED
        if not self._enabled:
            return MotorState.DISABLED
        return MotorState.MOVING if self.shaft.moving else MotorState.STATIONARY

    @property
    def ready(self) -> bool:
        """Whether power-on initialization has completed."""
        return self._boot_remaining == 0

    def advance(self, seconds: float) -> CanFrame | None:
        if not math.isfinite(seconds) or seconds < 0:
            raise ValueError("Expected a finite nonnegative duration")
        self._boot_remaining = max(0.0, self._boot_remaining - seconds)
        if self._silence_remaining is not None:
            self._silence_remaining -= seconds
            if self._silence_remaining <= 0:
                self._silent = True
                self._silence_remaining = None
        if (
            self.shaft.advance(seconds)
            and self.config.command_replies
            and self.config.completion_replies
        ):
            return self._reply(Code.MOVE, 2)
        return None

    def _reply(self, code: Code, value: int) -> CanFrame | None:
        if not self._silent and not (code is Code.POSITION and self.config.suppress_position):
            return encode_response(self.can_id, code, value)
        return None

    def handle(self, command: Command) -> CanFrame | None:
        if self.state is MotorState.BOOTING or self._silent:
            return None
        code = command.code
        match code:
            case Code.POSITION:
                if self._position_drops > 0:
                    self._position_drops -= 1
                    return None
                signed_counts = round(self.shaft.position - self.zero)
                return self._reply(code, (signed_counts + (1 << 47)) % (1 << 48) - (1 << 47))
            case Code.SPEED:
                return self._reply(code, round(self.shaft.rpm))
            case Code.RUN_STATE:
                return self._reply(code, self.shaft.phase)
            case Code.ENABLE_STATE:
                return self._reply(code, int(self._enabled))
            case Code.STALL_STATE:
                return self._reply(code, int(self._stalled))
            case Code.ENABLE:
                success = not command.enable or not (self.config.reject_enable or self._stalled)
                if success:
                    self._enabled = command.enable
                    if not self._enabled:
                        self.shaft.stop()
            case Code.ZERO:
                success = not self.shaft.moving and not self._stalled
                if success:
                    self.zero = self.shaft.position
            case Code.MOVE:
                status = self._move(command)
                return self._reply(code, status) if self.config.command_replies else None
            case Code.STOP:
                self.shaft.stop()
                success = True
        if code is Code.ENABLE and self.config.suppress_enable_ack:
            return None
        return self._reply(code, int(success)) if self.config.command_replies else None

    def _move(self, command: Command) -> int:
        if not self._enabled or self._stalled:
            return 0
        if command.speed == 0:
            self.shaft.stop(command.acceleration)
            return 1 if self.shaft.moving or not self.config.completion_replies else 2
        if self.config.stall_on_move:
            self._stalled = True
            self._enabled = False
            self.shaft.stop()
            return 0
        self.shaft.move(self.zero + command.target, command.speed, command.acceleration)
        self._position_drops = self.config.drop_position_responses_after_move
        if self.config.silence_after_move_delay is not None:
            self._silence_remaining = self.config.silence_after_move_delay
        return 1
