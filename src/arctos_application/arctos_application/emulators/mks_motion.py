"""Deterministic shaft motion for a virtual MKS motor."""

import math
from dataclasses import dataclass

COUNTS_PER_REVOLUTION = 16_384
_COUNTS_PER_SECOND_PER_RPM = COUNTS_PER_REVOLUTION / 60


@dataclass
class MotorMotion:
    """Use continuous encoder counts for position and RPM for velocity."""

    position: float = 0.0
    rpm: float = 0.0
    target: float | None = None
    speed: int = 0
    acceleration: int = 0
    phase: int = 1

    @property
    def moving(self) -> bool:
        return self.target is not None or self.rpm != 0

    def move(self, target: float, speed: int, acceleration: int) -> None:
        self.target = target
        self.speed = speed
        self.acceleration = acceleration

    def stop(self, acceleration: int = 0) -> None:
        self.target = None
        self.speed = 0
        self.acceleration = acceleration
        if acceleration == 0:
            self.rpm = 0.0
            self.phase = 1

    def advance(self, seconds: float) -> bool:
        """Advance the shaft and report when a pending move or ramped stop completes."""
        if not math.isfinite(seconds) or seconds < 0:
            raise ValueError("Expected a finite nonnegative duration")
        was_moving = self.moving
        # Small bounded integration steps support braking and mid-move retargeting.
        while seconds > 0 and self.moving:
            dt = min(seconds, 0.002)
            self._step(dt)
            seconds -= dt
        return was_moving and not self.moving

    def _step(self, dt: float) -> None:
        distance = 0.0 if self.target is None else self.target - self.position
        desired = 0.0
        if self.target is not None and distance == 0:
            self.stop()
            return
        if self.target is not None:
            desired = math.copysign(self.speed, distance)
        if self.acceleration:
            ramp = 1 / ((256 - self.acceleration) * 50e-6)
            if self.target is not None:
                # Braking speed from v² = 2ad, converted back to RPM.
                braking = math.sqrt(2 * ramp * abs(distance) / _COUNTS_PER_SECOND_PER_RPM)
                desired = math.copysign(min(self.speed, braking), distance)
            change = min(abs(desired - self.rpm), ramp * dt)
            next_rpm = self.rpm + math.copysign(change, desired - self.rpm)
            delta = (self.rpm + next_rpm) * 0.5 * dt * _COUNTS_PER_SECOND_PER_RPM
        else:
            next_rpm = desired
            delta = desired * dt * _COUNTS_PER_SECOND_PER_RPM
        if self.target is not None and delta * distance > 0 and abs(delta) >= abs(distance):
            self.position = self.target
            self.stop()
        else:
            prev_speed = abs(self.rpm)
            speed = abs(next_rpm)
            if speed == 0:
                self.phase = 1
            elif self.acceleration and speed < prev_speed:
                self.phase = 3
            elif self.acceleration and speed > prev_speed and speed < self.speed:
                self.phase = 2
            else:
                self.phase = 4
            self.rpm = next_rpm
            self.position += delta
