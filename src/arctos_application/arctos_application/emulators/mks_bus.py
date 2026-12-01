"""Standalone software-in-the-loop MKS devices on a virtual CAN bus."""

import argparse
import json
import signal
import xml.etree.ElementTree as ET
from collections.abc import Callable, Iterable
from pathlib import Path
from time import monotonic
from types import FrameType

from arctos_application.adapters.udp_can import UdpCanTransport
from arctos_application.emulators.mks_motor import MksMotor, MotorConfig
from arctos_application.interfaces.can_transport import CanTransport
from arctos_application.protocols.mks_device import decode_request


class MksBus:
    """Route validated unicast messages and tick every device, including on idle polls."""

    def __init__(
        self,
        transport: CanTransport,
        devices: Iterable[MksMotor],
        clock: Callable[[], float] = monotonic,
    ) -> None:
        self._transport = transport
        self._devices: dict[int, MksMotor] = {}
        for device in devices:
            if device.can_id in self._devices:
                raise ValueError(f"Duplicate motor ID {device.can_id}")
            self._devices[device.can_id] = device
        if not self._devices:
            raise ValueError("At least one motor must be configured")
        self._clock = clock
        self._last_tick = clock()

    def step(self, timeout: float = 0.01) -> None:
        frame = self._transport.receive(timeout)
        now = self._clock()
        elapsed = now - self._last_tick
        self._last_tick = now
        for device in self._devices.values():
            response = device.advance(elapsed)
            if response is not None:
                self._transport.send(response)
        if frame is not None and (device := self._devices.get(frame.arbitration_id)) is not None:
            command = decode_request(frame)
            if command is not None and (response := device.handle(command)) is not None:
                self._transport.send(response)


def motor_ids_from_urdf(path: Path) -> list[int]:
    """Read explicitly assigned CAN IDs from the expanded production description."""
    root = ET.parse(path).getroot()
    ids = [
        int(value)
        for component in root.findall("ros2_control")
        if component.findtext("hardware/plugin") == "arctos_interface/ArctosInterface"
        for joint in component.findall("joint")
        if (value := joint.findtext("param[@name='motor_id']")) is not None
    ]
    if not ids:
        raise ValueError("Expected an expanded production URDF with explicit motor_id parameters")
    return ids


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--broker-host", default="127.0.0.1")
    parser.add_argument("--broker-port", default=29500, type=int)
    parser.add_argument("--local-host", default="127.0.0.1")
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument("--motor-id", action="append", type=int)
    source.add_argument("--urdf", type=Path, help="Expanded production URDF containing the CAN IDs")
    parser.add_argument("--config", type=Path, help="JSON object keyed by decimal motor ID")
    args = parser.parse_args()

    try:
        ids = motor_ids_from_urdf(args.urdf) if args.urdf else args.motor_id
        overrides = json.loads(args.config.read_text()) if args.config else {}
        if not isinstance(overrides, dict) or set(overrides) - {str(motor_id) for motor_id in ids}:
            raise ValueError("Motor overrides must be keyed by configured decimal CAN IDs")
        devices = [
            MksMotor(motor_id, MotorConfig(**overrides.get(str(motor_id), {}))) for motor_id in ids
        ]
        if len(ids) != len(set(ids)):
            raise ValueError("Duplicate motor IDs")
    except (ValueError, TypeError, OSError, ET.ParseError) as error:
        parser.error(str(error))

    stop_after: float | None = None

    def stop(_signal: int, _frame: FrameType | None) -> None:
        nonlocal stop_after
        if stop_after is None:
            # Keep answering queries while ros2_control sends bounded disable
            # requests during orderly launch shutdown.
            stop_after = monotonic() + 1.5

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    with UdpCanTransport((args.broker_host, args.broker_port), (args.local_host, 0)) as transport:
        bus = MksBus(transport, devices)
        while not all(device.ready for device in devices):
            bus.step(0.01)
        print("READY", *ids, flush=True)
        while stop_after is None or monotonic() < stop_after:
            bus.step()


if __name__ == "__main__":
    main()
