#!/usr/bin/env python3
"""Direct SocketCAN CLI for MKS SERVO42D/57D motors using Arctos gear ratios."""

from __future__ import annotations

import argparse
import contextlib
import math
import shlex
import socket
import struct
import sys
import time
from collections.abc import Sequence
from dataclasses import dataclass

with contextlib.suppress(ImportError):
    import readline  # noqa: F401

# Linux Classical CAN frame layout: uint32 can_id, uint8 len, 3 pad bytes, uint8 data[8]
_CAN_FRAME = struct.Struct("=IB3x8s")
_CAN_EFF_FLAG = 0x80000000
_CAN_RTR_FLAG = 0x40000000
_CAN_ERR_FLAG = 0x20000000
_CAN_SFF_MASK = 0x7FF

# MKS SERVO42D/57D protocol constants (firmware V1.0.9)
ENCODER_COUNTS_PER_REV = 16384.0
MAX_ABS_ENCODER_COUNTS = 8388607
MAX_MOTOR_SPEED_RPM = 3000

CMD_READ_POSITION = 0x31
CMD_READ_SPEED = 0x32
CMD_READ_ENABLED = 0x3A
CMD_SET_ZERO = 0x92
CMD_ENABLE = 0xF3
CMD_REL_POSITION = 0xF4
CMD_ABS_POSITION = 0xF5
CMD_ESTOP = 0xF7


@dataclass(frozen=True)
class JointSpec:
    """Arctos joint-to-MKS mapping matching arctos_ros2_control.xacro."""

    name: str
    motor_id: int
    gear_ratio: float
    inverted: bool = False


# Official Arctos Robotics gear ratios for active 3-DOF joints (X, Y, Z)
ARCTOS_JOINTS: tuple[JointSpec, ...] = (
    JointSpec("X_joint", motor_id=1, gear_ratio=13.5),
    JointSpec("Y_joint", motor_id=2, gear_ratio=150.0),
    JointSpec("Z_joint", motor_id=3, gear_ratio=150.0),
)


def resolve_joint(token: str) -> JointSpec:
    """Resolve a joint axis (X..C), ROS joint name (X_joint..C_joint), or CAN ID (1..6)."""
    cleaned = token.strip()
    upper = cleaned.upper()

    for spec in ARCTOS_JOINTS:
        axis = spec.name.split("_", 1)[0].upper()
        if upper in {axis, spec.name.upper()} or cleaned == str(spec.motor_id):
            return spec

    raise ValueError(f"Unknown joint or CAN ID {token!r}; use X..C, X_joint..C_joint, or 1..6")


def compute_checksum(can_id: int, payload_without_checksum: bytes) -> int:
    """Compute MKS 8-bit checksum: (can_id + sum(payload_bytes)) & 0xFF."""
    return (can_id + sum(payload_without_checksum)) & 0xFF


def pack_mks_frame(can_id: int, payload_without_checksum: bytes) -> bytes:
    """Append the MKS checksum byte to a command payload."""
    checksum = compute_checksum(can_id, payload_without_checksum)
    return payload_without_checksum + bytes((checksum,))


_REPLY_DLC: dict[int, int] = {
    CMD_READ_POSITION: 8,
    CMD_READ_SPEED: 4,
    CMD_READ_ENABLED: 3,
    CMD_SET_ZERO: 3,
    CMD_ENABLE: 3,
    CMD_REL_POSITION: 3,
    CMD_ABS_POSITION: 3,
    CMD_ESTOP: 3,
}


def verify_mks_reply(can_id: int, data: bytes, expected_id: int, expected_cmd: int) -> bool:
    """Validate reply CAN ID, command byte, exact reply DLC, and MKS checksum."""
    expected_dlc = _REPLY_DLC.get(expected_cmd)
    if (
        can_id != expected_id
        or len(data) < 2
        or data[0] != expected_cmd
        or (expected_dlc is not None and len(data) != expected_dlc)
    ):
        return False

    return data[-1] == compute_checksum(can_id, data[:-1])


def joint_rad_to_counts(joint_rad: float, gear_ratio: float, inverted: bool) -> int:
    """Convert joint angle in radians to signed 24-bit MKS encoder counts."""
    sign = -1.0 if inverted else 1.0
    motor_revs = (joint_rad * sign * gear_ratio) / (2.0 * math.pi)
    counts = round(motor_revs * ENCODER_COUNTS_PER_REV)
    return max(-MAX_ABS_ENCODER_COUNTS, min(MAX_ABS_ENCODER_COUNTS, counts))


def counts_to_joint_rad(encoder_counts: int, gear_ratio: float, inverted: bool) -> float:
    """Convert signed 48-bit MKS encoder counts to joint angle in radians."""
    sign = -1.0 if inverted else 1.0
    motor_revs = encoder_counts / ENCODER_COUNTS_PER_REV
    return (motor_revs * (2.0 * math.pi) / gear_ratio) * sign


def rpm_to_joint_rad_s(motor_rpm: int, gear_ratio: float, inverted: bool) -> float:
    """Convert signed motor RPM to joint angular velocity in rad/s."""
    sign = -1.0 if inverted else 1.0
    motor_rad_s = motor_rpm * (2.0 * math.pi / 60.0)
    return (motor_rad_s / gear_ratio) * sign


def _build_position_payload(
    can_id: int, cmd: int, speed_rpm: int, acceleration: int, target_counts: int
) -> bytes:
    """Build an 8-byte MKS F4 (relative) or F5 (absolute) position frame payload."""
    clamped_speed = max(0, min(MAX_MOTOR_SPEED_RPM, speed_rpm))
    clamped_acc = max(0, min(255, acceleration))
    clamped_counts = max(-MAX_ABS_ENCODER_COUNTS, min(MAX_ABS_ENCODER_COUNTS, target_counts))

    # Pack big-endian uint16 speed, uint8 acc, and signed 24-bit two's-complement target
    raw_counts = clamped_counts & 0xFFFFFF
    body = bytes(
        (
            cmd,
            (clamped_speed >> 8) & 0xFF,
            clamped_speed & 0xFF,
            clamped_acc,
            (raw_counts >> 16) & 0xFF,
            (raw_counts >> 8) & 0xFF,
            raw_counts & 0xFF,
        )
    )
    return pack_mks_frame(can_id, body)


def build_abs_position_payload(
    can_id: int, speed_rpm: int, acceleration: int, target_counts: int
) -> bytes:
    """Build an 8-byte MKS F5 absolute-position frame payload."""
    return _build_position_payload(can_id, CMD_ABS_POSITION, speed_rpm, acceleration, target_counts)


def build_rel_position_payload(
    can_id: int, speed_rpm: int, acceleration: int, delta_counts: int
) -> bytes:
    """Build an 8-byte MKS F4 relative-position frame payload."""
    return _build_position_payload(can_id, CMD_REL_POSITION, speed_rpm, acceleration, delta_counts)


class MksSocketCan:
    """Minimal blocking SocketCAN client for direct MKS transactions."""

    def __init__(self, interface: str) -> None:
        self._sock = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
        try:
            self._sock.bind((interface,))
        except BaseException:
            self._sock.close()
            raise

    def __enter__(self) -> MksSocketCan:
        return self

    def __exit__(self, *_args: object) -> None:
        self._sock.close()

    def send(self, can_id: int, data: bytes) -> None:
        """Send a standard 11-bit Classical CAN data frame."""
        raw = _CAN_FRAME.pack(can_id & _CAN_SFF_MASK, len(data), data.ljust(8, b"\x00"))
        self._sock.send(raw)

    def transact(self, can_id: int, data: bytes, timeout_s: float) -> bytes | None:
        """Send a request and wait for the matching MKS reply until timeout_s elapses."""
        expected_cmd = data[0]
        deadline = time.monotonic() + timeout_s
        self.send(can_id, data)

        while True:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                return None

            self._sock.settimeout(remaining)
            try:
                raw = self._sock.recv(_CAN_FRAME.size)
            except TimeoutError, BlockingIOError:
                return None

            rx_id, rx_len, rx_buf = _CAN_FRAME.unpack(raw)
            if rx_id & (_CAN_EFF_FLAG | _CAN_RTR_FLAG | _CAN_ERR_FLAG):
                continue

            rx_data = rx_buf[:rx_len]
            if verify_mks_reply(rx_id & _CAN_SFF_MASK, rx_data, can_id, expected_cmd):
                return rx_data


def _print_status(bus: MksSocketCan, spec: JointSpec, timeout_s: float) -> bool:
    """Query enabled state (3A), encoder position (31), and speed (32) for one joint."""
    en_reply = bus.transact(
        spec.motor_id, pack_mks_frame(spec.motor_id, bytes((CMD_READ_ENABLED,))), timeout_s
    )
    pos_reply = bus.transact(
        spec.motor_id, pack_mks_frame(spec.motor_id, bytes((CMD_READ_POSITION,))), timeout_s
    )
    spd_reply = bus.transact(
        spec.motor_id, pack_mks_frame(spec.motor_id, bytes((CMD_READ_SPEED,))), timeout_s
    )

    if en_reply is None and pos_reply is None and spd_reply is None:
        print(f"{spec.name} (ID {spec.motor_id}, ratio {spec.gear_ratio}): NO REPLY")
        return False

    enabled_text = "unknown" if en_reply is None else ("ON" if en_reply[1] == 1 else "OFF")

    if pos_reply is not None:
        counts = int.from_bytes(pos_reply[1:7], "big", signed=True)
        rad = counts_to_joint_rad(counts, spec.gear_ratio, spec.inverted)
        pos_text = f"{math.degrees(rad):+8.3f} deg ({rad:+.4f} rad, {counts} counts)"
    else:
        pos_text = "timeout"

    if spd_reply is not None:
        rpm = int.from_bytes(spd_reply[1:3], "big", signed=True)
        rad_s = rpm_to_joint_rad_s(rpm, spec.gear_ratio, spec.inverted)
        spd_text = f"{math.degrees(rad_s):+7.2f} deg/s ({rpm} RPM)"
    else:
        spd_text = "timeout"

    print(
        f"{spec.name} (ID {spec.motor_id}, ratio {spec.gear_ratio}): "
        f"enabled={enabled_text} | pos={pos_text} | speed={spd_text}"
    )
    return True


def _add_command_subparsers(parser: argparse.ArgumentParser, *, required: bool) -> None:
    subparsers = parser.add_subparsers(dest="command", required=required)

    status_parser = subparsers.add_parser("status", help="Read enabled state, position, and speed")
    status_parser.add_argument(
        "joint",
        nargs="?",
        default="all",
        help="Joint axis (X..C), name (X_joint..C_joint), CAN ID (1..6), or 'all'",
    )

    for cmd_name, help_text in (
        ("enable", "Enable motor driver (F3 01)"),
        ("disable", "Disable motor driver (F3 00)"),
        ("zero", "Set current encoder position as zero (92)"),
        ("estop", "Send parameterless emergency stop (F7)"),
    ):
        sub = subparsers.add_parser(cmd_name, help=help_text)
        sub.add_argument(
            "joint", help="Joint axis (X..C), name (X_joint..C_joint), or CAN ID (1..6)"
        )

    move_parser = subparsers.add_parser(
        "move", help="Move to absolute position (F5) or by relative offset (F4 with -r/--relative)"
    )
    move_parser.add_argument(
        "joint", help="Joint axis (X..C), name (X_joint..C_joint), or CAN ID (1..6)"
    )

    target_group = move_parser.add_mutually_exclusive_group(required=True)
    target_group.add_argument("--deg", type=float, help="Target joint angle in degrees")
    target_group.add_argument("--rad", type=float, help="Target joint angle in radians")
    target_group.add_argument("--counts", type=int, help="Target raw motor encoder counts")

    move_parser.add_argument(
        "-r",
        "--relative",
        action="store_true",
        help="Move by a relative offset from the current position (MKS F4)",
    )

    move_parser.add_argument(
        "--speed-rpm",
        type=int,
        default=100,
        help="Motor speed in RPM, 0..3000 (default: 100)",
    )
    move_parser.add_argument(
        "--acc",
        type=int,
        default=10,
        help="MKS acceleration ramp 0..255, 0 disables ramp (default: 10)",
    )


def _build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Send direct MKS SERVO42D/57D CAN commands over SocketCAN. "
        "Omit the command to start an interactive '>> ' shell."
    )
    parser.add_argument(
        "-i",
        "--interface",
        default="can0",
        help="Linux SocketCAN interface name (default: can0)",
    )
    parser.add_argument(
        "--timeout-ms",
        type=int,
        default=100,
        help="Per-transaction reply timeout in milliseconds (default: 100)",
    )
    _add_command_subparsers(parser, required=False)
    return parser


def _execute_command(bus: MksSocketCan, args: argparse.Namespace, timeout_s: float) -> int:
    """Execute one parsed MKS CLI command against an open SocketCAN bus."""
    if args.command == "status":
        targets = ARCTOS_JOINTS if args.joint.lower() == "all" else (resolve_joint(args.joint),)
        results = [_print_status(bus, spec, timeout_s) for spec in targets]
        return 0 if all(results) else 1

    spec = resolve_joint(args.joint)

    if args.command in {"enable", "disable"}:
        state_byte = 1 if args.command == "enable" else 0
        frame = pack_mks_frame(spec.motor_id, bytes((CMD_ENABLE, state_byte)))
        reply = bus.transact(spec.motor_id, frame, timeout_s)
        if reply is None:
            print(
                f"{spec.name} (ID {spec.motor_id}): timeout waiting for F3 reply",
                file=sys.stderr,
            )
            return 1
        status = "accepted" if reply[1] == 1 else "rejected"
        print(f"{spec.name} (ID {spec.motor_id}): {args.command} {status} ({reply.hex(' ')})")
        return 0 if reply[1] == 1 else 1

    if args.command == "zero":
        frame = pack_mks_frame(spec.motor_id, bytes((CMD_SET_ZERO,)))
        reply = bus.transact(spec.motor_id, frame, timeout_s)
        if reply is None:
            print(
                f"{spec.name} (ID {spec.motor_id}): timeout waiting for 92 reply",
                file=sys.stderr,
            )
            return 1
        print(f"{spec.name} (ID {spec.motor_id}): set-zero reply ({reply.hex(' ')})")
        return 0

    if args.command == "estop":
        frame = pack_mks_frame(spec.motor_id, bytes((CMD_ESTOP,)))
        reply = bus.transact(spec.motor_id, frame, timeout_s)
        if reply is None:
            print(f"{spec.name} (ID {spec.motor_id}): sent F7 (no reply within timeout)")
            return 0
        print(f"{spec.name} (ID {spec.motor_id}): estop reply ({reply.hex(' ')})")
        return 0

    if args.command == "move":
        if args.counts is not None:
            target_counts = args.counts
        else:
            target_rad = math.radians(args.deg) if args.deg is not None else args.rad
            target_counts = joint_rad_to_counts(target_rad, spec.gear_ratio, spec.inverted)

        if args.relative:
            frame = build_rel_position_payload(
                spec.motor_id, args.speed_rpm, args.acc, target_counts
            )
            cmd_label = "F4 (rel)"
        else:
            frame = build_abs_position_payload(
                spec.motor_id, args.speed_rpm, args.acc, target_counts
            )
            cmd_label = "F5"

        reply = bus.transact(spec.motor_id, frame, timeout_s)
        target_deg = math.degrees(
            counts_to_joint_rad(target_counts, spec.gear_ratio, spec.inverted)
        )
        reply_text = "no reply" if reply is None else reply.hex(" ")
        print(
            f"{spec.name} (ID {spec.motor_id}): {cmd_label} -> {target_deg:+.3f} deg "
            f"({target_counts} counts, {args.speed_rpm} RPM, acc {args.acc}) | "
            f"tx={frame.hex(' ')} | rx={reply_text}"
        )
        return 0

    return 0


def _run_shell(bus: MksSocketCan, interface: str, timeout_s: float) -> int:
    """Run an interactive '>> ' prompt reusing the open SocketCAN socket."""
    cmd_parser = argparse.ArgumentParser(prog="", add_help=True)
    _add_command_subparsers(cmd_parser, required=True)
    print(f"MKS CAN CLI on {interface} (type 'help' for commands, 'quit' to exit)")

    while True:
        try:
            line = input(">> ").strip()
        except EOFError, KeyboardInterrupt:
            print()
            return 0

        if not line or line.startswith("#"):
            continue

        if line.lower() in {"quit", "exit", "q"}:
            return 0

        if line.lower() in {"help", "?"}:
            cmd_parser.print_help()
            continue

        try:
            tokens = shlex.split(line)
            parsed = cmd_parser.parse_args(tokens)
            _execute_command(bus, parsed, timeout_s)
        except SystemExit:
            # Keep the interactive shell open after argparse usage or --help output
            continue
        except (OSError, ValueError) as error:
            print(f"Error: {error}", file=sys.stderr)


def main(argv: Sequence[str] | None = None) -> int:
    """Parse CLI arguments and run either one command or the interactive shell."""
    args = _build_parser().parse_args(argv)
    timeout_s = max(0.001, args.timeout_ms / 1000.0)

    try:
        with MksSocketCan(args.interface) as bus:
            if args.command is None:
                return _run_shell(bus, args.interface, timeout_s)
            return _execute_command(bus, args, timeout_s)
    except (OSError, ValueError) as error:
        print(f"Error: {error}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
