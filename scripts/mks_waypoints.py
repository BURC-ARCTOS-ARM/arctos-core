#!/usr/bin/env python3
"""Run X/Y/Z joint waypoints on the Arctos arm over SocketCAN (no ROS 2 required).

Reuses the MKS frame builders and SocketCAN client from mks_can_cli.py.

Two modes:
  stop    Move to each waypoint with all joints arriving together, wait, optionally pause.
  smooth  Fit a smooth curve through all waypoints and stream small absolute (F5)
          targets at a fixed rate so the arm flows through them without stopping.

Waypoint file: one waypoint per line, joint angles in degrees, '#' starts a comment.
  X  Y  Z  [speed_deg_s]  [pause_s]

The plan is printed and checked against joint limits first. Nothing moves unless
--execute is given. Ctrl+C sends emergency stop (F7) to X, Y and Z.
"""

from __future__ import annotations

import argparse
import math
import sys
import time
from dataclasses import dataclass

from mks_can_cli import (
    ARCTOS_JOINTS,
    CMD_ESTOP,
    CMD_READ_POSITION,
    JointSpec,
    MksSocketCan,
    build_abs_position_payload,
    counts_to_joint_rad,
    joint_rad_to_counts,
    pack_mks_frame,
)

# ---------------------------------------------------------------------------
# Safety configuration. UPDATE THESE after measuring the real arm.
# Limits are joint degrees relative to the zero you set with `mks_can_cli.py zero`.
# Defaults are copied from arctos.xacro (X ±180, Y -0.96..2.18 rad, Z -90..70 deg).
# ---------------------------------------------------------------------------
JOINT_LIMITS_DEG: dict[str, tuple[float, float]] = {
    "X_joint": (-180.0, 180.0),
    "Y_joint": (-55.0, 124.9),
    "Z_joint": (-90.0, 70.0),
}

# Maximum joint speed allowed by this script (deg/s). Kept low for demos.
MAX_JOINT_SPEED_DEG_S: dict[str, float] = {
    "X_joint": 15.0,  # 15 deg/s * 13.5 / 6 = ~34 motor RPM
    "Y_joint": 8.0,  # 8 deg/s * 150 / 6 = 200 motor RPM
    "Z_joint": 8.0,
}

ARRIVAL_TOLERANCE_DEG = 0.5

# Set from --speed-rpm: run every joint at this motor RPM instead of a deg/s speed.
SPEED_RPM: int | None = None


@dataclass
class Waypoint:
    deg: tuple[float, float, float]  # X, Y, Z
    speed_deg_s: float | None  # None -> use --speed
    pause_s: float
    line_no: int


# ---------------------------------------------------------------------------
# Unit helpers
# ---------------------------------------------------------------------------


def joint_deg_s_to_motor_rpm(deg_s: float, spec: JointSpec) -> int:
    """Joint deg/s -> motor RPM (deg/s / 360 * 60 * ratio = deg/s * ratio / 6)."""
    return round(abs(deg_s) * spec.gear_ratio / 6.0)


def motor_rpm_floor(rpm: int) -> int:
    """MKS treats 0 RPM as 'no speed'; always send at least 1 RPM."""
    return max(1, rpm)


# ---------------------------------------------------------------------------
# Waypoint loading and validation
# ---------------------------------------------------------------------------


def load_waypoints(path: str) -> list[Waypoint]:
    waypoints: list[Waypoint] = []
    with open(path, encoding="utf-8") as handle:
        for line_no, raw in enumerate(handle, start=1):
            line = raw.split("#", 1)[0].replace(",", " ").strip()
            if not line:
                continue
            fields = line.split()
            if len(fields) not in (3, 4, 5):
                raise ValueError(
                    f"{path}:{line_no}: expected 'X Y Z [speed_deg_s] [pause_s]', "
                    f"got {raw.strip()!r}"
                )
            values = [float(f) for f in fields]
            speed = values[3] if len(values) >= 4 and values[3] > 0 else None
            pause = values[4] if len(values) == 5 else 0.0
            waypoints.append(Waypoint((values[0], values[1], values[2]), speed, pause, line_no))
    if not waypoints:
        raise ValueError(f"{path}: no waypoints found")
    return waypoints


def check_limits(points: list[tuple[float, float, float]], label: str) -> list[str]:
    errors = []
    for index, point in enumerate(points):
        for spec, value in zip(ARCTOS_JOINTS, point, strict=True):
            low, high = JOINT_LIMITS_DEG[spec.name]
            if not low <= value <= high:
                errors.append(
                    f"{label} {index}: {spec.name} = {value:+.2f} deg is outside [{low}, {high}]"
                )
    return errors


def joint_speed_deg_s(spec: JointSpec, speed_deg_s: float) -> float:
    """Speed a joint may use: --speed-rpm (converted per gear ratio) if given, else
    speed_deg_s; never above MAX_JOINT_SPEED_DEG_S."""
    if SPEED_RPM is not None:
        speed_deg_s = SPEED_RPM * 6.0 / spec.gear_ratio
    return min(speed_deg_s, MAX_JOINT_SPEED_DEG_S[spec.name])


def peak_speed_ratio(
    start_point: tuple[float, float, float],
    samples: list[tuple[float, tuple[float, ...]]],
    dt: float,
) -> float:
    """Highest (curve speed / allowed speed) over all joints and samples."""
    worst = 0.0
    previous: tuple[float, ...] = start_point
    for _, point in samples:
        for j, spec in enumerate(ARCTOS_JOINTS):
            allowed = joint_speed_deg_s(spec, math.inf)
            worst = max(worst, abs(point[j] - previous[j]) / dt / allowed)
        previous = point
    return worst


def segment_duration(
    start: tuple[float, float, float], end: tuple[float, float, float], speed_deg_s: float
) -> float:
    """Time for a segment so the slowest-finishing joint runs at its allowed speed;
    the other joints are slowed to arrive at the same moment."""
    duration = 0.0
    for spec, a, b in zip(ARCTOS_JOINTS, start, end, strict=True):
        duration = max(duration, abs(b - a) / joint_speed_deg_s(spec, speed_deg_s))
    return duration


# ---------------------------------------------------------------------------
# Smooth path: piecewise cubic Hermite through all waypoints
# ---------------------------------------------------------------------------


def build_smooth_path(
    points: list[tuple[float, float, float]], durations: list[float], dt: float
) -> list[tuple[float, tuple[float, ...]]]:
    """Sample a C1-smooth curve through every waypoint at a fixed time step.

    Tangents: zero at the first and last waypoint (arm starts and ends at rest),
    Catmull-Rom style in between, and zero for any joint that changes direction at
    a waypoint, so the curve never overshoots past a waypoint (or a joint limit).
    """
    times = [0.0]
    for duration in durations:
        times.append(times[-1] + duration)

    count = len(points)
    tangents: list[list[float]] = []
    for i in range(count):
        row = []
        for j in range(3):
            if i in (0, count - 1):
                row.append(0.0)
                continue
            before, here, after = points[i - 1][j], points[i][j], points[i + 1][j]
            if (here - before) * (after - here) <= 0:  # direction change or flat
                row.append(0.0)
                continue
            span = times[i + 1] - times[i - 1]
            row.append((after - before) / span if span > 0 else 0.0)
        tangents.append(row)

    samples: list[tuple[float, tuple[float, ...]]] = []
    total = times[-1]
    steps = max(1, math.ceil(total / dt))
    segment = 0
    for k in range(1, steps + 1):
        t = min(total, k * dt)
        while segment < count - 2 and t > times[segment + 1]:
            segment += 1
        t0, t1 = times[segment], times[segment + 1]
        h = t1 - t0
        if h <= 0:
            samples.append((t, points[segment + 1]))
            continue
        s = (t - t0) / h
        h00 = 2 * s**3 - 3 * s**2 + 1
        h10 = s**3 - 2 * s**2 + s
        h01 = -2 * s**3 + 3 * s**2
        h11 = s**3 - s**2
        value = tuple(
            h00 * points[segment][j]
            + h10 * h * tangents[segment][j]
            + h01 * points[segment + 1][j]
            + h11 * h * tangents[segment + 1][j]
            for j in range(3)
        )
        samples.append((t, value))
    return samples


# ---------------------------------------------------------------------------
# Bus helpers
# ---------------------------------------------------------------------------


def read_positions_deg(bus: MksSocketCan, timeout_s: float) -> tuple[float, float, float]:
    result = []
    for spec in ARCTOS_JOINTS:
        frame = pack_mks_frame(spec.motor_id, bytes((CMD_READ_POSITION,)))
        reply = bus.transact(spec.motor_id, frame, timeout_s)
        if reply is None:
            raise RuntimeError(f"{spec.name} (ID {spec.motor_id}) did not reply to position read")
        counts = int.from_bytes(reply[1:7], "big", signed=True)
        result.append(math.degrees(counts_to_joint_rad(counts, spec.gear_ratio, spec.inverted)))
    return (result[0], result[1], result[2])


def send_targets(
    bus: MksSocketCan,
    targets_deg: tuple[float, ...],
    rpms: list[int],
    acc: int,
    timeout_s: float,
) -> None:
    for spec, target, rpm in zip(ARCTOS_JOINTS, targets_deg, rpms, strict=True):
        counts = joint_rad_to_counts(math.radians(target), spec.gear_ratio, spec.inverted)
        frame = build_abs_position_payload(spec.motor_id, motor_rpm_floor(rpm), acc, counts)
        reply = bus.transact(spec.motor_id, frame, timeout_s)
        if reply is not None and reply[1] == 0:
            print(f"  WARNING: {spec.name} rejected F5 target {target:+.2f} deg", file=sys.stderr)


def estop_all(bus: MksSocketCan, timeout_s: float) -> None:
    for spec in ARCTOS_JOINTS:
        bus.transact(spec.motor_id, pack_mks_frame(spec.motor_id, bytes((CMD_ESTOP,))), timeout_s)
    print("Emergency stop (F7) sent to X, Y, Z.", file=sys.stderr)


def coordinated_move(
    bus: MksSocketCan,
    start: tuple[float, float, float],
    end: tuple[float, float, float],
    speed_deg_s: float,
    acc: int,
    timeout_s: float,
) -> None:
    """Move all joints so they start and finish together, then wait for arrival."""
    duration = segment_duration(start, end, speed_deg_s)
    if duration <= 0:
        return
    rpms = [
        joint_deg_s_to_motor_rpm(abs(b - a) / duration, spec)
        for spec, a, b in zip(ARCTOS_JOINTS, start, end, strict=True)
    ]
    send_targets(bus, end, rpms, acc, timeout_s)
    wait_for_arrival(bus, end, deadline_s=duration * 2.0 + 3.0, timeout_s=timeout_s)


def wait_for_arrival(
    bus: MksSocketCan, target: tuple[float, ...], deadline_s: float, timeout_s: float
) -> None:
    end_time = time.monotonic() + deadline_s
    while True:
        current = read_positions_deg(bus, timeout_s)
        error = max(abs(c - t) for c, t in zip(current, target, strict=True))
        if error <= ARRIVAL_TOLERANCE_DEG:
            return
        if time.monotonic() > end_time:
            raise RuntimeError(
                f"Did not reach {fmt(target)} in time; at {fmt(current)} (error {error:.2f} deg)"
            )
        time.sleep(0.05)


def stream_smooth(
    bus: MksSocketCan,
    start_point: tuple[float, float, float],
    samples: list[tuple[float, tuple[float, ...]]],
    dt: float,
    lead_s: float,
    acc: int,
    timeout_s: float,
) -> None:
    """Stream the sampled curve as F5 targets, aimed lead_s ahead of the schedule.

    Each command's speed is the path speed at that moment, but its target sits
    lead_s further along the curve. The motor therefore never reaches a target
    (and never brakes) before the next command replaces it, so it moves at a
    continuous speed instead of stopping and starting every update. The last
    commands converge on the final waypoint so the arm still ends exactly there.
    """
    lead_steps = max(0, round(lead_s / dt))
    positions: list[tuple[float, ...]] = [start_point] + [p for _, p in samples]
    last = len(positions) - 1
    start = time.monotonic()
    for k, (t, _) in enumerate(samples, start=1):
        aim = min(k + lead_steps, last)
        # Path speed now (between the scheduled points k-1 and k), per joint.
        rpms = [
            joint_deg_s_to_motor_rpm(abs(positions[k][j] - positions[k - 1][j]) / dt, spec)
            for j, spec in enumerate(ARCTOS_JOINTS)
        ]
        send_targets(bus, positions[aim], rpms, acc, timeout_s)
        sleep_for = start + t - time.monotonic()
        if sleep_for > 0:
            time.sleep(sleep_for)


def fmt(point: tuple[float, ...]) -> str:
    return "(" + ", ".join(f"{v:+7.2f}" for v in point) + ")"


# ---------------------------------------------------------------------------
# Main
# ---------------------------------------------------------------------------


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("waypoints", help="Waypoint file (X Y Z [speed_deg_s] [pause_s], degrees)")
    parser.add_argument("-i", "--interface", default="can0")
    parser.add_argument("--mode", choices=("stop", "smooth"), default="smooth")
    parser.add_argument(
        "--speed", type=float, default=5.0, help="Default joint speed in deg/s (default: 5)"
    )
    parser.add_argument(
        "--speed-rpm",
        type=int,
        help="Run every joint at this motor RPM (like mks_can_cli.py --speed-rpm); "
        "overrides --speed and the file's speed column",
    )
    parser.add_argument("--acc", type=int, default=10, help="MKS acceleration 0..255 (default: 10)")
    parser.add_argument(
        "--rate", type=float, default=20.0, help="Smooth mode update rate in Hz (default: 20)"
    )
    parser.add_argument(
        "--lead",
        type=float,
        default=0.3,
        help="Smooth mode look-ahead in seconds: each target is aimed this far ahead so "
        "motors never brake between updates (default: 0.3; 0 = old stop-and-go behavior)",
    )
    parser.add_argument("--loops", type=int, default=1, help="Repeat the path N times (default: 1)")
    parser.add_argument("--timeout-ms", type=int, default=100)
    parser.add_argument(
        "--execute", action="store_true", help="Actually move the arm (default: dry run)"
    )
    args = parser.parse_args()

    global SPEED_RPM
    if args.speed_rpm is not None:
        if args.speed_rpm <= 0:
            parser.error("--speed-rpm must be positive")
        SPEED_RPM = args.speed_rpm

    waypoints = load_waypoints(args.waypoints)
    points = [w.deg for w in waypoints]
    durations = [
        segment_duration(a.deg, b.deg, b.speed_deg_s or args.speed)
        for a, b in zip(waypoints, waypoints[1:])
    ]

    errors = check_limits(points, "waypoint")
    dt = 1.0 / args.rate
    samples = build_smooth_path(points, durations, dt) if len(points) > 1 else []
    if args.mode == "smooth" and samples:
        # The curve runs faster than the segment average between waypoints. Stretch
        # the timing so its peak stays within --speed-rpm and MAX_JOINT_SPEED_DEG_S.
        peak = peak_speed_ratio(points[0], samples, dt)
        if peak > 1.0:
            durations = [d * peak * 1.02 for d in durations]
            samples = build_smooth_path(points, durations, dt)
    if args.mode == "smooth" and not errors:
        errors = check_limits([s[1] for s in samples], "smooth sample")[:3]  # type: ignore[misc]

    if SPEED_RPM is not None:
        per_joint = ", ".join(
            f"{spec.name[0]} {joint_speed_deg_s(spec, 0.0):.1f}" for spec in ARCTOS_JOINTS
        )
        speed_text = f"{SPEED_RPM} motor RPM -> deg/s {per_joint} (after caps)"
    else:
        speed_text = f"{args.speed} deg/s"
    print(f"{len(waypoints)} waypoints, mode={args.mode}, speed={speed_text}")
    if args.mode == "smooth" and any(w.pause_s for w in waypoints[1:-1]):
        print("NOTE: smooth mode does not stop at middle waypoints; their pauses are ignored. "
              "Use --mode stop to pause at every waypoint.")
    print("        X        Y        Z    seg time")
    for i, w in enumerate(waypoints):
        seg = f"{durations[i - 1]:6.1f} s" if i else "  start"
        pause = f"  pause {w.pause_s:.1f} s" if w.pause_s else ""
        print(f"  {fmt(w.deg)}  {seg}{pause}")
    print(f"Path time (no pauses): {sum(durations):.1f} s")
    if args.mode == "smooth":
        print(f"Smooth samples: {len(samples)} at {args.rate:g} Hz")

    if errors:
        print("\nLimit check FAILED:", file=sys.stderr)
        for error in errors:
            print(f"  {error}", file=sys.stderr)
        return 1
    if not args.execute:
        print("\nDry run only. Add --execute to move the arm.")
        return 0

    timeout_s = max(0.001, args.timeout_ms / 1000.0)
    with MksSocketCan(args.interface) as bus:
        try:
            current = read_positions_deg(bus, timeout_s)
            print(f"\nCurrent position: {fmt(current)}")
            for loop in range(args.loops):
                if args.loops > 1:
                    print(f"--- loop {loop + 1}/{args.loops} ---")
                print(f"Moving to start waypoint {fmt(points[0])}")
                coordinated_move(bus, current, points[0], args.speed, args.acc, timeout_s)
                time.sleep(waypoints[0].pause_s)

                if args.mode == "stop":
                    for prev, w in zip(waypoints, waypoints[1:]):
                        print(f"-> {fmt(w.deg)}")
                        coordinated_move(
                            bus, prev.deg, w.deg, w.speed_deg_s or args.speed, args.acc, timeout_s
                        )
                        time.sleep(w.pause_s)
                else:
                    stream_smooth(bus, points[0], samples, dt, args.lead, args.acc, timeout_s)
                    wait_for_arrival(bus, points[-1], deadline_s=5.0, timeout_s=timeout_s)
                    time.sleep(waypoints[-1].pause_s)
                current = points[-1]
            print("Done.")
        except KeyboardInterrupt:
            estop_all(bus, timeout_s)
            return 130
        except RuntimeError as error:
            print(f"Error: {error}", file=sys.stderr)
            estop_all(bus, timeout_s)
            return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
