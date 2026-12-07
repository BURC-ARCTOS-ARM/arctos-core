ARCTOS — Build and Start Guide

Prerequisites
-------------
- Linux or WSL2 with SocketCAN support (`can`, `can_raw`, `gs_usb` or `slcan`)
- Docker Engine or Docker Desktop (for `make` targets)
- MKS SERVO42D/57D drivers set to Mode `SR_vFOC`, `CanRate` `500K`, and `CanID` `01`–`03`

Joint mapping (3-DOF active: X, Y, Z)
-------------------------------------
  X_joint: CAN ID 1, ratio 13.5
  Y_joint: CAN ID 2, ratio 150.0
  Z_joint: CAN ID 3, ratio 150.0

1. Build and test
-----------------
Run from the repository root:

  make preflight
  make setup
  make build
  make test

2. Bring up the MKS CANable interface
-------------------------------------
WSL2 only — attach the USB adapter from an elevated Windows PowerShell:

  usbipd list
  usbipd bind --busid <BUSID>
  usbipd attach --wsl --busid <BUSID>

Option A — candleLight firmware (`gs_usb`, creates `can0` automatically):

  sudo modprobe can can_raw gs_usb
  sudo ip link set can0 up type can bitrate 500000

Option B — slcan firmware (serial `/dev/ttyACM0`):

  sudo modprobe can can_raw slcan
  sudo slcand -o -c -s6 /dev/ttyACM0 can0
  sudo ip link set can0 up

Verify the bus:

  ip -details link show can0
  candump can0

3. Direct CAN commands (no ROS 2 required)
------------------------------------------
Run on the Linux/WSL2 host (or inside the hardware container):

  python3 scripts/mks_can_cli.py -i can0 status
  python3 scripts/mks_can_cli.py -i can0 status X
  python3 scripts/mks_can_cli.py -i can0 enable X
  python3 scripts/mks_can_cli.py -i can0 zero X
  python3 scripts/mks_can_cli.py -i can0 move X --deg 15 --speed-rpm 100 --acc 10
  python3 scripts/mks_can_cli.py -i can0 move X -r --deg -5 --speed-rpm 100 --acc 10
  python3 scripts/mks_can_cli.py -i can0 disable X
  python3 scripts/mks_can_cli.py -i can0 estop X

Targets accept axis (`X`..`C`), joint name (`X_joint`..`C_joint`), or CAN ID (`1`..`6`).
Use `--deg`, `--rad`, or `--counts` with `move`.

4. MoveIt 2 trajectory planning -> CAN
--------------------------------------
Start the dev container with host networking so it can access `can0`:

  export COMPOSE_FILE=compose.yaml:compose.hardware.yaml
  docker compose up -d dev

Stage the hardware bridge and MoveIt 2 (add `RVIZ=1` for interactive planning):

  make run-hardware CAN_INTERFACE=can0
  make run-hardware CAN_INTERFACE=can0 RVIZ=1

In a second terminal (with the same `COMPOSE_FILE`), activate the hardware
bridge and spawn `joint_state_broadcaster` and `arctos_controller`:

  make activate-hardware

Plan and execute trajectories from RViz MotionPlanning (`arm` group) or via
the `/move_action` MoveGroup action server.

Controls
--------
- Ctrl+C: Stop launch, send MKS disable (`F3 00`) to all configured motors,
  and verify disabled state (`3A`).

5. Waypoint demo (X, Y, Z; no ROS 2 required)
---------------------------------------------
scripts/mks_waypoints.py moves X, Y and Z through a list of joint waypoints
using mks_can_cli.py. Waypoint files hold one line per waypoint, in degrees
from the zero set with `mks_can_cli.py zero`:

  # X    Y    Z   [speed_deg_s]  [pause_s]
    0    0    0                   1.0
    20   10  -10

Modes:
  --mode stop    Coordinated move to each waypoint (all joints arrive together),
                 wait for arrival, optional pause.
  --mode smooth  (default) Smooth curve through all waypoints, streamed as F5
                 targets at --rate Hz (default 10) so the arm does not stop.

Smooth mode aims each target --lead seconds ahead (default 0.3) so the motors do
not brake between updates, and updates at --rate Hz (default 20). Pauses on
middle waypoints only apply in stop mode. --speed-rpm N runs every joint at N
motor RPM instead of a deg/s speed (still capped by MAX_JOINT_SPEED_DEG_S).

Runs as a dry run (prints the plan and limit check) unless --execute is given:

  python3 scripts/mks_waypoints.py waypoints/demo.txt
  python3 scripts/mks_waypoints.py waypoints/demo.txt --mode stop --speed 3 --execute
  python3 scripts/mks_waypoints.py waypoints/demo.txt --speed 5 --execute
  python3 scripts/mks_waypoints.py waypoints/demo.txt --loops 3 --execute

Edit JOINT_LIMITS_DEG and MAX_JOINT_SPEED_DEG_S at the top of the script to
match the measured arm before running on hardware. Ctrl+C, a missed waypoint
or a motor that stops replying sends F7 (emergency stop) to X, Y and Z.
