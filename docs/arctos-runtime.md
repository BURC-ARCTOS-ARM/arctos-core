# ARCTOS runtime

| Package | Responsibility |
|---|---|
| `arctos_bringup` | System launch, ros2_control controller settings and the optional joint sweep |
| `arctos_description` | Six-axis Xacro model, meshes, gripper and model viewer |
| `arctos_hardware_interface` | MKS codec, transaction client and the ros2_control system plugin |
| `arctos_moveit_config` | SRDF, KDL, joint limits, OMPL selection through bringup, trajectory action mapping and RViz profile |
| `arctos_application` | Reusable Python CAN interfaces, SocketCAN, in-process virtual CAN, UDP wire codec, transport and broker |
| `arctos_can` | Device-independent C++ frame type, wire codec, SocketCAN and UDP transports |

## Build and run

```sh
make setup
make build
make ci
make sim
make sim SCENARIO=joint_sweep
make sim BACKEND=can
make sim BACKEND=can SCENARIO=joint_sweep
make sim BACKEND=can SCENARIO=multi_joint_sweep
make sim BACKEND=can SCENARIO=moveit_sweep
make sim BACKEND=can RVIZ=1 SCENARIO=joint_sweep
make sim BACKEND=can RVIZ=1 SCENARIO=pick_and_place
```

`make run` uses the same simulation defaults. `make sim SCENARIO=joint_sweep`
executes one bounded trajectory from measured joint positions and prints
`Joint sweep passed` after verifying the final feedback. It moves the base by
0.15 radians while holding the other five joints. The launch stays up for
inspection. Stop it with Ctrl-C. The installed production smoke test runs the
same scenario headlessly and stops the launch after verification.

On a host terminal, the Make target uses an attached Compose TTY so Ctrl-C is
forwarded to `ros2 launch`. Launch then shuts down ROS control before the CAN
broker/emulator grace period expires. Noninteractive Make recipes retain
`docker compose exec -T`.

Bringup validates mode and backend before starting processes. The mappings are
`sim/mock → GenericSystem`, `sim/can → production plugin + UDP broker + MKS
emulator`, and `hardware/socketcan → production plugin staged unconfigured`.
For CAN simulation, launch waits for broker bind readiness, emulator broker
registration and motor boot completion before starting ROS. The production
plugin must then confirm every motor's enable acknowledgement, enabled-state
query and initial encoder position before controller activation. Controllers
and scenarios start only after the emulator is ready. Individual waits are
bounded: Xacro expansion is limited to 15 seconds, emulator startup delay to
30 seconds, registration retries and scenario action waits have deadlines, and
the controller spawner waits at most 30 seconds. Launch shutdown owns and
terminates the broker and emulator; unexpected process exit shuts down the
simulation.

After one missed position or velocity response, the previous numeric state is
retained but marked stale internally and a warning identifies the joint, CAN
ID and channel. Three consecutive missed samples (default
`feedback_failure_limit=3`) return a hardware read error. Fresh replies reset
that channel's counter and log recovery. Transport/socket exceptions fail the
read immediately. This bounded policy does not assert that a physical motor
stopped. The 20 ms default per-query deadline can make a read cycle exceed the
nominal 10 ms controller period before the three-sample threshold is reached.

Robot state publisher publishes the selected description and TF from feedback.
The state broadcaster and MoveIt see the production plugin's encoder-derived
joint states. `joint_sweep` moves X; `multi_joint_sweep` moves X and A while
checking other joints remain stationary. `moveit_sweep` asks MoveIt to plan and
execute a bounded X/A goal through the configured trajectory action. The CAN
emulator reads motor IDs from that same expanded Xacro. It has no ROS
dependency. Use `EMULATOR_CONFIG=/path/to/faults.json` to run deterministic
device fault scenarios, for example `{"2":{"reject_enable":true}}`.
Other focused profiles include `{"2":{"suppress_enable_ack":true}}` (enable
accepted but its F3 reply lost), `{"1":{"initial_counts":4096,"drop_position_responses_after_move":1,"silence_after_move_delay":0.5}}`
(transient feedback loss followed by communication loss during motion), and
`{"1":{"initial_counts":4096,"stall_on_move":true}}` (mechanical stall with
live stationary feedback).

The activation regression is reproduced by starting a CAN simulation with
motor 2 configured to reject enablement. The plugin reports the affected joint,
rolls back earlier enabled motors, and returns activation failure. The
controller spawner then fails and bringup does not execute a trajectory.
The lost-ack case also verifies rollback of the attempted motor: the 3A state
query determines whether disablement is confirmed when an F3 acknowledgement
is absent.

Ordinary deactivation, error and shutdown send disable requests to every
configured motor and query enabled state before reporting success. The broker
and emulator keep their sockets available for 1.5 seconds after SIGINT so the
bounded disable checks can complete. Missing state confirmation is reported as
unknown, not as disabled.

Simulation launch sets `ROS_DOMAIN_ID=67` by default and limits discovery to
localhost. It clears static peers. Use a different `SIM_DOMAIN_ID` for concurrent
simulations in the same container, and reserve the chosen domain for simulation.
For inspection from another terminal **in the same container**, set
`ROS_DOMAIN_ID=67 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_STATIC_PEERS=`
in that shell. Keep physical deployments on their own domain and network.

## RViz display selection

RViz is optional (`RVIZ=0` by default). `DISPLAY_BACKEND` selects how the
visualization reaches the developer, independently of the robot backend:

| Setting | Display delivery |
| --- | --- |
| `auto` (default) | Browser on macOS; native X11 only when a host X11 socket is detected on Linux/WSLg; browser fallback otherwise |
| `native` | Forward to the configured host display; fail clearly if no display is detected |
| `browser` | Container-local Xvfb, VNC and noVNC, then open the host default browser |
| `virtual` | Container-local invisible Xvfb for graphical tests |

On Docker Desktop for macOS, `auto` selects the browser; no XQuartz or host
OpenGL forwarding is required. From a host terminal, run:

```sh
make setup
make sim BACKEND=can RVIZ=1 SCENARIO=joint_sweep
```

The target waits for the browser endpoint, prints the exact URL, and opens the
host's default browser once. `OPEN_BROWSER=0` suppresses automatic opening;
the URL remains available for manual use. The browser displays actual RViz
rendered in container-local Xvfb. Compose binds the port to host loopback only,
and VNC listens only on container loopback. Keep the terminal running.
Graphical joint sweeps repeat until Ctrl+C. For an easily visible two-joint
motion, use:

```sh
make sim BACKEND=can RVIZ=1 SCENARIO=multi_joint_sweep
```

That demonstration alternates X by 0.30 rad and A by 0.25 rad while holding the
other joints, within the active robot limits. Display startup is checked before
ROS starts; failure is reported instead of leaving the scenario waiting for
RViz. Ctrl+C shuts down the ROS stack and its display processes. Headless
commands (`RVIZ=0`) do not start display services.

Linux and WSLg `auto` selection prefers native X11 only when a configured
display and its X11 socket are detected. Otherwise it prints a diagnostic and
uses the browser. `RVIZ_DISPLAY` can specify a non-default native display.
Native Linux/WSLg forwarding is implemented but has not been tested on those
hosts. Browser and virtual modes can be selected explicitly:

```sh
make sim BACKEND=can RVIZ=1 DISPLAY_BACKEND=browser SCENARIO=multi_joint_sweep
make sim BACKEND=can RVIZ=1 DISPLAY_BACKEND=browser OPEN_BROWSER=0 SCENARIO=joint_sweep
make sim BACKEND=can RVIZ=1 DISPLAY_BACKEND=virtual SCENARIO=multi_joint_sweep
```

The repeating-mode integration regression remains present. It quarantines only
the known intermittent MoveIt `move_group` abort (`SIGABRT`/`SIGSEGV`) seen under
heavy Xvfb suite startup, and xfails only on that process-death signature.
Reproduce with `pytest -m integration -k repeating tests/integration/test_can_sil_bringup.py`.

### Pick-and-place presentation

Run the repeated workpiece transfer with a dedicated fullscreen RViz profile:

```sh
make sim BACKEND=can RVIZ=1 SCENARIO=pick_and_place
```

After production joint-state and controller readiness, the scenario reads the
active URDF's arm limits and derives two station configurations from the current
measured joint state. MoveIt FK establishes their reachable end-effector poses,
vertical pickup clearance and separation; MoveGroup then plans each bounded
joint-space leg against the workcell collision scene. Cartesian interpolation
was not used because its measured path fraction was incomplete for this robot
configuration. Each trajectory must complete and fresh encoder-derived joint
state plus FK must reach its target before the workpiece changes between world
and attached collision-object state. A narrowly scoped ACM exception permits
the workpiece to touch the gripper links and the current station support during
pickup or placement; the station exception is removed before transfer. Cycles
alternate directions until Ctrl+C.

This production CAN configuration has no gripper actuation or feedback.
Grasp and release are logical MoveIt attachment operations after pose
verification; gripper mechanics, contact forces and grasp stability are not
simulated. `pick_and_place.rviz` shows the planning scene once without the
engineering MotionPlanning panel, planned/start robot ghosts, or interactive
manipulation handles. It starts fullscreen with a fixed three-quarter overview
camera. The existing interactive engineering profile remains unchanged.

`make setup` rebuilds/recreates the development service when its display
dependencies or localhost port mapping changes. Native XQuartz forwarding is
not selected by default on macOS.

## Verification scope

The installed GenericSystem trajectory and headless CAN SIL trajectories have
been verified on ARM64. Native AMD64 production image validation remains
pending. Physical mode has only been checked offline. Calibration and
commissioning are required before operating the physical arm.

The production UDP probe measured 200 samples on ARM64: a single position
transaction had 0.173 ms median, 0.188 ms 95th percentile and 0.249 ms maximum;
a complete twelve-query, six-motor read had 2.126 ms median, 2.401 ms 95th
percentile and 3.885 ms maximum before freshness checks. The controller is configured for 100 Hz
(10 ms). End-to-end CAN trajectories completed with time-evolving feedback;
the Xvfb RViz joint sweep published joint states at 94.1 Hz and logged six
controller read overruns, with a 37.4 ms maximum among those overrun samples.
That run includes container scheduling and visualization load. The values are
local UDP characterization, not a real-time guarantee or physical CAN timing
estimate.

After feedback freshness and shutdown verification were added, the isolated
200-sample ARM64 UDP probe measured position transactions at 0.178 ms median,
0.198 ms p95 and 0.407 ms maximum. The twelve-query six-motor read measured
2.133 ms median, 2.426 ms p95 and 2.735 ms maximum. The host-facing Make
commands were also rerun: CAN joint sweep published at 97.9 Hz, multi-joint at
98.0 Hz, and the MoveIt sweep at 25.3 Hz during its shorter planned execution.
The Xvfb RViz joint sweep published at 94.0 Hz. These launches showed transient
feedback misses and controller-period overruns under container load; the
feedback recovered, but the isolated probe does not characterize full-stack
worst-case scheduling. The plugin faults after three consecutive missing
samples per required channel. In the sustained-silence regression, the read
error occurred about 0.12 seconds after the first stale warning, following the
emulator's configured 0.5-second post-motion silence delay.

Ctrl-C through host `make sim` now reaches the launch process, and the
controller manager deactivates the production interface before the broker and
emulator exit. On this Lyrical ARM64 image, `move_group` still segfaults in its
destructor during orderly launch shutdown; controller manager, robot state
publisher, RViz, broker and emulator shut down, and completed scenarios remain
successful. This MoveIt shutdown defect is separate from the Make signal
forwarding behavior.

## Physical execution

On a Linux execution environment with a deliberately provisioned SocketCAN
interface visible in that environment, use:

```sh
make run-hardware CAN_INTERFACE=can0
```

This stages the production plugin in **unconfigured** state. The default
Compose service does not expose a physical CAN network. Physical commissioning
must separately approve activation, calibration and controller startup.

The six-axis Xacro uses `inverted=false` for all motors. Garrett's older YAML
uses `true` and carries homing and calibration values outside the current
plugin's configuration contract. Activation verifies enable acknowledgement,
enabled state and encoder feedback; rollback checks device state even if its
acknowledgement was lost. Transient feedback loss retains the last numeric
state until recovery, while three consecutive missed samples fault the
hardware read. F5 acceptance remains unobserved by the production write path.
Deactivation and shutdown now verify disabled state where communication remains
available. The current trajectory controller acts on the arm only. The mock
reports gripper jaw states for visualization; CAN mode does not emulate the
gripper. Commissioning must establish directions, homing, offsets, speeds,
loop timing and fault response before physical activation.

## Provenance and scope

The robot assets, configuration, MKS protocol, plugin and trajectory examples
came from Garrett Sylvia's ARCTOS workspace. The incoming description credits
Coen Heerink and declares MIT. The hardware and MoveIt packages retain their
incoming MIT and Apache-2.0 declarations, respectively. Launchpad scaffold
files retain their existing Apache-2.0 declaration. Confirm source and mesh
redistribution terms before publication.

The maintainer's original workspace ZIP contains the excluded three-axis
variant, single-motor bench files, superseded controller and MoveIt settings,
and vendor PDFs. The active workspace uses its own installed assets. Vendor
PDF redistribution and confirmation of source and mesh licensing remain open.

[Trajectory fixtures](../tests/fixtures/trajectories/) capture Garrett's
full-range base-joint example and the derived CAN frame listing. The recording
starts near −π rad. Treat both as offline reference data and use the bounded
joint sweep for the simulation demonstration.

The [portable virtual CAN network](virtual-can.md) runs independently of the
robot stack. The mode-to-backend selection in `arctos_bringup` remains the
extension point for future CAN-level simulation.

See [production CAN communication](production-can.md) for plugin configuration,
transaction semantics and the isolated UDP responder tests.
