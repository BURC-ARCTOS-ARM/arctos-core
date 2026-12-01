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
```

`make run` uses the same simulation defaults. `make sim SCENARIO=joint_sweep`
executes one bounded trajectory from measured joint positions and prints
`Joint sweep passed` after verifying the final feedback. It moves the base by
0.15 radians while holding the other five joints. The launch stays up for
inspection. Stop it with Ctrl-C. The installed production smoke test runs the
same scenario headlessly and stops the launch after verification.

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

Robot state publisher publishes the selected description and TF from feedback.
The state broadcaster and MoveIt see the production plugin's encoder-derived
joint states. `joint_sweep` moves X; `multi_joint_sweep` moves X and A while
checking other joints remain stationary. `moveit_sweep` asks MoveIt to plan and
execute a bounded X/A goal through the configured trajectory action. The CAN
emulator reads motor IDs from that same expanded Xacro. It has no ROS
dependency. Use `EMULATOR_CONFIG=/path/to/faults.json` to run deterministic
device fault scenarios, for example `{"2":{"reject_enable":true}}`.

The activation regression is reproduced by starting a CAN simulation with
motor 2 configured to reject enablement. The plugin reports the affected joint,
rolls back earlier enabled motors, and returns activation failure. The
controller spawner then fails and bringup does not execute a trajectory.

Simulation launch sets `ROS_DOMAIN_ID=67` by default and limits discovery to
localhost. It clears static peers. Use a different `SIM_DOMAIN_ID` for concurrent
simulations in the same container, and reserve the chosen domain for simulation.
For inspection from another terminal **in the same container**, set
`ROS_DOMAIN_ID=67 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_STATIC_PEERS=`
in that shell. Keep physical deployments on their own domain and network.

## RViz on Docker Desktop for macOS

Install XQuartz, enable **Authenticate connections** and **Allow connections from
network clients** in its Security settings, then quit and reopen XQuartz. Run
these commands from the repository root in an XQuartz terminal. The first
pipeline copies only the current display's cookie to a private workspace file so
the container can authenticate. Keep XQuartz authentication enabled.

```sh
umask 077
touch .arctos-xauthority
chmod 600 .arctos-xauthority
/opt/X11/bin/xauth nlist "$DISPLAY" |
  sed 's/^..../ffff/' |
  /opt/X11/bin/xauth -f .arctos-xauthority nmerge -
test -s .arctos-xauthority
make sim RVIZ=1 SCENARIO=joint_sweep
```

If XQuartz uses a display number other than 0, pass
`RVIZ_DISPLAY=host.docker.internal:<number>`. RViz and the scenario run inside
the standard development container. Docker Desktop routes the X11 connection to
the host. The cookie file is ignored by Git and Docker builds. Remove it and
disable network listening when you finish. Successful RViz display also requires
a working OpenGL/GLX path on the host. The headless launch works independently
of the display path. RViz rendering was verified with Xvfb in the ARM64
container. Native XQuartz forwarding remains unverified.

## Verification scope

The installed GenericSystem trajectory and headless CAN SIL trajectories have
been verified on ARM64. Native AMD64 production image validation remains
pending. Physical mode has only been checked offline. Calibration and
commissioning are required before operating the physical arm.

The production UDP probe measured 200 samples on ARM64: a single position
transaction had 0.173 ms median, 0.188 ms 95th percentile and 0.249 ms maximum;
a complete twelve-query, six-motor read had 2.126 ms median, 2.401 ms 95th
percentile and 3.885 ms maximum. The controller is configured for 100 Hz
(10 ms). End-to-end CAN trajectories completed with time-evolving feedback;
the Xvfb RViz joint sweep published joint states at 94.1 Hz and logged six
controller read overruns, with a 37.4 ms maximum among those overrun samples.
That run includes container scheduling and visualization load. The values are
local UDP characterization, not a real-time guarantee or physical CAN timing
estimate.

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
plugin's configuration contract. Activation now checks enable acknowledgement,
enabled state and encoder feedback, and attempts verified disable rollback on
failure. Read timeouts can still retain stale feedback during operation, F5
acceptance is not confirmed, and disable is not yet verified on ordinary
shutdown. The current trajectory controller acts on the arm only. The mock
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
