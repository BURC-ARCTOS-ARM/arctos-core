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
```

`make run` uses the same simulation defaults. `make sim SCENARIO=joint_sweep`
executes one bounded trajectory from measured joint positions and prints
`Joint sweep passed` after verifying the final feedback. It moves the base by
0.15 radians while holding the other five joints. The launch stays up for
inspection. Stop it with Ctrl-C. The installed production smoke test runs the
same scenario headlessly and stops the launch after verification.

Bringup validates mode and backend before starting ROS nodes. Its current
mapping is `sim → generic_system` and `hardware → socketcan`. It expands one
URDF for the selected backend. Robot state publisher publishes the description
for controller manager and publishes TF from joint states. Controller manager
loads GenericSystem or the production plugin and owns the hardware lifecycle.
The joint state broadcaster provides feedback, and MoveIt uses
`/arctos_controller/follow_joint_trajectory` to execute arm plans.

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

The installed GenericSystem trajectory and production smoke test have been
verified on ARM64. Native AMD64 production image validation remains pending.
Physical mode has been checked offline. Calibration and commissioning are
required before operating the physical arm.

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
plugin's configuration contract. The plugin enables motors on activation and
can continue after missing feedback. At the current 100 Hz target, serial
20 ms CAN query timeouts can overrun the loop. Confirm directions, homing,
offsets, achievable speeds, loop timing, startup, stop and fault response
before enabling physical hardware. The current trajectory controller acts on
the arm only. The mock reports gripper jaw states for visualization.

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
