# ARCTOS

ARCTOS is a six-axis robot arm workspace on BURC Launchpad and ROS 2 Lyrical.
It includes GenericSystem simulation and CAN-level software-in-the-loop
simulation using the production MKS plugin and stateful virtual motors.

## Contributor quickstart

Start Docker Desktop or Docker Engine, then run these commands from the checkout:

```sh
make preflight
make setup
make build
make sim SCENARIO=joint_sweep
make sim BACKEND=can SCENARIO=joint_sweep
make sim BACKEND=can SCENARIO=multi_joint_sweep
make sim BACKEND=can SCENARIO=moveit_sweep
make sim BACKEND=can RVIZ=1 SCENARIO=multi_joint_sweep
make sim BACKEND=can RVIZ=1 SCENARIO=pick_and_place
make sim RVIZ=1 SCENARIO=figure8
```

The GenericSystem joint sweep moves the base by 0.15 radians from its measured
start. `BACKEND=can` launches a loopback broker and six stateful motors before
starting ROS. The same scenarios then execute through the production CAN
stack. `RVIZ=1` automatically selects a display backend; on macOS it starts
container-local RViz and opens the noVNC URL in the host's default browser.
The service is available at
`http://localhost:6080/vnc.html?autoconnect=true&resize=scale&path=websockify`.
Joint sweeps repeat until Ctrl+C. Use `DISPLAY_BACKEND=native|browser|virtual`
to override selection, or `OPEN_BROWSER=0` to suppress browser opening. No
XQuartz setup is needed for the default macOS path.
Use `make ci` to build and run the Launchpad quality gates and tests.

Physical bringup requires explicit selection with
`make run-hardware CAN_INTERFACE=can0` in a Linux environment with that interface.
The plugin starts unconfigured. Physical activation is a separate commissioning
step.

See the [ARCTOS runtime guide](docs/arctos-runtime.md) for package responsibilities,
macOS RViz setup, hardware limitations, provenance, and backend selection. See
the [Launchpad developer reference](docs/launchpad.md) for container workflows,
quality checks and deployment.

Maintained by the Boston University Robotics Club.
