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
```

The GenericSystem joint sweep moves the base by 0.15 radians from its measured
start. `BACKEND=can` launches a loopback broker and six stateful motors before
starting ROS. The same scenarios then execute through the production CAN
stack. Add `RVIZ=1` after configuring host display access.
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
