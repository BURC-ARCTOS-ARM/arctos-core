# 🦾 ARCTOS

A Boston University Robotics Club (BURC) robotics project, powered by BURC Launchpad.

## Project overview

- **Purpose and scope** — Describe the robot, its users, and what the team plans to build.
- **Subsystems and deployment** — Record the planned hardware, software responsibilities, and deployment environment.

## Contributor quickstart

Clone this project repository and open its root. Install the host prerequisites in the
[Launchpad developer reference](docs/launchpad.md), then run:

```sh
make preflight
make setup
make build
make sim
```

Use `make help` for the command reference and `make ci` to run the software checks
before opening a pull request. Follow the developer reference to attach VS Code to
the development container.

## Current implementation

The [starter application](docs/starter-application.md) is a replaceable demonstration
of ROS 2 heartbeat communication and virtual motor emulation. Robot hardware is
unconfigured, model directories are empty, and bringup does not start a physics simulator.

## Maintainers

Boston University Robotics Club · burobotclub@gmail.com.
Record the project lead and subsystem owners here as the team assigns them.
