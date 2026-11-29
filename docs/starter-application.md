# Starter application

This replaceable demonstration exercises the Python and C++ ROS 2 packages, virtual motor emulation, and the software delivery path. It does not implement a robot’s hardware integration, provide robot models, or launch a physics simulator. See the [Launchpad developer reference](launchpad.md) for build and test commands.

## Application architecture

The [bringup launch file](../src/arctos_bringup/launch/bringup_launch.py) starts separate Python and C++ processes. The packages share a ROS message contract on `heartbeat` (`std_msgs/msg/UInt64`). The Python node publishes an incrementing counter once a second. The C++ node subscribes and passes the sequence to a service that detects discontinuities. The bringup package declares dependencies on both application packages.

```mermaid
flowchart TD
    Bringup["arctos_bringup sets LAUNCHPAD_MODE"] --> PyMain["Python __main__.py"]
    Bringup --> CppMain["C++ main.cpp"]
    PyMain --> PyCompose["Python composition.py"]
    CppMain --> CppCompose["C++ composition.cpp"]
    PyCompose --> Publisher["HeartbeatNode"]
    CppCompose --> Subscriber["HeartbeatMonitorNode"]
    Publisher -->|heartbeat · UInt64| Subscriber
    Publisher --> Heartbeat["HeartbeatService"]
    Subscriber --> Monitor["HeartbeatMonitor service"]
```

- **Entry points and application owners.** The entry points establish and shut down the ROS context. Each composition root builds its process’s object graph, and its `Application` registers nodes and spins a single-threaded executor. Python also destroys its nodes and closes registered resources on shutdown.
- **Composition roots.** Put decisions about execution mode and concrete dependencies in `composition.py` or `composition.cpp`. Pass dependencies to nodes and services at construction so the same behavior can run against test doubles or production implementations.
- **Services and interfaces.** Services own application behavior and can run in tests without a ROS graph. The Python `MotorService` depends on the `Motor` protocol, and the demonstration `MotorDriver` depends on the `CanTransport` protocol. The C++ monitor node receives its ROS-independent service through constructor injection.
- **Adapters and nodes.** Device adapters handle protocol encoding and transport I/O. ROS nodes translate messages into service calls, publish results, and schedule periodic work. The emulator also has a ROS scheduling node so its protocol logic can be exercised separately.

## Simulation, hardware, and CAN

The launch argument `mode` accepts `sim` (the default) and `hardware`. Bringup exports it as `LAUNCHPAD_MODE` for both processes. Execution mode is independent of the image stage, so the production image can run the same simulation as the development environment.

In simulation, the Python composition root connects the driver to a stateful motor emulator using two in-process, queue-backed `VirtualCanTransport` endpoints. The emulator processes one pending command per timer callback. With no namespace applied, the motor ROS node receives `std_msgs/msg/Int32` commands on `/motor/command` and publishes available feedback on `/motor/feedback`.

```mermaid
flowchart LR
    Command["/motor/command"] --> Node["MotorNode"]
    Node --> Feedback["/motor/feedback"]
    Node --> Service["MotorService"]
    Service -->|Motor protocol| Driver["MotorDriver"]
    Driver <-->|CanTransport| Pair["Connected virtual CAN endpoints"]
    Pair <-->|CanTransport| Emulator["MotorEmulator"]
    Timer["EmulatorNode timer"] --> Emulator
```

| Component | Behavior |
| --- | --- |
| `CanFrame` and `CanTransport` | Represent classical CAN data frames with standard or extended IDs and up to eight payload bytes. The transport exposes `send`, `receive`, and `close`. |
| `VirtualCanTransport` | Transfers frames between paired endpoints in the Python process. It requires no kernel CAN interface and does not model arbitration, bus timing, or physical faults. |
| `SocketCanTransport` | Opens a raw Linux SocketCAN socket on a preconfigured physical CAN or kernel `vcan` interface. The adapter handles classical data frames. The starter does not wire it into either run mode. |
| `MotorDriver` and `MotorEmulator` | Use demo frame IDs `0x101` for position commands and `0x201` for feedback, each with a signed 32-bit little-endian payload. The emulator echoes the requested position. This protocol is incompatible with production motor protocols such as CANopen and MKS. |

The development toolchain includes `ip`, `candump`, `cansend`, and `cangen`. These tools operate on interfaces exposed by the Linux kernel. They cannot observe the Python queue-backed transport.

Before enabling hardware mode, the project must implement its actual device protocol, provision the CAN interface and bitrate, and give its deployment access to that interface through the appropriate network namespace and permissions. Wire the transport and resource cleanup into the Python composition root. Validate the configuration and device behavior on the intended robot before operating it. The supplied Compose file contains only the development service and has no physical CAN configuration. The current Python hardware branch raises `NotImplementedError`, and the C++ monitor uses the same implementation in both modes. The repository’s tests establish software behavior in emulation.

### Robot descriptions and simulation assets

Put URDF or Xacro descriptions in `src/arctos_description/urdf/`, semantic descriptions in `srdf/`, visual and collision geometry in `meshes/`, and alternative simulation models in `models/`. These directories start as placeholders. CMake installs their contents under `share/arctos_description` and excludes the placeholder files.

Resolve installed assets through the ROS package index using `ament_index_python.packages.get_package_share_directory` in Python or `ament_index_cpp::get_package_share_directory` in C++. Put system launch and configuration files in `arctos_bringup` and declare dependencies in the consuming package’s manifest. Project maintainers supply the robot model, choose and configure any physics simulator or planning stack, and integrate it into bringup. The default bringup does not start a simulator or load robot description assets.

## Extending or replacing the example

### Python

1. Put application logic under `src/arctos_application/arctos_application/services/` and write package-local unit tests under `src/arctos_application/test/`.
2. Define external dependency contracts under `interfaces/`, implement concrete dependencies in `adapters/` or `emulators/`, and assemble them in `composition.py`. Update the ROS layer under `nodes/` when topics, messages, or scheduling change.
3. Keep package metadata and ament resource registration in `setup.py`, `setup.cfg`, `resource/`, and `package.xml`. The `ament_python` package installs a console script named `heartbeat`. That executable starts the whole Python application, including the motor node in simulation.
4. Run `make format` and `make lint`, then `make build` and `make test`. Use `make sim` to exercise the installed application with the C++ monitor.

### C++

1. Keep ROS-independent logic in `src/arctos_cpp/src/services/` with headers under `include/arctos_cpp/services/`. Put ROS topics, timers, and message handling in `nodes/` within those source and include trees.
2. Add new targets and dependencies to the package’s `CMakeLists.txt` and declare their ROS dependency keys in `package.xml`. Follow the existing split between the standalone `heartbeat_monitor_service` library and the installed `heartbeat_monitor` executable.
3. Register tests under `if(BUILD_TESTING)` with `ament_add_gtest`. Rebuild with `make build` and run `make check`, `make analyze`, and `make test`.
