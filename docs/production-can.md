# Production CAN communication

```text
ros2_control ArctosInterface
  ├── MKS codec and joint/motor conversions
  ├── MKS transaction client
  │     └── CanTransport
  │           ├── SocketCanTransport
  │           └── UdpCanTransport ── IPv4 UDP ── virtual CAN broker
  └── Transport configuration and ownership
```

The hardware plugin owns the selected transport from configure until cleanup,
shutdown, or error. The generic `arctos_can` library transports Classical CAN
data frames with standard or extended identifiers. Both adapters use
`arctos_can::CanFrame`, and the production codec uses this same representation.
MKS accepts standard IDs, validates DLC and checksums, and retains the
existing command bytes, signed decoding, and unit conversions. SocketCAN
filters non-data frames, and the UDP codec validates the datagram envelope.
The relocated SocketCAN adapter is based on Garrett Sylvia's MIT-licensed
implementation.

## Select a transport

Set `can_transport` explicitly in the ros2_control `<hardware>` parameters.

| Selection | Required parameters |
|---|---|
| `socketcan` | `can_interface` with a Linux CAN network interface name |
| `udp` | `can_broker_host` with a numeric unicast IPv4 address and `can_broker_port` in 1–65535 |

Parameters for the other transport are rejected. Validation happens before
opening a transport. UDP configuration succeeds only after the broker
acknowledges registration. A failed configure releases its socket and reports
an error. Neither path falls back to the other.

The launch defaults to GenericSystem. `make sim BACKEND=can` starts the
loopback broker and six-motor emulator before launching the production plugin
with UDP parameters. Hardware mode remains explicitly selected and stages the
SocketCAN plugin unconfigured. For offline inspection of the UDP configuration,
expand the installed Xacro after building:

```sh
xacro "$(ros2 pkg prefix --share arctos_description)/urdf/arctos.xacro" \
  use_mock_hardware:=false can_transport:=udp \
  can_broker_host:=127.0.0.1 can_broker_port:=29500
```

This prints URDF. UDP launch orchestration belongs to a later work package.

## Transactions and errors

The MKS client sends the encoded request through the selected transport. It
uses a steady-clock deadline starting before send. Every receive gets only the
remaining budget, rounded up to the adapter's milliseconds. The client checks
the absolute deadline again on return. Unrelated IDs and commands, extended IDs,
invalid checksums, and malformed payloads are ignored. Position and speed replies
must meet the existing decoders' exact DLC requirements. Enable feedback retains
the existing command and checksum validation without assigning new meaning to
its status bytes.

A matching response returns a frame. An elapsed deadline returns an empty
optional. Invalid parameters or lifecycle state and socket failures propagate
as exceptions from the communication layer. The plugin catches these at the
ROS callback boundary, logs them, and returns an error. Activation requires a
positive documented F3 acknowledgement, a positive 3A enabled-state reply and
valid 31 encoder feedback for each motor before setting initial command state.
If any stage fails, it attempts reverse-order disable and confirms the disabled
state with F3 and 3A. A failed acknowledgement or state query is logged as
unconfirmed. During ordinary deactivation, disable remains a best-effort send.

MKS replies have no transaction ID. A late or duplicate reply for a different
ID or command is ignored. A matching old reply can satisfy a later request
within that later request's deadline. Request serialization and deadline
checks do not resolve this ambiguity. UDP retains its existing delivery,
membership, and timing limits. See [the virtual bus protocol](virtual-can.md).

## Reproduce the isolated verification

From the Launchpad development terminal with the rebuilt overlay sourced:

```sh
make build
source /usr/local/bin/launchpad-env.sh
launchpad-pytest -v tests/integration/test_mks_udp.py
make test
```

The plugin integration test starts a Python broker and scripted responder on
ephemeral loopback ports. It checks the production request bytes, decoded
feedback, timeout, and Linux UDP socket-error propagation. It loads the
installed plugin with pluginlib and exercises its UDP configuration and
one joint's command and feedback paths with predetermined replies. It also
checks cleanup, reopening and rejection of invalid config or a silent broker.
Stateful emulator tests additionally cover accepted startup, nonzero encoder
synchronization, rejection, partial activation rollback, delayed readiness,
missing acknowledgements and unavailable encoder feedback. Full stack CAN SIL
tests live in `tests/integration/test_can_sil_bringup.py`.

The codec tests characterize Garrett's implementation and its wire bytes.
Physical CAN I/O, motor calibration, firmware conformance, and commissioning
remain open. The CAN SIL emulator exposed an activation defect: the plugin
reported activation success when an enable command was rejected and could
synchronize fallback joint positions without fresh encoder feedback. Activation
now requires a valid enable acknowledgement, enabled-state query and initial
encoder reply for every motor; failure triggers reverse-order disable and
verification. Other production policies needing later fault-injection review
include transient stale values during the configured feedback tolerance, F5
motion acceptance not observed by the write path, and duplicate-target
suppression. Three consecutive missed samples now fault `read()` with a motor
and channel diagnostic. Deactivation/error/shutdown attempt every configured
disable and query enabled state; lost acknowledgement with a confirmed `3A=0`
is distinguished from unknown or still-enabled state.
Sequential blocking transactions can still overrun the controller update
period under container and visualization load. The protocol description
documents F5 response status 1 as accepted, 2 as completed, and 0 as rejected.
The plugin still sends F5 without synchronously waiting for those replies:
doing so would add sequential blocking to every changed target, and the existing
transaction client filters unrelated asynchronous replies without correlation
IDs. The emulator demonstrates rejection via a stationary/stalled state, but
the production plugin does not yet report that rejection as a write failure.

The [stateful emulator](mks-emulator.md) exercises the installed six-axis
plugin. [ARCTOS runtime](arctos-runtime.md) documents full CAN SIL bringup,
trajectory and MoveIt scenarios, along with the measured timing limitations.
