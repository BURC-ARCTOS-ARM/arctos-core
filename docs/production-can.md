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

The existing launch still defaults to GenericSystem. Its explicit hardware
mode generates SocketCAN configuration and stages the plugin unconfigured.
For offline inspection of the future UDP configuration, expand the installed
Xacro after building:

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
ROS callback boundary, logs them, and returns an error. During deactivation,
it attempts each disable send even if an earlier send fails. A successful send
indicates socket acceptance only.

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

The integration test starts a Python broker and scripted responder on
ephemeral loopback ports. It checks the production request bytes, decoded
feedback, timeout, and Linux UDP socket-error propagation. It loads the
installed plugin with pluginlib and exercises its UDP configuration and
one joint's command and feedback paths with predetermined replies. It also
checks cleanup, reopening and rejection of invalid config or a silent broker.
The responder has no motor state or dynamics.

The codec tests characterize Garrett's implementation and its wire bytes.
Physical CAN I/O, motor calibration, firmware conformance, and commissioning
remain open. Pre-existing production policies to exercise with the forthcoming
emulator include activation after missing replies, fallback position at
activation, stale feedback on read timeouts, unconfirmed F5 acceptance,
duplicate-target suppression, and unconfirmed disable. A local disable send
failure is now reported, but the driver does not confirm motor disable or roll
back an interrupted activation. Sequential blocking transactions can still
overrun the controller update period.

The [stateful emulator](mks-emulator.md) also exercises the installed six-axis
plugin over UDP while keeping the normal bringup unchanged.
