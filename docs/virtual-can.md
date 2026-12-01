# Portable virtual CAN

A Python broker manages one IPv4 unicast UDP bus. The Python and C++ adapters
each own one UDP socket and use the broker as their only destination. The
broker forwards each valid frame from a registered endpoint to every other
registered endpoint. It has no ROS, robot, or device dependencies.

Start the installed broker in the Launchpad container after `make build`:

```sh
ros2 run arctos_application virtual_can_broker --host 127.0.0.1 --port 29500
```

The standalone module also runs with
`python3 -m arctos_application.emulators.can_broker`. Defaults are loopback
and port 29500. Pass `--port 0` for an ephemeral port. The broker prints
`READY <address> <port>` after binding and exits cleanly on SIGINT or SIGTERM.
Run participants in the same container for loopback access. To connect across
containers, explicitly use a reachable IPv4 bind address and a private
network. The broker trusts the network on which it listens.

## Participant API

Python uses the existing `CanTransport` contract and defaults to an ephemeral
loopback socket.

```python
from arctos_application.adapters.udp_can import UdpCanTransport
from arctos_application.interfaces.can_transport import CanFrame

with UdpCanTransport(("127.0.0.1", 29500)) as bus:
    bus.send(CanFrame(0x123, b"\x12\x34"))
    frame = bus.receive(0.5)
```

C++ consumers can use `find_package(arctos_can REQUIRED)` and link
`arctos_can::arctos_can`. This standalone ament library contains a device-neutral
frame type, transport interface, wire codec, and UDP adapter. Its runtime has
no ROS libraries or hardware dependencies.

```cpp
#include <chrono>
#include "arctos_can/udp_can.hpp"

arctos_can::UdpCanTransport bus({.port = 29500});
bus.send({.arbitration_id = 0x123, .dlc = 2, .data = {0x12, 0x34}});
const auto frame = bus.receive(std::chrono::milliseconds{500});
```

Both clients use numeric IPv4 addresses. They retry registration up to three
times by default, giving each attempt up to 250 ms. An exact acknowledgement
from the configured broker completes registration. Construction fails and
releases the socket when no acknowledgement arrives. Receive with a zero
timeout polls immediately. A positive timeout bounds the wait for a valid
frame, including when malformed messages arrive. Empty polls return Python
`None` or C++ `std::nullopt`. Close is idempotent and sends best-effort
deregistration before releasing the socket. Subsequent send and receive
operations raise errors. Use each socket from one thread at a time.

## Wire protocol

| Type | Message | Size |
|---|---|---|
| `01` | REGISTER | 1 byte |
| `02` | UNREGISTER | 1 byte |
| `03` | FRAME | 14 bytes |
| `04` | REGISTER_ACK | 1 byte |

FRAME offsets count from zero.

| Offset | Field |
|---|---|
| 0 | FRAME type `03` |
| 1–4 | Big-endian 32-bit identifier field. Bit 31 marks an extended ID. Bits 29 and 30 must be zero. The remaining bits encode the CAN ID. |
| 5 | DLC, from 0 through 8 |
| 6–13 | Eight payload bytes. Encoders zero unused bytes, and decoders ignore bytes past the DLC. |

Standard IDs must fit in 11 bits and extended IDs in 29 bits. Receivers discard
malformed lengths, invalid IDs, reserved flags, and DLCs above eight. The
broker registers the source IP and port, acknowledges repeat registrations,
ignores repeat deregistrations, and discards frames from unregistered senders.
Frames never loop back through the broker to their sending endpoint.

## Reproduce verification

From a Launchpad development terminal with the installed overlay sourced:

```sh
make build
launchpad-pytest -v tests/integration/test_virtual_can_interop.py
make ci
```

The integration test starts a standalone broker on an ephemeral port, a C++
participant, and a Python observer process. The test process acts as another
Python participant. It exchanges standard and extended frames in both
directions, checks the observer's copies, and exercises a peer leaving and a
new peer joining. CTest runs the separate C++ wire and transport tests. All
tests use ordinary loopback UDP and run without a ROS graph.

## Limits and hardware integration boundary

UDP can lose, duplicate, or reorder messages. A participant that crashes or
loses its deregistration packet can leave a stale registry entry until broker
restart. The broker implements neither participant expiry nor automatic
reconnection. There is no authentication, physical arbitration, electrical
model, or precise bus timing.

`arctos_can::CanFrame` is the proposed shared transport representation. In
the next work package, adapt Garrett's standard-ID `MksCanFrame` at the MKS
codec boundary, then have SocketCAN and UDP share the neutral transport
contract. Keep checksum and reply matching in one MKS layer above the
selected transport. The production plugin and its existing SocketCAN path
are unchanged in this work package.
