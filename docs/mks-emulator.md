# Stateful MKS emulator

```text
UDP CAN broker ← CanTransport → MksBus → configured MksMotor instances
                                    ├── device request and reply codec
                                    └── deterministic shaft model
```

The device codec is independent of the C++ encoder. See the
[MKS protocol and conformance reference](hardware/mks_can_protocol.md) for
supported bytes, manual sections, corrections and production differences.
This work uses the published CAN V1.0.9 text from Makerbase's repository history
and Garrett Sylvia's checked-in reference. The vendor PDF remains outside this repository.

## Device and motion model

The nominal profile represents a commissioned, calibrated bus FOC drive.
Startup delay is zero by default. A configured delay models a silent booting
device. Once ready it remains disabled until a valid enable succeeds.
Configuration can supply a nonzero starting coordinate relative to an
established zero reference. The default startup coordinate is zero.

Only ready, enabled, nonstalled devices accept motion. The stall fault triggers
on a move, stops the shaft, latches stall and disables the virtual driver
(the stall-protection profile). A rejected-enable device retains its disabled
state and can answer polls. A silent device models disconnection and processes
no commands. Zeroing works while stationary and moves the reference without
moving the shaft. Disable and emergency stop cancel pending motion immediately.
A new valid target replaces the old move without completing the old target.
Calibration, physical homing, group or broadcast, flash writes, limit switches,
and wire-time settings changes are outside this profile. Malformed and
unsupported requests are discarded. Supported requests that fail device-state
checks return the documented failure status when command replies are enabled.

The shaft stores continuous encoder counts and signed RPM. Position and speed
are quantized at the response boundary. Model steps approximate the vendor's
ramp with a continuous slope of 1 RPM per
`(256 - acceleration) * 50 microseconds`. Zero acceleration selects an immediate
speed change. The model estimates a braking speed from the remaining distance,
integrates in steps of at most 2 ms, and stops at the target without overshoot.
After a speed decrease or direction reversal, a ramped motor first decelerates.
The FOC profile assumes the manual's speed scaling at 16/32/64 subdivisions.
Positive RPM follows increasing coordinates. Physical CW/CCW and calibration
remain unverified. This is a kinematic approximation at the shaft, with no
load, inertia, electrical response or bus arbitration.

The standalone process advances every motor against a monotonic clock on
traffic and on idle receive timeouts. Finishing a move can emit an unsolicited
F5 completion. Device configuration can disable immediate and asynchronous
motion status. A fully silent device also suppresses telemetry.

## Standalone use

Build and source the Launchpad overlay. Run the broker and emulator in
separate terminals in the same container.

```sh
make build
source /usr/local/bin/launchpad-env.sh
ros2 run arctos_application virtual_can_broker --port 29500
```

```sh
source /usr/local/bin/launchpad-env.sh
urdf="$(mktemp)"
xacro "$(ros2 pkg prefix --share arctos_description)/urdf/arctos.xacro" \
  use_mock_hardware:=false can_transport:=udp \
  can_broker_host:=127.0.0.1 can_broker_port:=29500 >"$urdf"
ros2 run arctos_application mks_motor_emulator --urdf "$urdf" --broker-port 29500
```

The emulator extracts IDs 1 through 6 from the active production Xacro
expansion. Gear ratios and inversion remain production joint-to-motor
conversion inputs. The active mapping is X/Y/Z/A/B/C to IDs 1–6, with ratios
13.5, 150, 150, 48, 67.82 and 67.82 and all six inversion flags false. The
emulator reads the IDs only. These settings do not establish physical calibration. Standalone experiments
can supply repeated `--motor-id` options in place of `--urdf`. IDs must be unique
and in 1 through 2047.

An optional `--config` JSON file supplies overrides keyed by decimal motor ID.
For example, `{"1":{"initial_counts":4096},"2":{"stall_on_move":true}}`.
Other settings include `startup_delay` in seconds and boolean flags
`reject_enable`, `suppress_enable_ack`, `silent`, `suppress_position`,
`stall_on_move`, `command_replies`, and `completion_replies`. For motion fault
tests, `drop_position_responses_after_move` drops a bounded count of position
replies after the next accepted move; `silence_after_move_delay` suppresses all
responses after that many elapsed seconds. A silent device models a broken
communication path; a stalled device continues answering state queries with
stationary feedback. These targeted inputs are deterministic fault fixtures,
not a general scheduling system.

## Installed production-plugin demonstration

```sh
make build
source /usr/local/bin/launchpad-env.sh
launchpad-pytest -s -v tests/integration/test_mks_udp.py -k 'stateful_emulator or emulator_bus'
```

The isolated plugin tests cover nonzero encoder synchronization, intermediate
motion feedback, rejected enablement, lost enable acknowledgement after
acceptance, partial rollback, delayed readiness, missing initial encoder
feedback, transient feedback loss and recovery, sustained communication loss,
mechanical stall, and verified shutdown disablement. The runtime guide records
the feedback freshness threshold and full-stack timing measurements.

The isolated probe measures 200 position transactions and 200 twelve-query,
six-motor reads. The full launch also records joint-state publication rate and
controller-manager overruns. These local ARM64 UDP measurements do not
establish real-time scheduling or physical CAN performance.
