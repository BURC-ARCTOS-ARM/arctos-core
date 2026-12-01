# MKS SERVO42D/57D CAN protocol

Original protocol notes by Garrett Sylvia, targeting firmware V1.0.9.
Verified subset and corrections below use Makerbase's [CAN User Manual V1.0.9](https://github.com/makerbase-motor/MKS-SERVO42D-57D/blob/34d6940845a5e6b7742238e2ac57401488f90920/User%20Manual/V1.0.9/MKS%20SERVO42%2657D_CAN%20User%20Manual%20V1.0.9.pdf).
Page numbers refer to that revision. All frame examples are hex.

## How a frame works

```
01 30 31
│  │  └─ checksum: (0x01 + 0x30) & 0xFF = 0x31
│  └─ command code 30: read encoder
└─ CAN ID 1: which driver (the CAN identifier, not a data byte)
```

- **CAN ID:** each driver has one, 1–2047 (default `01`). ID `00` broadcasts to all drivers.
- **Command code:** the first data byte. It says what to do.
- **Parameters:** any bytes between the code and the checksum. Multi-byte values are big-endian.
- **Checksum:** the CAN ID plus every data byte before it, keeping the low 8 bits.
- **Reply:** the driver answers with its ID, the same code, a result, and a checksum. Broadcast and group commands get no reply.

Bus: standard 11-bit IDs, 500 kbit/s by default.

## Get one motor moving

### 1. Wire one driver

```
 PC ──USB── CANable          Driver (42D or 57D)       12–24 V supply
            CAN_H ─────────── CAN_H
            CAN_L ─────────── CAN_L
            GND ───────────── GND ─────────────────── −
                              V+ ──────────────────── +
```

One driver on a short cable doesn't need a 120 Ω terminator.

### 2. Set up the driver on its screen menu

| Menu item | Setting |
|---|---|
| `CAL` | Run once with nothing attached to the shaft |
| `Mode` | `SR_vFOC` (CAN control) |
| `CanRate` | `500K` |
| `CanID` | `01` |

### 3. Open the CANable

Use cangaroo at 500 kbit/s. The MKS CANable v2.0 needs its slcan firmware for cangaroo.

### 4. Send these frames in order

| Step | Send | Effect | Expected reply |
|---|---|---|---|
| 1 | `01 31 32` | Read the position (checks the link) | CAN ID 1, eight payload bytes beginning with `31` |
| 2 | `01 83 03 E8 6F` | Set current to 1000 mA | `01 83 01 85` |
| 3 | `01 F3 01 F5` | Enable the motor | `01 F3 01 F5` |
| 4 | `01 F6 00 3C 02 35` | Spin forward at 60 RPM | `01 F6 01 F8` |
| 5 | `01 F6 00 00 02 F9` | Ramp to a stop | `01 F6 02 F9` when stopped |
| 6 | `01 92 93` | Call this position zero | `01 92 01 94` |
| 7 | `01 F5 00 3C 02 00 40 00 74` | Turn to 1 revolution | `01 F5 01 F7`, then `01 F5 02 F8` |
| 8 | `01 F5 00 3C 02 00 00 00 34` | Turn back to zero | `01 F5 01 F7`, then `01 F5 02 F8` |
| 9 | `01 F3 00 F4` | Disable the motor | `01 F3 01 F5` |

The documented emergency-stop request is CAN ID 1 with payload `F7 F8` (see §9.2.3).

Step 4, spin at a speed:

```
01 F6 00 3C 02 35
│  │  └─┬─┘ │  └─ checksum
│  │    │   └─ acc: 2 (ramp rate; 00 = no ramp)
│  │    └─ 0x003C → direction 0 (forward), speed 60 RPM
│  └─ F6: speed mode
└─ CAN ID 1
```

Step 7, go to a position:

```
01 F5 00 3C 02 00 40 00 74
│  │  └─┬─┘ │  └──┬───┘ └─ checksum
│  │    │   │     └─ target: 0x004000 = 16,384 counts = 1 revolution from zero
│  │    │   └─ acc: 2
│  │    └─ speed: 0x003C = 60 RPM
│  └─ F5: absolute move in encoder counts
└─ CAN ID 1
```

Reply to step 7:

```
01 F5 02 F8
│  │  │  └─ checksum
│  │  └─ status 02: move complete (01 started, 00 failed, 03 hit a limit)
│  └─ F5: the command this reply is for
└─ CAN ID 1
```

If nothing replies, check that the bit rate, CAN ID, and mode match step 2, and that CAN_H and CAN_L aren't swapped.

---

## Advanced reference

From here on, diagrams label only the command code and parameters.

### Units

| Quantity | Unit |
|---|---|
| Encoder position | 16,384 counts per motor revolution (`4000`) |
| Microstep position | 3200 per revolution at 16 microsteps (`C80`) |
| Speed | RPM, 0–3000 |
| Acceleration `acc` | 0–255. Speed changes 1 RPM every (256 − `acc`) × 50 µs. `0` = no ramp. |

| Mode | Maximum speed |
|---|---|
| `SR_OPEN` | 400 RPM |
| `SR_CLOSE` | 1500 RPM |
| `SR_vFOC` | 3000 RPM |

Speeds are calibrated for 16, 32, or 64 microsteps. At other settings, actual speed = set speed × 16 ÷ microsteps.

### Motion commands

| Code | Moves | Target |
|---|---|---|
| `F6` | At a speed until stopped | None, or a run time |
| `FD` | Relative distance in microsteps | uint24 |
| `FE` | To an absolute microstep position | int24 |
| `F4` | Relative distance in encoder counts | int24 |
| `F5` | To an absolute encoder position | int24 |

Signed targets span ±8,388,607 counts, about ±512 motor revolutions.

`FE` and `F5` need a zero first, from `92` or homing. Without one, zero is the power-on position. `F5` accepts a new target mid-move.

#### Direction and speed in `F6` and `FD`

```
   0x81      0x40
1000 0001  0100 0000
│└┬┘ └┬─┘  └───┬───┘
│ │   └────────┴─ speed = 0x140 = 320 RPM
│ └─ reserved (000)
└─ direction: 1 = reverse (0 = forward)
```

The manual calls `0` CCW and `1` CW, but its examples disagree. Check on your hardware.

#### `F6` with a run time

```
01 F6 01 40 02 00 01 F4 2F
   │  └─┬─┘ │  └──┬───┘
   │    │   │     └─ run time: 0x0001F4 = 500 × 10 ms = 5 s
   │    │   └─ acc: 2
   │    └─ 0x0140 → forward, 320 RPM
   └─ F6: speed mode
```

`01 FF C8 C8` saves the running `F6` command and repeats it at every power-on. `01 FF CA CA` turns that off.

#### `FD` relative microsteps

```
01 FD 01 40 02 00 FA 00 3B
   │  └─┬─┘ │  └──┬───┘
   │    │   │     └─ distance: 0x00FA00 = 64,000 microsteps = 20 rev at 16 microsteps
   │    │   └─ acc: 2
   │    └─ 0x0140 → forward, 320 RPM
   └─ FD: relative move in microsteps
```

#### `FE` absolute microsteps

```
01 FE 02 58 02 00 0C 80 E7
   │  └─┬─┘ │  └──┬───┘
   │    │   │     └─ target: 0x000C80 = 3200 microsteps = 1 rev at 16 microsteps
   │    │   └─ acc: 2
   │    └─ speed: 0x0258 = 600 RPM
   └─ FE: absolute move in microsteps
```

#### `F4` relative encoder counts

```
01 F4 02 58 02 FF C0 00 10
   │  └─┬─┘ │  └──┬───┘
   │    │   │     └─ distance: 0xFFC000 = −16,384 counts = 1 rev backward
   │    │   └─ acc: 2
   │    └─ speed: 0x0258 = 600 RPM
   └─ F4: relative move in encoder counts
```

The manual prints this frame's checksum as `09`. The correct value is `10`.

#### Stopping a move

Send the same code with speed `0` and target `0`:

```
01 F5 00 00 02 00 00 00 F8
   │  └─┬─┘ │  └──┬───┘
   │    │   │     └─ target: 0
   │    │   └─ acc 2: ramp down (00: stop at once)
   │    └─ speed: 0
   └─ F5: same code as the running move
```

| Frame | Effect |
|---|---|
| `01 F7 F8` | Emergency stop request documented in V1.0.9 §9.2.3. |
| `01 F7 01 F9` | Legacy variant in Garrett's notes and the production helper. V1.0.9 does not establish priority semantics for it. |

Avoid immediate and emergency stops above 1000 RPM.

### Homing

| Method | Needs | Set up with |
|---|---|---|
| Set zero here | Nothing | `92` |
| Home switch | Switch on `IN_1` | `90` mode `00` |
| Hard stop | Solid mechanical stop | `90` mode `01`, `94` |
| Single turn at power-on | Nothing; zero within one motor turn | `90` mode `02`, `9A` |

#### `90` homing setup

```
01 90 00 00 00 64 00 00 F5
   │  │  │  └─┬─┘ │  │
   │  │  │    │   │  └─ mode 00: home switch (01: hard stop, 02: single turn)
   │  │  │    │   └─ limits 00: off (01: on)
   │  │  │    └─ speed: 0x0064 = 100 RPM
   │  │  └─ direction 00: CW (01: CCW)
   │  └─ trigger 00: switch reads low when closed (01: high)
   └─ 90: homing setup
```

#### `94` hard-stop parameters

```
01 94 00 00 20 00 02 58 0F
   │  └────┬────┘ └─┬─┘
   │       │        └─ current: 0x0258 = 600 mA (torque used to find the stop)
   │       └─ back-off: 0x00002000 = 8192 counts = 180°
   └─ 94: hard-stop homing parameters
```

#### `9A` single-turn power-on homing

```
01 9A 02 01 02 00 A0
   │  │  │  │  └─ direction 00: CW (01: CCW)
   │  │  │  └─ speed 02 (00 slowest to 04 fastest)
   │  │  └─ zero 01: store the current angle (00: clear, 02: keep)
   │  └─ mode 02: nearest (00: off, 01: fixed direction)
   └─ 9A: single-turn power-on homing
```

#### Running homing

| Frame | Effect |
|---|---|
| `01 91 00 92` | Run the homing method set by `90` |
| `01 91 01 93` | Move straight to the stored zero |
| `01 92 93` | Call the current position zero |

After you first turn on limits or change limit settings, run `91` once.

### Configuration

| Frame | Sets |
|---|---|
| `01 80 00 81` | Calibrate the encoder, with no load |
| `01 82 05 88` | Mode `05` `SR_vFOC` (`03` `SR_OPEN`, `04` `SR_CLOSE`; `00`–`02` are pulse-input modes) |
| `01 84 10 95` | Microsteps: `10` = 16 |
| `01 8A 02 8D` | Bit rate: `00` 125K, `01` 250K, `02` 500K, `03` 1M |
| `01 9B 04 A0` | Holding current: `04` = 50% (`00` = 10% … `08` = 90%) |
| `01 88 01 8A` | Overcurrent stall protection: `01` on, `00` off |
| `01 89 01 8B` | 256-microstep smoothing: `01` on, `00` off |
| `01 87 01 89` | Screen auto-off: `01` on, `00` off |
| `01 8F 01 91` | Button lock. The manual's labels for `00` and `01` are unclear. |
| `01 3D 3E` | Clear a stall |
| `01 3F 40` | Restore factory settings. Calibration is kept. |
| `01 41 42` | Restart the driver |

#### `83` current

```
01 83 07 D0 5B
   │  └─┬─┘
   │    └─ current: 0x07D0 = 2000 mA (max 3000 on 42D, 5200 on 57D)
   └─ 83: set working current
```

`01 83 07 D0 00 5B` applies the current without saving it.

#### `8B` CAN ID and `8D` group ID

```
01 8B 00 02 8E
   │  └─┬─┘
   │    └─ new ID: 0x0002
   └─ 8B: set CAN ID (the driver answers on ID 2 afterward)
```

```
01 8D 00 50 DE
   │  └─┬─┘
   │    └─ group ID: 0x0050
   └─ 8D: set group ID
```

#### `95` position-reached threshold

```
01 95 01 00 C8 5F
   │  │  └─┬─┘
   │  │    └─ threshold: 0x00C8 = 200 (65,535 = 360°)
   │  └─ 01: on (00: off)
   └─ 95: a move reports complete only within this error
```

#### `98` heartbeat timeout

```
01 98 00 00 03 E8 84
   │  └────┬────┘
   │       └─ timeout: 0x000003E8 = 1000 ms (0 = off)
   └─ 98: stop the motor if no command arrives in time
```

#### `9D` position-error protection

```
01 9D 01 00 14 36 B0 99
   │  │  └─┬─┘ └─┬─┘
   │  │    │     └─ error limit: 0x36B0 = 14,000 = 180° (28,000 = 360°)
   │  │    └─ window: 0x0014 = 20 × 15 ms = 300 ms
   │  └─ 01: on (00: off)
   └─ 9D: position-error stall protection
```

#### `96`/`97` PID gains

```
01 96 00 00 DC 00 64 D7
   │  │  └─┬─┘ └─┬─┘
   │  │    │     └─ Ki: 0x0064 = 100 (default)
   │  │    └─ Kp: 0x00DC = 220 (default)
   │  └─ 00: Kp and Ki (01: Kd and Kv)
   └─ 96: FOC-mode gains (97: closed-loop-mode gains)
```

The manual advises against changing the factory gains.

#### `8C` reply behavior

```
01 8C 01 01 8F
   │  │  └─ YY 01: also reply when a move finishes (00: don't)
   │  └─ XX 01: immediate command status (00: suppress; F1 remains pollable)
   └─ 8C: reply behavior
```

#### `4C` checksum method

| Frame | Effect |
|---|---|
| `01 4C 00 4D` | Sum checksum (default) |
| `01 4C 01 4E` | Checksum byte is always `6B` |

### Reading status

| Send | Reads | Reply data |
|---|---|---|
| `01 31 32` | Position | int48 encoder counts |
| `01 30 31` | Position with turn count | int32 turns, uint16 angle (0–`3FFF`) |
| `01 32 33` | Speed | int16 RPM |
| `01 33 34` | Microstep count | int32 |
| `01 39 3A` | Position error | int32, 51,200 = 360° |
| `01 F1 F2` | Run state | `00` query failed, `01` stopped, `02` accelerating, `03` decelerating, `04` full speed, `05` homing, `06` calibrating |
| `01 3A 3B` | Enabled | `01` yes, `00` no |
| `01 3E 3F` | Stalled | `01` yes, `00` no |
| `01 3B 3C` | Homing results | Two status bytes for single-turn and other zero return. Each uses `00` running, `01` done, `02` failed (§5.1.8). |
| `01 34 35` | I/O ports | Bit 0 `IN_1`, bit 1 `IN_2`, bit 2 `OUT_1`, bit 3 `OUT_2` |
| `01 38 39` | Voltage, current | uint16 mV, uint16 mA |
| `01 40 41` | Versions | Calibration flag, hardware, firmware, bootloader |

Position reply:

```
01 31 FF FF FF 09 3C 96 0A
   │  └───────┬───────┘
   │          └─ int48 0xFFFFFF093C96 = −16,171,882 counts ≈ −987 revolutions
   └─ 31: position
```

#### `00` read a setting

```
01 00 82 83
   │  └─ setting: 82 (mode)
   └─ 00: read a stored setting (reply FF FF if unsupported)
```

#### `01` periodic report

```
01 01 31 03 E8 1E
   │  │  └─┬─┘
   │  │    └─ interval: 0x03E8 = 1000 ms (0000 = off)
   │  └─ value to send: 31 (position)
   └─ 01: send a value on a timer
```

### I/O

| Port | 57D | 42D |
|---|---|---|
| `IN_1` | Home or left limit | Home or left limit |
| `IN_2` | Right limit | Not present; remap with `9E` |
| `OUT_1` | Stall output | Not present |

```
01 36 14 4B
   │  └─ 0x14 = 0001 0100 → OUT1_mask 01 (write OUT_1), OUT_1 = 1
   └─ 36: write outputs
```

| Bits | Field |
|---|---|
| 7–6 | `OUT2_mask`: `01` writes `OUT_2` |
| 5–4 | `OUT1_mask`: `01` writes `OUT_1` |
| 3 | `OUT_2` value |
| 2 | `OUT_1` value |

| Frame | Effect |
|---|---|
| `01 9E 01 A0` | Remap limits: left → `En`, right → `Dir`. Tie `COM` high. |
| `01 9F 00 A0` | 42D `IN_1` as input (`01`: output) |

### Multiple motors

#### Group move

```
50 FD 01 2C 64 00 0C 80 6A
│  │  └─┬─┘ │  └──┬───┘
│  │    │   │     └─ 0x000C80 = 3200 microsteps = 1 rev at 16 microsteps
│  │    │   └─ acc: 0x64 = 100
│  │    └─ 0x012C → forward, 300 RPM
│  └─ FD: relative move
└─ group ID 0x50: every driver in the group moves; none replies
```

#### Synchronized start

| Step | Frame | Effect |
|---|---|---|
| 1 | `00 4A 01 4B` | All drivers: hold motion commands until told to start |
| 2 | `01 F6 02 80 02 7B` | Driver 1: forward, 640 RPM. Replies status `05` (queued). |
| 3 | `02 FD 80 64 02 04 E2 00 CB` | Driver 2: reverse, 100 RPM, 320,000 microsteps. Replies `05`. |
| 4 | `00 4B 4B` | All drivers: start now |

On a large bus, repeat step 4 at about 1 ms intervals in case a driver misses it.

### Firmware update

| Frame | Effect |
|---|---|
| `00 50 02 52` | All drivers go silent (ignore everything but `50`) |
| `01 50 01 52` | Driver 1 restarts into boot mode |
| `00 50 03 53` | All drivers leave silent mode |


## V1.0.9 conformance of the exercised production path

| Manual | Subject | Production finding |
|---|---|---|
| p. 25, Part 4 | Standard ID metadata, DLC up to eight, byte-sum checksum including CAN ID | Agrees for MKS unicast. ID 0 is broadcast and replies are suppressed. The emulator's subset serves unicast only. |
| p. 27, §§5.1.2–5.1.3 | `31` returns signed 48-bit accumulated counts. `32` returns signed 16-bit RPM. Both requests have DLC 2 and responses have DLC 8 and 4 respectively. | Layouts and scaling agree. The `31` prose and examples disagree on which physical direction increases counts. The emulator uses signed coordinate velocity consistently. Physical direction remains unverified. |
| pp. 29, 50, 70, §§5.1.7, 5.4.3, 9.2.1 | `3A` enable, `3E` stall and `F1` run status | Emulator implements the three queries. The current automatic startup does not poll them. |
| p. 71, §9.2.2 | `F3` request DLC 3, argument 0/1, reply DLC 3 with success or failure | Request agrees. Activation now checks the F3 acknowledgement, `3A` enabled-state reply and initial encoder response. A lost F3 acknowledgement fails activation even if the following state query shows enabled; rollback then attempts disable and verifies state. |
| pp. 68–69, §9.1 and pp. 90–94, §11.4 | `F5` DLC 8, speed 0–3000 RPM, one-byte acceleration and signed three-byte target. Coordinates use 16,384 counts/turn and match `31`. | Serialization, signed target bounds and scaling agree for the commissioned bus FOC profile. Production sends F5 without checking acceptance or asynchronous completion. |
| pp. 90, 93–94, §11.4 | Zeroing note on p. 90 and power-on-zero fallback on pp. 93–94 | The default profile starts at power-on zero. A configured nonzero start represents an already commissioned coordinate offset. Mandatory fresh zeroing on every power cycle cannot be established from the two passages. |
| pp. 59–60, §§7.3.5–7.3.6 | `92` sets current coordinate to zero. `91` uses a configured return-to-zero method. | The emulator supports `92`. Active ARCTOS startup sends neither command and the robot description contains no homing configuration. Homing and fresh encoder calibration are outside this commissioned profile. |
| p. 71, §9.2.3 | `F7` DLC 2, response DLC 3 | Production F7 request helper now sends the parameterless manufacturer form. Independent golden vector: ID `01`, payload `F7 F8`. Emulator's STOP response remains a separate DLC-3 response. |
| p. 41, §5.2.12 | Reply policy controls immediate and asynchronous status | Production assumes replies for enable and telemetry. The emulator accepts reply settings at composition time. `F1` remains pollable with immediate replies disabled, as documented. Telemetry queries remain pollable as a simulation policy where suppression wording is ambiguous. |

The signed position example above corrects the decimal count. Its original checksum `0A` recalculates correctly. The p. 93 F5 ramped stop example prints nine payload bytes. The p. 92 layout establishes DLC 8. For CAN ID 1 and
acceleration 2 the payload is `F5 00 00 02 00 00 00 F8`. The p. 90 F5
±one-turn examples recalculate to `92` and `11` respectively. The p. 41
reply-mode example prints an oversized FD payload, so only its stated
response policy is used. These checks establish the software profile
against the publication. Installed firmware behavior remains unmeasured.
