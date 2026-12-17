# Pi ↔ Arduino Serial Protocol

Implemented in `robot_arm/hardware/protocol.py` (Pi),
`firmware/arm_firmware/protocol.{h,cpp}` (Arduino) and mirrored in
`robot_arm/hardware/sim_arduino.py` (simulator). **Protocol version = firmware
MAJOR version** (currently 2). Change the protocol incompatibly → bump the
major version in `config.h` *and* `firmware.expected_major_version` in
`arm.yaml`.

Version 2 changed the meaning of `LIM`'s last value from the joint's *home*
angle to its *rest* angle (see below). Same fields, different meaning: exactly
the kind of change the major version exists for. A Pi expecting 2 refuses
firmware 1.x with "re-flash the Arduino" rather than misreading it.

## Physical layer

USB serial, **115200 baud**, 8N1. The Uno resets when the port is opened
(DTR line), so the Pi waits for the `BOOT` message before talking.

## Framing

Every message is one line of printable ASCII:

```text
$MOVE,17,90.0,45.0,120.0,90.0,800*1D\n
│└──────────── body ──────────────┘│└┤
start                              │ checksum = XOR of every body byte, 2 uppercase hex digits
                                   separator
```

* `$` starts a frame. A receiver that sees `$` discards any partial frame
  and starts fresh, which is how it resynchronises after noise.
* Fields are comma-separated. Fields may not contain `$ * , \r \n`.
* Angles are degrees with one decimal. Integers are plain decimal.
* A line with a bad checksum is **silently dropped** by the Arduino (the Pi
  will time out waiting for an ACK) and counted as `bad_lines` by the Pi.

Computing a checksum by hand (Python):

```python
from functools import reduce
body = b"MOVE,17,90.0,45.0,120.0,90.0,800"
print(f"${body.decode()}*{reduce(lambda a, b: a ^ b, body):02X}")   # $MOVE,...,800*1D
```

## Pi → Arduino commands

Every command's second field is a **sequence number** (`seq`), an unsigned
32-bit integer that the Pi increments per command. The Arduino replies to
every command with exactly one `ACK,seq` or `NAK,seq,REASON`.

| Command | Arguments | Allowed in firmware state | Effect |
|---|---|---|---|
| `HELLO` | – | any | Replies `INFO`, one `LIM` per joint, then `ACK` |
| `ATTACH` | – | not `EST`/`FLT` | Start servo pulses at current positions (after a reboot: the rest pose); `DET` → `RDY` |
| `DETACH` | – | any | Stop pulses (servos go **limp**); → `DET` unless latched |
| `MOVE` | `a0,…,a(N-1),duration_ms` | `RDY`, `MOV` | Smooth move of all joints; → `MOV` |
| `STOP` | – | any | Freeze all joints where they are; `MOV` → `RDY` |
| `ESTOP` | – | any | Freeze + latch `EST`; `MOVE`/`ATTACH` refused until `CLEAR` |
| `CLEAR` | – | any | Clear an `EST`/`FLT` latch → `RDY` (or `DET` if detached) |
| `PING` | – | any | Heartbeat. Just feeds the watchdog |

**Any** valid (checksum-correct) command feeds the watchdog, not just `PING`.

### NAK reasons

| Reason | Meaning |
|---|---|
| `ARGS` | Wrong number of fields or a field that isn't a number |
| `STATE` | Not allowed in the current firmware state |
| `LIMIT` | A `MOVE` angle is outside the firmware's hard limits (nothing moved) |
| `UNKNOWN` | Unrecognised command name |

`MOVE` is **all-or-nothing**: every angle is validated before any joint
starts moving.

## Arduino → Pi messages

| Message | Fields | When |
|---|---|---|
| `BOOT` | `firmware_version` | Once, at the end of `setup()` |
| `INFO` | `firmware_version, num_joints` | Reply to `HELLO` |
| `LIM` | `joint, min_deg, max_deg, rest_deg` | Reply to `HELLO`, one per joint. `rest_deg`: where the firmware assumes the joint is at power-up, so what it holds on the first `ATTACH` |
| `ACK` | `seq` | Command accepted |
| `NAK` | `seq, reason` | Command refused |
| `TEL` | `state, fault, last_move_seq, moving, a0, …, a(N-1)` | Every 50 ms (20 Hz) |
| `LOG` | `text` | Free-text diagnostics (logged by the Pi at INFO) |

### Telemetry fields

| Field | Values |
|---|---|
| `state` | `DET` detached · `RDY` ready · `MOV` moving · `EST` e-stopped · `FLT` faulted |
| `fault` | `0` none · `1` watchdog |
| `last_move_seq` | `seq` of the last **accepted** `MOVE` (0 after boot) |
| `moving` | `1` if any joint is still interpolating |
| `a0…` | **Commanded** joint angles (servos have no position sensor) |

The Pi considers a move finished only when `last_move_seq` equals *that
move's* seq **and** `moving` is `0`. Checking `moving` alone would be fooled
by a telemetry frame sent just before the `MOVE` was processed.

## Timing

| Constant | Value | Where |
|---|---|---|
| Motion update | 20 ms (50 Hz) | `MOTION_INTERVAL_MS` |
| Telemetry | 50 ms (20 Hz) | `TELEMETRY_INTERVAL_MS` |
| Firmware watchdog | 500 ms without a valid command while `RDY`/`MOV` → `FLT` | `WATCHDOG_TIMEOUT_MS` |
| Pi heartbeat | every 100 ms | `safety.heartbeat_interval_s` |
| Pi telemetry timeout | 500 ms → `COMM_TIMEOUT` fault | `safety.telemetry_timeout_s` |
| Pi ACK timeout | 300 ms | `serial.command_timeout_s` |

## Sequences

### Startup handshake

```mermaid
sequenceDiagram
    participant Pi
    participant Ard as Arduino
    Pi->>Ard: (open port → Uno resets)
    Note over Ard: bootloader ~1-2 s
    Ard-->>Pi: $BOOT,2.0.0*08
    Pi->>Ard: $HELLO,1*5F
    Ard-->>Pi: $INFO,2.0.0,4*08
    Ard-->>Pi: $LIM,0,5.0,175.0,90.0*69  (…one per joint)
    Ard-->>Pi: $ACK,1*54
    Note over Pi: verify version, joint count,<br/>arm.yaml limits ⊆ firmware limits,<br/>firmware rest pose = arm.yaml park pose
    Pi->>Ard: $CLEAR,2*47
    Ard-->>Pi: $ACK,2*..
    Pi->>Ard: $ATTACH,3*14
    Ard-->>Pi: $ACK,3*..
    Ard-->>Pi: $TEL,RDY,0,0,0,90.0,140.0,40.0,90.0*13   (holding the rest pose)
    Pi->>Ard: $MOVE,4,90.0,90.0,90.0,90.0,3750*24   (homing, slowly)
```

### Watchdog

```mermaid
sequenceDiagram
    participant Pi
    participant Ard as Arduino
    Pi->>Ard: $PING,5*09
    Note over Pi: Pi crashes / hangs / cable pulled
    Note over Ard: 500 ms with no valid command
    Ard->>Ard: stop all joints (HOLD position), state FLT
    Ard-->>Pi: $LOG,watchdog - no command from Pi - holding position*52
    Ard-->>Pi: $TEL,FLT,1,17,0,90.0,45.0,120.0,90.0*36
    Note over Pi: (after restart) HELLO → CLEAR → ATTACH → home
```

## Talking to the firmware by hand

You can test the firmware with the Arduino IDE's Serial Monitor (115200 baud,
"Newline" line ending), no Pi needed. Paste these lines one at a time:

```text
$HELLO,1*5F
$ATTACH,3*14
$MOVE,4,90.0,90.0,90.0,90.0,2000*27
```

Note that after `ATTACH` the **watchdog is armed**: if you don't send another
command within 0.5 s (and you can't type that fast), the firmware latches
`FLT`, and you'll see it in the telemetry. That's the watchdog doing its job.
Send `$CLEAR,2*47` to release it. For leisurely bench testing, temporarily
raise `WATCHDOG_TIMEOUT_MS` in `config.h` (and put it back afterwards!).
