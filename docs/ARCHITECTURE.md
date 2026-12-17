# Architecture

This document explains how the pieces fit together and, more importantly,
**why** they're arranged this way. Diagrams render on GitHub and in VS Code
with the *Markdown Preview Mermaid Support* extension.

---

## 1. Two computers, two jobs

```mermaid
flowchart LR
    subgraph Pi["Raspberry Pi 5 (Linux, Python)"]
        direction TB
        Shell["Shell<br/>(main thread)"]
        Sup["Supervisor<br/>(50 Hz loop)"]
        Vis["Vision pipeline<br/>(camera → Hailo)"]
        Link["ArduinoLink<br/>(serial-rx thread)"]
        Shell -- "requests (queue)" --> Sup
        Sup -- "status snapshot" --> Shell
        Vis -- "latest result" --> Sup
        Sup -- "commands" --> Link
        Link -- "telemetry, ACKs" --> Sup
    end
    subgraph Ard["Arduino (bare metal, C++)"]
        FW["Firmware loop<br/>motion @ 50 Hz · telemetry @ 20 Hz · watchdog"]
    end
    Cam["Pi Camera 3"] --> Vis
    Hailo["Hailo NPU"] <--> Vis
    Link <== "USB serial<br/>115200 baud" ==> FW
    FW --> Servos["4 servos"]
```

**Why not let the Pi drive the servos directly?** Linux is not a real-time
operating system. A Python program on the Pi can be paused for tens of
milliseconds at any moment (garbage collection, SD-card writes, other
processes). Servos need a pulse every 20 ms, and safety checks must never
pause. The Arduino runs *only* the firmware loop, so its timing is
deterministic. The split follows each machine's strengths:

| Raspberry Pi | Arduino |
|---|---|
| Decides *what* to do | Makes sure it happens *smoothly and safely* |
| Vision, planning, UI, logging | Interpolation, pulse generation |
| Soft limits, modes, faults | Hard limits, watchdog |
| Can crash, hang, or reboot | Must keep working when the Pi doesn't |

---

## 2. Threads on the Pi

| Thread | Owner | Job | Talks to others via |
|---|---|---|---|
| `MainThread` | `app.py` / `ArmShell` | Reads your commands | `Supervisor.submit()` (queue) and `supervisor.status` |
| `supervisor` | `Supervisor` | Every decision; owns all state | request queue in, `LatestValue[SystemStatus]` out |
| `serial-rx` | `ArduinoLink` | Parses everything the Arduino sends | `LatestValue[Telemetry]`, Futures for ACKs, event queues |
| `vision` | `VisionPipeline` | Camera frame → Hailo → detections | `LatestValue[VisionResult]` |
| picamera2 internals | picamera2 | Frame capture, JPEG encoding | (library-managed) |

Three communication tools, each chosen for a reason:

* **Queue** for *events that must not be lost* (operator requests). Every
  request is processed exactly once, in order.
* **`LatestValue`** for *state that's continuously updated* (telemetry,
  camera results, system status). Readers always get the newest value; old
  values are overwritten, never queued. In a control loop, acting on stale
  data is worse than skipping a sample.
* **`Future`** for *one reply to one question* (was command #17
  acknowledged?).

### The single-writer rule

Only the supervisor thread ever changes the arm's state, mode, active move or
active behavior. Everyone else **asks** (by submitting a request) and
**looks** (by reading the published snapshot). With exactly one writer:

* there are no data races on state, and no locks in the decision logic;
* every decision in a tick is made from one consistent view of the world;
* the order of events in the log is the order things actually happened.

The one deliberate exception is **emergency stop**. `emergency_stop()` writes
`ESTOP` straight to the serial port from whichever thread calls it, *then*
queues the state bookkeeping. The safety action should never wait in line.

---

## 3. The supervisor's tick

```mermaid
flowchart TD
    A([every 20 ms]) --> B[process queued requests]
    B --> C{state is HOMING,<br/>READY or MOVING?}
    C -- yes --> D[health checks]
    C -- no --> E
    D --> E[run the handler for the current state]
    E --> F{AUTONOMOUS and<br/>READY/MOVING?}
    F -- yes --> G[step the behavior → validate → send MOVE]
    F -- no --> H
    G --> H[send heartbeat PING]
    H --> I[publish SystemStatus snapshot]
    I --> A
```

**Health checks, in order.** The first failure wins, so the fault names the
root cause and not a symptom:

1. Serial link alive? → `COMM_LOST`
2. Unexpected `BOOT` from the Arduino? → `ARDUINO_RESET` (usually a power brownout)
3. Telemetry fresh (< 0.5 s)? → `COMM_TIMEOUT`
4. Firmware in `ESTOP`? → go to `ESTOPPED` (someone else stopped it; maybe a hardware button)
5. Firmware reporting a fault or unexpectedly detached? → `ARDUINO_FAULT`
6. Active move overdue? → `MOTION_TIMEOUT`
7. Autonomous behavior needs vision but vision is stale? → **degrade** (see §6)

**Heartbeats come from the tick itself**, not from a separate timer thread.
If the supervisor ever hangs, heartbeats stop, and within 0.5 s the Arduino's
watchdog freezes the arm. A dedicated heartbeat thread would keep saying
"all good" while the brain was frozen.

---

## 4. State machine

```mermaid
stateDiagram-v2
    [*] --> INITIALIZING
    INITIALIZING --> HOMING: handshake OK,<br/>servos attached
    HOMING --> READY: home reached
    READY --> MOVING: move command
    MOVING --> READY: move complete / stop
    MOVING --> MOVING: retarget

    INITIALIZING --> FAULT
    HOMING --> FAULT
    READY --> FAULT
    MOVING --> FAULT
    INITIALIZING --> ESTOPPED
    HOMING --> ESTOPPED
    READY --> ESTOPPED
    MOVING --> ESTOPPED
    FAULT --> ESTOPPED

    FAULT --> INITIALIZING: reset
    ESTOPPED --> INITIALIZING: reset

    READY --> SHUTTING_DOWN: quit
    SHUTTING_DOWN --> [*]
```

(Every state can also go to `SHUTTING_DOWN`; those arrows are left out for
readability.)

The legal transitions live in **one table**, `ALLOWED_TRANSITIONS` in
`core/states.py`. The state machine refuses anything else with an
`InvalidTransition` exception. That turns a whole class of bugs ("how did
it get from FAULT to READY without a reset?") into an immediate, loud error
at the exact line that caused it.

Design points worth noticing:

* **Faults latch.** Nothing clears a fault automatically. An intermittent
  problem (a loose wire) that silently recovered would hide until it caused
  damage. A human must look, fix, and `reset`.
* **Recovery always re-initializes.** `reset` goes to `INITIALIZING`, never
  straight back to `READY`: re-handshake, re-verify, re-home. It's slower,
  but always from a known-good starting point.
* **The first fault is kept.** When something breaks, several checks often
  fail in quick succession. The first is usually the cause; later ones are
  logged but don't overwrite it.
* **Initialization blocks on purpose.** `INITIALIZING` runs as simple
  straight-line code with timeouts, because nothing can move during it (no
  `MOVE` is sent until `HOMING`). E-stop still works through its fast path.

### Modes are orthogonal to states

`ControlMode` (`MANUAL` / `AUTONOMOUS`) answers *who is in charge*, while
`ArmState` answers *what the arm is doing*. Keeping them separate avoids
multiplying states (`MANUAL_MOVING`, `AUTO_MOVING`...). The rules connecting
them are simple:

* You can only *enter* `AUTONOMOUS` from `READY`.
* In `AUTONOMOUS`, operator motion commands are refused; `stop`, `estop`,
  `mode manual` and `quit` always work.
* Any fault, e-stop or `stop` forces `MANUAL`, so autonomy never resumes on
  its own after a problem.

---

## 5. Life of a command

What happens when you type `move 90 60 120 90`:

```mermaid
sequenceDiagram
    participant You
    participant Shell as Shell (main thread)
    participant Sup as Supervisor thread
    participant Plan as MotionPlanner
    participant Link as ArduinoLink
    participant FW as Arduino

    You->>Shell: move 90 60 120 90
    Shell->>Sup: submit(MoveRequest) → Future
    Note over Sup: next tick (≤ 20 ms)
    Sup->>Sup: mode MANUAL? state READY/MOVING?
    Sup->>Plan: plan(current, target)
    Plan-->>Sup: PlannedMove (limits OK, duration 1.0 s)
    Sup->>Link: command(MOVE, ...)
    Link->>FW: $MOVE,17,90.0,60.0,120.0,90.0,1000*..
    FW->>FW: re-check hard limits (all-or-nothing)
    FW-->>Link: $ACK,17*..
    Link-->>Sup: Future resolved
    Sup->>Sup: READY → MOVING, publish status
    Sup-->>Shell: CommandResult "moving, 1.0 s"
    loop every 50 ms
        FW-->>Link: $TEL,MOV,0,17,1,...
    end
    FW-->>Link: $TEL,RDY,0,17,0,... (last_move_seq=17, moving=0)
    Sup->>Sup: MOVING → READY
```

Two details prevent subtle bugs:

* The link registers the Future for seq 17 *before* writing the bytes;
  otherwise a very fast ACK could arrive before anyone was waiting for it.
* Completion requires `last_move_seq == 17` in telemetry, not just
  `moving == 0`. A telemetry frame sent *just before* the Arduino processed
  the MOVE would say `moving=0`, and would otherwise end the move before it
  started.

---

## 6. Safety in layers

No single check is trusted to be perfect ("defense in depth"):

| Layer | Where | Catches |
|---|---|---|
| Config validation | `config.py` | Nonsense limits, bad poses, typos, before anything starts |
| Handshake | `Supervisor._verify_firmware` | Firmware/config version or limit mismatch |
| State + mode gating | `Supervisor._handle_request` | Commands at the wrong time or from the wrong source |
| Motion planner | `motion/planner.py` | Out-of-range or NaN targets; excessive speed |
| Firmware hard limits | `arm_firmware.ino` `handleMove` | A Pi bug that slipped past everything above |
| Pi watchdog | `Supervisor._check_health` | Arduino silent, rebooted, unplugged, or stuck mid-move |
| Arduino watchdog | `arm_firmware.ino` `checkWatchdog` | Pi crashed, hung, or cable pulled |
| Operator | `estop`, Ctrl-C, **physical power switch** | Everything else |

**Fault vs. degrade.** Not every problem is a fault. If vision stops while a
tracking behavior runs, the arm itself is still perfectly healthy. The
supervisor just stops the behavior, returns to `MANUAL` and logs a warning,
with no re-home needed. Faults are reserved for "the system can no longer
trust itself to move safely".

**Hold, don't drop.** On e-stop, faults and watchdog trips, the firmware
*freezes the servos in place* rather than detaching them. A detached (limp)
arm falls under gravity. Servos are only detached at a clean shutdown,
after parking in a resting pose.

---

## 7. Simulation as a first-class citizen

```mermaid
flowchart LR
    Sup[Supervisor] --> Link[ArduinoLink]
    Link --> T{Transport}
    T -- real --> Serial[SerialTransport<br/>pyserial] --> USB((USB)) --> Ard[Arduino firmware]
    T -- --sim --> Sim[SimulatedArduino<br/>same protocol, same logic]
    Sup --> V{VisionSource}
    V -- real --> Pipe[VisionPipeline<br/>picamera2 + Hailo]
    V -- --sim --> SV[SimulatedVision<br/>closed loop with the arm]
```

The seams are the `Transport` and `VisionSource` interfaces (Python
`Protocol`s). Everything above them is production code, running unchanged in
simulation and in the tests. The simulated Arduino speaks the real byte-level
protocol and mirrors the firmware's logic, so protocol bugs, race conditions
and failure handling can all be exercised on a laptop.

`SimulatedVision` is closed-loop: it reads the arm's joint angles to work out
where the arm-mounted camera points, so a tracking behavior visibly converges
in simulation, just as it should on the real arm.

The **3-D simulator** (`armsim/`, [SIMULATION.md](SIMULATION.md)) moves the
seam further out, to the edge of the Pi itself. The robot program uses the
real `SerialTransport` on a virtual serial port, and on the other end runs
the real Arduino firmware, compiled for the PC, driving servos in a physics
model. Only the camera and detector are swapped (`vision/sim_camera.py`), for
ones that read rendered frames from the simulator. So the 3-D simulator
exercises everything except the Pi's camera and Hailo drivers and the
electrical side of the arm.

---

## 8. Known limitations / where to go next

* **No position feedback.** Standard hobby servos can't report their real
  angle. Servos with a feedback wire (or an external encoder) would let the
  firmware detect stalls and collisions.
* **Retargeting restarts the easing curve.** Each new `MOVE` starts from zero
  velocity. Fine for point-to-point moves; for continuous tracking, a
  velocity-continuous profile (trapezoidal or jerk-limited) would be
  smoother. That change lives entirely in `joint.cpp` (+ `sim_arduino.py`).
* **Joint space only.** Commands are servo angles. Forward/inverse kinematics
  (angles ↔ gripper x/y/z) would be a natural new `motion/kinematics.py`,
  and would let behaviors say "go to this point" instead of "set these angles".
* **Interfaces.** The shell is one client of the request API. A web dashboard,
  gamepad or ROS 2 bridge would be another module in `interface/` sending
  the same requests. None of them needs changes to the core.
* **Run as a service.** For unattended use, wrap it in a systemd unit
  (SIGTERM already triggers a clean park-and-shutdown).
