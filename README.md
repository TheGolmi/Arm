# Robot Arm Control Software

Control software for a 4-DOF hobby-servo robot arm:

| Part | Role |
|---|---|
| **Raspberry Pi 5** (`robot_arm/`, Python) | The brain: state machine, safety checks, operator shell, vision, autonomous behaviors |
| **Arduino Uno/Nano** (`firmware/`, C++) | The muscles: smooth servo motion, hard joint limits, watchdog, telemetry |
| **Pi Camera Module 3** | Live video from a camera mounted on the arm |
| **Hailo AI HAT** | Real-time object detection (YOLOv8) on the NPU |

This is meant as a **reference to learn from**: a clean, heavily commented
starting point that shows how a robot control system is structured when it's
done carefully. Every file opens with an explanation of what it does and *why*
it's built that way. Look for `WHY:` comments on the non-obvious decisions.

It includes **two simulators**, so you can run, debug and test everything on a
laptop before the real arm ever moves: a quick built-in one (`--sim`), and a
3-D physics simulator that runs your real Arduino firmware
([docs/SIMULATION.md](docs/SIMULATION.md)).

---

## Quick start (on any computer, no hardware)

Run these **from inside this folder** (the one containing `pyproject.toml`):

```bash
cd ~/path/to/Arm                     # wherever you cloned/unzipped it

python3 -m venv .venv                # 1. create a private Python for this project (once)
source .venv/bin/activate            # 2. switch to it (every new terminal)
                                     #    Windows: .venv\Scripts\activate
pip install -e ".[dev]"              # 3. install this project + dev tools (once)

python -m robot_arm --sim            # simulated Arduino + simulated camera
```

Why the virtual environment (`.venv`)? Modern Linux distributions (Ubuntu
23.04+, Debian 12+, Raspberry Pi OS Bookworm) block `pip install` into the
system Python, which prints `error: externally-managed-environment`. A venv
keeps this project's packages separate from the operating system's. Once it's
activated, your prompt starts with `(.venv)`, and plain `python`/`pip` refer
to it. (Outside a venv, Ubuntu only has `python3`.)

If step 1 says `ensurepip is not available`, install the venv module first:
`sudo apt install python3-venv`.

Then try:

```text
arm[READY|MANUAL]> status
arm[READY|MANUAL]> move 90 60 120 90        # all four joints, degrees
arm[READY|MANUAL]> jog elbow -10            # one joint, relative
arm[READY|MANUAL]> watch                    # live status line (Enter to exit)
arm[READY|MANUAL]> behavior center_on_target
arm[READY|MANUAL]> mode auto                # the arm now tracks the simulated target
arm[READY|AUTONOMOUS]> detections
arm[READY|AUTONOMOUS]> stop                 # (or Ctrl-C) back to manual
arm[READY|MANUAL]> e                        # emergency stop
arm[ESTOPPED|MANUAL]> reset                 # re-initialize and re-home
arm[READY|MANUAL]> quit                     # park, detach, exit
```

In another terminal, `tail -f logs/arm.log` shows everything that's happening,
thread by thread.

In **VS Code**, open this folder, then use the Run & Debug panel's
*"Run (full simulation)"* configuration. Breakpoints work in every thread.

### The 3-D simulator: check it before the real arm moves

![The 3-D simulator](docs/images/simulator.png)

A physics model of the arm, a simulated Uno **running the real firmware**,
and a rendered wrist camera. The robot program talks to it through a
(virtual) serial port, exactly as it talks to the real arm:

```bash
sudo apt install g++                 # once: compiles the firmware for your PC
pip install -e ".[dev,sim]"          # once: adds MuJoCo

python -m armsim                     # terminal 1: the simulated arm (opens a window)
python -m robot_arm --sim-world      # terminal 2: the robot program, unchanged
```

The simulator's `sim>` prompt injects failures (Arduino reset, unplugged USB,
hung firmware, camera loss, shoves, payloads) so you can watch the robot
program handle them. It can load **your own arm's URDF** (e.g. exported from
CAD), and you can put **objects** on the table for the camera to detect;
`python -m armsim --check` checks that the arm model matches the robot
program. **[docs/SIMULATION.md](docs/SIMULATION.md)** has the details and a
pre-flight checklist.

For the real hardware, see **[docs/HARDWARE_SETUP.md](docs/HARDWARE_SETUP.md)**.

---

## How it's organised

```text
robot_arm/
├── app.py                 Composition root: builds and wires every object, startup/shutdown order
├── config.py              Loads + validates config/arm.yaml into typed, immutable objects
├── logging_setup.py       Log file (everything) + console (warnings only)
├── core/                  ── the decision-making core ──
│   ├── states.py          ArmState, ControlMode, and the legal-transition table
│   ├── state_machine.py   Generic table-driven state machine
│   ├── supervisor.py      ★ THE main loop: requests → health → state handler → autonomy → heartbeat
│   ├── requests.py        What other threads can ask the supervisor to do
│   ├── status.py          Immutable snapshot the supervisor publishes every tick
│   └── faults.py          Every known failure mode, by name
├── hardware/              ── talking to the Arduino ──
│   ├── protocol.py        Pure message encode/decode + checksums
│   ├── transport.py       Byte-pipe interface + real serial port
│   ├── arduino_link.py    Reader thread, sequence numbers, ACK matching, telemetry
│   └── sim_arduino.py     A software Arduino (mirrors the firmware) for dev + tests
├── motion/planner.py      Safety gate for every move: limits, speed caps, durations
├── vision/                ── seeing ──
│   ├── camera.py          Pi Camera 3 via picamera2 (two hardware-scaled streams)
│   ├── detector.py        Hailo NPU object detection
│   ├── pipeline.py        Camera → Hailo → latest result, on its own thread
│   ├── sim_vision.py      Closed-loop fake camera for laptop development
│   ├── sim_camera.py      Camera + detector that read from the 3-D simulator
│   └── types.py           Detection / BoundingBox / VisionResult
├── autonomy/              ── autonomous mode ──
│   ├── behavior.py        Behavior base class, context, plug-in registry
│   └── behaviors/         Examples: scan.py, center_on_target.py (add yours here)
└── interface/
    ├── shell.py           The SSH terminal shell (manual mode)
    └── video_stream.py    Optional browser preview with detection boxes

firmware/arm_firmware/     Arduino sketch (open arm_firmware.ino in the Arduino IDE)
├── arm_firmware.ino       Non-blocking loop, command handling, firmware state machine
├── config.h               Pins, servo calibration, hard limits, timing
├── joint.h / joint.cpp    One servo: calibration + smooth (smoothstep) motion
└── protocol.h / .cpp      Line framing, checksums, zero-allocation parsing

armsim/                    The 3-D simulator (python -m armsim)
├── simulation.py          Real-time loop: physics, firmware, serial port, camera, window
├── firmware.py            Compiles firmware/arm_firmware for the PC and loads it
├── firmware_host/         Stand-ins for Arduino.h / Servo.h, plus the C bridge
├── arduino.py             The board: bootloader, auto-reset, UART speed, buffers
├── serial_port.py         Virtual serial port (a pty) the robot program opens
├── servo.py               Hobby-servo motor model: pulse width -> torque
├── scene.py               Builds the world: room + arm (MJCF or URDF) + motors + camera + objects
├── urdf.py                Loads a CAD-exported URDF: mesh paths, visuals, fixed links
├── world.py               MuJoCo world: servo mapping, physics, person, objects, disturbances
├── camera.py              Renders the wrist camera + simulated detections
├── frame_server.py        Serves camera frames to the robot program
├── console.py             The sim> prompt: inspect, move objects, inject faults
├── check.py               python -m armsim --check: does the arm model match arm.yaml?
└── models/                room.xml (floor, table, person), builtin_arm.xml (the stand-in arm)

models/                    Your own arm and objects for the simulator (see models/README.md)
├── example_arm/           Example CAD-style URDF arm: urdf/ + meshes/ (STL, millimetres)
└── objects/               Meshes for sim_world.yaml `objects:` (bottle.stl)

config/arm.yaml            Every tunable value, commented
config/sim_world.yaml      The 3-D simulator: arm model, servo wiring, camera, objects, person
config/sim_world_urdf_example.yaml   The same, with the example URDF arm
docs/                      ARCHITECTURE.md, PROTOCOL.md, HARDWARE_SETUP.md, SIMULATION.md
tests/                     171 tests: unit, integration against --sim, and the 3-D simulator
```

### Suggested reading order

1. **[docs/ARCHITECTURE.md](docs/ARCHITECTURE.md)**: the big picture (threads, states, safety layers).
2. `core/states.py` and `core/state_machine.py`: the states and the rules between them.
3. **`core/supervisor.py`**: the heart of the system. Read it top to bottom.
4. `hardware/protocol.py` then `hardware/arduino_link.py`: how commands reach the Arduino.
5. `firmware/arm_firmware/arm_firmware.ino`: the other end of the cable
   (compare with `hardware/sim_arduino.py`).
6. `motion/planner.py`: how every move is checked.
7. `vision/` then `autonomy/`: seeing and deciding.
8. `interface/shell.py`: how you drive it all.
9. `tests/test_supervisor_sim.py`: executable examples of every behavior above.

---

## States and modes

| State | Meaning | Leave by |
|---|---|---|
| `INITIALIZING` | Connect, handshake, verify firmware/limits, attach servos | automatic → `HOMING` |
| `HOMING` | Slow move to the home pose | automatic → `READY` |
| `READY` | Holding position, accepting commands | a move → `MOVING` |
| `MOVING` | Executing a move (can be retargeted) | automatic → `READY` |
| `FAULT` | Something went wrong; motion stopped, **latched** | `reset` |
| `ESTOPPED` | Operator emergency stop, **latched** | `reset` |
| `SHUTTING_DOWN` | Park, detach, stop | (terminal) |

The **mode** is separate: `MANUAL` (you command from the shell) or `AUTONOMOUS`
(a behavior commands). Any fault or e-stop forces `MANUAL`. See
[docs/ARCHITECTURE.md](docs/ARCHITECTURE.md) for why they're kept apart.

## Shell commands

| Command | What it does |
|---|---|
| `status`, `watch [s]` | Full status / live one-line status |
| `move A0 A1 A2 A3 [speed]` | Move all joints to absolute angles |
| `jog JOINT DELTA [speed]` | Move one joint by a relative amount |
| `goto POSE`, `home`, `poses` | Named poses from `arm.yaml` |
| `limits`, `detections` | Joint limits / what the camera sees |
| `behavior [NAME]`, `mode manual\|auto` | Choose and run autonomous behaviors |
| `stop` or **Ctrl-C** | Stop moving, back to manual |
| `estop` or **`e`** | Emergency stop (latched) |
| `reset` | Clear a fault/e-stop, re-initialize, re-home |
| `quit` or Ctrl-D | Park, detach, exit |

`help` lists everything; `help <command>` shows details.

---

## Extending it

### Adding a shell command

Add one method to `ArmShell` in `robot_arm/interface/shell.py`. The method name
after `do_` becomes the command, and the docstring becomes its `help`:

```python
    def do_wave(self, arg: str) -> None:
        """wave
        Wave the wrist back and forth three times."""
        for _ in range(3):
            self._report(self._sup.request(JogRequest("wrist", 20.0)))
            self._sup.wait_for_state(ArmState.READY, timeout=5.0)
            self._report(self._sup.request(JogRequest("wrist", -20.0)))
            self._sup.wait_for_state(ArmState.READY, timeout=5.0)
```

The shell only *asks*; the supervisor still enforces every rule (mode,
state, limits, speed), so a new command can't bypass the safety checks.

If you need something the existing requests can't express, add a request
dataclass in `core/requests.py` and a matching `case` in
`Supervisor._handle_request`.

### Adding an autonomous behavior

Create `robot_arm/autonomy/behaviors/my_behavior.py`:

```python
from robot_arm.autonomy.behavior import Behavior, BehaviorContext, register_behavior
from robot_arm.motion.planner import MotionCommand


@register_behavior("follow_cup")
class FollowCup(Behavior):
    """Point at the nearest cup."""

    requires_vision = True

    def __init__(self, gain_deg: float = 25.0) -> None:  # params come from arm.yaml
        self.gain_deg = gain_deg

    def step(self, ctx: BehaviorContext) -> MotionCommand | None:
        if ctx.vision is None or not ctx.vision_is_new:
            return None
        cup = ctx.vision.best("cup")
        if cup is None:
            return None
        target = list(ctx.joint_angles)
        target[ctx.joint_index("base")] += self.gain_deg * (cup.bbox.center[0] - 0.5)
        return MotionCommand(tuple(target), speed_dps=60)
```

Import it in `robot_arm/autonomy/behaviors/__init__.py`, optionally add
parameters under `autonomy.behaviors.follow_cup` in `config/arm.yaml`, and
it's available in the shell: `behavior follow_cup`, then `mode auto`.

Behaviors return *intentions*; they never touch hardware. The supervisor clamps
them to joint limits, caps speeds, and stops them on any fault, e-stop or loss
of vision. Try your behavior in `--sim` first.

---

## Testing and code quality

```bash
pytest                        # 171 tests, no hardware needed
pytest --ignore-glob='tests/test_sim_*'   # the quick ones only (97 tests, ~20 s)
ruff check .                  # lint
mypy robot_arm armsim tests   # static type checking
```

The 3-D simulator tests (`tests/test_sim_*.py`, about a minute) run the real
firmware and the robot program against the physics model. They are skipped
if MuJoCo or g++ isn't installed, and the camera ones need a display (or
`xvfb-run -a pytest`).

The integration tests in `tests/test_supervisor_sim.py` run the real
supervisor, link and protocol code against the simulated Arduino. That
includes the failure paths: frozen or rebooting Arduino, unplugged USB,
e-stop, crashing behaviors, lost vision, mismatched firmware.

## Safety notes

* Hobby servos have **no position feedback**. Reported angles are what the
  firmware *commanded*, not where the joint actually is. A blocked joint
  still "arrives".
* Power up with the arm **in its park pose**, where `quit` leaves it. The
  firmware assumes it's there (`restDeg` in `config.h`, checked against
  `arm.yaml` at startup) and the Pi homes slowly from there. If the arm is
  elsewhere, the servos jump to the park pose at full speed on first attach.
* Power the servos from their **own supply** (never the Arduino's 5 V pin),
  with a common ground. Brownouts are the #1 cause of mysterious resets
  (reported as the `ARDUINO_RESET` fault).
* The arm is only as safe as its **limits**. Start with narrow limits in
  `arm.yaml` and slow speeds, and widen them once you've watched it move.
* Software e-stop is not a substitute for a **physical power switch** on the
  servo supply within reach.

## What has and hasn't been verified

* ✅ All Python code runs, and the test suite passes, in simulation.
* ✅ The Arduino firmware compiles for the Uno (ATmega328P) with `avr-gcc`
  and no warnings, using about 37% of flash and 41% of RAM.
* ✅ The firmware's C++ source, compiled for a PC, runs inside the 3-D
  simulator, driven by the unchanged robot program over a virtual serial
  port: handshake, moves, limits, e-stop, reset, unplugging, watchdog and
  autonomous tracking all behave as designed, and are covered by tests.
  [docs/SIMULATION.md](docs/SIMULATION.md#what-the-simulator-found) lists
  what the simulator caught.
* ⚠️ The real **Pi Camera / Hailo / serial-port** code paths
  (`vision/camera.py`, `vision/detector.py`, `interface/video_stream.py`,
  `SerialTransport`) follow the official picamera2/Hailo examples but could not
  be run without the hardware. Bring them up step by step with the checklist
  in [docs/HARDWARE_SETUP.md](docs/HARDWARE_SETUP.md).
