# The 3-D simulator

`python -m armsim` is a virtual robot arm: a physics model of the arm on a
table in a room, a simulated Arduino Uno **running your real firmware**, and
a rendered wrist camera. The robot program (`python -m robot_arm`) connects
to it exactly as it would to the real arm, through a serial port and a
camera. Nothing in the robot program knows the difference, apart from where
the camera frames come from.

Use it to check a change (new behavior, new firmware logic, new limits) on
your PC before trying it on the real arm.

![The simulator window: the arm tracking a person, with the wrist camera's view in the corner](images/simulator.png)

---

## Three ways to run the robot program

| | `--sim` | `--sim-world` (this page) | real arm |
|---|---|---|---|
| Robot program (`robot_arm/`) | real | real | real |
| Serial link | in-process fake | **real serial code, virtual port** | USB |
| Arduino firmware | Python copy (`sim_arduino.py`) | **the real `.ino`, compiled for your PC** | the real `.ino` on the Uno |
| Arm | angles only | **physics: motors, gravity, collisions** | real |
| Camera + detector | fake detections | **rendered images, simulated detector** | Pi Camera 3 + Hailo |
| Needs | Python | Python, MuJoCo, g++ | the hardware |
| Good for | fast tests, logic | **"would this work on the arm?"** | the final check |

`--sim` is still the quickest way to try something, and it's what the main
test suite uses. The 3-D simulator adds what `--sim` can't show: the actual
firmware's behavior, servos that take time to move and sag under gravity,
the arm hitting the table, and what the camera actually sees.

---

## How it fits together

```mermaid
flowchart LR
    subgraph Robot program — python -m robot_arm --sim-world
        Sup[Supervisor] --> Link[ArduinoLink]
        Link --> ST[SerialTransport<br/>pyserial]
        Sup --> VP[VisionPipeline]
        VP --> SC[SimCameraClient<br/>+ SimDetector]
    end
    subgraph Simulator — python -m armsim
        PTY[virtual serial port<br/>/tmp/armsim/ttyACM0] --> Board[simulated Uno<br/>bootloader, UART speed, reset]
        Board --> FW[your firmware<br/>compiled with g++]
        FW -- servo pulse widths --> Servo[servo motor model]
        Servo --> Phys[MuJoCo physics<br/>arm, table, room, person]
        Phys --> Cam[wrist camera render<br/>+ detections]
        Cam --> Sock[camera socket<br/>/tmp/armsim/camera.sock]
    end
    ST <--> PTY
    SC <--> Sock
```

The firmware is the actual `firmware/arm_firmware/*.ino` and `*.cpp`,
compiled with small stand-ins for the Arduino library (`armsim/firmware_host/`).
It reads commands from the serial port, keeps its own clock, and sets servo
pulse widths. The simulator turns each pulse width into motor torque, so a
joint moves the way a hobby servo does, against gravity and friction.

---

## Install (once)

```bash
sudo apt install g++                 # compiles the Arduino firmware for your PC
source .venv/bin/activate            # the project's virtual environment (see README)
pip install -e ".[dev,sim]"          # adds MuJoCo
```

Linux and macOS work as-is. On Windows, use WSL.

## Run it (two terminals)

**Terminal 1: the simulator**

```bash
python -m armsim
```

The first start compiles the firmware (a few seconds; it's cached after that,
and recompiled automatically when you change the firmware). A window opens
showing the arm in its parked pose, servos limp, and a `sim>` prompt appears.

**Terminal 2: the robot program, unchanged**

```bash
python -m robot_arm --sim-world
```

Opening the serial port resets the simulated Uno, just as it does with a real
one. After the ~1 s bootloader, the firmware says `BOOT`, the robot program
shakes hands, attaches the servos and homes. Everything from the README's
quick start works here:

```text
arm[READY|MANUAL]> goto look_left
arm[READY|MANUAL]> move 90 60 120 90
arm[READY|MANUAL]> behavior center_on_target
arm[READY|MANUAL]> mode auto            # the arm turns to follow the person
```

In VS Code, start *"Simulator (3-D)"* and then *"Run (3-D simulator)"* from the
Run & Debug panel, and you can set breakpoints in the robot program while the
simulated arm runs.

### The window

| | |
|---|---|
| Top left | Board state (firmware state in brackets), robot program connected or not, simulated time and speed (1.00x = real time), camera frame rate |
| Bottom left | What the arm's camera sees, with the simulated detector's boxes and a crosshair at the image center |
| Red line | Where the camera is pointing |
| Mouse | Left-drag to rotate the view, right-drag to move it, scroll to zoom. Tab / Shift+Tab show MuJoCo's own panels |

Closing the window stops the simulator.

### The `sim>` console

This is where you make things go wrong on purpose. Type `help` for details.

| Command | What it simulates | What the robot program should do |
|---|---|---|
| `status` | Board, serial port, camera, and each joint's commanded vs. actual angle and load | |
| `reset` | Reset button, or a brownout from the servo supply | Fault `ARDUINO_RESET` or `COMM_TIMEOUT`; `reset` in the shell recovers |
| `unplug` / `plug` | USB cable pulled / plugged back in | Fault `COMM_LOST`; after `plug`, `reset` recovers |
| `freeze [SECONDS]` | Firmware hangs (servos hold, no telemetry) | Fault `COMM_TIMEOUT` |
| `camera off` / `camera on` | Camera stops delivering frames | In autonomous mode, falls back to MANUAL (not a fault) |
| `target patrol` / `wander` / `stop` / `hidden` | How the person moves | Tracking follows, or loses the target |
| `target at X Y` | Person stands at X metres ahead of the arm, Y to its left | |
| `target speed M_PER_S` | How fast the person walks | |
| `push JOINT TORQUE [SECONDS]` | Someone shoves a joint (N·m; e.g. `push shoulder 0.8 1`) | The servo fights back and recovers; nothing to report (no feedback) |
| `payload KG` | Something held at the wrist | Joints sag below their commanded angles (see `status`) |
| `quit` | | Robot program sees the port vanish: `COMM_LOST` |

Other options: `python -m armsim --help` (`--headless` for no window,
`--no-camera` to save CPU, `--run-dir` to run two simulators side by side).

---

## A pre-flight checklist

Run through this in the simulator after any change to the firmware, the
config or the supervisor, before trying it on the arm.

1. **Startup.** Start the simulator, then the robot program. Expect: BOOT,
   handshake, then the arm unfolds slowly from park to home (no jump), then
   READY. In `sim> status`, every joint's *actual* angle is within a degree
   or two of *commanded*.
2. **Every pose.** `goto` each pose in `arm.yaml`, and watch that it points
   where its name says and doesn't hit the table (`sim> status` lists
   contacts, and the simulator prints a warning when the arm touches
   something).
3. **Limits.** `move` a joint past its limit: refused by the robot program.
   Then lower a limit in `firmware/arm_firmware/config.h` only, restart both
   programs, and check the handshake refuses to run with mismatched limits.
4. **E-stop.** `e` mid-move: the arm freezes where it is; `reset` re-homes.
5. **Each failure.** `sim> reset`, `sim> unplug` + `plug`, `sim> freeze 2`.
   Each should produce the fault in the table above, and `reset` in the shell
   should bring it back to READY.
6. **Robot program crash.** Find the robot program's PID and `kill -9` it.
   The firmware's watchdog should hold the arm in place (it keeps its pose
   instead of going limp), and `sim>` prints the watchdog log message.
7. **Autonomy.** `behavior center_on_target`, `mode auto`. The arm should turn
   to the person and keep the crosshair on them as they walk (`sim> target
   patrol`). `sim> target hidden`: it should stop and wait. `sim> camera off`:
   back to MANUAL.
8. **Load.** `sim> payload 0.2` and `sim> push shoulder 0.8 1`: does the arm
   still hold its pose?

The automated version of most of this runs with `pytest` (next section).

---

## Automated tests

```bash
pytest tests/test_sim_firmware.py     # the real firmware, compiled, on a virtual clock
pytest tests/test_sim_world.py        # physics model: directions, speeds, sag, collisions
pytest tests/test_sim_end_to_end.py   # robot program + simulator, both complete
```

`test_sim_firmware.py` needs only g++. It drives the firmware directly, with
time controlled by the test, so it's fast and exact: smooth moves, limits,
watchdog, e-stop latch, reset, receive-buffer overflow.

`test_sim_end_to_end.py` starts the simulator and the real robot program in
the same process and checks startup, moves, e-stop, every injected fault, and
autonomous tracking. The camera tests need OpenGL; without a display they are
skipped, or run them under a virtual display with `xvfb-run -a pytest`.

All of these are skipped automatically if MuJoCo or g++ isn't installed.

---

## Making the simulator match your arm

The simulator is only as useful as its likeness to your arm. Measure, and
update:

| What | Where |
|---|---|
| Firmware: pins, calibration, limits, timing | `firmware/arm_firmware/config.h` (the simulator compiles it, so nothing else to change) |
| Robot program settings | `config/arm.yaml` (shared by real and simulated runs) |
| Link lengths, masses, joint axes, camera position and field of view | `armsim/models/arm_scene.xml` (MuJoCo's XML format; comments explain each part) |
| Servo strength and speed, which pin drives which joint, horn offsets | `config/sim_world.yaml`, section `servos` |
| Where the arm starts, camera resolution and rate, detector noise, the person | `config/sim_world.yaml` |

Servo datasheets give stall torque in kg·cm: divide by 10.2 for N·m (an
MG996R's ~10 kg·cm is about 1.0 N·m). Speed is usually given as seconds per
60°: 0.15 s/60° is 400 °/s.

---

## What the simulator can't tell you

It is a good model, not the real thing. Things to know:

* **The detector is not the Hailo model.** Detections come from the
  renderer's knowledge of which pixels belong to which object, plus noise and
  random misses. That tests your behavior's logic, but not how well YOLO sees
  your room, its false positives, or its latency.
* **The firmware runs on a 64-bit PC, not an 8-bit AVR.** On the Uno, `int`
  is 16 bits and `double` is the same as `float`. Code that overflows an `int`
  on the Uno works fine here. Keep compiling with the Arduino IDE (or
  `arduino-cli`), and watch its warnings. `loop()` runs once per simulated
  millisecond; on the Uno it runs much faster.
* **Servos are generic.** A motor-plus-gear-friction model tuned from typical
  datasheet numbers. Real servos have backlash, a bit of overshoot,
  temperature effects, and wide unit-to-unit variation.
* **No electrical model.** A stalled servo can pull the supply down and reset
  the Arduino. The simulator only shows the result (`sim> reset`), not the
  cause.
* **Camera.** No lens distortion, motion blur or auto-exposure. The frame
  rate is limited by your PC's graphics. Without a GPU, expect 10–25 fps
  instead of 30.
* **Timing.** The simulator runs in real time and the robot program uses the
  real clock. On a busy PC both slow down a little, and the robot program may
  warn about loop overruns that wouldn't happen on the Pi.

---

## What the simulator found

These came up while hooking the robot program up to the simulator, and are
the kind of thing it's for:

1. **Reset during the bootloader: fixed.** After the Arduino resets, the
   robot program faults with `COMM_TIMEOUT` before the board has finished
   booting. `reset` in the shell sent `HELLO` straight into the bootloader,
   which swallowed it, so recovery failed with `HANDSHAKE_FAILED`.
   `ArduinoLink.handshake` now repeats `HELLO` until the sketch answers. The
   Python `SimulatedArduino` didn't catch this because it queued bytes
   during its boot delay instead of dropping them. Now it drops them, and
   `test_reset_while_the_arduino_bootloader_runs_recovers` checks it.
2. **`look_left` looked right: fixed.** The poses in `arm.yaml` assumed a
   bigger base angle turns left, while the tracking behavior (`pan_sign:
   1.0`) assumes it turns right. They now agree, and a comment explains how
   to flip both if your servo is mounted the other way.
3. **Parking kept going after the cable was gone: fixed.** If the serial link
   died during the shutdown park, the robot program waited out the whole
   park timeout. It now stops at once.
4. **A dead camera buried the shell in tracebacks: fixed.** The vision thread
   printed a full traceback twice a second. Now: the traceback once, then a
   short line at 2, 4, 8, 16... failures, and a note when it recovers.
5. **Startup lurch: fixed (firmware 2.0).** Shutdown parks the arm at
   `[90, 140, 40, 90]` and lets the servos go limp, but the firmware assumed
   the arm powered up at home. So on every start, `ATTACH` drove the shoulder
   and elbow 50° at full speed (measured: up to 289°/s, against a homing
   speed of 20°/s), and the robot program reported READY while the shoulder
   was still at 116°. Now the firmware's power-up pose is the park pose
   (`restDeg` in `config.h`), so `ATTACH` holds the arm where it lies and
   homing is a slow, planned move (peak 22°/s, within 0.6° of home at READY).
   The handshake refuses to start if `restDeg` and the park pose disagree,
   and because `LIM` changed meaning, the firmware major version went to 2.
   `test_startup_moves_slowly_from_park_to_home` measures this.

---

## Troubleshooting

| Symptom | Fix |
|---|---|
| `no C++ compiler found` | `sudo apt install g++` |
| `No module named 'mujoco'` | `pip install -e ".[dev,sim]"` inside the venv |
| Robot program: `No simulator found at /tmp/armsim` | Start `python -m armsim` first |
| `another simulator is already running with run_dir ...` | Stop the other one, or use `--run-dir` for a second one (and pass that folder to `--sim-world`) |
| `could not create an OpenGL context` (e.g. over SSH) | Run on the desktop, or `python -m armsim --headless` (renders with EGL; needs GPU drivers), or `--no-camera` |
| Firmware compiler warnings printed at startup | Read them: the same code runs on the Uno |
| `supervisor loop overran` warnings, camera fps low | The PC is busy rendering. Try `--no-camera`, or lower `camera.width/height/fps` in `config/sim_world.yaml` |
