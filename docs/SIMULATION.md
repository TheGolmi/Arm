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
| `objects` | Lists the objects from `sim_world.yaml`, their labels and where they are now | |
| `place NAME X Y [Z]` | Moves an object (upright) to X metres ahead, Y to the left, e.g. `place cup 0.3 -0.2` | The detector reports it in its new place |
| `quit` | | Robot program sees the port vanish: `COMM_LOST` |

Other options: `python -m armsim --help` (`--check` to check the arm model,
`--config` for another sim_world file, `--headless` for no window,
`--no-camera` to save CPU, `--run-dir` to run two simulators side by side).

---

## A pre-flight checklist

Run through this in the simulator after any change to the firmware, the
config or the supervisor, before trying it on the arm.

0. **The model.** If you changed the arm model or its servo mapping:
   `python -m armsim --check` reports no problems.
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
pytest tests/test_sim_scene.py        # building the world: URDF import, servo mapping, objects, --check
pytest tests/test_sim_end_to_end.py   # robot program + simulator, both complete
```

`test_sim_world.py` runs every check on both the built-in arm and the
example URDF arm. Add your own config to `ARM_CONFIGS` at the top of the
file to run them on your arm too.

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
| The arm itself: link lengths, masses, joint axes, looks | Your arm's URDF ([next section](#using-your-own-arm-urdf)), or `armsim/models/builtin_arm.xml` (the stand-in arm, commented) |
| Which servo drives which joint, on which pin, and its strength and speed | `config/sim_world.yaml`, `servos:` |
| Where the camera sits and looks, its resolution and rate | `config/sim_world.yaml`, `camera:` |
| What's on the table | `config/sim_world.yaml`, `objects:` ([below](#adding-objects)) |
| Where the arm starts, detector noise, the person | `config/sim_world.yaml` |

Servo datasheets give stall torque in kg·cm: divide by 10.2 for N·m (an
MG996R's ~10 kg·cm is about 1.0 N·m). Speed is usually given as seconds per
60°: 0.15 s/60° is 400 °/s.

After any change, run the model check:

```bash
python -m armsim --check
```

It needs no window and doesn't compile the firmware. It poses the arm the way
the robot program will and reports: the arm's size and mass; each servo's
travel within the model's joint limits against `arm.yaml`'s limits; where the
camera looks at home and whether its image is upright; what +10° on each
servo does to the camera, and whether pan and tilt turn the way
`center_on_target` expects; collisions and gravity load (holding torque as a
share of stall torque) in every pose from `arm.yaml`; and whether each object
stays where it was put. Lines marked `PROBLEM` say what to change. The exit
status is 1 if there are any, so it works in scripts.

---

## Using your own arm (URDF)

A URDF is the standard description of a robot arm: its links (with meshes,
masses and inertias) and the joints between them. CAD programs export one:
SolidWorks (`sw_urdf_exporter`), Fusion 360 (`fusion2urdf`), Onshape
(`onshape-to-robot`). Or write one by hand; it's plain XML.

`models/example_arm/` is a worked example: the built-in arm, exported the CAD
way. `config/sim_world_urdf_example.yaml` maps it. Compare them with yours.

![The example URDF arm with a cup and a bottle mesh on the table, and what its wrist camera detects](images/urdf_arm_and_objects.png)

### 1. Put the files in `models/`

Keep the layout the exporter made (a ROS "package"):

```
models/my_arm/
├── urdf/my_arm.urdf
└── meshes/base_link.STL, link1.STL, ...
```

Mesh paths like `package://my_arm/meshes/link1.STL` are found by the folder
name (`my_arm`), or because `meshes/` sits next to `urdf/`. Relative paths are
resolved from the URDF's folder. If the meshes are somewhere else entirely
(an absolute `C:\...` path from the exporter's PC, say), set
`arm: mesh_dir:` to their folder and they're found by file name. Your URDF is
never modified; the simulator fixes a copy as it loads it.

### 2. Make a config for it

```bash
cp config/sim_world_urdf_example.yaml config/sim_world_my_arm.yaml
```

and point it at your URDF:

```yaml
arm:
  model: ../models/my_arm/urdf/my_arm.urdf
  mount_pos: [0.0, 0.0, 0.75]   # where the URDF's first link's origin goes: the table top
```

The first link in the URDF is screwed to the table at `mount_pos`. If its
origin isn't at the bottom of the base, raise or lower `mount_pos`. If the arm
faces the wrong way, set `mount_yaw_deg` (the arm's "forward" should be +x).

### 3. Map joints to servos

For each servo, in the order `arm.yaml` and `config.h` list them, name the URDF
joint it drives and say how servo degrees relate to joint angles:

```
servo angle = zero_deg + direction × joint angle
```

* **`joint`**: the URDF `<joint name=...>`. Get it wrong and the error lists
  the joints there are.
* **`zero_deg`**: the servo angle at which the joint is at 0. A URDF's 0 is the
  pose the arm was modelled in, which is often not the servo's 90°.
* **`direction`**: `1` if a bigger servo angle turns the joint the way its
  URDF `<axis>` calls positive (the right-hand rule: thumb along the axis,
  fingers curl the positive way), `-1` if the other way.

Example, from the example arm: its forearm was drawn pointing straight up
(joint 0), and with the servo at 90° the forearm is level, pointing forward.
That's +90° of joint about its `+y` axis, so `zero_deg = 90 + 90 = 180`. A
bigger servo angle raises the forearm, which is the negative way about `+y`,
so `direction: -1`.

Don't work these out on paper for long: guess, then let `--check` tell you
which way each servo really turns the camera.

Joints no servo drives (a gripper, a passive link) are locked at 0. Servo
joints must be revolute (hinge) joints.

### 4. Place the camera

```yaml
camera:
  mount_body: camera_link     # the URDF link the camera is fixed to
  pos: [0.0, 0.0, 0.02]       # lens position, in that link's frame (metres)
  forward: [0.0, 0.0, 1.0]    # the direction the lens looks, in that link's frame
  up: [-1.0, 0.0, 0.0]        # the direction that's "up" in the image
```

All three are in the link's own frame, *as the link is in the URDF's zero
pose*, so look at the link in your CAD model. `--check` reports where the
camera looks at the home pose and whether its image is upright.

### 5. Check it, then run it

```bash
python -m armsim --config config/sim_world_my_arm.yaml --check
python -m armsim --config config/sim_world_my_arm.yaml
python -m robot_arm --sim-world      # unchanged
```

To make it the default, copy your settings into `config/sim_world.yaml`.

### What's handled for you, and what isn't

The loader fixes what CAD exports usually get wrong for a simulator:

| In the URDF | What the simulator does |
|---|---|
| `package://` mesh paths | Resolves them (see step 1) |
| Visual and collision meshes | Draws the visual ones and collides with the collision ones (MuJoCo would otherwise drop the visuals) |
| Fixed links (`camera_link`, `tool0`...) | Keeps them, so the camera can go on one |
| COLLADA (`.dae`) meshes | MuJoCo loads STL, OBJ and MSH only. A `.dae` visual is skipped with a note (the collision shape is drawn instead). Convert with Blender or MeshLab |
| `effort="0"`, `lower="0" upper="0"` | Ignored: the servo model sets the torque, and an unset limit means no limit (noted) |
| Links touching the base at their joint | Not counted as collisions (they'd jam the joint) |
| A `world` link | Fine |

What only you can fix:

* **Units.** URDF is in metres. Meshes drawn in millimetres need
  `scale="0.001 0.001 0.001"` on each `<mesh>`; exporters normally add it.
  `--check` reports an arm several metres long if they didn't.
* **Masses.** CAD computes them from the materials you assigned. Unassigned
  parts get a default density, and a 3-D-printed part counted as solid steel
  makes the servos look far too weak. `--check` shows the total moving mass
  and each servo's gravity load; compare with a kitchen scale.
* **Overlapping links.** If neighbouring links overlap away from their joint
  in the CAD model, the arm "collides" with itself at rest. Fix the model, or
  set `arm: self_collision: false` (it still hits the table and objects).
* **Detail.** Collisions use each mesh's convex hull, so a U-shaped bracket
  collides like a solid block. Very detailed visual meshes slow the camera;
  a few thousand triangles per link is plenty.

---

## Adding objects

Anything the arm or camera should meet goes in `objects:` in
`config/sim_world.yaml`:

```yaml
objects:
  - name: cup                    # used by `place` and in messages
    shape: cylinder              # sphere | capsule | cylinder | box | ellipsoid | mesh
    size: [0.04, 0.045]          # radius, half-height (metres)
    pos: [0.32, 0.28, 0.795]     # where its CENTRE is: x ahead, y left, z up
    rgba: [0.95, 0.95, 0.95, 1]  # colour, 0..1
    mass: 0.15                   # kg; leave out (or 0) to fix it in place
    detect_as: cup               # what the simulated detector reports
  - name: bottle
    shape: mesh
    mesh: ../models/objects/bottle.stl
    scale: 0.001                 # the file is in millimetres
    pos: [0.42, -0.32, 0.75]     # a mesh is placed by its file's origin
    mass: 0.3
    detect_as: bottle
```

| Shape | `size:` |
|---|---|
| `sphere` | `[radius]` |
| `capsule`, `cylinder` | `[radius, half-length]` (along z) |
| `box` | `[half-x, half-y, half-z]` |
| `ellipsoid` | `[radius-x, radius-y, radius-z]` |
| `mesh` | none: give `mesh:` (an `.stl` or `.obj`) and `scale:` |

Also: `euler_deg: [x, y, z]` rotates it, and `collide: false` makes a ghost
the camera sees but nothing touches.

* **Heights.** `pos` is the centre, so something standing on the table top
  (z = 0.75) has z = 0.75 + its half-height. A mesh goes by its file's
  origin, usually the bottom. `--check` says if an object falls or flies off.
* **Fixed or movable.** With a `mass`, the object has physics: the arm can
  knock it over, and it falls if put in the air. Without, it never moves.
* **Detection labels.** The robot program's Hailo model (YOLOv8, trained on
  COCO) knows 80 kinds of things, so use their names: `person`, `cup`,
  `bottle`, `sports ball`, `book`, `cell phone`, `teddy bear`, `apple`...
  An object without `detect_as` is visible but never detected, like
  clutter. To have the arm track one, set `target_label` in `arm.yaml`
  (`autonomy: behaviors: center_on_target:`).
* **Meshes.** STL and OBJ files from Thingiverse, Printables or your CAD
  program work. Keep them closed (watertight) and under a few thousand
  triangles. Put them in `models/objects/`.

While the simulator runs, `objects` lists them and `place NAME X Y [Z]` moves
one (upright again; without Z, back to its configured height), so you can
test tracking without restarting.

For permanent furniture, edit `armsim/models/room.xml` (MuJoCo's XML format).
Anything in the room becomes detectable by adding its body name under
`detection: objects:`, the way `person` is.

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
| `servos: the arm model has no joint named '...'` | Use one of the joint names the message lists (from your URDF) |
| `these meshes in the URDF can't be found` | Set `arm: mesh_dir:` to the folder that has them ([step 1](#1-put-the-files-in-models)) |
| `--check`: `pan AWAY` / `tilt AWAY` | That servo's `direction` is wrong, or your arm really turns that way: then flip `pan_sign`/`tilt_sign` in `arm.yaml` |
| The arm is huge, or a speck | Mesh units: add or fix `scale="0.001 0.001 0.001"` on the URDF's `<mesh>` elements |
| `supervisor loop overran` warnings, camera fps low | The PC is busy rendering. Try `--no-camera`, or lower `camera.width/height/fps` in `config/sim_world.yaml` |
