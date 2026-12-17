# Hardware Setup and Bring-up

Bring the system up **one layer at a time**. Each step below proves one
piece works before the next depends on it. When something goes wrong, you'll
know exactly which layer to look at.

**Before any of this**, run your firmware and config through the 3-D
simulator's pre-flight checklist ([SIMULATION.md](SIMULATION.md)). Set the
simulator's link lengths and servo specs to match your arm first. It catches
logic mistakes, wrong directions and collisions while nothing real can break.

---

## 1. Wiring

```text
                 ┌─────────────── USB cable (data + Arduino power) ───────────────┐
                 │                                                                │
        ┌────────┴────────┐                                              ┌────────┴────────┐
        │ Raspberry Pi 5  │                                              │  Arduino Uno    │
        │ + Hailo AI HAT  │                                              │                 │
        │ + Camera Module │                                              │ D3 ─── base     │ signal
        └─────────────────┘                                              │ D5 ─── shoulder │ wires
                                                                         │ D6 ─── elbow    │ (orange/
                                                                         │ D9 ─── wrist    │  yellow)
                                                                         │ GND ──┐         │
                                                                         └───────┼─────────┘
                                                                                 │ common ground!
        ┌──────────────────────────┐                                             │
        │ Servo power supply       │  + ──────────── red wires of all servos     │
        │ 5-6 V, enough amps       │  − ──────────── brown/black wires ──────────┘
        └──────────────────────────┘      (1000 µF capacitor across + and −, near the servos)
```

**Power is the #1 source of trouble**:

* **Never power the servos from the Arduino's 5 V pin.** A single servo
  starting up can draw more than the Arduino (or the Pi's USB port) can supply.
  The voltage sags, the Arduino resets, and the Pi reports `ARDUINO_RESET`.
* Size the supply for the **stall** current of all servos at once. For
  MG996R-class servos that's ~2.5 A each, so a 5-6 V, 10 A supply for four.
* **Connect the grounds**: servo supply − to Arduino GND. Without a shared
  ground reference the signal wires are meaningless and servos jitter wildly.
* Put a **physical switch** on the servo supply within reach. It's the real
  emergency stop.
* Power up with the arm **resting in its park pose** (`poses.park` in
  `arm.yaml`, the pose `quit` leaves it in). When the servos are first
  attached, the firmware holds them at that pose (`restDeg` in `config.h`),
  then the Pi moves the arm home slowly. If the arm is somewhere else, the
  servos jump to the park pose at full speed, and no software can prevent
  that (hobby servos don't know where they are until the first pulse). So
  the very first time, and after any crash, fold the arm into the park pose
  by hand before powering the servos.

### Restarts and the Uno auto-reset

Opening the serial port toggles the USB DTR line, which **resets an Uno or
Nano**. That's handy for uploading sketches, but it means that every time the
Pi program starts, the Arduino reboots, stops sending pulses for ~2 s (most
servos go limp), and then waits, detached, for the Pi to `ATTACH`.

* Start the program with the arm **resting in the park pose**. The shutdown
  sequence (`quit`) leaves it in exactly that pose for this reason.
* To make the Arduino survive Pi restarts, disable auto-reset with a
  **10 µF capacitor between RESET and GND**, and remove it when uploading new
  firmware. The Pi then sees no `BOOT` message, waits `serial.boot_wait_s`,
  and carries on. Initialization already handles both cases.

Pins, calibration and hard limits live in `firmware/arm_firmware/config.h`.
Any digital pin works with the Servo library; avoid D0/D1 (USB serial).

---

## 2. Flash the Arduino

**Arduino IDE:** open `firmware/arm_firmware/arm_firmware.ino` (the IDE shows
the other files as tabs) → *Tools › Board › Arduino Uno* (or Nano) → select
the port → *Upload*.

**arduino-cli:**

```bash
arduino-cli core install arduino:avr
arduino-cli lib install Servo
arduino-cli compile --fqbn arduino:avr:uno firmware/arm_firmware
arduino-cli upload  --fqbn arduino:avr:uno -p /dev/ttyACM0 firmware/arm_firmware
```

(Nano clones with the old bootloader: `--fqbn arduino:avr:nano:cpu=atmega328old`.)

---

## 3. Prepare the Raspberry Pi

Raspberry Pi OS (64-bit, Bookworm or later) on a Pi 5.

```bash
sudo apt update && sudo apt full-upgrade -y

# Hailo runtime, drivers, and the models in /usr/share/hailo-models
sudo apt install -y hailo-all
# Camera library + OpenCV (OpenCV is only used for the optional video overlay)
sudo apt install -y python3-picamera2 python3-opencv
sudo reboot

# Let your user open the serial port without sudo, then log out and back in
sudo usermod -aG dialout $USER
```

Check the hardware is visible:

```bash
hailortcli fw-control identify      # should describe the Hailo-8 / Hailo-8L
rpicam-hello --list-cameras         # should list the imx708 (Camera Module 3)
ls /usr/share/hailo-models/         # pick the right .hef for vision.model_path
ls /dev/serial/by-id/               # the Arduino's stable device path
```

Install this project in a virtual environment that can **also see the apt
packages** (picamera2 and Hailo are installed system-wide and can't be
pip-installed):

```bash
git clone <this repo> ~/Arm && cd ~/Arm
python3 -m venv --system-site-packages .venv
source .venv/bin/activate
pip install -e ".[dev]"
pytest                                # everything should pass on the Pi too
```

Then edit `config/arm.yaml`: `serial.port`, `vision.model_path`, and your joint
limits and poses.

**Tip: develop from your laptop.** VS Code's *Remote - SSH* extension opens
the Pi's folder in your local editor, with debugging, terminals and all.

---

## 4. Staged bring-up checklist

### Stage 1: firmware alone (Arduino IDE Serial Monitor, 115200 baud, "Newline")

- [ ] After reset you see `$BOOT,2.0.0*08` followed by `$TEL,DET,...` lines.
- [ ] `$HELLO,1*5F` → `INFO`, four `LIM` lines, `ACK`.
- [ ] Take the servo horns off (or disconnect the linkage) for the first
      power-up. `$ATTACH,3*14` → servos hum and hold their rest angles
      (`restDeg` in `config.h`). Fit the horns with the arm in that pose.
- [ ] Within 0.5 s telemetry shows `FLT,1`: the watchdog tripped because you
      stopped talking. **That's correct.** Send `$CLEAR,2*47`.

### Stage 2: Pi + Arduino, no camera

Close the Serial Monitor first (only one program can use the port).

```bash
python -m robot_arm --no-vision --log-level INFO
```

- [ ] Reaches `READY` (the log shows `INITIALIZING -> HOMING -> READY`).
- [ ] `jog base 5`, `jog base -5`: the joint moves the way you expect. If
      it's reversed, swap `pulseAt0`/`pulseAt180` for it in `config.h`.
- [ ] Repeat for every joint, then calibrate (below) and set real limits.
- [ ] `e` freezes the arm; `reset` re-homes it.
- [ ] Kill the Pi program abruptly while `READY` (from a second terminal:
      `pkill -9 -f robot_arm`). Within 0.5 s the Arduino watchdog freezes the
      arm in place. Support the arm, then start the program again (opening
      the port resets the Uno, see "Restarts and the Uno auto-reset" above);
      it re-handshakes and re-homes.
- [ ] (Optional, arm supported by hand) unplug the USB cable: the Pi reports
      `COMM_LOST`. If the Arduino is powered only by USB, unplugging also
      cuts *its* power, so the servos stop getting pulses and go limp. Plug
      it back in and `reset`.
- [ ] `quit` parks and releases the arm.

### Stage 3: camera + Hailo, simulated Arduino

Set `stream.enabled: true` in `arm.yaml`, then:

```bash
python -m robot_arm --sim-arduino
```

- [ ] `status` shows `Vision  ~30 fps`.
- [ ] Open `http://<pi-address>:8000` and check that the boxes follow objects.
- [ ] `detections` lists what's in front of the camera.
- [ ] If detections are noticeably poor, check the color order the model
      receives: see `LORES_FORMAT` in `vision/camera.py`.

### Stage 4: everything

```bash
python -m robot_arm
```

- [ ] `behavior center_on_target`, `mode auto`, and stand in front of it.
- [ ] If the arm turns **away** from you, flip `pan_sign` (or `tilt_sign`) in
      `arm.yaml`.
- [ ] If it oscillates, lower `gain_deg`; if it's sluggish, raise it a bit.
- [ ] Step out of view: the log shows `target 'person' lost` and the arm holds
      still. Step back in and it resumes tracking.
- [ ] (Never hot-unplug the camera ribbon.) The "vision pipeline stalls →
      autonomy stops and returns to MANUAL without a fault" case is covered by
      the automated test `test_losing_vision_degrades_to_manual_without_faulting`.

---

## 5. Calibrating a servo

The default mapping (500 µs = 0°, 2500 µs = 180°) is only typical. For each joint:

1. Temporarily set that joint's limits wide in *both* `config.h` and `arm.yaml`
   (carefully, with the arm free to move).
2. `move` it to 0 and 180 (or the widest angles it can safely reach) and
   measure the real angle with a protractor.
3. Adjust `pulseAt0` / `pulseAt180` in `config.h` until commanded equals actual.
4. Set real **hard** limits in `config.h` (where the joint would hit something),
   then slightly narrower **soft** limits in `arm.yaml`.
5. Re-flash, restart, and check that the handshake passes.

---

## 6. Running over SSH

If your SSH connection drops, the program receives SIGHUP, parks the arm and
exits. That's safe, but annoying mid-session. Run it inside **tmux** so it
survives disconnects:

```bash
tmux new -s arm          # start a session
python -m robot_arm
# Ctrl-b then d          -> detach (the program keeps running)
tmux attach -t arm       # reconnect later
```

A second SSH window with `tail -f ~/Arm/logs/arm.log` is the best way to see
what's going on.

---

## 7. Troubleshooting

| Symptom | Likely cause | Fix |
|---|---|---|
| `ARDUINO_RESET` fault, often when moving | Servo supply brownout | Separate/bigger supply, common ground, capacitor |
| `HANDSHAKE_FAILED` | Wrong port/baud, Serial Monitor still open, firmware not flashed | Check `serial.port`; close other programs using the port |
| `Permission denied: /dev/ttyACM0` | User not in `dialout` | `sudo usermod -aG dialout $USER`, log out/in |
| `CONFIG_MISMATCH ... exceeds firmware hard limits` | `arm.yaml` limits wider than `config.h` | Narrow `arm.yaml` or widen `config.h` and re-flash |
| `CONFIG_MISMATCH ... major version` | Old firmware on the board | Re-flash `firmware/arm_firmware` |
| `COMM_TIMEOUT` | Cable, USB hub power, Arduino hung | Try another cable/port; check `bad_lines` in the log |
| Servos jitter at rest | No common ground, noisy supply, cheap servos | Ground, capacitor, shorter signal wires |
| Arm jumps at power-up | Not resting in the park pose when attached | Fold it into the park pose by hand before powering the servos |
| `CONFIG_MISMATCH` ... "rest angle" | `restDeg` in `config.h` and `poses.park` in `arm.yaml` differ | Make them match, re-flash |
| `vision failed to start` in the log | Hailo not installed/detected, wrong `.hef` path | `hailortcli fw-control identify`, `ls /usr/share/hailo-models` |
| Camera not found | Ribbon cable backwards or loose (Pi 5 uses the smaller 22-pin connector) | Reseat; `rpicam-hello --list-cameras` |
| `supervisor loop overran` warnings | Pi overloaded | Disable the video stream; check `top` |

---

## 8. Upgrades worth considering

* **Feedback servos** (with a 4th wire from the internal potentiometer) or
  external encoders: the firmware can then report *measured* angles and
  detect stalls and collisions (compare commanded vs. measured).
* **Current sensing** on the servo supply (e.g. an INA219): detect a jam
  before a servo burns out.
* **Hardware e-stop button** wired to an Arduino input that triggers the same
  code path as the `ESTOP` command. The Pi already treats a firmware-reported
  `EST` state as an e-stop.
