# QDD48: a quasi-direct-drive actuator for the arm

A small robot joint built from a brushless motor, a 7:1 planetary gear stage, an mjbots
moteus-c1 controller and two absolute encoders, in a 48 mm square aluminium housing. It is
meant to replace the Miuzei 20 kg hobby servos at the base, shoulder and elbow of the arm, for
the job the arm has now: pressing keys on a keyboard, accurately and safely.

It follows the idea of the TA-40 smart actuator (motor, gearbox, driver and encoders in one
housing, on a CAN bus) without the harmonic drive. A 7:1 planetary is not as stiff, but it can
be pushed back by hand, which is what makes it safe next to people and lets it feel a key press.

**Status: design revision A. Nothing has been built or tested yet.** Values marked `MEASURE` in
`design/params.py` are assumptions from shop listings; check them on the real parts before you
order the machined ones (section 7.1).

![Section through QDD48-G](images/section_G.png)

| Document | What is in it |
|---|---|
| [BOM.md](BOM.md) | What to buy and what to have made, with links, quantities and costs ([bom_ots.csv](bom_ots.csv), [bom_mts.csv](bom_mts.csv)) |
| [manufacturing/README.md](manufacturing/README.md) | The files to send to the shops, and what to check when the parts arrive |
| [manufacturing/drawings/QDD48_drawing_set_revA.pdf](manufacturing/drawings/QDD48_drawing_set_revA.pdf) | All 18 drawing sheets (parts, tools, assemblies) |
| [calculations/CALCULATIONS.md](calculations/CALCULATIONS.md) | Torque, heat, strength, accuracy, transparency and safety numbers |
| [manufacturing/gears/GEARS.md](manufacturing/gears/GEARS.md) | Gear data, tooth profiles and notes for the EDM shop |

## 1. What it has to do

* Press keyboard keys: 0.45-0.65 N per key, about 1 N at bottom-out.
* Land the fingertip within about +/-2 mm of a key centre without help from the camera.
* Be safe beside people: low force and low reflected inertia, feel contact and stop, and know
  where the arm is at power-up so it never lurches.
* Stay close to the size of the Miuzei servo, and stay as cheap as the job allows.

Accuracy and safety come first; torque and speed matter much less.

## 2. How it works

From the back of the actuator to the output (the section above):

1. **Electronics bay** (behind the bulkhead of the main housing 101, closed by the printed rear
   cover 104). The moteus-c1 controller sits on four standoffs. Its on-board encoder chip faces
   forward and reads a 6 x 2.5 mm magnet in holder 207, on the tail of the sun rod (G, through the
   motor's hollow shaft) or on the motor's rear shaft (T), so the controller always knows the
   rotor angle.
2. **Motor bay.** The motor's base is screwed to the bulkhead from the bay side. Two motors fit,
   which gives the two variants (below).
3. **Rotor hub 206 and sun rod 205.** The hub is screwed to the motor's rotor and carries the
   12-tooth steel sun gear, bonded in.
4. **Planetary stage.** Three 30-tooth steel planets, each on two MR84ZZ bearings and a ground
   needle-roller pin, run between the sun and the 72 internal teeth cut into the aluminium ring
   housing 102. The ring is fixed, the planet carrier (201 + 202) is the output: 1 + 72/12 = 7:1.
5. **Output encoder.** A 32 mm ring magnet on the carrier's rear plate turns with the output. An
   MA600 sensor board beside it, behind the printed cap 105 on the +x side, reads the absolute
   angle of the output itself, after the gears, so backlash cannot hide from it.
6. **Output bearings.** Two thin 6706ZZ bearings (30 x 37 x 4) carry the carrier in the ring
   housing; the stainless lip plate 103 holds their outer rings.
7. **Output plate 203.** Your link bolts here: 4 x M3 on a 30 mm circle and a 6 H7 centring hole.
   The housing has 2 x M3 (5 deep) on each side face for brackets.

**Why 7:1 and not more.** The gear ratio multiplies the motor's torque by 7, but it multiplies the
rotor's inertia and friction seen from the output by 7 squared (49), not by 90 000 as a 300:1 servo
gearbox does. So the joint stays light to push back, and the motor current is an honest
measure of the joint torque: a key press shows up in the current, and so does a hand.

### Two variants

| | QDD48-G | QDD48-T |
|---|---|---|
| Motor | iFlight iPower GM3506 gimbal motor (hollow shaft) | T-Motor MN3508 KV380 |
| Size | 48 x 48 x 65.1 mm | 48 x 48 x 75.2 mm |
| Mass | 317 g | 332 g |
| Continuous / peak torque | 0.50 / 1.17 N m | 0.72 / 1.74 N m (continuous limited by the c1) |
| Torque to backdrive by hand | about 36 mN m | about 106 mN m |
| Used at | base, elbow (and wrist if you go to four actuators) | shoulder |

The G motor is smoother (less cogging) and more transparent; the T motor carries more torque for
the same heat. Both share every part except the main housing 101, the encoder cap 105, the sun
rod 205, the rotor hub 206 and the magnet holder 207.

## 3. Compared with the servo it replaces

| | Miuzei 20 kg servo | QDD48-G | QDD48-T | TA-40 (harmonic) |
|---|---|---|---|---|
| Size (mm) | 40 x 20 x 40.5 (54.5 with ears) | 48 x 48 x 65.1 | 48 x 48 x 75.2 | dia 40 x 55.6 |
| Mass | 60 g | 317 g | 332 g | 210 g |
| Peak torque | 1.96 N m (stall) | 1.17 N m | 1.74 N m | 3.3 N m |
| Backlash | 0.5-1 deg, plus deadband | 0.16 deg nominal | 0.16 deg | ~0.01 deg |
| Feedback to the Pi | none | motor and output angle, torque, temperature, faults | same | yes |
| Can be pushed back by hand | no | yes | yes | barely |
| Price each | $13-18 | about $400-820 (BOM.md) | about $440-870 | $448-646 |

To be plain about it: the QDD48 is about 1.6 times longer than the servo and about 5 times
heavier, and it costs far more. Its 48 mm square section is close to the servo's height with its
ears (54.5 mm). In return it brings a real motor controller, two absolute encoders, a torque
measurement and bearings that carry the arm's loads, which is what the accuracy and safety goals
need. The extra mass at the elbow is the reason the recommended configuration keeps the light
Miuzei servo at the wrist (section 4).

## 4. Which actuator goes where

| Configuration | Base | Shoulder | Elbow | Wrist | Verdict ([CALCULATIONS.md](calculations/CALCULATIONS.md), section 4) |
|---|---|---|---|---|---|
| **A (recommended)** | G | T | G | Miuzei servo | works; the shoulder runs close to its continuous rating at the far edge of the keyboard, so add the spring |
| C (budget) | G | G + 0.5 N m spring | G | Miuzei servo | works with margin, but only with the spring |

The **shoulder gravity spring** (a torsion spring on the shoulder axis, or an extension spring to
a lever on the upper arm) carries about 0.5 N m of the arm's weight over the keyboard. It belongs
to the arm's structure, not to the actuator. It is recommended in every configuration: it takes
most of the shoulder's heat away and makes the arm sink slowly, instead of dropping, when power is
cut. Set it so the unpowered arm just floats in the middle of the keyboard.

Two more things from the calculations for the arm's design:

* Put the **turntable on its own bearing** (a thin 6806/6808 or a lazy-susan ring in the base) and
  let the base actuator only turn it. Hung on the base actuator alone, the arm would rock by
  about 0.07 deg on its output bearings.
* The moteus-c1 is rated 5 A continuous without a heat sink. That is what limits the T
  actuator to 0.72 N m continuous, and why the spring is worth having even in configuration A.

## 5. Safety

### What the hardware gives you

* **Low force.** At its peak current setting the shoulder can push the fingertip with about
  6.7 N (G joints less); with the normal-use current limit (6 A on T) about 3.3 N. A Miuzei
  servo pushes 7.5 N at stall and does not notice that it is pushing.
* **Low inertia and backdrivable.** The arm moves when you push it (about 0.1-0.4 N at the
  fingertip). Nothing is wound up in a stiff gearbox.
* **Contact sensing.** The controllers measure motor current, so the joint torque is known to a
  few mN m. A key press (0.5 N) is visible; so is a hand.
* **Absolute position at power-up.** The output encoder knows where each joint is the moment
  power comes on. No homing move, no lurch.
* **Hard limits below the software.** Each moteus-c1 enforces its own position limits, current
  limit and command watchdog, whatever the Pi does.
* **Emergency stop.** A twist-release e-stop button in the 24 V line cuts power to all
  actuators (BOM.md, S5).

### What happens when power goes

The joints are backdrivable and have no brake, so with power cut **the arm falls under its own
weight**. It is light and slow to fall at the elbow, but the shoulder carries the whole arm. This is
the main reason for the shoulder spring: with it, the unpowered arm sinks slowly. Keep hands from
under the arm while it is powered; there are no pinch points in the actuators themselves (the
gears are fully enclosed), but the links can trap a finger against the table.

### What the arm software must do

These are requirements for the arm's control software (the `robot_arm` package, developed
separately); the actuators make them possible but do not enforce all of them:

1. **Send every position command with a torque cap and a watchdog** (`maximum_torque`,
   `watchdog_timeout` in the moteus Python library). If the Pi stops talking, each controller
   stops on its own within the timeout.
2. **Compare the measured joint torques with a gravity model** and stop (or back off) when the
   difference is larger than a key press should cause. This is the contact detection that a
   servo cannot do.
3. **Limit speed and acceleration** (`servo.default_velocity_limit`, `servo.default_accel_limit`):
   the motors could turn the output at more than 2900 deg/s; nothing here needs more than about
   120 deg/s.
4. **Start from where the arm is.** Read the absolute output angles at start-up and plan the first
   move from there.
5. **Stop everything on any controller fault** (over-temperature, over-current, lost encoder).

## 6. Accuracy

| Source of error, per joint | Size |
|---|---|
| Motor encoder after calibration, seen at the output | +/-0.036 deg |
| Gear transmission error (EDM profiles +/-5 um) | +/-0.065 deg |
| Backlash (lost motion), nominal / min / max | 0.16 / 0.11 / 0.27 deg |
| Output-bearing tilt (out of the joint's plane) | ~0.07 deg |

At the fingertip (260 mm reach) that is about **+/-0.6 mm typical** and **+/-2.9 mm worst case**,
before the links bend. Hobby servos manage +/-5 mm or more.

Two habits keep it at the typical end:

* **Approach every key from the same direction** (from above, moving down). Gravity then keeps
  the backlash taken up the same way at every joint.
* **Use both encoders.** The motor encoder (fine, smooth, before the backlash) controls the motor;
  the output encoder (after the backlash) gives the absolute angle at start-up and shows the
  backlash and any slip. Comparing the two is a free health check.

The camera on the wrist can then close the loop on the key itself and remove most of what is left.

**Output tilt.** The two deep-groove output bearings have a little internal play, which lets the
output tilt by about 0.07 deg under a side load (out of the joint's plane, so it does not change
the joint angle). It is small for this job. If it ever matters, two upgrades fit the same
envelope in a revision B: preload the pair with a thin spacer between the outer rings, or use a
thin-section crossed-roller bearing.

## 7. Building it

### 7.1 Before ordering the machined parts: measure the bought ones

Buy the motors, a moteus-c1, an MA600 breakout and the bearings first, and check these values in
`design/params.py` (they are tagged `MEASURE`). If one is off, change it, run
`python build_all.py` and the models, drawings and BOM follow.

| Value | Where it matters |
|---|---|
| Motor heights (GM3506 17.8 mm, MN3508 26.5 mm, mounting face to rotor top) and bell diameters | hub position, sun length, housing length |
| Motor base and rotor screw patterns and thread depths (GM3506: M3 base holes 16 / 19 mm apart, M2.5 rotor holes 12 mm apart) | bulkhead slots, hub holes, screw lengths |
| MN3508 rear shaft (4 mm dia, 4 mm long) | c1 magnet holder 207T |
| GM3506 bell: cylindrical length at the top >= 1 mm | the hub's centring skirt |
| moteus-c1 component heights (0.9 mm motor side, 6.5 mm far side) | bay depth, standoffs |
| MA600 board outline, chip and connector position (from the mjbots STEP) | window and cap 105 |
| GH connector clearance under the cap | cap depth (4 mm) |

A printed fit check (manufacturing/README.md) is the cheap way to catch the rest.

### 7.2 Ordering

[BOM.md](BOM.md) lists everything with links. The machined parts go to the shops described in
[manufacturing/README.md](manufacturing/README.md); quote all parts of one arm together.

### 7.3 Tools and supplies

Hex keys 1.3 / 1.5 / 2 mm and a PH0 screwdriver, a small torque screwdriver (0.25-1 N m), a vise with soft jaws or a small
arbor press, the two assembly tools (901 sun centring jig, 902 bearing press sleeve), a depth gauge
(or a straight edge and feeler gauges), isopropyl alcohol, the Loctite products and grease in BOM.md
section 4, and a soldering iron for the motor leads.

Adhesive rules: degrease both surfaces with isopropyl alcohol. Stainless steel and aluminium are
slow surfaces for Loctite retaining compounds: give each bond 24 h at room temperature before
loading it (Loctite SF 7649 activator speeds this up). Screws into metal get Loctite 243 and the
torques on the assembly drawing (M2 0.25 N m, M2.5 0.5 N m, M3 0.9 N m).

### 7.4 Assembly

Inspect the parts first (manufacturing/README.md). The assembly drawings
(`manufacturing/drawings/QDD48-G_...pdf`, `QDD48-T_...pdf`) show where everything goes.

**Carrier**

1. Press the 3 mm dowel pin into its hole in the carrier shaft 201 (Loctite 641).
2. Press the three needle rollers into the dia 4 P7 holes of 201, square, to the depth on the
   drawing.
3. Push two MR84ZZ into each planet 204 (light press into the 8 K6 bore). Grease the pins thinly
   and slide the planets on.
4. Put Loctite 648 on the free ends of the pins and push the rear plate 202 on until its bosses
   clamp the planet bearings' inner rings. Check that each planet turns freely. Let it cure.
5. Bond the ring magnet onto the spigot of 202 with Loctite 638. Keep steel tools away from it: it
   is brittle and snaps onto steel hard enough to crack.
6. Press both 6706ZZ onto the 30 k5 seat of 201 with Loctite 641, pushing **on the inner rings
   only** with the press sleeve 902, until the rear bearing sits on the shoulder.

**Motor, hub and sun**

7. Put the motor into the main housing 101, its leads through the slot in the bulkhead, and screw
   it from the bay side with 4 x M3 x 6 low-head screws (Loctite 243). Leave them just snug: the
   holes are oversize so that the motor can still move to centre.
8. Screw the rotor hub 206 to the rotor (G: 4 x M2.5 x 5, tight, the skirt centres it on the bell;
   T: 4 x M3 x 5, snug only).
9. Put Loctite 638 on the shank of the sun rod 205 and slide it into the hub (on G its tail goes
   through the motor's hollow shaft).
10. Fit the ring housing 102 onto 101 (the spigot enters the groove) with 4 x M2.5 x 12 countersunk
    screws at the corners.
11. Slide the **centring jig 901** into the bearing bore of 102 and over the sun's teeth. It holds
    the sun on the axis of the output bearings and so pulls the motor into line. Now tighten the
    motor screws (and on T the hub screws) through the bay, and leave the jig in place while the
    638 cures (24 h).
12. Take the jig out. Turn the rotor by hand: the sun should run true (0.02 mm or better on a dial
    gauge, if you have one).
13. Bond the c1 magnet into its holder 207, and the holder onto the sun rod's tail (G) or the
    motor's rear shaft (T), pushed fully home, both with Loctite 638.

**Gear stage and output**

14. Put a thin film of grease (Super Lube 21030) on the sun and ring teeth. More is not better: it
    adds drag that the joint then has to overcome when you push it.
15. Insert the carrier from the front, turning it slowly so that the planets find the sun and the
    ring, and push the bearings into the 37 H7 bore until the rear outer ring sits on the ends of
    the ring-gear teeth.
16. **Measure the stand-out** of the front outer ring above the front face of 102 with the depth
    gauge. It should be 0 to 0.10 mm, so that the lip plate clamps the rings. Bearing widths vary
    by up to 0.12 mm each, so it can come out below the face. If it does, lay a shim ring on the
    outer ring: 0.05 or 0.10 mm stainless shim, inner diameter 35.2 mm, outer 36.9 mm (it must
    touch the outer ring only).
17. Screw on the lip plate 103 (4 x M2 x 4 button heads, Loctite 243, 0.25 N m). The output must
    still turn smoothly.
18. Put the output plate 203 on: dowel into its hole, pilot into the carrier, 4 x M2.5 x 8
    countersunk screws (Loctite 243).
19. Backdrive the output by hand through a full turn: smooth, no tight spot, no click.

**Electronics**

20. Solder the three motor leads to the c1's phase pads, in any order (calibration sorts out the
    order). Keep them short.
21. Mount the c1 on the bay standoffs, encoder chip toward the motor (4 x M2.5 x 5). Lead the XT30
    and CAN (PH3) leads out through the side windows of the bay.
22. Screw the MA600 board to the shelf of cap 105 (2 x M2 x 3, chip toward the magnet), plug in its
    cable, lead it into the bay to the c1's AUX2 port, and screw the cap to the +x face
    (2 x M2.5 x 6).
23. Leave the rear cover 104 off until the first power-up has passed, then fit it (4 x M2 x 5).

### 7.5 First power-up and calibration

Everything here uses mjbots' own tools: `pip install moteus moteus-gui` on the Pi or a laptop,
with the USB CAN-FD adapter connected and the bus wired as in section 8. The
[moteus documentation](https://mjbots.github.io/moteus/) has the details of every setting named
here.

1. **One controller at a time,** set its CAN ID: base 1, shoulder 2, elbow 3. In
   `python -m moteus_gui.tview --target 1`: `conf set id.id 2`, then `conf write`.
2. **Calibrate the motor** with nothing attached to the output (the motor turns several times):
   `python -m moteus.moteus_tool --target 2 --calibrate`.
3. **Set up the output encoder** on AUX2 as in mjbots' guide
   [Configuring an off-axis MA600 encoder with moteus](https://blog-575.pages.dev/2025/02/27/configuring-an-off-axis-ma600-encoder-with-moteus):
   the MA600 as a second position source with the output as its reference,
   `motor_position.rotor_to_output_ratio` = 1/7 (0.142857), and the MA600 used to set the absolute
   output position at start-up while the motor encoder runs the control loop. Then set the output
   zero with the joint at its zero angle.
4. **Set the limits**, then `conf write`:
   * `servopos.position_min` / `servopos.position_max`: the joint's range, in output turns,
     a little inside the arm's mechanical stops.
   * `servo.max_current_A`: 3 A on G (its winding resistance limits it to about 4 A anyway);
     6 A on T for normal use (holds the stretched-out arm and accelerates it; 12 A is its peak).
   * `servo.default_velocity_limit` and `servo.default_accel_limit`: start at 0.3 turn/s and
     1 turn/s^2 at the output.
   * `servo.default_timeout_s`: the watchdog, for example 0.1 s.
   * `servo.flux_brake_min_voltage`: a little above the supply (25.5 V on 24 V). The supply cannot
     take energy back; flux braking burns it in the motor instead of letting the bus voltage rise
     when a joint brakes.
5. **Tune** the position gains with mjbots' tuning guide; the defaults are a safe start for these
   small motors.

### 7.6 Bring-up checks

* **Transparency:** with the controller in stop mode, the output should turn with two fingers
  (about 36 mN m on G, 106 mN m on T).
* **Backlash:** hold the output still and rock the motor gently both ways: the difference between
  the motor angle / 7 and the MA600 angle is the lost motion (expect about 0.16 deg; more than 0.3
  deg means a gear or bearing problem).
* **Heat:** hold the shoulder's worst keyboard pose for 15 minutes. The motor case should stay below
  about 70 C (an IR thermometer is enough). The calculations assume 7 K/W from the windings to the
  air; this test tells you the real number.
* **Holding current:** compare the shoulder's current over the keyboard with CALCULATIONS.md
  (about 3.9 A typical on T without the spring, much less with it).

## 8. Connecting it to the Raspberry Pi

```
Raspberry Pi 5 --USB-- mjcanfd-usb-1x --PH3-- c1 base(1) --PH3-- c1 shoulder(2) --PH3-- c1 elbow(3) --[120 ohm]
                                                                                    (junction board if needed)
24 V supply --e-stop-- XT30 star ------------- c1 base ------- c1 shoulder ------- c1 elbow
Raspberry Pi 5 --USB-- Arduino (as now) -- Miuzei wrist servo
```

The pi3hat CAN board does not fit a Raspberry Pi 5 (and the Hailo AI HAT is on the header), so
the CAN-FD bus comes from a USB adapter. The adapter terminates its own end of the bus; put the
120 ohm terminator at the far end. Never plug or unplug an XT30 with the power on.

On the Pi, the [moteus Python library](https://pypi.org/project/moteus/) does the talking:

```python
import asyncio
import moteus

async def main():
    shoulder = moteus.Controller(id=2)
    await shoulder.set_stop()                        # clears a fault, motor off
    state = await shoulder.query()
    print("shoulder at", state.values[moteus.Register.POSITION], "turns")   # absolute, output side

    # Go to 0.10 turn (36 deg). Every command carries a torque cap and a watchdog.
    for _ in range(500):
        state = await shoulder.set_position(position=0.10, velocity=0.0,
                                            maximum_torque=0.8,      # N m at the output
                                            watchdog_timeout=0.1,    # s
                                            query=True)
        if abs(state.values[moteus.Register.POSITION] - 0.10) < 0.001:
            break
        await asyncio.sleep(0.01)
    print("torque", state.values[moteus.Register.TORQUE], "N m")      # for contact detection

asyncio.run(main())
```

For the arm software this means a second kind of joint next to the Arduino-driven servo: three
joints on the CAN bus that report position, velocity, torque, temperature and faults at a few
hundred hertz, and the wrist still on the Arduino. The safety rules in section 5 belong in that
joint layer.

## 9. The design files

```
hardware/actuator/
  README.md                  this file
  BOM.md, bom_ots.csv, bom_mts.csv
  requirements.txt           Python packages for the scripts
  design/
    params.py                every dimension and number (edit this)
    gears.py                 tooth profiles, mesh check            -> manufacturing/gears/
    cad.py                   3-D models, fit and overlap checks    -> manufacturing/step, stl, assembly
    calc.py                  calculations                          -> calculations/CALCULATIONS.md
    drawings.py              2-D drawings                          -> manufacturing/drawings/
    bom.py                   bill of materials                     -> BOM.md, bom_*.csv
    build_all.py             runs all of the above in order
  calculations/              CALCULATIONS.md, masses.json, cad_check.json
  manufacturing/             everything for the shops (see its README)
  images/                    sections, gear mesh, drawing previews
```

To rebuild after changing `params.py` (about five minutes; CadQuery needs Python 3.10 or newer):

```bash
pip install -r requirements.txt
```

```bash
cd design && python build_all.py
```

`python build_all.py calc bom` runs only the named steps.

## 10. Known limitations and next steps

* Not built yet. The first actuator will show what the calculations missed; expect a revision B.
* The `MEASURE` values (section 7.1) come from listings, not drawings.
* The arm falls when power is cut unless the shoulder spring is fitted.
* The output-bearing stand-out may need a shim (step 16).
* The moteus-c1 has no heat sink here, which caps the T actuator at 0.72 N m continuous.
* Cost: machining the gear parts dominates. BOM.md, section 7, lists where to cut, including a
  ready-made alternative (DAMIAO DM-J3507-2EC).
