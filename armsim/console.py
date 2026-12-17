"""The simulator's command prompt: inspect the world and inject faults.

This is where the simulator earns its keep. Real hardware fails in ways
that are hard (or expensive) to trigger on purpose: a USB cable pulled
mid-move, the Arduino rebooting, the sketch hanging, the camera dying,
someone bumping the arm. Here each is one command, so you can check that the
robot program notices and reacts the way it should.

Commands run on the simulation thread via ``Simulation.call``, so this
console never touches simulation state directly (the same single-writer
idea as the robot program's Supervisor).
"""

from __future__ import annotations

import cmd
import shlex

from armsim.simulation import Simulation, SimulationError


class SimConsole(cmd.Cmd):
    intro = "Simulator console. Type `help` for commands, `quit` to stop the simulator."
    prompt = "sim> "

    def __init__(self, sim: Simulation) -> None:
        super().__init__()
        self.sim = sim

    # -- plumbing -----------------------------------------------------------------

    def onecmd(self, line: str) -> bool:
        try:
            return super().onecmd(line)
        except (SimulationError, ValueError) as exc:
            print(f"error: {exc}")
        except TimeoutError:
            print("error: the simulation did not respond (is it still running?)")
        return False

    def emptyline(self) -> bool:
        return False  # don't repeat the last command (it might be `unplug`)

    def default(self, line: str) -> None:
        print(f"unknown command: {line.split()[0]!r} (try `help`)")

    # -- looking --------------------------------------------------------------------

    def do_status(self, arg: str) -> None:
        """status
        Board, serial port, camera, joints (commanded vs. actual angle), contacts."""
        print(self.sim.call(self.sim.describe))

    # -- the Arduino and its cable ------------------------------------------------------

    def do_reset(self, arg: str) -> None:
        """reset
        Press the Arduino's reset button: it reboots (servos go limp for ~1 s).
        Expect the robot program to fault with ARDUINO_RESET or COMM_TIMEOUT."""
        self.sim.call(self.sim.press_reset)

    def do_unplug(self, arg: str) -> None:
        """unplug
        Pull the USB cable: the serial port vanishes and the Uno loses power.
        Expect COMM_LOST in the robot program. Undo with `plug`."""
        self.sim.call(self.sim.unplug_usb)

    def do_plug(self, arg: str) -> None:
        """plug
        Plug the USB cable back in (the Uno powers up and boots)."""
        self.sim.call(self.sim.plug_usb)

    def do_freeze(self, arg: str) -> None:
        """freeze [SECONDS]
        Hang the Arduino sketch (as if stuck in a loop) for SECONDS (default 2).
        Servos hold their last position; telemetry stops. Expect COMM_TIMEOUT."""
        seconds = float(arg) if arg.strip() else 2.0
        self.sim.call(lambda: self.sim.freeze_firmware(seconds))

    # -- the camera ---------------------------------------------------------------------

    def do_camera(self, arg: str) -> None:
        """camera on|off
        Stop or restart camera frames. With the camera off during autonomous
        mode, the robot program should fall back to MANUAL (vision lost)."""
        word = arg.strip().lower()
        if word not in ("on", "off"):
            print("usage: camera on|off")
            return
        self.sim.call(lambda: self.sim.set_camera(word == "on"))

    # -- the world ----------------------------------------------------------------------

    def do_target(self, arg: str) -> None:
        """target [patrol|wander|stop|hidden] | target at X Y | target speed M_PER_S
        Control the person: walk back and forth, wander, stand still, leave the
        room, stand at (X, Y) metres (X forward from the arm, Y to its left)."""
        words = shlex.split(arg)
        print(self.sim.call(lambda: self.sim.target(words)))

    def do_objects(self, arg: str) -> None:
        """objects
        List the objects from sim_world.yaml, what the detector calls them,
        and where they are now."""
        print(self.sim.call(self.sim.objects_report))

    def do_place(self, arg: str) -> None:
        """place NAME X Y [Z]
        Move an object to (X, Y) metres, upright, e.g. `place cup 0.3 -0.2`
        (X forward from the arm, Y to its left). Without Z it keeps its
        configured height (standing on the table, for the cup)."""
        words = shlex.split(arg)
        if len(words) not in (3, 4):
            print("usage: place NAME X Y [Z]")
            return
        name, x, y = words[0], float(words[1]), float(words[2])
        z = float(words[3]) if len(words) == 4 else None
        self.sim.call(lambda: self.sim.place_object(name, x, y, z))

    def do_push(self, arg: str) -> None:
        """push JOINT TORQUE_NM [SECONDS]
        Apply an outside torque to a joint (someone bumps the arm), e.g.
        `push shoulder 0.8 1` (JOINT as named in sim_world.yaml's servos).
        Positive pushes toward bigger servo angles. The servo fights back;
        watch `status`."""
        words = shlex.split(arg)
        if len(words) not in (2, 3):
            print("usage: push JOINT TORQUE_NM [SECONDS]")
            return
        joint, torque = words[0], float(words[1])
        seconds = float(words[2]) if len(words) == 3 else 1.0
        self.sim.call(lambda: self.sim.push(joint, torque, seconds))

    def do_payload(self, arg: str) -> None:
        """payload KG
        Hang extra mass on the camera's link (e.g. a future gripper) and see how
        far the joints sag below their commanded angles. `payload 0` removes it."""
        if not arg.strip():
            print("usage: payload KG")
            return
        kilograms = float(arg)
        self.sim.call(lambda: self.sim.set_payload(kilograms))

    # -- leaving ------------------------------------------------------------------------

    def do_quit(self, arg: str) -> bool:
        """quit
        Stop the simulator."""
        self.sim.stop()
        return True

    do_exit = do_quit

    def do_EOF(self, arg: str) -> bool:  # Ctrl-D
        print()
        return self.do_quit(arg)
