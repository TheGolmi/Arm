"""Interactive command shell: how you drive the arm over SSH.

Built on Python's standard-library ``cmd.Cmd``, which gives us for free:

* a prompt and read-eval loop,
* ``help`` / ``help <command>`` generated from each method's docstring,
* tab completion (``complete_<command>`` methods) and, with ``readline``,
  arrow-key history,
* **adding a command = adding one method.** Write ``def do_wave(self, arg):``
  with a docstring and ``wave`` exists, listed in ``help``.

The shell is deliberately *thin*. It parses what you type, turns it into a
request object, hands it to the supervisor, and prints the answer. It never
decides whether something is allowed (the supervisor does) and never
touches hardware. So a future web UI or gamepad controller can reuse all
the same requests and rules.

Safety choices you'll notice:

* **Ctrl-C = STOP**, not "exit". In a robot shell the panic reflex should
  stop the robot; use ``quit`` (or Ctrl-D) to leave.
* **Pressing Enter on an empty line does nothing.** ``cmd.Cmd``'s default
  repeats the last command, which after ``jog elbow 10`` means one stray
  keypress moves the arm again.
* ``estop`` (or just ``e``) is the fastest command to type.

Adding your own command: see "Adding a shell command" in README.md.
"""

from __future__ import annotations

import cmd
import contextlib
import os
import select
import sys
import time
from pathlib import Path
from typing import IO

from robot_arm.autonomy.behavior import available_behaviors
from robot_arm.config import ArmConfig
from robot_arm.core.requests import (
    CommandResult,
    GotoPoseRequest,
    JogRequest,
    MoveRequest,
    ResetRequest,
    SelectBehaviorRequest,
    SetModeRequest,
    StopRequest,
)
from robot_arm.core.states import ArmState, ControlMode
from robot_arm.core.status import SystemStatus
from robot_arm.core.supervisor import Supervisor

try:  # arrow-key history + tab completion on Linux/macOS
    import readline
except ImportError:  # pragma: no cover - e.g. plain Windows
    readline = None  # type: ignore[assignment]

HISTORY_FILE = Path.home() / ".robot_arm_history"

INTRO = """
Robot arm control shell. Type 'help' for commands, 'help <command>' for details.
  Ctrl-C = STOP the arm     'e' = EMERGENCY STOP     'quit' = park and exit
Logs: tail -f logs/arm.log   (in another terminal)
"""


class ArmShell(cmd.Cmd):
    """The operator's terminal interface."""

    intro = INTRO

    def __init__(
        self,
        supervisor: Supervisor,
        stdin: IO[str] | None = None,
        stdout: IO[str] | None = None,
    ) -> None:
        super().__init__(stdin=stdin, stdout=stdout)
        if stdin is not None:
            self.use_rawinput = False  # read from the given stream, not input()
        self._sup = supervisor
        self._cfg: ArmConfig = supervisor.config
        self._update_prompt()

    # ------------------------------------------------------------------ running

    def run(self) -> None:
        """Run the shell until 'quit'. Ctrl-C stops the arm and keeps going."""
        self._load_history()
        intro: str | None = self.intro
        try:
            while True:
                try:
                    self.cmdloop(intro)
                    return
                except KeyboardInterrupt:
                    self._print("\n^C -> STOP   (type 'quit' to exit)")
                    self._report(self._sup.request(StopRequest()))
                    intro = ""  # don't repeat the banner
        finally:
            self._save_history()

    # ------------------------------------------------------------------ cmd.Cmd hooks

    def emptyline(self) -> bool:
        return False  # do NOT repeat the previous command (see module docstring)

    def default(self, line: str) -> None:
        self._print(f"unknown command: {line.split()[0]!r}  (type 'help')")

    def postcmd(self, stop: bool, line: str) -> bool:
        self._update_prompt()
        return stop

    def _update_prompt(self) -> None:
        status = self._sup.status.get()
        if status is None:
            self.prompt = "arm> "
        else:
            self.prompt = f"arm[{status.state}|{status.mode}]> "

    # ------------------------------------------------------------------ information

    def do_status(self, arg: str) -> None:
        """status
        Show state, mode, joint angles, fault, behavior and vision summary."""
        self._print(format_status(self._sup.status.get(), self._cfg))

    def do_watch(self, arg: str) -> None:
        """watch [SECONDS]
        Live one-line status display. Press Enter to stop watching
        (or give SECONDS to watch for a fixed time). Ctrl-C still stops the arm."""
        try:
            duration = float(arg) if arg.strip() else None
        except ValueError:
            self._print("usage: watch [SECONDS]")
            return
        interactive = duration is None and sys.stdin.isatty()
        if duration is None and not interactive:
            duration = 3.0  # piped input: can't wait for Enter
        end = time.monotonic() + (duration or 0.0)
        version = 0
        try:
            while True:
                status, version = self._sup.status.wait_newer(version, timeout=1.0)
                self.stdout.write("\r\033[K" + format_status_line(status, self._cfg))
                self.stdout.flush()
                if interactive:
                    if _enter_pressed(0.2):
                        break
                else:
                    time.sleep(0.2)
                    if time.monotonic() >= end:
                        break
        finally:
            self.stdout.write("\n")

    def do_detections(self, arg: str) -> None:
        """detections
        List what the vision system sees in the most recent frame."""
        status = self._sup.status.get()
        if status is None or status.vision is None:
            self._print("no vision data (vision disabled or not started)")
            return
        v = status.vision
        self._print(f"frame {v.frame_id}, {status.vision_age_s or 0:.2f} s old, "
                    f"{v.fps:.1f} fps, inference {v.inference_ms:.1f} ms")
        if not v.detections:
            self._print("  (nothing detected)")
        for d in sorted(v.detections, key=lambda d: -d.score):
            cx, cy = d.bbox.center
            self._print(f"  {d.label:<14} {d.score:4.2f}  center ({cx:.2f}, {cy:.2f})  "
                        f"size {d.bbox.width:.2f}x{d.bbox.height:.2f}")

    do_det = do_detections

    def do_limits(self, arg: str) -> None:
        """limits
        Show each joint's soft limits, home angle and speed cap."""
        self._print(f"  {'#':<2} {'joint':<10} {'min':>6} {'max':>6} {'home':>6} {'max dps':>8}")
        for i, j in enumerate(self._cfg.joints):
            self._print(f"  {i:<2} {j.name:<10} {j.min_deg:6.1f} {j.max_deg:6.1f} "
                        f"{j.home_deg:6.1f} {j.max_speed_dps:8.1f}")

    def do_poses(self, arg: str) -> None:
        """poses
        List the named poses you can 'goto'."""
        for name, angles in sorted(self._cfg.poses.items()):
            self._print(f"  {name:<12} " + "  ".join(f"{a:6.1f}" for a in angles))

    # ------------------------------------------------------------------ motion

    def do_move(self, arg: str) -> None:
        """move A0 A1 ... [SPEED]
        Move all joints to absolute angles (degrees), optionally at SPEED deg/s.
        Example: move 90 60 120 90 30"""
        n = self._cfg.num_joints
        values = self._parse_numbers(arg)
        if values is None or len(values) not in (n, n + 1):
            self._print(f"usage: move {' '.join(self._cfg.joint_names)} [speed]")
            return
        speed = values[n] if len(values) > n else None
        self._report(self._sup.request(MoveRequest(tuple(values[:n]), speed)))

    def do_jog(self, arg: str) -> None:
        """jog JOINT DELTA [SPEED]
        Move one joint by DELTA degrees. JOINT is a name or index.
        Example: jog elbow -10"""
        parts = arg.split()
        numbers = self._parse_numbers(" ".join(parts[1:])) if len(parts) >= 2 else None
        if numbers is None or len(numbers) not in (1, 2):
            self._print(f"usage: jog <{'|'.join(self._cfg.joint_names)}> DELTA [speed]")
            return
        speed = numbers[1] if len(numbers) == 2 else None
        self._report(self._sup.request(JogRequest(parts[0], numbers[0], speed)))

    def complete_jog(self, text: str, line: str, begidx: int, endidx: int) -> list[str]:
        return [n for n in self._cfg.joint_names if n.startswith(text)]

    def do_goto(self, arg: str) -> None:
        """goto POSE [SPEED]
        Move to a named pose from arm.yaml (see 'poses')."""
        parts = arg.split()
        if not parts:
            self._print("usage: goto POSE [speed]   (see 'poses')")
            return
        speed = self._parse_numbers(" ".join(parts[1:])) if len(parts) > 1 else []
        if speed is None:
            return
        self._report(self._sup.request(GotoPoseRequest(parts[0], speed[0] if speed else None)))

    def complete_goto(self, text: str, line: str, begidx: int, endidx: int) -> list[str]:
        return [p for p in self._cfg.poses if p.startswith(text)]

    def do_home(self, arg: str) -> None:
        """home
        Move to the home pose (same as 'goto home')."""
        self.do_goto("home " + arg)

    # ------------------------------------------------------------------ safety

    def do_stop(self, arg: str) -> None:
        """stop
        Stop moving now and switch to MANUAL. (Ctrl-C does the same.)"""
        self._report(self._sup.request(StopRequest()))

    def do_estop(self, arg: str) -> None:
        """estop   (shortcut: e)
        EMERGENCY STOP: halt immediately and latch until 'reset'."""
        self._sup.emergency_stop("operator typed estop")
        # The Arduino has already halted; wait briefly for the supervisor's
        # bookkeeping so the prompt and 'status' show ESTOPPED straight away.
        self._sup.wait_for_state(ArmState.ESTOPPED, timeout=0.5)
        self._print("EMERGENCY STOP sent. Use 'reset' when it's safe to continue.")

    do_e = do_estop

    def do_reset(self, arg: str) -> None:
        """reset
        Clear a FAULT or e-stop, then re-initialize and re-home.
        Make sure the arm's path to home is clear first!"""
        self._report(self._sup.request(ResetRequest()))

    # ------------------------------------------------------------------ modes and behaviors

    def do_mode(self, arg: str) -> None:
        """mode [manual|auto]
        Show or change the control mode."""
        choice = arg.strip().lower()
        if not choice:
            status = self._sup.status.get()
            self._print(f"mode: {status.mode if status else '?'}")
            return
        modes = {"manual": ControlMode.MANUAL, "auto": ControlMode.AUTONOMOUS,
                 "autonomous": ControlMode.AUTONOMOUS}
        if choice not in modes:
            self._print("usage: mode [manual|auto]")
            return
        self._report(self._sup.request(SetModeRequest(modes[choice])))

    def complete_mode(self, text: str, line: str, begidx: int, endidx: int) -> list[str]:
        return [m for m in ("manual", "auto") if m.startswith(text)]

    def do_behavior(self, arg: str) -> None:
        """behavior [NAME]
        Without NAME: list behaviors. With NAME: select the one 'mode auto' runs."""
        name = arg.strip()
        if not name:
            status = self._sup.status.get()
            selected = status.selected_behavior if status else None
            for behavior, summary in available_behaviors().items():
                marker = "*" if behavior == selected else " "
                self._print(f" {marker} {behavior:<20} {summary}")
            return
        self._report(self._sup.request(SelectBehaviorRequest(name)))

    def complete_behavior(self, text: str, line: str, begidx: int, endidx: int) -> list[str]:
        return [b for b in available_behaviors() if b.startswith(text)]

    # ------------------------------------------------------------------ leaving

    def do_quit(self, arg: str) -> bool:
        """quit
        Park the arm, release the hardware and exit."""
        self._print("shutting down...")
        return True  # returning True ends cmdloop()

    do_exit = do_quit

    def do_EOF(self, arg: str) -> bool:
        """Ctrl-D: same as quit."""
        self._print("")
        return self.do_quit(arg)

    # ------------------------------------------------------------------ helpers

    def _print(self, text: str = "") -> None:
        self.stdout.write(text + "\n")

    def _report(self, result: CommandResult) -> None:
        self._print(str(result))

    def _parse_numbers(self, text: str) -> list[float] | None:
        try:
            return [float(x) for x in text.split()]
        except ValueError:
            self._print(f"not a number in: {text!r}")
            return None

    def _load_history(self) -> None:
        if readline is not None and self.use_rawinput:
            with contextlib.suppress(OSError):
                readline.read_history_file(HISTORY_FILE)
            readline.set_history_length(500)

    def _save_history(self) -> None:
        if readline is not None and self.use_rawinput:
            with contextlib.suppress(OSError):
                readline.write_history_file(HISTORY_FILE)


# ---------------------------------------------------------------------------
# Formatting (plain functions, so they're easy to test and reuse)
# ---------------------------------------------------------------------------


def _angles(names: tuple[str, ...], angles: tuple[float, ...] | None) -> str:
    if angles is None:
        return "-"
    return "  ".join(f"{n} {a:6.1f}" for n, a in zip(names, angles, strict=False))


def format_status(status: SystemStatus | None, cfg: ArmConfig) -> str:
    """Multi-line human-readable status."""
    if status is None:
        return "no status yet (still starting up)"
    names = cfg.joint_names
    tel = status.telemetry
    lines = [
        f"State     {status.state} ({status.time_in_state_s:.1f} s)     Mode  {status.mode}",
    ]
    if status.link_connected:
        age = "none"
        if status.telemetry_age_s is not None:
            age = f"{status.telemetry_age_s:.2f} s old"
        firmware = status.firmware_version or "?"
        lines.append(f"Link      connected, firmware {firmware}, telemetry {age}")
    else:
        lines.append("Link      DISCONNECTED")
    if tel is not None:
        motion = "moving" if tel.moving else "idle"
        lines.append(
            f"Joints    {_angles(names, tel.angles)}   ({motion}, firmware {tel.state.name})"
        )
    lines.append(f"Target    {_angles(names, status.commanded_target)}")
    lines.append(
        f"Behavior  selected: {status.selected_behavior or '-'}   "
        f"active: {status.active_behavior or '-'}"
    )
    if status.vision is not None:
        v = status.vision
        seen = ", ".join(f"{d.label} {d.score:.2f}" for d in v.detections[:5]) or "nothing"
        lines.append(f"Vision    {v.fps:.1f} fps, {v.inference_ms:.0f} ms inference, sees: {seen}")
    else:
        lines.append("Vision    " + ("starting" if status.vision_available else "unavailable"))
    if status.fault is not None:
        lines.append(f"FAULT     {status.fault}   -> fix the cause, then 'reset'")
    if status.loop_overruns:
        lines.append(f"Warning   supervisor loop overran {status.loop_overruns} time(s)")
    return "\n".join(lines)


def format_status_line(status: SystemStatus | None, cfg: ArmConfig) -> str:
    """Compact one-line status for ``watch``."""
    if status is None:
        return "starting..."
    tel = status.telemetry
    joints = _angles(cfg.joint_names, tel.angles if tel else None)
    moving = "MOV" if tel is not None and tel.moving else "   "
    vision = ""
    if status.vision is not None:
        vision = f" | {status.vision.fps:4.1f} fps {len(status.vision.detections)} det"
    fault = f" | {status.fault.code}" if status.fault else ""
    return f"{status.state!s:<13} {status.mode!s:<10} | {joints} {moving}{vision}{fault}"


def _enter_pressed(timeout: float) -> bool:
    """Wait up to ``timeout`` for the user to press Enter (Linux/macOS only)."""
    if os.name == "nt":  # select() doesn't work on Windows consoles
        time.sleep(timeout)
        return False
    ready, _, _ = select.select([sys.stdin], [], [], timeout)
    if ready:
        sys.stdin.readline()
        return True
    return False
