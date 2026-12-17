"""Tests for the command shell, driving it with onecmd() and a StringIO."""

from __future__ import annotations

import io

from robot_arm.core import ArmState
from robot_arm.interface.shell import ArmShell, format_status
from tests.conftest import SimRig


def make_shell(rig: SimRig) -> tuple[ArmShell, io.StringIO]:
    out = io.StringIO()
    return ArmShell(rig.supervisor, stdin=io.StringIO(), stdout=out), out


def test_status_and_limits_print(rig: SimRig) -> None:
    shell, out = make_shell(rig)
    shell.onecmd("status")
    shell.onecmd("limits")
    text = out.getvalue()
    assert "State     READY" in text
    assert "shoulder" in text


def test_move_usage_error_and_rejection(rig: SimRig) -> None:
    shell, out = make_shell(rig)
    shell.onecmd("move 1 2")
    assert "usage: move" in out.getvalue()
    shell.onecmd("move 200 90 90 90")
    assert "REJECTED" in out.getvalue()


def test_empty_line_does_not_repeat_last_command(rig: SimRig) -> None:
    shell, out = make_shell(rig)
    shell.onecmd("jog base 5")
    assert rig.wait_state(ArmState.READY)
    angle = rig.sim.joint_angles[0]
    shell.onecmd("")  # user just presses Enter
    assert rig.wait_state(ArmState.READY)
    assert rig.sim.joint_angles[0] == angle


def test_estop_command_and_prompt(rig: SimRig) -> None:
    shell, out = make_shell(rig)
    shell.onecmd("e")
    shell.postcmd(False, "e")
    assert rig.status.state is ArmState.ESTOPPED
    assert shell.prompt.startswith("arm[ESTOPPED|MANUAL]")


def test_quit_ends_the_loop(rig: SimRig) -> None:
    shell, _ = make_shell(rig)
    assert shell.onecmd("quit") is True


def test_format_status_before_startup() -> None:
    assert "starting" in format_status(None, None)  # type: ignore[arg-type]
