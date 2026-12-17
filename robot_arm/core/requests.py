"""Requests that other threads send to the Supervisor, and its replies.

Why requests instead of calling methods on the supervisor directly?
    The supervisor's state (state machine, mode, active move) is only ever
    touched by the supervisor's own thread: the **single-writer rule**. If
    the shell thread could call ``supervisor.move(...)`` and change state
    directly, it could do so halfway through the supervisor's tick. Suppose
    health checks had just decided "all is well", then the shell starts a
    move, then the tick carries on with a stale view. Bugs like this are
    rare, timing-dependent and miserable to debug.

    Instead, the shell *describes* what it wants as one of the small
    immutable objects below and drops it in the supervisor's queue. The
    supervisor handles requests one at a time, at a well-defined point in
    its loop, and answers through a Future with a ``CommandResult``.
    There's no locking to get wrong, because there's nothing shared to lock.

Adding a new kind of request = add a dataclass here, add a ``case`` for it
in ``Supervisor._handle_request``, and (usually) a shell command that
sends it.
"""

from __future__ import annotations

from dataclasses import dataclass

from robot_arm.core.states import ControlMode


@dataclass(frozen=True)
class CommandResult:
    """The supervisor's answer to a request."""

    ok: bool
    message: str = ""

    @classmethod
    def accepted(cls, message: str = "") -> CommandResult:
        return cls(True, message)

    @classmethod
    def rejected(cls, message: str) -> CommandResult:
        return cls(False, message)

    def __str__(self) -> str:
        prefix = "OK" if self.ok else "REJECTED"
        return f"{prefix}: {self.message}" if self.message else prefix


# --- Motion (manual mode only) ------------------------------------------------


@dataclass(frozen=True)
class MoveRequest:
    """Move all joints to absolute angles."""

    angles: tuple[float, ...]
    speed_dps: float | None = None


@dataclass(frozen=True)
class JogRequest:
    """Move one joint by a relative amount."""

    joint: str  # name or index as text, e.g. "elbow" or "2"
    delta_deg: float
    speed_dps: float | None = None


@dataclass(frozen=True)
class GotoPoseRequest:
    """Move to a named pose from arm.yaml (``home``, ``park``, ...)."""

    pose: str
    speed_dps: float | None = None


# --- Always allowed -------------------------------------------------------------


@dataclass(frozen=True)
class StopRequest:
    """Stop moving now (and leave autonomous mode). Never rejected."""


@dataclass(frozen=True)
class ResetRequest:
    """Clear a FAULT or ESTOP and re-initialize."""


@dataclass(frozen=True)
class ShutdownRequest:
    """Park, release hardware and stop the supervisor."""


# --- Mode / autonomy -----------------------------------------------------------------


@dataclass(frozen=True)
class SetModeRequest:
    mode: ControlMode


@dataclass(frozen=True)
class SelectBehaviorRequest:
    """Choose which behavior runs when autonomous mode is entered."""

    name: str


#: Every request type the supervisor understands.
Request = (
    MoveRequest
    | JogRequest
    | GotoPoseRequest
    | StopRequest
    | ResetRequest
    | ShutdownRequest
    | SetModeRequest
    | SelectBehaviorRequest
)
