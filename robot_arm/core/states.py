"""The arm's states, control modes, and which state changes are legal.

State vs. Mode: two separate questions
--------------------------------------
It's tempting to make "AUTONOMOUS" a state next to "MOVING", but they answer
different questions:

* **State** (``ArmState``): *What is the arm doing, and is it healthy?*
  e.g. READY, MOVING, FAULT.
* **Mode** (``ControlMode``): *Who is allowed to command it?*
  MANUAL (you, at the shell) or AUTONOMOUS (a behavior).

An arm can be MOVING in either mode, and FAULT means the same thing in both.
If you combined them you'd need MANUAL_MOVING, AUTO_MOVING, MANUAL_READY,
AUTO_READY... and the table below would double in size with every new mode.
Keeping them orthogonal keeps both small. (Formally, this is avoiding a
"state explosion".)

The transition table
--------------------
``ALLOWED_TRANSITIONS`` is the single source of truth for which state
changes are legal. The state machine refuses anything not listed. That
catches whole classes of bugs, like accidentally going FAULT -> READY
without an operator reset, at the moment they happen, with a clear error,
rather than as strange behavior later.

    INITIALIZING ──► HOMING ──► READY ◄──► MOVING
          ▲                                    │
          │ reset         any state ──► FAULT / ESTOPPED / SHUTTING_DOWN
          └──────────────── FAULT, ESTOPPED

(A rendered diagram lives in docs/ARCHITECTURE.md.)
"""

from __future__ import annotations

from enum import Enum


class ArmState(Enum):
    """Lifecycle / health state of the arm. Owned by the Supervisor."""

    #: Connecting to the Arduino, checking firmware compatibility and
    #: attaching the servos. Nothing moves in this state.
    INITIALIZING = "INITIALIZING"

    #: Moving slowly to the home pose so every session starts from a known
    #: position.
    HOMING = "HOMING"

    #: Idle, holding position, accepting commands.
    READY = "READY"

    #: Executing a move. New targets may arrive mid-move ("retargeting").
    MOVING = "MOVING"

    #: Something went wrong. Motion is stopped and the fault is latched:
    #: it stays until an operator explicitly resets. An automatic recovery
    #: could hide an intermittent hardware problem until it hurts something.
    FAULT = "FAULT"

    #: Operator emergency stop. Like FAULT, latched until reset. Kept
    #: separate so logs and the UI distinguish "a human hit stop" from
    #: "the system detected a problem".
    ESTOPPED = "ESTOPPED"

    #: Parking and releasing hardware. Terminal: no way out.
    SHUTTING_DOWN = "SHUTTING_DOWN"

    def __str__(self) -> str:
        return self.value


class ControlMode(Enum):
    """Who is in charge of commanding motion."""

    MANUAL = "MANUAL"  # operator commands from the shell
    AUTONOMOUS = "AUTONOMOUS"  # the active Behavior decides

    def __str__(self) -> str:
        return self.value


_ALWAYS_ALLOWED = {ArmState.FAULT, ArmState.ESTOPPED, ArmState.SHUTTING_DOWN}

#: For each state, the set of states it may transition to.
ALLOWED_TRANSITIONS: dict[ArmState, frozenset[ArmState]] = {
    ArmState.INITIALIZING: frozenset({ArmState.HOMING} | _ALWAYS_ALLOWED),
    ArmState.HOMING: frozenset({ArmState.READY} | _ALWAYS_ALLOWED),
    ArmState.READY: frozenset({ArmState.MOVING} | _ALWAYS_ALLOWED),
    ArmState.MOVING: frozenset({ArmState.READY} | _ALWAYS_ALLOWED),
    # A fault can escalate to an e-stop, but never directly back to READY:
    # recovery always goes through INITIALIZING (re-handshake + re-home).
    ArmState.FAULT: frozenset({ArmState.INITIALIZING, ArmState.ESTOPPED, ArmState.SHUTTING_DOWN}),
    ArmState.ESTOPPED: frozenset({ArmState.INITIALIZING, ArmState.SHUTTING_DOWN}),
    ArmState.SHUTTING_DOWN: frozenset(),
}

#: States in which the Arduino is expected to be attached, healthy and
#: streaming telemetry. The supervisor's health checks apply here.
ACTIVE_STATES = frozenset({ArmState.HOMING, ArmState.READY, ArmState.MOVING})

#: States in which new motion commands are accepted.
MOTION_STATES = frozenset({ArmState.READY, ArmState.MOVING})

#: States that need an operator ``reset`` to leave.
LATCHED_STATES = frozenset({ArmState.FAULT, ArmState.ESTOPPED})
