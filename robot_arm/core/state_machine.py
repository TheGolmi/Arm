"""A small, generic, table-driven finite state machine (FSM).

This class knows nothing about robot arms: it enforces a transition table,
records *when* and *why* each change happened, and tells listeners. The
arm-specific decisions (when to change state, what to do in each state)
live in ``supervisor.py``. Keeping the mechanism separate from the policy
makes each easier to read and to test.

Threading: this object is **owned by the Supervisor thread** and is only
ever modified from it (the "single writer" rule; see supervisor.py). Other
threads read state through the Supervisor's published ``SystemStatus``
snapshot, never by calling into this object directly, so no lock is needed.
"""

from __future__ import annotations

import logging
import time
from collections import deque
from collections.abc import Callable, Mapping
from dataclasses import dataclass
from enum import Enum
from typing import Generic, TypeVar

log = logging.getLogger(__name__)

S = TypeVar("S", bound=Enum)


class InvalidTransition(RuntimeError):
    """Raised when code asks for a state change the table doesn't allow.

    This always indicates a *programming* error, never a hardware problem,
    so it's an exception rather than a return value: it should be loud.
    """


@dataclass(frozen=True)
class TransitionRecord(Generic[S]):
    """One entry in the state history."""

    from_state: S
    to_state: S
    reason: str
    monotonic_time: float  # for measuring durations
    wall_time: float  # for showing humans "when"


class StateMachine(Generic[S]):
    """Enforces a transition table and keeps a short history.

    Example::

        fsm = StateMachine(ArmState.INITIALIZING, ALLOWED_TRANSITIONS)
        fsm.transition(ArmState.HOMING, "handshake OK")
        fsm.state            # ArmState.HOMING
        fsm.time_in_state()  # seconds since entering HOMING
    """

    def __init__(
        self,
        initial: S,
        transitions: Mapping[S, frozenset[S]],
        history_size: int = 50,
    ) -> None:
        self._state = initial
        self._transitions = transitions
        self._entered_at = time.monotonic()
        self._history: deque[TransitionRecord[S]] = deque(maxlen=history_size)
        self._listeners: list[Callable[[TransitionRecord[S]], None]] = []

    @property
    def state(self) -> S:
        return self._state

    @property
    def entered_at(self) -> float:
        """``time.monotonic()`` timestamp of the last transition."""
        return self._entered_at

    def time_in_state(self) -> float:
        return time.monotonic() - self._entered_at

    @property
    def history(self) -> list[TransitionRecord[S]]:
        """Most recent transitions, oldest first."""
        return list(self._history)

    def can_transition(self, to_state: S) -> bool:
        return to_state in self._transitions.get(self._state, frozenset())

    def add_listener(self, callback: Callable[[TransitionRecord[S]], None]) -> None:
        """Call ``callback(record)`` after every successful transition."""
        self._listeners.append(callback)

    def transition(self, to_state: S, reason: str = "") -> TransitionRecord[S]:
        """Move to ``to_state`` if the table allows it.

        Raises:
            InvalidTransition: if the transition isn't in the table.
        """
        if not self.can_transition(to_state):
            raise InvalidTransition(
                f"illegal transition {self._state.name} -> {to_state.name} ({reason})"
            )
        record = TransitionRecord(
            from_state=self._state,
            to_state=to_state,
            reason=reason,
            monotonic_time=time.monotonic(),
            wall_time=time.time(),
        )
        self._state = to_state
        self._entered_at = record.monotonic_time
        self._history.append(record)
        log.info("STATE %s -> %s  (%s)", record.from_state.name, to_state.name, reason)
        for callback in self._listeners:
            # A broken listener must never break the state machine itself.
            try:
                callback(record)
            except Exception:
                log.exception("state listener %r failed", callback)
        return record
