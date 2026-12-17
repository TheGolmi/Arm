"""A thread-safe "mailbox" that only ever holds the newest value.

WHY this exists instead of a ``queue.Queue``:
    In a real-time system, most data streams are *state* not *events*. When
    the supervisor asks "where is the arm?" or "what does the camera see?",
    it wants the **latest** answer. A queue would hand it the *oldest*
    unread item, and if the producer (camera @ 30 fps) is faster than the
    consumer, the queue grows and the consumer falls further and further
    behind reality. Acting on a half-second-old camera frame is how robots
    oscillate and overshoot.

    ``LatestValue`` is "newest wins": ``set()`` overwrites, ``get()`` never
    blocks, and nobody ever sees stale backlog. Dropping frames is fine;
    lagging is not.

Queues are still the right tool for *events* that must not be lost
(operator commands, ACKs) - see ``core/supervisor.py`` and
``hardware/arduino_link.py`` for those.

The ``version`` counter lets a consumer cheaply ask "has anything new arrived
since I last looked?" without comparing whole objects.
"""

from __future__ import annotations

import threading
from typing import Generic, TypeVar

T = TypeVar("T")


class LatestValue(Generic[T]):
    """Holds the most recent value written by any thread.

    Example::

        telemetry: LatestValue[Telemetry] = LatestValue()
        telemetry.set(msg)                      # producer thread
        latest = telemetry.get()                # consumer thread (never blocks)
        value, ver = telemetry.wait_newer(ver)  # or block until something new
    """

    def __init__(self, initial: T | None = None) -> None:
        # A Condition is a Lock plus the ability to sleep until notified.
        # Readers need the lock too so they never see a half-updated pair of
        # (value, version).
        self._cond = threading.Condition()
        self._value: T | None = initial
        self._version = 0 if initial is None else 1

    def set(self, value: T) -> None:
        """Replace the stored value and wake anyone waiting in ``wait_newer``."""
        with self._cond:
            self._value = value
            self._version += 1
            self._cond.notify_all()

    def get(self) -> T | None:
        """Return the newest value (or ``None`` if nothing was ever set)."""
        with self._cond:
            return self._value

    def get_with_version(self) -> tuple[T | None, int]:
        """Return ``(value, version)`` atomically."""
        with self._cond:
            return self._value, self._version

    @property
    def version(self) -> int:
        """Increments on every ``set()``. 0 means never set."""
        with self._cond:
            return self._version

    def wait_newer(self, version: int, timeout: float | None = None) -> tuple[T | None, int]:
        """Block until the version exceeds ``version`` or the timeout expires.

        Returns the current ``(value, version)`` either way; compare the
        returned version with the one you passed in to tell which happened.
        """
        with self._cond:
            self._cond.wait_for(lambda: self._version > version, timeout)
            return self._value, self._version
