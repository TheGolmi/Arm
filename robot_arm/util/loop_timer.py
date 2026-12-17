"""Fixed-rate loop helper.

Control loops should run at a steady rate: controllers are tuned assuming
a fixed time step, and a steady heartbeat keeps the Arduino's watchdog happy.
The naive approach

    while True:
        do_work()
        time.sleep(0.02)

actually runs *slower* than 50 Hz because the sleep doesn't account for how
long ``do_work()`` took, and the error accumulates ("drift"). ``LoopTimer``
instead schedules against absolute deadlines: tick N is due at
``start + N * period``, so an occasional slow tick doesn't shift all the
following ones.

Two more details worth noticing:

* ``time.monotonic()`` is used, never ``time.time()``. Wall-clock time can
  jump. The Raspberry Pi has no battery-backed clock, so NTP may correct it
  by *days* shortly after boot. A monotonic clock only ever moves forward at
  a steady rate, which is what interval measurements need.
* If we fall far behind (e.g. the process was paused), we don't try to
  "catch up" by running a burst of back-to-back ticks; we skip the missed
  ticks and count an overrun. Bursting would send the hardware a flurry of
  commands, which is the opposite of what you want after a hiccup.
"""

from __future__ import annotations

import logging
import threading
import time

log = logging.getLogger(__name__)


class LoopTimer:
    """Paces a loop at ``rate_hz`` and counts overruns.

    Usage::

        timer = LoopTimer(50.0, name="supervisor")
        while not stop.is_set():
            do_work()
            timer.sleep(stop)   # returns early if `stop` is set
    """

    #: Don't log every overrun; a struggling loop would flood the log.
    WARN_INTERVAL_S = 5.0

    def __init__(self, rate_hz: float, name: str = "loop") -> None:
        if rate_hz <= 0:
            raise ValueError("rate_hz must be positive")
        self.period = 1.0 / rate_hz
        self.name = name
        self.overruns = 0
        self._next_deadline = time.monotonic() + self.period
        self._last_warning = 0.0

    def reset(self) -> None:
        """Restart the schedule from now (e.g. after a deliberate long pause)."""
        self._next_deadline = time.monotonic() + self.period

    def sleep(self, stop_event: threading.Event | None = None) -> None:
        """Sleep until the next tick is due.

        Args:
            stop_event: if given, we wait on it instead of ``time.sleep`` so a
                shutdown request wakes the loop immediately instead of up to
                one period later.
        """
        now = time.monotonic()
        remaining = self._next_deadline - now
        if remaining > 0:
            if stop_event is not None:
                stop_event.wait(remaining)
            else:
                time.sleep(remaining)
            self._next_deadline += self.period  # absolute schedule -> no drift
            return

        # We're late: the work took longer than one period.
        self.overruns += 1
        lateness = -remaining
        # A few ms late now and then is harmless (the OS scheduler, garbage
        # collection...). Missing a whole tick is worth a warning.
        if lateness > self.period and now - self._last_warning > self.WARN_INTERVAL_S:
            self._last_warning = now
            log.warning(
                "%s loop overran by %.1f ms (total overruns: %d)",
                self.name, lateness * 1000.0, self.overruns,
            )
        else:
            log.debug("%s loop %.1f ms late", self.name, lateness * 1000.0)
        self._next_deadline = now + self.period  # skip missed ticks, don't burst
