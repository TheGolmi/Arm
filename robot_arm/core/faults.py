"""Fault codes: every way the system knows it can go wrong, by name.

Why an enum instead of free-text error strings?
    * You can ``grep`` for ``FaultCode.COMM_TIMEOUT`` and find every place
      that raises or handles it.
    * Code can react to the *kind* of fault (e.g. a future auto-retry for
      COMM_LOST) without parsing messages.
    * The list below doubles as documentation of the system's failure modes.
      Adding a new failure mode means adding it here first.

A ``Fault`` pairs the code with a human-readable message and a timestamp.
"""

from __future__ import annotations

import time
from dataclasses import dataclass, field
from enum import Enum


class FaultCode(Enum):
    """Categories of problems the supervisor can detect."""

    #: Telemetry from the Arduino stopped arriving (cable, crash, brownout).
    COMM_TIMEOUT = "COMM_TIMEOUT"
    #: The serial port itself failed or disappeared (USB unplugged).
    COMM_LOST = "COMM_LOST"
    #: The Arduino didn't answer HELLO correctly.
    HANDSHAKE_FAILED = "HANDSHAKE_FAILED"
    #: Firmware version, joint count or limits don't match arm.yaml.
    CONFIG_MISMATCH = "CONFIG_MISMATCH"
    #: The Arduino reported its own fault (e.g. its watchdog fired).
    ARDUINO_FAULT = "ARDUINO_FAULT"
    #: The Arduino rebooted unexpectedly. Almost always a power problem:
    #: servos stalling pull the supply voltage down and reset the board.
    ARDUINO_RESET = "ARDUINO_RESET"
    #: A move took much longer than planned to report completion.
    MOTION_TIMEOUT = "MOTION_TIMEOUT"
    #: An autonomous behavior raised an exception or asked for nonsense.
    BEHAVIOR_ERROR = "BEHAVIOR_ERROR"
    #: A bug: an unexpected exception inside the supervisor itself.
    INTERNAL_ERROR = "INTERNAL_ERROR"

    def __str__(self) -> str:
        return self.value


@dataclass(frozen=True)
class Fault:
    """A latched fault: what went wrong, in words, and when."""

    code: FaultCode
    message: str
    wall_time: float = field(default_factory=time.time)

    def __str__(self) -> str:
        return f"{self.code.value}: {self.message}"
