"""An immutable snapshot of the whole system, published every tick.

Other threads (the shell, a future web UI, tests) need to *read* the
supervisor's state. Rather than letting them reach into the supervisor's
live variables, which could be changing at that very moment, the supervisor
builds one of these frozen snapshots at the end of each tick and publishes
it through a ``LatestValue``. Readers get a consistent picture where every
field describes the same instant, without any locks of their own.
"""

from __future__ import annotations

from dataclasses import dataclass

from robot_arm.core.faults import Fault
from robot_arm.core.states import ArmState, ControlMode
from robot_arm.hardware.protocol import Telemetry
from robot_arm.vision.types import VisionResult


@dataclass(frozen=True)
class SystemStatus:
    state: ArmState
    mode: ControlMode
    time_in_state_s: float
    fault: Fault | None  # the latched fault, if in FAULT (or ESTOPPED after one)

    link_connected: bool
    firmware_version: str | None
    telemetry: Telemetry | None
    telemetry_age_s: float | None
    commanded_target: tuple[float, ...] | None  # where the current/last move is heading

    selected_behavior: str | None  # runs when you switch to AUTONOMOUS
    active_behavior: str | None  # running right now (AUTONOMOUS only)

    vision_available: bool
    vision: VisionResult | None
    vision_age_s: float | None

    loop_overruns: int  # supervisor ticks that ran late; should stay ~0
