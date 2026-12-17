"""Example behavior: sweep one joint back and forth.

The simplest useful behavior. It demonstrates:

* a behavior that doesn't need vision (``requires_vision = False``),
* keeping state between steps (``self._toward_high``),
* waiting for one move to finish before issuing the next
  (``ctx.is_moving``).

With the camera on the arm, sweeping the base is a natural "look around"
routine. A good first exercise is combining this with ``center_on_target``:
scan until something is detected, then track it.
"""

from __future__ import annotations

from robot_arm.autonomy.behavior import Behavior, BehaviorContext, BehaviorError, register_behavior
from robot_arm.motion.planner import MotionCommand


@register_behavior("scan")
class ScanBehavior(Behavior):
    """Sweep one joint between two angles, forever."""

    requires_vision = False

    def __init__(
        self,
        joint: str = "base",
        low_deg: float = 45.0,
        high_deg: float = 135.0,
        speed_dps: float = 25.0,
    ) -> None:
        if not low_deg < high_deg:
            raise BehaviorError("scan: low_deg must be less than high_deg")
        self.joint = joint
        self.low_deg = low_deg
        self.high_deg = high_deg
        self.speed_dps = speed_dps
        self._index = 0
        self._toward_high = True

    def on_start(self, ctx: BehaviorContext) -> None:
        self._index = ctx.joint_index(self.joint)
        # Head for whichever end is farther away, so the first sweep is a
        # full one.
        middle = (self.low_deg + self.high_deg) / 2.0
        self._toward_high = ctx.joint_angles[self._index] < middle

    def step(self, ctx: BehaviorContext) -> MotionCommand | None:
        if ctx.is_moving:
            return None  # still sweeping; nothing to decide

        target = list(ctx.joint_angles)
        target[self._index] = self.high_deg if self._toward_high else self.low_deg
        self._toward_high = not self._toward_high
        return MotionCommand(tuple(target), self.speed_dps)
