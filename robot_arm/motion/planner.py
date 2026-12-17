"""Validate motion targets and work out how long each move should take.

This is the Pi's safety gate for motion. **Every** move, whether typed at
the shell, produced by an autonomous behavior, or part of homing and
parking, passes through ``MotionPlanner.plan()`` before any bytes go to the
Arduino. One gate, one set of rules, one place to audit.

It is one of several layers ("defense in depth"):

    1. config.py      - limits themselves are sane (min < max, home inside, ...)
    2. planner.py     - every target is inside the limits and speed-capped   <- here
    3. firmware       - the Arduino re-checks its own hard limits (NAK LIMIT)
    4. watchdogs      - both sides stop the arm if the other goes silent

Any single layer might have a bug. All four failing at once is far less
likely.

Reject vs. clamp
----------------
* Operator commands are **rejected** when out of range: if you typed
  ``move 200 ...`` you made a mistake and should be told, not silently
  given something else.
* Autonomous commands are **clamped** to the limits: a tracking behavior
  following a target to the edge of the workspace should stop at the edge,
  not fault the whole system.

Timing
------
The firmware moves every joint along a smoothstep curve
(``3t^2 - 2t^3``) so motion starts and stops gently. All joints in one move
share the same duration so they arrive together (a "synchronized" move).
The duration is set by the joint that has the farthest to go relative to its
speed limit. Because smoothstep's peak speed is 1.5x its average, the
duration is multiplied by 1.5 so the *peak* speed respects the limit.
"""

from __future__ import annotations

import math
from collections.abc import Sequence
from dataclasses import dataclass

from robot_arm.config import JointConfig, MotionConfig

#: Peak/average speed ratio of the smoothstep profile (its max slope).
SMOOTHSTEP_PEAK_FACTOR = 1.5


class MotionError(ValueError):
    """A requested move is invalid (wrong length, NaN, out of limits, ...)."""


@dataclass(frozen=True)
class MotionCommand:
    """An *intention* to move: where to, and optionally how fast.

    This is what autonomous behaviors return. It has not been validated yet;
    the supervisor passes it through ``MotionPlanner.plan()``.
    """

    target: tuple[float, ...]
    speed_dps: float | None = None  # None = use the configured default


@dataclass(frozen=True)
class PlannedMove:
    """A validated move, ready to send to the firmware."""

    start: tuple[float, ...]
    target: tuple[float, ...]
    duration_s: float
    clamped_joints: tuple[str, ...] = ()  # names of joints that were clamped

    @property
    def duration_ms(self) -> int:
        return max(1, round(self.duration_s * 1000.0))


class MotionPlanner:
    """Stateless validator/timer for moves. Safe to share between threads."""

    def __init__(self, joints: Sequence[JointConfig], motion: MotionConfig) -> None:
        self._joints = tuple(joints)
        self._motion = motion

    @property
    def joints(self) -> tuple[JointConfig, ...]:
        return self._joints

    def plan(
        self,
        start: Sequence[float],
        target: Sequence[float],
        speed_dps: float | None = None,
        *,
        clamp: bool = False,
    ) -> PlannedMove:
        """Validate ``target`` and compute the move duration.

        Args:
            start: current joint angles (from telemetry).
            target: desired joint angles.
            speed_dps: requested peak speed; each joint is further capped by
                its own ``max_speed_dps``.
            clamp: clamp out-of-range targets instead of rejecting them.

        Raises:
            MotionError: if the request is malformed or (when not clamping)
                out of limits.
        """
        n = len(self._joints)
        if len(target) != n:
            raise MotionError(f"expected {n} angles, got {len(target)}")
        if len(start) != n:
            raise MotionError(f"expected {n} start angles, got {len(start)}")
        if not all(math.isfinite(a) for a in target):
            # NaN is sneaky: every comparison with NaN is False, so a
            # "min <= a <= max" check would NOT catch it. Test explicitly.
            raise MotionError(f"target contains a non-finite value: {tuple(target)}")

        speed = self._motion.default_speed_dps if speed_dps is None else speed_dps
        if not (math.isfinite(speed) and speed > 0):
            raise MotionError(f"speed must be a positive number (got {speed_dps})")

        final: list[float] = []
        clamped: list[str] = []
        violations: list[str] = []
        for joint, angle in zip(self._joints, target, strict=True):
            if joint.contains(angle):
                final.append(float(angle))
            elif clamp:
                final.append(joint.clamp(angle))
                clamped.append(joint.name)
            else:
                violations.append(
                    f"{joint.name}={angle:.1f} outside [{joint.min_deg:.0f}, {joint.max_deg:.0f}]"
                )
        if violations:
            raise MotionError("out of limits: " + "; ".join(violations))

        # Slowest joint (relative to its own speed cap) sets the duration.
        duration = 0.0
        for joint, a0, a1 in zip(self._joints, start, final, strict=True):
            joint_speed = min(speed, joint.max_speed_dps)
            duration = max(duration, SMOOTHSTEP_PEAK_FACTOR * abs(a1 - a0) / joint_speed)
        duration = max(duration, self._motion.min_duration_s)

        return PlannedMove(
            start=tuple(float(a) for a in start),
            target=tuple(final),
            duration_s=duration,
            clamped_joints=tuple(clamped),
        )
