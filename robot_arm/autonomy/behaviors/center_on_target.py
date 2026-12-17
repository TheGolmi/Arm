"""Example behavior: keep a detected object centered in the camera image.

This is *visual servoing*: using camera feedback directly to steer the arm.
Because the camera rides on the arm ("eye-in-hand"), centering the target
in the image means pointing the arm at it, with no camera calibration or
3-D math needed.

The control law is a proportional (P) controller on each axis::

    error_x = target_center_x - 0.5          (-0.5 .. +0.5; + means "target is right")
    pan    += pan_sign  * gain_deg * error_x
    tilt   += tilt_sign * gain_deg * -error_y (image y grows DOWNWARD, hence the minus)

Choosing ``gain_deg``: an error of 0.5 (target at the image edge) is half
the field of view, about 33° for the Camera Module 3. A gain equal to the
FOV (~66) would try to correct the whole error in one step. That overshoots
in practice, because the image we're reacting to is already a few tens of
milliseconds old by the time the arm moves (*latency*). Roughly half the FOV
(~30) converges quickly without oscillating. Tune it and watch what
happens: this is a hands-on lesson in control loops.

Things to try improving:
    * add a derivative (D) term to damp oscillation,
    * predict the target's motion to compensate for latency,
    * fall back to ``scan`` when the target is lost for a while,
    * use ``bbox.area`` with shoulder/elbow to keep a constant distance.
"""

from __future__ import annotations

import logging

from robot_arm.autonomy.behavior import Behavior, BehaviorContext, register_behavior
from robot_arm.motion.planner import MotionCommand

log = logging.getLogger(__name__)


@register_behavior("center_on_target")
class CenterOnTargetBehavior(Behavior):
    """Point the camera at the most confident detection of one class."""

    requires_vision = True

    def __init__(
        self,
        target_label: str = "person",
        pan_joint: str = "base",
        tilt_joint: str = "wrist",
        gain_deg: float = 30.0,
        deadband: float = 0.04,
        pan_sign: float = 1.0,
        tilt_sign: float = 1.0,
        min_score: float = 0.5,
        speed_dps: float = 60.0,
    ) -> None:
        self.target_label = target_label
        self.pan_joint = pan_joint
        self.tilt_joint = tilt_joint
        self.gain_deg = gain_deg
        self.deadband = deadband
        self.pan_sign = pan_sign
        self.tilt_sign = tilt_sign
        self.min_score = min_score
        self.speed_dps = speed_dps
        self._pan = 0
        self._tilt = 0
        self._target_visible = False

    def on_start(self, ctx: BehaviorContext) -> None:
        self._pan = ctx.joint_index(self.pan_joint)
        self._tilt = ctx.joint_index(self.tilt_joint)
        log.info("tracking '%s' with %s/%s", self.target_label, self.pan_joint, self.tilt_joint)

    def step(self, ctx: BehaviorContext) -> MotionCommand | None:
        # Only react to frames we haven't reacted to yet. Acting twice on the
        # same (old) frame would apply the same correction twice and
        # overshoot.
        if ctx.vision is None or not ctx.vision_is_new:
            return None

        target = ctx.vision.best(self.target_label, self.min_score)
        self._log_visibility_change(target is not None)
        if target is None:
            return None  # hold still; a smarter behavior might search

        center_x, center_y = target.bbox.center
        error_x = center_x - 0.5
        error_y = center_y - 0.5
        if abs(error_x) < self.deadband:
            error_x = 0.0  # close enough; avoids jittering around the center
        if abs(error_y) < self.deadband:
            error_y = 0.0
        if error_x == 0.0 and error_y == 0.0:
            return None

        # Correct relative to where the arm IS (roughly where it was when the
        # frame was captured), not where it's heading. The image error was
        # measured from the current pose; adding it to a not-yet-reached
        # target would count earlier corrections twice and overshoot.
        new_target = list(ctx.joint_angles)
        new_target[self._pan] += self.pan_sign * self.gain_deg * error_x
        new_target[self._tilt] += self.tilt_sign * self.gain_deg * -error_y
        # Out-of-range values are fine here: the supervisor clamps autonomous
        # commands to the joint limits.
        return MotionCommand(tuple(new_target), self.speed_dps)

    def _log_visibility_change(self, visible: bool) -> None:
        if visible != self._target_visible:
            self._target_visible = visible
            log.info("target '%s' %s", self.target_label, "acquired" if visible else "lost")
