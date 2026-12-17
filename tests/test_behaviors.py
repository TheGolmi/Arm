"""Unit tests for behaviors.

Because behaviors only *return* intentions (they never touch hardware),
testing one is just: build a context, call step(), check the answer.
"""

from __future__ import annotations

import pytest

from robot_arm.autonomy import BehaviorContext, BehaviorError, create_behavior
from robot_arm.autonomy.behaviors.center_on_target import CenterOnTargetBehavior
from robot_arm.autonomy.behaviors.scan import ScanBehavior
from robot_arm.config import JointConfig
from robot_arm.vision.types import BoundingBox, Detection, VisionResult

JOINTS = tuple(
    JointConfig(name, 10, 170, 90, 90) for name in ("base", "shoulder", "elbow", "wrist")
)


def context(
    angles: tuple[float, ...] = (90.0, 90.0, 90.0, 90.0),
    *,
    moving: bool = False,
    target_center: tuple[float, float] | None = None,
    vision_is_new: bool = True,
) -> BehaviorContext:
    vision = None
    if target_center is not None:
        cx, cy = target_center
        box = BoundingBox(cx - 0.05, cy - 0.05, cx + 0.05, cy + 0.05)
        vision = VisionResult(1, 0.0, (Detection("person", 0, 0.9, box),), 5.0, 30.0)
    return BehaviorContext(
        now=0.0, dt=0.05, joint_angles=angles, commanded_target=None, is_moving=moving,
        vision=vision, vision_is_new=vision_is_new, joints=JOINTS,
    )


# --- registry -----------------------------------------------------------------


def test_create_by_name_with_params() -> None:
    behavior = create_behavior("scan", {"low_deg": 30, "high_deg": 60})
    assert isinstance(behavior, ScanBehavior)
    assert behavior.name == "scan"


def test_unknown_behavior_lists_the_available_ones() -> None:
    with pytest.raises(BehaviorError, match="available: .*scan"):
        create_behavior("dance")


def test_bad_parameter_is_reported() -> None:
    with pytest.raises(BehaviorError, match="bad parameters"):
        create_behavior("scan", {"speeed": 10})


# --- scan -----------------------------------------------------------------------


def test_scan_alternates_ends_and_waits_while_moving() -> None:
    scan = ScanBehavior(joint="base", low_deg=45, high_deg=135)
    scan.on_start(context((90.0, 90.0, 90.0, 90.0)))

    first = scan.step(context())
    assert first is not None and first.target[0] == 45.0  # 90 is not < middle, so go low first

    assert scan.step(context(moving=True)) is None  # busy: no new decision

    second = scan.step(context((45.0, 90.0, 90.0, 90.0)))
    assert second is not None and second.target[0] == 135.0
    assert second.target[1:] == (90.0, 90.0, 90.0)  # other joints untouched


# --- center_on_target ---------------------------------------------------------------


def make_tracker(**kwargs: float) -> CenterOnTargetBehavior:
    tracker = CenterOnTargetBehavior(gain_deg=30.0, deadband=0.05, **kwargs)  # type: ignore[arg-type]
    tracker.on_start(context())
    return tracker


def test_target_right_and_above_turns_base_up_and_tilts_wrist_up() -> None:
    command = make_tracker().step(context(target_center=(0.7, 0.3)))
    assert command is not None
    base, _, _, wrist = command.target
    assert base == pytest.approx(90 + 30 * 0.2)
    assert wrist == pytest.approx(90 + 30 * 0.2)  # image y up = tilt up


def test_signs_flip_direction() -> None:
    command = make_tracker(pan_sign=-1.0).step(context(target_center=(0.7, 0.5)))
    assert command is not None and command.target[0] < 90


def test_centered_target_inside_deadband_does_nothing() -> None:
    assert make_tracker().step(context(target_center=(0.52, 0.48))) is None


def test_stale_frame_and_missing_target_do_nothing() -> None:
    tracker = make_tracker()
    assert tracker.step(context(target_center=(0.9, 0.5), vision_is_new=False)) is None
    assert tracker.step(context(target_center=None)) is None
