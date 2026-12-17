"""Unit tests for the motion planner: the Pi's safety gate for every move."""

from __future__ import annotations

import math

import pytest

from robot_arm.config import JointConfig, MotionConfig
from robot_arm.motion.planner import SMOOTHSTEP_PEAK_FACTOR, MotionError, MotionPlanner

JOINTS = (
    JointConfig("base", 10, 170, 90, max_speed_dps=90),
    JointConfig("shoulder", 30, 150, 90, max_speed_dps=30),
)
HOME = (90.0, 90.0)


@pytest.fixture
def planner() -> MotionPlanner:
    return MotionPlanner(JOINTS, MotionConfig(default_speed_dps=60, min_duration_s=0.05))


def test_duration_set_by_slowest_joint_including_peak_factor(planner: MotionPlanner) -> None:
    # base: 60 deg at min(60, 90)=60 dps -> 1.0 s ; shoulder: 30 deg at min(60, 30)=30 dps -> 1.0 s
    plan = planner.plan(HOME, (150.0, 120.0))
    assert plan.duration_s == pytest.approx(1.0 * SMOOTHSTEP_PEAK_FACTOR)
    assert plan.target == (150.0, 120.0)
    assert plan.clamped_joints == ()


def test_per_joint_speed_cap_beats_requested_speed(planner: MotionPlanner) -> None:
    # Asking for 1000 dps doesn't help: shoulder is capped at 30 dps.
    plan = planner.plan(HOME, (90.0, 120.0), speed_dps=1000)
    assert plan.duration_s == pytest.approx(30 / 30 * SMOOTHSTEP_PEAK_FACTOR)


def test_minimum_duration(planner: MotionPlanner) -> None:
    assert planner.plan(HOME, HOME).duration_s == pytest.approx(0.05)


def test_out_of_limits_is_rejected_with_a_useful_message(planner: MotionPlanner) -> None:
    with pytest.raises(MotionError, match="base=200.0 outside"):
        planner.plan(HOME, (200.0, 90.0))


def test_clamp_mode_clamps_and_reports(planner: MotionPlanner) -> None:
    plan = planner.plan(HOME, (200.0, 0.0), clamp=True)
    assert plan.target == (170.0, 30.0)
    assert plan.clamped_joints == ("base", "shoulder")


@pytest.mark.parametrize("bad", [math.nan, math.inf, -math.inf])
def test_non_finite_targets_are_rejected_even_when_clamping(
    planner: MotionPlanner, bad: float
) -> None:
    with pytest.raises(MotionError, match="non-finite"):
        planner.plan(HOME, (bad, 90.0), clamp=True)


def test_wrong_number_of_angles(planner: MotionPlanner) -> None:
    with pytest.raises(MotionError, match="expected 2 angles"):
        planner.plan(HOME, (90.0,))


@pytest.mark.parametrize("speed", [0.0, -5.0, math.nan])
def test_bad_speed(planner: MotionPlanner, speed: float) -> None:
    with pytest.raises(MotionError, match="speed"):
        planner.plan(HOME, HOME, speed_dps=speed)


def test_duration_ms_rounds_and_is_never_zero(planner: MotionPlanner) -> None:
    assert planner.plan(HOME, HOME).duration_ms == 50
