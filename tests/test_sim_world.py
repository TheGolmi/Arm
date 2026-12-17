"""The simulated arm's physics and geometry (needs MuJoCo: pip install -e ".[sim]").

The convention tests matter most: they pin down that the simulated arm
moves the way the robot program's behaviors assume (bigger base angle =
camera turns right, bigger wrist angle = camera tilts up). Every test runs
twice: with the built-in MJCF arm and with the example URDF arm, which is
the same arm drawn the CAD way (different joint zeros and axes), mapped to
servos in config/sim_world_urdf_example.yaml. Add your own config to
ARM_CONFIGS and these tell you whether your mapping is right.
"""

from __future__ import annotations

import numpy as np
import pytest

pytest.importorskip("mujoco")

from armsim.config import CONFIG_DIR, load_sim_config  # noqa: E402
from armsim.world import World  # noqa: E402

ARM_CONFIGS = ["sim_world.yaml", "sim_world_urdf_example.yaml"]

HOME_PULSES = [1500, 1500, 1500, 1500]


def pulse(deg: float) -> int:
    return round(500 + 2000 * deg / 180)


@pytest.fixture(params=ARM_CONFIGS)
def world(request: pytest.FixtureRequest) -> World:
    w = World(load_sim_config(CONFIG_DIR / request.param))
    w.set_pose((90.0, 90.0, 90.0, 90.0))
    return w


def run(world: World, pulses: list[int], seconds: float) -> None:
    for _ in range(round(seconds / world.dt)):
        world.step(pulses)


def view_direction(world: World, pose: tuple[float, ...]) -> np.ndarray:
    world.set_pose(pose)
    start, end = world.camera_ray("wrist_cam", 1.0)
    return end - start


def test_home_pose_looks_straight_ahead(world: World) -> None:
    np.testing.assert_allclose(view_direction(world, (90, 90, 90, 90)), [1, 0, 0], atol=1e-6)


def test_bigger_base_angle_turns_the_camera_right(world: World) -> None:
    assert view_direction(world, (110, 90, 90, 90))[1] < -0.3  # -y is to the arm's right


def test_bigger_wrist_angle_tilts_the_camera_up(world: World) -> None:
    assert view_direction(world, (90, 90, 90, 110))[2] > 0.3


def test_named_poses_do_not_collide(world: World) -> None:
    # Poses from config/arm.yaml (and home): no part of the arm may touch anything.
    for pose in [(90, 90, 90, 90), (90, 140, 40, 90), (90, 100, 70, 45), (30, 90, 90, 90),
                 (150, 90, 90, 90)]:
        world.set_pose(pose)
        assert world.arm_contacts() == set(), pose


def test_servo_reaches_commanded_angle(world: World) -> None:
    run(world, [pulse(120), pulse(100), pulse(80), pulse(70)], 1.5)
    for joint, target in zip(world.joint_states(), (120, 100, 80, 70), strict=True):
        assert joint.actual_deg == pytest.approx(target, abs=1.0), joint.name


def test_servo_has_a_top_speed(world: World) -> None:
    run(world, HOME_PULSES, 0.3)
    run(world, [pulse(150), *HOME_PULSES[1:]], 0.12)
    # A 60 deg step at ~400 deg/s needs ~0.15 s plus acceleration; not there yet.
    assert world.servo_angle(0) < 145
    run(world, [pulse(150), *HOME_PULSES[1:]], 0.4)
    assert world.servo_angle(0) == pytest.approx(150, abs=1.0)


def test_unpowered_arm_in_park_pose_is_held_by_gear_friction(world: World) -> None:
    world.set_pose((90, 140, 40, 90))
    run(world, [0, 0, 0, 0], 2.0)
    for joint, rest in zip(world.joint_states(), (90, 140, 40, 90), strict=True):
        assert joint.commanded_deg is None  # limp
        assert joint.actual_deg == pytest.approx(rest, abs=6.0), joint.name


def test_payload_makes_the_shoulder_sag(world: World) -> None:
    reach_out = [pulse(90), pulse(140), pulse(60), pulse(110)]
    run(world, reach_out, 1.5)
    unloaded = world.servo_angle(1) - 140
    world.set_payload(0.3)
    run(world, reach_out, 1.5)
    loaded = world.servo_angle(1) - 140
    assert abs(loaded) > abs(unloaded) + 0.5
    assert world.joint_states()[1].load > 0.3
