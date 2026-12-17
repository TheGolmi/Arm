"""Building the simulated world: URDF arms, servo mapping, objects, --check.

(Needs MuJoCo: pip install -e ".[sim]".) The convention tests for both arms
are in test_sim_world.py; these cover how a scene is put together and what
happens when the inputs are wrong.
"""

from __future__ import annotations

import dataclasses
import shutil
from collections.abc import Callable
from pathlib import Path
from typing import Any

import numpy as np
import pytest

mujoco = pytest.importorskip("mujoco")

from armsim.check import ProgramConfig, load_program_config, run_check  # noqa: E402
from armsim.config import (  # noqa: E402
    CONFIG_DIR,
    ObjectConfig,
    SimConfig,
    SimConfigError,
    load_sim_config,
    sim_config_from_dict,
)
from armsim.scene import ARM_PREFIX, SceneError, build_scene, camera_orientation  # noqa: E402
from armsim.urdf import HIDDEN_GROUP, UrdfError, load_urdf, resolve_mesh_path  # noqa: E402
from armsim.world import World  # noqa: E402

REPO = CONFIG_DIR.parent
EXAMPLE_URDF = REPO / "models" / "example_arm" / "urdf" / "example_arm.urdf"
EXAMPLE_MESHES = REPO / "models" / "example_arm" / "meshes"


@pytest.fixture(scope="module")
def urdf_cfg() -> SimConfig:
    return load_sim_config(CONFIG_DIR / "sim_world_urdf_example.yaml")


@pytest.fixture(scope="module")
def builtin_cfg() -> SimConfig:
    return load_sim_config(CONFIG_DIR / "sim_world.yaml")


def with_arm(cfg: SimConfig, **changes: Any) -> SimConfig:
    return dataclasses.replace(cfg, arm=dataclasses.replace(cfg.arm, **changes))


def with_servo(cfg: SimConfig, index: int, **changes: Any) -> SimConfig:
    servos = list(cfg.servos)
    servos[index] = dataclasses.replace(servos[index], **changes)
    return dataclasses.replace(cfg, servos=tuple(servos))


def copy_urdf(tmp_path: Path, edit: Callable[[str], str] = lambda text: text) -> Path:
    """The example arm as a ROS package in tmp_path, its URDF passed through ``edit``."""
    package = tmp_path / "example_arm"
    shutil.copytree(EXAMPLE_MESHES, package / "meshes")
    (package / "urdf").mkdir()
    urdf = package / "urdf" / "example_arm.urdf"
    urdf.write_text(edit(EXAMPLE_URDF.read_text()))
    return urdf


# =============================================================================
# Mesh paths
# =============================================================================


def test_package_path_resolves_to_the_folder_named_after_the_package(tmp_path: Path) -> None:
    urdf = copy_urdf(tmp_path)
    found = resolve_mesh_path("package://example_arm/meshes/forearm.stl", urdf, None)
    assert found == (tmp_path / "example_arm" / "meshes" / "forearm.stl").resolve()


def test_package_path_with_a_renamed_package_folder(tmp_path: Path) -> None:
    # Exported as "my_arm_description" but the folder was renamed: the
    # <package>/urdf + <package>/meshes layout still finds it.
    urdf = copy_urdf(tmp_path)
    found = resolve_mesh_path("package://my_arm_description/meshes/wrist.stl", urdf, None)
    assert found is not None and found.name == "wrist.stl"


def test_relative_and_mesh_dir_paths(tmp_path: Path) -> None:
    urdf = copy_urdf(tmp_path)
    assert resolve_mesh_path("../meshes/wrist.stl", urdf, None) is not None
    elsewhere = tmp_path / "cad_export"
    elsewhere.mkdir()
    (elsewhere / "wrist.stl").write_bytes((EXAMPLE_MESHES / "wrist.stl").read_bytes())
    found = resolve_mesh_path(r"C:\Users\me\Desktop\wrist.stl", urdf, elsewhere)
    assert found == (elsewhere / "wrist.stl").resolve()  # mesh_dir wins, by file name
    # Without mesh_dir, a uniquely named file near the URDF is still found.
    found = resolve_mesh_path(r"C:\Users\me\Desktop\forearm.stl", urdf, None)
    assert found == (tmp_path / "example_arm" / "meshes" / "forearm.stl").resolve()
    assert resolve_mesh_path("package://example_arm/meshes/nope.stl", urdf, None) is None


def test_missing_meshes_are_listed_with_the_fix(tmp_path: Path) -> None:
    urdf = copy_urdf(tmp_path, lambda t: t.replace("forearm.stl", "forearm_v2.stl"))
    with pytest.raises(UrdfError, match=r"(?s)forearm_v2\.stl.*mesh_dir"):
        load_urdf(urdf)


def test_not_a_urdf(tmp_path: Path) -> None:
    path = tmp_path / "arm.urdf"
    path.write_text("<mujoco/>")
    with pytest.raises(UrdfError, match="not a URDF"):
        load_urdf(path)


# =============================================================================
# URDF import
# =============================================================================


def test_visuals_are_kept_and_collision_twins_hidden() -> None:
    spec, notes = load_urdf(EXAMPLE_URDF)
    assert notes == []
    geoms = [g for g in spec.geoms if g.parent.name == "forearm"]
    visual = [g for g in geoms if g.contype == 0 and g.conaffinity == 0]
    collision = [g for g in geoms if g.contype or g.conaffinity]
    assert len(visual) == 1 and len(collision) == 1
    assert visual[0].group < HIDDEN_GROUP <= collision[0].group
    assert spec.body("camera_link") is not None  # fixed link kept, not merged


def test_collada_visual_is_skipped_with_a_note(tmp_path: Path) -> None:
    def to_dae(text: str) -> str:  # only the forearm's <visual>, as exporters do
        return text.replace(
            '<visual>\n      <geometry><mesh filename="package://example_arm/meshes/forearm.stl"',
            '<visual>\n      <geometry><mesh filename="package://example_arm/meshes/forearm.dae"',
        )

    urdf = copy_urdf(tmp_path, to_dae)
    (tmp_path / "example_arm" / "meshes" / "forearm.dae").write_text("<COLLADA/>")
    spec, notes = load_urdf(urdf)
    assert any("forearm" in n and ".dae" in n for n in notes)
    geoms = [g for g in spec.geoms if g.parent.name == "forearm"]
    assert len(geoms) == 1 and geoms[0].group < HIDDEN_GROUP  # the collision shape is drawn


def test_cad_effort_zero_and_empty_limits_do_not_freeze_the_arm(
    tmp_path: Path, urdf_cfg: SimConfig
) -> None:
    def cad_defaults(text: str) -> str:
        text = text.replace('effort="1.0"', 'effort="0"')
        unset = 'lower="0" upper="0" effort="0"'
        return text.replace('lower="-1.5708" upper="1.5708" effort="0"', unset)

    cfg = with_arm(urdf_cfg, model=copy_urdf(tmp_path, cad_defaults))
    world = World(cfg)
    assert any("waist" in n and "no limits" in n for n in world.scene.notes)
    world.set_pose((90, 90, 90, 90))
    for _ in range(round(1.0 / world.dt)):
        world.step([round(500 + 2000 * a / 180) for a in (120, 100, 80, 70)])
    angles = [j.actual_deg for j in world.joint_states()]
    np.testing.assert_allclose(angles, [120, 100, 80, 70], atol=1.5)


# =============================================================================
# The arm in the scene
# =============================================================================


def test_unmapped_joints_are_locked(urdf_cfg: SimConfig) -> None:
    scene = build_scene(urdf_cfg)
    assert scene.locked_joints == ["gripper_finger"]
    assert mujoco.mj_name2id(scene.model, mujoco.mjtObj.mjOBJ_JOINT, "arm/gripper_finger") < 0
    assert scene.joints == [ARM_PREFIX + j for j in
                            ("waist", "shoulder_pitch", "elbow_pitch", "wrist_pitch")]


def test_unknown_servo_joint_lists_the_real_ones(urdf_cfg: SimConfig) -> None:
    cfg = with_servo(urdf_cfg, 0, joint="base")
    with pytest.raises(SceneError, match=r"no joint named 'base'.*waist.*gripper_finger"):
        build_scene(cfg)


def test_servo_on_a_sliding_joint_is_refused(urdf_cfg: SimConfig) -> None:
    cfg = with_servo(urdf_cfg, 3, joint="gripper_finger")
    with pytest.raises(SceneError, match="must be a hinge"):
        build_scene(cfg)


def test_unknown_camera_link_lists_the_real_ones(urdf_cfg: SimConfig) -> None:
    cfg = dataclasses.replace(urdf_cfg, camera=dataclasses.replace(urdf_cfg.camera,
                                                                   mount_body="camera_mount"))
    with pytest.raises(SceneError, match=r"no link named 'camera_mount'.*camera_link"):
        build_scene(cfg)


def test_mount_position_and_yaw(builtin_cfg: SimConfig) -> None:
    cfg = with_arm(builtin_cfg, mount_pos=(0.1, -0.2, 0.75), mount_yaw_deg=90.0)
    world = World(cfg)
    np.testing.assert_allclose(world.data.xpos[world.scene.arm_root], [0.1, -0.2, 0.75])
    world.set_pose((90, 90, 90, 90))
    start, end = world.camera_ray("wrist_cam", 1.0)
    np.testing.assert_allclose(end - start, [0, 1, 0], atol=1e-6)  # forward is now +y


def test_self_collision_off_keeps_contact_with_the_world(builtin_cfg: SimConfig) -> None:
    model = build_scene(with_arm(builtin_cfg, self_collision=False)).model
    geom = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "arm/forearm")
    assert (model.geom_contype[geom], model.geom_conaffinity[geom]) == (2, 1)


def test_camera_orientation() -> None:
    # Looking along +x with +z up: camera -z = +x, camera +y = +z.
    quat = np.array(camera_orientation((1, 0, 0), (0, 0, 1)))
    mat = np.zeros(9)
    mujoco.mju_quat2Mat(mat, quat)
    axes = mat.reshape(3, 3)
    np.testing.assert_allclose(-axes[:, 2], [1, 0, 0], atol=1e-9)
    np.testing.assert_allclose(axes[:, 1], [0, 0, 1], atol=1e-9)
    with pytest.raises(SceneError, match="parallel"):
        camera_orientation((1, 0, 0), (2, 0, 0))


# =============================================================================
# Objects
# =============================================================================


def test_objects_free_fixed_and_mesh(builtin_cfg: SimConfig) -> None:
    scene = build_scene(builtin_cfg)
    m = scene.model
    cup = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "cup")
    ball = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "ball")
    bottle = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "bottle")
    assert m.body_jntnum[cup] == 1 and m.body_mass[cup] == pytest.approx(0.15)
    assert m.body_jntnum[ball] == 0  # mass 0: fixed in place
    assert m.body_mass[bottle] == pytest.approx(0.3)
    mesh = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_MESH, "bottle/mesh")
    verts = m.mesh_vert[m.mesh_vertadr[mesh]:m.mesh_vertadr[mesh] + m.mesh_vertnum[mesh]]
    height = verts[:, 2].max() - verts[:, 2].min()  # compiled vertices are scaled
    assert height == pytest.approx(0.228, abs=1e-3)  # 228 mm in the file, scale 0.001
    assert scene.labels == {"person": "person", "cup": "cup", "bottle": "bottle",
                            "ball": "sports ball"}


def test_ghost_object_does_not_collide(builtin_cfg: SimConfig) -> None:
    ghost = ObjectConfig(name="ghost", shape="box", pos=(0.3, 0, 0.8), size=(0.02, 0.02, 0.02),
                         collide=False)
    model = build_scene(dataclasses.replace(builtin_cfg, objects=(ghost,))).model
    geom = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "ghost")
    assert model.geom_contype[geom] == 0 and model.geom_conaffinity[geom] == 0


def test_object_name_clash_with_the_room(builtin_cfg: SimConfig) -> None:
    clash = ObjectConfig(name="table", shape="sphere", pos=(0, 0, 1), size=(0.1,))
    with pytest.raises(SceneError, match="already used"):
        build_scene(dataclasses.replace(builtin_cfg, objects=(clash,)))


def test_place_moves_objects_upright(builtin_cfg: SimConfig) -> None:
    world = World(builtin_cfg)
    cup = world.model.body("cup").id
    # Knock the cup over, then put it back somewhere else.
    world.data.qpos[world.model.jnt_qposadr[world.model.body_jntadr[cup]] + 3:][:4] = \
        [0.7071, 0.7071, 0, 0]
    world.place("cup", 0.2, -0.1)
    assert tuple(world.data.xpos[cup]) == pytest.approx((0.2, -0.1, 0.795))
    np.testing.assert_allclose(world.data.xquat[cup], [1, 0, 0, 0], atol=1e-9)
    world.place("ball", 1.0, -1.0, 0.11)  # fixed objects move too
    ball = world.model.body("ball").id
    assert tuple(world.data.xpos[ball]) == pytest.approx((1.0, -1.0, 0.11))
    with pytest.raises(ValueError, match="no object named 'mug'"):
        world.place("mug", 0, 0)


def test_cup_falls_when_placed_in_the_air(builtin_cfg: SimConfig) -> None:
    world = World(builtin_cfg)
    world.place("cup", 0.3, -0.2, 1.1)
    for _ in range(round(1.0 / world.dt)):
        world.step([0, 0, 0, 0])
    z = next(o.position[2] for o in world.object_states() if o.name == "cup")
    assert z == pytest.approx(0.795, abs=0.01)  # landed on the table


@pytest.mark.parametrize(
    ("entry", "message"),
    [
        ({"shape": "cone", "pos": [0, 0, 1]}, "shape"),
        ({"shape": "box", "size": [0.1], "pos": [0, 0, 1]}, r"half-x, half-y, half-z"),
        ({"shape": "mesh", "pos": [0, 0, 1]}, "mesh"),
        ({"shape": "mesh", "mesh": "nope.stl", "pos": [0, 0, 1]}, "nope.stl"),
        ({"shape": "sphere", "size": [0.1], "pos": [0, 0]}, "pos"),
        ({"shape": "sphere", "size": [0.1], "pos": [0, 0, 1], "mass": -1}, "mass"),
        ({"shape": "sphere", "size": [0.1], "pos": [0, 0, 1], "colour": "red"}, "colour"),
    ],
)
def test_bad_objects_are_reported(entry: dict[str, object], message: str) -> None:
    raw = {"servos": [{"joint": "base", "pin": 3}], "objects": [{"name": "thing", **entry}]}
    with pytest.raises(SimConfigError, match=message):
        sim_config_from_dict(raw, CONFIG_DIR)


def test_duplicate_object_names() -> None:
    thing = {"name": "a", "shape": "sphere", "size": [0.1], "pos": [0, 0, 1]}
    raw = {"servos": [{"joint": "base", "pin": 3}], "objects": [thing, thing]}
    with pytest.raises(SimConfigError, match="duplicate"):
        sim_config_from_dict(raw, CONFIG_DIR)


def test_old_model_key_gets_a_hint() -> None:
    with pytest.raises(SimConfigError, match="'model' is now 'room'"):
        sim_config_from_dict({"model": "x.xml", "servos": []}, CONFIG_DIR)


# =============================================================================
# --check
# =============================================================================


def test_check_passes_for_both_shipped_configs(builtin_cfg: SimConfig, urdf_cfg: SimConfig) -> None:
    for cfg in (builtin_cfg, urdf_cfg):
        report = run_check(cfg)
        assert report.problems == 0, report.text()


def test_check_catches_a_reversed_base_servo(urdf_cfg: SimConfig) -> None:
    report = run_check(with_servo(urdf_cfg, 0, direction=1.0))
    assert report.problems >= 1
    assert "pan AWAY" in report.text() and "pan_sign: -1" in report.text()


def test_check_catches_a_reversed_wrist_servo(builtin_cfg: SimConfig) -> None:
    report = run_check(with_servo(builtin_cfg, 3, direction=-1.0))
    assert "tilt AWAY" in report.text()


def test_check_catches_millimetre_meshes(tmp_path: Path, urdf_cfg: SimConfig) -> None:
    urdf = copy_urdf(tmp_path, lambda t: t.replace(' scale="0.001 0.001 0.001"', ""))
    report = run_check(with_arm(urdf_cfg, model=urdf, self_collision=False))
    assert "millimetres" in report.text()


def test_check_catches_joint_limits_narrower_than_arm_yaml(urdf_cfg: SimConfig) -> None:
    report = run_check(with_servo(urdf_cfg, 2, zero_deg=150.0))  # elbow off by 30 deg
    assert "arm.yaml allows" in report.text()


def test_check_without_arm_yaml(builtin_cfg: SimConfig) -> None:
    report = run_check(builtin_cfg, ProgramConfig())
    assert report.problems == 0
    assert "arm.yaml not found" in report.text()


def test_program_config_reads_pan_and_tilt() -> None:
    program = load_program_config(CONFIG_DIR / "arm.yaml")
    assert (program.pan_joint, program.tilt_joint) == ("base", "wrist")
    assert "park" in program.poses and program.home == (90.0, 90.0, 90.0, 90.0)


# =============================================================================
# What the camera sees
# =============================================================================


def _gl_available() -> bool:
    try:
        model = mujoco.MjModel.from_xml_string("<mujoco><worldbody/></mujoco>")
        mujoco.Renderer(model, 8, 8).close()
        return True
    except Exception:
        return False


@pytest.mark.skipif(not _gl_available(), reason="needs OpenGL for camera rendering")
@pytest.mark.parametrize("config", ["sim_world.yaml", "sim_world_urdf_example.yaml"])
def test_camera_detects_configured_objects(config: str) -> None:
    from armsim.camera import CameraSensor

    cfg = load_sim_config(CONFIG_DIR / config)
    cfg = dataclasses.replace(
        cfg, detection=dataclasses.replace(cfg.detection, miss_rate=0.0)
    )
    world = World(cfg)
    sensor = CameraSensor(world.model, cfg.camera, cfg.detection, world.scene.labels)
    try:
        world.set_pose((49, 90, 90, 72))  # turned left, looking down at the cup
        assert "cup" in [d["label"] for d in sensor.capture(world.data, 1).detections]
        world.set_pose((127, 90, 90, 80))  # turned right, at the bottle (a mesh)
        assert "bottle" in [d["label"] for d in sensor.capture(world.data, 2).detections]
        world.place("cup", 0.32, -0.28)  # move the cup in front of the bottle
        labels = [d["label"] for d in sensor.capture(world.data, 3).detections]
        assert "cup" in labels
    finally:
        sensor.close()
