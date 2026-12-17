"""Assembles the simulated world: room + arm + motors + camera + objects.

    room.xml ──────────────┐
    arm (MJCF or URDF) ────┼──►  MjSpec  ──compile──►  MjModel
    sim_world.yaml ────────┘
      servos:   which arm joints are driven, motors, gearbox friction
      camera:   which link it's on, where, which way it looks
      objects:  cups, balls, meshes...

MuJoCo's model-editing API (``MjSpec``) does the work: load the room, load
the arm, attach the arm to the table at ``arm: mount_pos``, then add what
the config describes. Building the scene in code like this, instead of in
one big XML file, is what lets you swap in your own arm's URDF and add
objects without touching MuJoCo XML at all.

Everything from the arm model is renamed with an ``arm/`` prefix (so a link
called "table" in your URDF can't clash with the room's table). Config files
use the arm model's own names; this module translates.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

import mujoco
import numpy as np

from armsim.config import ArmModelConfig, CameraConfig, ObjectConfig, SimConfig
from armsim.urdf import UrdfError, load_urdf

ARM_PREFIX = "arm/"


class SceneError(ValueError):
    pass


@dataclass
class Scene:
    """The compiled model plus what the rest of the simulator needs to know."""

    model: mujoco.MjModel
    joints: list[str]            # compiled joint names, in servo order
    actuators: list[str]         # compiled motor names, in servo order
    camera: str
    arm_root: int                # body id of the arm's base (welded to the table)
    arm_bodies: set[int]         # moving parts of the arm (for contact reports)
    payload_body: int
    labels: dict[str, str]       # body name -> label for the simulated detector
    objects: list[str]           # body names of the configured objects
    locked_joints: list[str] = field(default_factory=list)  # arm joints with no servo
    notes: list[str] = field(default_factory=list)          # worth telling the user


def build_scene(cfg: SimConfig) -> Scene:
    """Build and compile the world described by ``cfg``.

    Raises:
        SceneError: with a message naming what's wrong and how to fix it.
    """
    notes: list[str] = []
    try:
        room = mujoco.MjSpec.from_file(str(cfg.room_path))
    except Exception as exc:
        raise SceneError(f"cannot load the room model {cfg.room_path}: {exc}") from exc
    arm, arm_notes = _load_arm(cfg.arm)
    notes += arm_notes

    locked = _prepare_arm(arm, cfg, notes)
    if locked:
        notes.append(
            "locked (no servo drives them): " + ", ".join(locked)
            + ". Add them to `servos:` to drive them."
        )
    root_name = _arm_root_name(arm, cfg)

    # Place the arm on the table. A frame is a coordinate system in the
    # parent; attaching a spec at a frame inserts all its bodies there.
    yaw = math.radians(cfg.arm.mount_yaw_deg)
    frame = room.worldbody.add_frame(
        pos=list(cfg.arm.mount_pos), quat=[math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2)]
    )
    room.attach(arm, frame=frame, prefix=ARM_PREFIX)
    _exclude_base_contacts(room, room.body(ARM_PREFIX + root_name))

    # One torque motor per servo. armsim/servo.py computes the torque.
    joints = [ARM_PREFIX + s.joint for s in cfg.servos]
    actuators = []
    for joint in joints:
        motor = room.add_actuator(name=f"{joint}/motor", target=joint)
        motor.trntype = mujoco.mjtTrn.mjTRN_JOINT
        actuators.append(motor.name)

    _add_camera(room, cfg.camera)
    _add_objects(room, cfg.objects)

    try:
        model = room.compile()
    except Exception as exc:
        raise SceneError(f"MuJoCo could not build the scene: {exc}") from exc

    labels = dict(cfg.detection.objects)
    labels.update({o.name: o.detect_as for o in cfg.objects if o.detect_as})
    for body in labels:
        if mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, body) < 0:
            raise SceneError(f"detection.objects: there is no body named '{body}' in the scene")

    root = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, ARM_PREFIX + root_name)
    payload_name = cfg.arm.payload_body or cfg.camera.mount_body
    payload = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, ARM_PREFIX + payload_name)
    if payload < 0:
        raise SceneError(f"arm.payload_body: the arm has no link named '{payload_name}'")
    return Scene(
        model=model,
        joints=joints,
        actuators=actuators,
        camera=cfg.camera.name,
        arm_root=root,
        arm_bodies={b for b in range(model.nbody) if b != root and _descends(model, b, root)},
        payload_body=payload,
        labels=labels,
        objects=[o.name for o in cfg.objects],
        locked_joints=locked,
        notes=notes,
    )


# =============================================================================
# The arm
# =============================================================================


def _load_arm(arm_cfg: ArmModelConfig) -> tuple[mujoco.MjSpec, list[str]]:
    if arm_cfg.is_urdf:
        try:
            return load_urdf(arm_cfg.model, arm_cfg.mesh_dir)
        except UrdfError as exc:
            raise SceneError(str(exc)) from exc
    try:
        return mujoco.MjSpec.from_file(str(arm_cfg.model)), []
    except Exception as exc:
        raise SceneError(f"cannot load the arm model {arm_cfg.model}: {exc}") from exc


def _prepare_arm(arm: mujoco.MjSpec, cfg: SimConfig, notes: list[str]) -> list[str]:
    """Check the servo joints exist, apply gearbox properties, lock the rest.

    Returns the names of the joints that were locked; appends to ``notes``.
    """
    available = [j.name for j in arm.joints if j.type != mujoco.mjtJoint.mjJNT_FREE]
    for servo in cfg.servos:
        joint = arm.joint(servo.joint)
        if joint is None:
            raise SceneError(
                f"servos: the arm model has no joint named '{servo.joint}'. "
                f"Its joints are: {', '.join(available) or '(none)'}"
            )
        if joint.type != mujoco.mjtJoint.mjJNT_HINGE:
            raise SceneError(f"servos: joint '{servo.joint}' must be a hinge (revolute) joint")
        # A hobby servo's gearbox dominates these, whatever the CAD file says.
        joint.armature = servo.armature
        joint.damping = [servo.damping, 0.0, 0.0]  # [linear, higher-order terms]
        joint.frictionloss = servo.frictionloss
        # MuJoCo turns a URDF <limit effort=...> into a hard torque clamp, and
        # CAD exporters often write effort="0". The servo model limits torque.
        joint.actfrclimited = mujoco.mjtLimited.mjLIMITED_FALSE
        if joint.limited == mujoco.mjtLimited.mjLIMITED_FALSE or joint.range[0] >= joint.range[1]:
            # Continuous, or lower="0" upper="0", which exporters write for "not set".
            joint.limited = mujoco.mjtLimited.mjLIMITED_FALSE
            notes.append(
                f"joint '{servo.joint}' has no limits in the model; only the servo's "
                "0-180 degree travel limits it (CAD exporters write lower=\"0\" upper=\"0\" "
                "when limits weren't set)"
            )

    # Joints no servo drives (a gripper, a passive link...) would flop
    # around, so weld them in their zero position instead.
    driven = {s.joint for s in cfg.servos}
    locked = []
    for joint in list(arm.joints):
        if joint.name not in driven and joint.type != mujoco.mjtJoint.mjJNT_FREE:
            locked.append(joint.name or "(unnamed)")
            arm.delete(joint)

    if not cfg.arm.self_collision:
        # Contacts happen when (contype & other.conaffinity) is non-zero. With
        # contype 2 / conaffinity 1, arm parts touch the world but not each other.
        for geom in arm.geoms:
            if geom.contype or geom.conaffinity:
                geom.contype, geom.conaffinity = 2, 1
    return locked


def _arm_root_name(arm: mujoco.MjSpec, cfg: SimConfig) -> str:
    root = arm.worldbody.first_body()
    if root is None:
        raise SceneError(f"the arm model {cfg.arm.model} has no bodies")
    for joint in root.joints:
        if joint.type == mujoco.mjtJoint.mjJNT_FREE:
            raise SceneError("the arm's base link must not have a free (floating) joint")
    if arm.body(cfg.camera.mount_body) is None:
        bodies = [b.name for b in arm.bodies if b.name and b.name != "world"]
        raise SceneError(
            f"camera.mount_body: the arm has no link named '{cfg.camera.mount_body}'. "
            f"Its links are: {', '.join(bodies)}"
        )
    return root.name


def _exclude_base_contacts(room: mujoco.MjSpec, root: mujoco.MjsBody) -> None:
    """Let the links on the arm's base touch it without "colliding".

    MuJoCo ignores contacts between a link and the link it's jointed to,
    except when that parent is welded to the world, as the arm's base is.
    CAD links usually touch or overlap at their joints, which would then
    jam the joint with friction. So exclude those pairs explicitly.
    """
    static = [root]  # the base, and links welded to it (e.g. by a locked joint)
    while static:
        body = static.pop()
        for child in body.bodies:
            room.add_exclude(bodyname1=body.name, bodyname2=child.name)
            if not list(child.joints):
                static.append(child)


def camera_orientation(forward: tuple[float, ...], up: tuple[float, ...]) -> list[float]:
    """Quaternion for a MuJoCo camera looking along ``forward`` with ``up`` up.

    A MuJoCo camera looks along its own -z axis, with +y up and +x to the
    right of the image. So its axes, written in the body's frame, are
    x = forward x up, y = up, z = -forward.
    """
    f = np.asarray(forward, dtype=float)
    u = np.asarray(up, dtype=float)
    if np.linalg.norm(f) < 1e-9 or np.linalg.norm(u) < 1e-9:
        raise SceneError("camera.forward and camera.up must not be zero")
    f /= np.linalg.norm(f)
    u = u - f * np.dot(u, f)  # make "up" perpendicular to "forward"
    if np.linalg.norm(u) < 1e-6:
        raise SceneError("camera.forward and camera.up must not be parallel")
    u /= np.linalg.norm(u)
    right = np.cross(f, u)
    rotation = np.column_stack([right, u, -f])
    quat = np.zeros(4)
    mujoco.mju_mat2Quat(quat, rotation.flatten())
    return [float(q) for q in quat]


def _add_camera(room: mujoco.MjSpec, cam: CameraConfig) -> None:
    body = room.body(ARM_PREFIX + cam.mount_body)
    camera = body.add_camera(name=cam.name, pos=list(cam.pos))
    camera.quat = camera_orientation(cam.forward, cam.up)
    camera.fovy = cam.fovy_deg


# =============================================================================
# Objects
# =============================================================================

_GEOM_TYPES = {
    "sphere": mujoco.mjtGeom.mjGEOM_SPHERE,
    "capsule": mujoco.mjtGeom.mjGEOM_CAPSULE,
    "cylinder": mujoco.mjtGeom.mjGEOM_CYLINDER,
    "box": mujoco.mjtGeom.mjGEOM_BOX,
    "ellipsoid": mujoco.mjtGeom.mjGEOM_ELLIPSOID,
    "mesh": mujoco.mjtGeom.mjGEOM_MESH,
}


def euler_quat(euler_deg: tuple[float, float, float]) -> list[float]:
    """Quaternion for rotations about x, then y, then z (degrees, fixed axes)."""
    quat = np.zeros(4)
    mujoco.mju_euler2Quat(quat, np.radians(euler_deg), "XYZ")
    return [float(q) for q in quat]


def _add_objects(room: mujoco.MjSpec, objects: tuple[ObjectConfig, ...]) -> None:
    for obj in objects:
        if room.body(obj.name) is not None:
            raise SceneError(f"objects: the name '{obj.name}' is already used in the room")
        body = room.worldbody.add_body(name=obj.name, pos=list(obj.pos))
        body.quat = euler_quat(obj.euler_deg)
        if obj.movable:
            body.add_freejoint(name=f"{obj.name}/free")
        geom = body.add_geom(name=obj.name, type=_GEOM_TYPES[obj.shape], rgba=list(obj.rgba))
        if obj.shape == "mesh":
            assert obj.mesh is not None  # checked by the config loader
            scale = obj.scale * 3 if len(obj.scale) == 1 else obj.scale
            room.add_mesh(name=f"{obj.name}/mesh", file=str(obj.mesh), scale=list(scale))
            geom.meshname = f"{obj.name}/mesh"
        else:
            geom.size = [*obj.size, *[0.0] * (3 - len(obj.size))]
        if obj.movable:
            geom.mass = obj.mass  # inertia follows from the shape
        if not obj.collide:
            geom.contype = geom.conaffinity = 0


def _descends(model: mujoco.MjModel, body: int, ancestor: int) -> bool:
    while body > 0:
        if body == ancestor:
            return True
        body = int(model.body_parentid[body])
    return False
