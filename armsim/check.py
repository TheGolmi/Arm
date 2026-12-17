"""``python -m armsim --check``: does the simulated arm match the robot program?

Run it whenever you change the arm model or its servo mapping in
sim_world.yaml. It builds the scene (no window, no firmware build), poses
the arm the way the robot program will, and reports:

* the arm: file, size, mass, any joints it locked;
* the servo mapping: each servo's travel within the model's joint limits,
  compared with the limits in arm.yaml;
* the camera: where it looks in the home pose, and which way is up in the image;
* directions: what +10 degrees on each servo does, and whether pan and tilt
  turn the way center_on_target (arm.yaml) expects;
* every named pose from arm.yaml: collisions, and how hard gravity loads
  each servo (holding torque / stall torque);
* the objects: whether each one rests where it was put.

Lines marked ``PROBLEM`` need fixing; ``note`` lines are worth a look. The
exit status is 1 if there are problems, so this works in scripts and CI.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import mujoco
import numpy as np
import yaml

from armsim.config import CONFIG_DIR, SimConfig
from armsim.world import World

#: Gravity alone shouldn't need more than this fraction of a servo's stall
#: torque, or there's little left for moving (and it runs hot).
LOAD_LIMIT = 0.8
#: An arm longer than this is almost certainly in the wrong units.
MAX_ARM_SIZE_M = 2.0
MIN_ARM_SIZE_M = 0.03
#: How far an object may move while settling before it's reported.
SETTLE_TOLERANCE_M = 0.01
STEP_DEG = 10.0


@dataclass
class ProgramConfig:
    """The parts of the robot program's arm.yaml the check needs."""

    path: Path | None = None
    joints: list[dict[str, Any]] = field(default_factory=list)
    poses: dict[str, list[float]] = field(default_factory=dict)
    pan_joint: str | None = None
    tilt_joint: str | None = None
    pan_sign: float = 1.0
    tilt_sign: float = 1.0

    @property
    def home(self) -> tuple[float, ...] | None:
        if not self.joints:
            return None
        return tuple(float(j.get("home_deg", 90.0)) for j in self.joints)

    def index_of(self, joint: str | None) -> int | None:
        names = [j.get("name") for j in self.joints]
        return names.index(joint) if joint in names else None


def find_arm_yaml(cfg: SimConfig) -> Path | None:
    """arm.yaml next to the simulator config, else the repository's."""
    candidates = [CONFIG_DIR / "arm.yaml"]
    if cfg.config_path is not None:
        candidates.insert(0, cfg.config_path.parent / "arm.yaml")
    return next((p for p in candidates if p.is_file()), None)


def load_program_config(path: Path | None) -> ProgramConfig:
    if path is None:
        return ProgramConfig()
    raw = yaml.safe_load(path.read_text()) or {}
    behavior = ((raw.get("autonomy") or {}).get("behaviors") or {}).get("center_on_target") or {}
    poses = {
        str(name): [float(v) for v in values]
        for name, values in (raw.get("poses") or {}).items()
        if isinstance(values, list)
    }
    return ProgramConfig(
        path=path,
        joints=list(raw.get("joints") or []),
        poses=poses,
        pan_joint=behavior.get("pan_joint", "base"),
        tilt_joint=behavior.get("tilt_joint", "wrist"),
        pan_sign=float(behavior.get("pan_sign", 1.0)),
        tilt_sign=float(behavior.get("tilt_sign", 1.0)),
    )


class Report:
    def __init__(self) -> None:
        self.lines: list[str] = []
        self.problems = 0

    def section(self, title: str) -> None:
        self.lines += ["", title, "-" * len(title)]

    def line(self, text: str = "") -> None:
        self.lines.append(text)

    def problem(self, text: str) -> None:
        self.problems += 1
        self.lines.append(f"  PROBLEM: {text}")

    def note(self, text: str) -> None:
        self.lines.append(f"  note: {text}")

    def text(self) -> str:
        return "\n".join(self.lines)


def run_check(cfg: SimConfig, program: ProgramConfig | None = None) -> Report:
    """Build the scene from ``cfg`` and check it. Raises SceneError if it can't be built."""
    program = program or load_program_config(find_arm_yaml(cfg))
    world = World(cfg)
    report = Report()
    report.line(f"Model check for {cfg.config_path or 'the simulator config'}")
    report.line(
        f"Robot program config: {program.path}" if program.path
        else "Robot program config: arm.yaml not found (checking the model alone)"
    )
    n = len(cfg.servos)
    if program.joints and len(program.joints) != n:
        report.problem(
            f"arm.yaml has {len(program.joints)} joints but sim_world.yaml maps {n} servos"
        )
        program = ProgramConfig()  # can't line them up; check the model alone
    home = program.home or tuple(90.0 for _ in range(n))
    names = [str(j.get("name")) for j in program.joints] or [s.joint for s in cfg.servos]

    _check_arm(world, cfg, report)
    _check_servos(world, cfg, program, names, report)
    _check_camera(world, cfg, home, report)
    _check_directions(world, cfg, program, names, home, report)
    _check_poses(world, cfg, program, names, home, report)
    _check_objects(world, cfg, report)

    report.line("")
    report.line(
        f"{report.problems} problem(s) found." if report.problems
        else "No problems found."
    )
    return report


# =============================================================================
# The sections
# =============================================================================


def _check_arm(world: World, cfg: SimConfig, report: Report) -> None:
    m, d = world.model, world.data
    scene = world.scene
    report.section("Arm")
    kind = "URDF" if cfg.arm.is_urdf else "MJCF"
    report.line(f"  model        {cfg.arm.model} ({kind})")
    links = sorted(_short(m, b) for b in scene.arm_bodies)
    report.line(f"  moving links {', '.join(links)}")
    mass = sum(float(m.body_mass[b]) for b in scene.arm_bodies)
    report.line(f"  moving mass  {mass:.3f} kg")
    world.set_pose(cfg.initial_pose_deg)
    root = d.xpos[scene.arm_root]
    size = max(
        (float(np.linalg.norm(d.geom_xpos[g] - root) + m.geom_rbound[g])
         for g in range(m.ngeom) if int(m.geom_bodyid[g]) in scene.arm_bodies),
        default=0.0,
    )
    report.line(f"  size         {size:.2f} m from the base, at the initial pose")
    if size > MAX_ARM_SIZE_M:
        report.problem(
            f"the arm is {size:.1f} m long. Are its meshes in millimetres? Add "
            'scale="0.001 0.001 0.001" to the <mesh> elements in the URDF.'
        )
    elif size < MIN_ARM_SIZE_M:
        report.problem(f"the arm is only {size * 1000:.0f} mm long: check the mesh scale")
    if mass < 0.01 or mass > 10:
        report.problem(
            f"a moving mass of {mass:.3f} kg is implausible: check the <inertial> masses"
        )
    for joint in scene.locked_joints:
        report.line(f"  locked       {joint} (no servo drives it)")
    for note in scene.notes:
        if not note.startswith("locked"):
            report.note(note)


def _check_servos(
    world: World, cfg: SimConfig, program: ProgramConfig, names: list[str], report: Report
) -> None:
    m = world.model
    report.section("Servos")
    report.line("  #  name       model joint       pin  zero_deg  dir  servo travel (joint limits)")
    for i, servo in enumerate(cfg.servos):
        joint = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, world.scene.joints[i])
        if m.jnt_limited[joint]:
            ends = [servo.zero_deg + servo.direction * math.degrees(q) for q in m.jnt_range[joint]]
            low, high = max(0.0, min(ends)), min(180.0, max(ends))
            travel = f"{low:5.1f} .. {high:5.1f}"
        else:
            low, high = 0.0, 180.0
            travel = "  0.0 .. 180.0 (unlimited joint)"
        report.line(
            f"  {i}  {names[i]:<10} {servo.joint:<17} {servo.pin:>3}  {servo.zero_deg:8.1f}  "
            f"{servo.direction:+3.0f}  {travel}"
        )
        if high - low < 1.0:
            report.problem(f"{names[i]}: the joint limits leave the servo no travel")
        if program.joints:
            j = program.joints[i]
            lo, hi = float(j.get("min_deg", 0.0)), float(j.get("max_deg", 180.0))
            if lo < low - 0.5 or hi > high + 0.5:
                report.problem(
                    f"{names[i]}: arm.yaml allows {lo:g}..{hi:g} deg but the model's joint "
                    f"limits only allow {low:.1f}..{high:.1f}. Narrow min_deg/max_deg in "
                    "arm.yaml, or fix zero_deg/direction if this mapping is wrong."
                )


def _check_camera(
    world: World, cfg: SimConfig, home: tuple[float, ...], report: Report
) -> None:
    report.section("Camera")
    report.line(f"  on link      {cfg.camera.mount_body}, {cfg.camera.fovy_deg:g} deg vertical FOV")
    world.set_pose(home)
    yaw, pitch, image_up = _camera_view(world, cfg)
    report.line(f"  home pose    looks {_describe_view(yaw, pitch)}")
    if abs(yaw) > 45 or abs(pitch) > 45:
        report.problem(
            "in the home pose the camera should look roughly straight ahead: check "
            "camera.forward, or the servos' zero_deg"
        )
    if image_up < 0.5:
        which = "upside down" if image_up < -0.5 else "sideways"
        report.problem(f"the camera image is {which}: check camera.up")


def _check_directions(
    world: World,
    cfg: SimConfig,
    program: ProgramConfig,
    names: list[str],
    home: tuple[float, ...],
    report: Report,
) -> None:
    report.section(f"Directions (each servo +{STEP_DEG:g} deg from home)")
    world.set_pose(home)
    yaw0, pitch0, _ = _camera_view(world, cfg)
    pos0 = _camera_pos(world, cfg)
    effects = []
    for i in range(len(cfg.servos)):
        pose = list(home)
        pose[i] += STEP_DEG
        world.set_pose(tuple(pose))
        yaw, pitch, _ = _camera_view(world, cfg)
        moved = _camera_pos(world, cfg) - pos0
        effects.append((yaw - yaw0, pitch - pitch0))
        turn = _describe_turn(yaw - yaw0, pitch - pitch0)
        report.line(
            f"  {names[i]:<10} camera {turn}; lens moves {moved[0] * 100:+.1f} cm forward, "
            f"{moved[2] * 100:+.1f} cm up"
        )
    world.set_pose(home)

    pan = program.index_of(program.pan_joint) if program.joints else 0
    tilt = program.index_of(program.tilt_joint) if program.joints else len(cfg.servos) - 1
    if pan is not None:
        right = -effects[pan][0] * program.pan_sign
        report.line(
            f"  pan ({names[pan]}, pan_sign {program.pan_sign:+g}): a target on the right "
            f"should turn the camera right ... {'OK' if right > 1 else 'NO'}"
        )
        if right <= 1:
            report.problem(
                f"center_on_target would pan AWAY from the target. If this mapping is "
                f"right (your real arm turns this way too), set pan_sign: "
                f"{-program.pan_sign:g} in arm.yaml; otherwise flip `direction` of "
                f"{cfg.servos[pan].joint} in sim_world.yaml."
            )
    if tilt is not None:
        up = effects[tilt][1] * program.tilt_sign
        report.line(
            f"  tilt ({names[tilt]}, tilt_sign {program.tilt_sign:+g}): a target above "
            f"should tilt the camera up ... {'OK' if up > 1 else 'NO'}"
        )
        if up <= 1:
            report.problem(
                f"center_on_target would tilt AWAY from the target. If this mapping is "
                f"right, set tilt_sign: {-program.tilt_sign:g} in arm.yaml; otherwise "
                f"flip `direction` of {cfg.servos[tilt].joint} in sim_world.yaml."
            )


def _check_poses(
    world: World,
    cfg: SimConfig,
    program: ProgramConfig,
    names: list[str],
    home: tuple[float, ...],
    report: Report,
) -> None:
    report.section("Poses (collisions; gravity load = holding torque / stall torque)")
    poses: dict[str, tuple[float, ...]] = {"initial": cfg.initial_pose_deg, "home": home}
    poses.update({k: tuple(v) for k, v in program.poses.items() if len(v) == len(cfg.servos)})
    m, d = world.model, world.data
    dofs = [int(m.jnt_dofadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, j)])
            for j in world.scene.joints]
    report.line("  pose          " + "".join(f"{n:>10}" for n in names) + "   touching")
    for name, pose in poses.items():
        world.set_pose(pose)
        loads = [abs(float(d.qfrc_bias[dof])) / s.stall_torque_nm
                 for dof, s in zip(dofs, cfg.servos, strict=True)]
        contacts = world.arm_contacts()
        touching = ", ".join(f"{a}/{b}" for a, b in sorted(contacts)) or "-"
        report.line(f"  {name:<13} " + "".join(f"{v:>10.0%}" for v in loads) + f"   {touching}")
        if contacts:
            report.problem(f"pose '{name}': the arm touches something ({touching})")
        for i, load in enumerate(loads):
            if load > LOAD_LIMIT:
                report.problem(
                    f"pose '{name}': gravity alone needs {load:.0%} of {names[i]}'s stall "
                    "torque: check the link masses, or use a stronger servo"
                )
    world.set_pose(cfg.initial_pose_deg)


def _check_objects(world: World, cfg: SimConfig, report: Report) -> None:
    report.section("Objects (after 1 s of physics, arm held at the initial pose)")
    if not cfg.objects:
        report.line("  none configured")
        return
    world.set_pose(cfg.initial_pose_deg)
    start = {o.name: o.position for o in world.object_states()}
    pulses = [
        round(s.pulse_at_0_us + (s.pulse_at_180_us - s.pulse_at_0_us) * deg / 180.0)
        for s, deg in zip(cfg.servos, cfg.initial_pose_deg, strict=True)
    ]
    for _ in range(round(1.0 / world.dt)):
        world.step(pulses)
    for obj, state in zip(cfg.objects, world.object_states(), strict=True):
        moved = float(np.linalg.norm(np.subtract(state.position, start[obj.name])))
        kind = f"{obj.mass:g} kg" if obj.movable else "fixed"
        label = f"detected as '{obj.detect_as}'" if obj.detect_as else "not detected"
        status = "rests where placed" if moved < SETTLE_TOLERANCE_M else f"moved {moved:.2f} m"
        report.line(f"  {obj.name:<12} {obj.shape:<9} {kind:<9} {label:<28} {status}")
        if moved >= SETTLE_TOLERANCE_M:
            report.note(
                f"{obj.name} didn't stay put: its pos is the CENTRE of the shape (for a mesh, "
                "the file's origin), so check its height above the surface it's meant to stand on"
            )


# =============================================================================
# Helpers
# =============================================================================


def _short(model: mujoco.MjModel, body: int) -> str:
    name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, body) or str(body)
    return name.split("/", 1)[-1]


def _camera_view(world: World, cfg: SimConfig) -> tuple[float, float, float]:
    """(yaw left of the arm's forward, pitch up, image-up's world z), degrees."""
    m, d = world.model, world.data
    cam = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_CAMERA, cfg.camera.name)
    axes = d.cam_xmat[cam].reshape(3, 3)  # columns: camera x (right), y (up), z (backward)
    forward = -axes[:, 2]
    yaw = math.degrees(math.atan2(forward[1], forward[0])) - cfg.arm.mount_yaw_deg
    yaw = (yaw + 180.0) % 360.0 - 180.0
    pitch = math.degrees(math.asin(max(-1.0, min(1.0, float(forward[2])))))
    return yaw, pitch, float(axes[2, 1])


def _camera_pos(world: World, cfg: SimConfig) -> np.ndarray:
    cam = mujoco.mj_name2id(world.model, mujoco.mjtObj.mjOBJ_CAMERA, cfg.camera.name)
    pos = world.data.cam_xpos[cam].copy()
    yaw = math.radians(cfg.arm.mount_yaw_deg)  # express it in the arm's own frame
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([c * pos[0] + s * pos[1], -s * pos[0] + c * pos[1], pos[2]])


def _describe_view(yaw: float, pitch: float) -> str:
    if abs(yaw) < 1:
        side = "straight ahead"
    else:
        side = f"{abs(yaw):.0f} deg {'left' if yaw > 0 else 'right'}"
    if abs(pitch) < 1:
        return f"{side}, level"
    return f"{side}, {abs(pitch):.0f} deg {'up' if pitch > 0 else 'down'}"


def _describe_turn(dyaw: float, dpitch: float) -> str:
    parts = []
    if abs(dyaw) >= 0.5:
        parts.append(f"turns {abs(dyaw):.0f} deg {'LEFT' if dyaw > 0 else 'RIGHT'}")
    if abs(dpitch) >= 0.5:
        parts.append(f"tilts {abs(dpitch):.0f} deg {'UP' if dpitch > 0 else 'DOWN'}")
    return " and ".join(parts) or "doesn't turn"
