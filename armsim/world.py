"""The physical world: the MuJoCo model, the servos, and the scripted person.

Responsibilities, per simulated millisecond (``step``):

1. ask each servo model for a torque, given the pulse on its Arduino pin and
   its joint's actual angle and speed,
2. apply those torques (plus any injected disturbance) and advance physics,
3. move the person.

Angles: the outside world (Arduino pulses, ``status``) talks in SERVO
degrees, 0..180. MuJoCo joints are in radians, with 0 wherever the arm model
(or the CAD drawing it came from) puts it.
``servo_deg = zero_deg + direction * degrees(q)`` converts between them,
with ``zero_deg`` and ``direction`` from each servo's entry in sim_world.yaml.

The model itself is assembled by armsim/scene.py (room + arm + objects).
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import mujoco
import numpy as np

from armsim.config import SimConfig
from armsim.scene import ARM_PREFIX, Scene, build_scene
from armsim.servo import ServoModel
from armsim.targets import PersonMover


@dataclass
class JointState:
    name: str
    pin: int
    pulse_us: int
    commanded_deg: float | None  # None = servo has no signal (limp)
    actual_deg: float
    torque_nm: float
    load: float                  # |torque| / stall torque, 0..1


@dataclass
class ObjectState:
    name: str
    label: str | None             # what the simulated detector calls it
    movable: bool
    position: tuple[float, float, float]


class World:
    """Owns ``MjModel``/``MjData``. Only the simulation thread may touch it."""

    def __init__(self, cfg: SimConfig, scene: Scene | None = None) -> None:
        self.cfg = cfg
        self.scene = scene or build_scene(cfg)
        self.model = self.scene.model
        self.data = mujoco.MjData(self.model)
        self.dt = float(self.model.opt.timestep)

        m = self.model
        self._servos = [ServoModel(s.spec()) for s in cfg.servos]
        self._qpos_adr: list[int] = []
        self._dof_adr: list[int] = []
        self._actuator: list[int] = []
        for joint, motor in zip(self.scene.joints, self.scene.actuators, strict=True):
            joint_id = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, joint)
            self._qpos_adr.append(int(m.jnt_qposadr[joint_id]))
            self._dof_adr.append(int(m.jnt_dofadr[joint_id]))
            self._actuator.append(mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_ACTUATOR, motor))
        self._torque = [0.0] * len(cfg.servos)
        self._pulse = [0] * len(cfg.servos)
        self._disturbance = [0.0] * len(cfg.servos)  # injected by `push`
        self._disturbance_until = [0.0] * len(cfg.servos)

        # The person.
        person_body = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, cfg.target.body)
        if person_body < 0 or m.body_mocapid[person_body] < 0:
            raise ValueError(f"target body '{cfg.target.body}' must be a mocap body in the model")
        self._person_mocap = int(m.body_mocapid[person_body])
        self.person = PersonMover(cfg.target.mode, cfg.target.speed_mps, cfg.detection.seed)
        self.person.x = float(self.data.mocap_pos[self._person_mocap][0])
        self.person.y = float(self.data.mocap_pos[self._person_mocap][1])

        # Payload: extra mass on the camera mount (`payload` command).
        self._payload_body = self.scene.payload_body
        self._payload_base_mass = float(m.body_mass[self._payload_body])

        # Arm bodies, for collision reports.
        self.arm_bodies = self.scene.arm_bodies

        # Objects: where each one starts, so `place` can restore its orientation.
        self._objects = {
            o.name: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, o.name) for o in cfg.objects
        }

        self.set_pose(cfg.initial_pose_deg)

    # ------------------------------------------------------------------ helpers

    @property
    def time_s(self) -> float:
        return float(self.data.time)

    @property
    def joint_names(self) -> list[str]:
        return [s.joint for s in self.cfg.servos]

    def servo_angle(self, index: int) -> float:
        servo = self.cfg.servos[index]
        q = float(self.data.qpos[self._qpos_adr[index]])
        return servo.zero_deg + servo.direction * math.degrees(q)

    def servo_speed(self, index: int) -> float:
        return self.cfg.servos[index].direction * math.degrees(
            float(self.data.qvel[self._dof_adr[index]])
        )

    def joint_angle(self, index: int, servo_deg: float) -> float:
        """The model's joint angle (radians) for a servo angle."""
        servo = self.cfg.servos[index]
        return math.radians((servo_deg - servo.zero_deg) * servo.direction)

    def set_pose(self, servo_degrees: tuple[float, ...]) -> None:
        """Place the arm instantly (no physics): used at startup."""
        for i, angle in enumerate(servo_degrees):
            self.data.qpos[self._qpos_adr[i]] = self.joint_angle(i, angle)
            self.data.qvel[self._dof_adr[i]] = 0.0
        mujoco.mj_forward(self.model, self.data)

    # ----------------------------------------------------------------- stepping

    def step(self, pulses_us: list[int]) -> None:
        """Advance one physics step with these servo pulse widths (0 = none)."""
        data = self.data
        now = data.time
        for i, servo in enumerate(self._servos):
            self._pulse[i] = pulses_us[i]
            torque = servo.torque(pulses_us[i], self.servo_angle(i), self.servo_speed(i))
            self._torque[i] = torque
            extra = self._disturbance[i] if now < self._disturbance_until[i] else 0.0
            # Torques are in the servo's sense (+ = toward bigger servo angles);
            # the motor acts on the model's joint, which may turn the other way.
            data.ctrl[self._actuator[i]] = self.cfg.servos[i].direction * (torque + extra)
        self.person.step(self.dt)
        position, orientation = self.person.pose()
        data.mocap_pos[self._person_mocap] = position
        data.mocap_quat[self._person_mocap] = orientation
        mujoco.mj_step(self.model, data)

    # ------------------------------------------------------------ fault injection

    def push(self, joint: int, torque_nm: float, seconds: float) -> None:
        """Apply an external torque to one joint for a while (a bump, a hand).
        Positive pushes toward bigger servo angles."""
        self._disturbance[joint] = torque_nm
        self._disturbance_until[joint] = self.data.time + seconds

    def set_payload(self, kilograms: float) -> None:
        """Hang extra mass on the camera mount (e.g. a gripper you might add)."""
        self.model.body_mass[self._payload_body] = self._payload_base_mass + kilograms
        mujoco.mj_setConst(self.model, self.data)

    @property
    def payload_kg(self) -> float:
        return float(self.model.body_mass[self._payload_body]) - self._payload_base_mass

    # ------------------------------------------------------------------ queries

    def joint_states(self) -> list[JointState]:
        states = []
        for i, (cfg, servo) in enumerate(zip(self.cfg.servos, self._servos, strict=True)):
            states.append(
                JointState(
                    name=cfg.joint,
                    pin=cfg.pin,
                    pulse_us=self._pulse[i],
                    commanded_deg=servo.commanded_deg,
                    actual_deg=self.servo_angle(i),
                    torque_nm=self._torque[i],
                    load=abs(self._torque[i]) / servo.spec.stall_torque_nm,
                )
            )
        return states

    def arm_contacts(self) -> set[tuple[str, str]]:
        """Pairs of (arm body, other body) currently touching."""
        m, d = self.model, self.data
        pairs: set[tuple[str, str]] = set()
        for i in range(d.ncon):
            contact = d.contact[i]
            b1 = int(m.geom_bodyid[contact.geom1])
            b2 = int(m.geom_bodyid[contact.geom2])
            if b1 not in self.arm_bodies and b2 not in self.arm_bodies:
                continue
            if b2 in self.arm_bodies and b1 not in self.arm_bodies:
                b1, b2 = b2, b1
            n1 = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, b1) or str(b1)
            n2 = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, b2) or "world"
            # Report arm links by their names in the arm model.
            n1, n2 = n1.removeprefix(ARM_PREFIX), n2.removeprefix(ARM_PREFIX)
            pairs.add((n1, n2))
        return pairs

    def object_states(self) -> list[ObjectState]:
        states = []
        for obj in self.cfg.objects:
            body = self._objects[obj.name]
            x, y, z = (float(v) for v in self.data.xpos[body])
            states.append(ObjectState(obj.name, obj.detect_as, obj.movable, (x, y, z)))
        return states

    def place(self, name: str, x: float, y: float, z: float | None = None) -> None:
        """Move an object instantly, upright again (as configured). Without
        ``z`` it goes back to its configured height, e.g. standing on the table."""
        if name not in self._objects:
            known = ", ".join(self._objects) or "none configured"
            raise ValueError(f"no object named '{name}' (objects: {known})")
        body = self._objects[name]
        m, d = self.model, self.data
        if z is None:
            z = next(o.pos[2] for o in self.cfg.objects if o.name == name)
        joint = int(m.body_jntadr[body])
        if joint >= 0:  # movable: set its free joint (position + orientation)
            adr, dof = int(m.jnt_qposadr[joint]), int(m.jnt_dofadr[joint])
            d.qpos[adr:adr + 3] = (x, y, z)
            d.qpos[adr + 3:adr + 7] = m.body_quat[body]  # back to its configured orientation
            d.qvel[dof:dof + 6] = 0.0
        else:  # fixed in place: move the body itself
            m.body_pos[body] = (x, y, z)
        mujoco.mj_forward(m, d)

    def camera_ray(self, camera_name: str, length: float = 3.0) -> tuple[np.ndarray, np.ndarray]:
        """Start and end points of the camera's line of sight (for drawing)."""
        cam = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_CAMERA, camera_name)
        start = self.data.cam_xpos[cam].copy()
        # A MuJoCo camera looks along its -z axis (third column of its rotation).
        forward = -self.data.cam_xmat[cam].reshape(3, 3)[:, 2]
        return start, start + forward * length
