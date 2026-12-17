"""The physical world: the MuJoCo model, the servos, and the scripted person.

Responsibilities, per simulated millisecond (``step``):

1. ask each servo model for a torque, given the pulse on its Arduino pin and
   its joint's actual angle and speed,
2. apply those torques (plus any injected disturbance) and advance physics,
3. move the person.

Angles: the outside world (Arduino pulses, ``status``) talks in SERVO
degrees, 0..180 with 90 = home. MuJoCo joints are in radians with 0 = home.
``servo_deg = 90 + degrees(q) - horn_offset`` converts between them.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import mujoco
import numpy as np

from armsim.config import SimConfig
from armsim.servo import ServoModel
from armsim.targets import PersonMover

ARM_ROOT_BODY = "arm_base"


@dataclass
class JointState:
    name: str
    pin: int
    pulse_us: int
    commanded_deg: float | None  # None = servo has no signal (limp)
    actual_deg: float
    torque_nm: float
    load: float                  # |torque| / stall torque, 0..1


class World:
    """Owns ``MjModel``/``MjData``. Only the simulation thread may touch it."""

    def __init__(self, cfg: SimConfig) -> None:
        self.cfg = cfg
        self.model = mujoco.MjModel.from_xml_path(str(cfg.model_path))
        self.data = mujoco.MjData(self.model)
        self.dt = float(self.model.opt.timestep)

        m = self.model
        self._servos = [ServoModel(s.spec()) for s in cfg.servos]
        self._qpos_adr: list[int] = []
        self._dof_adr: list[int] = []
        self._actuator: list[int] = []
        for servo in cfg.servos:
            joint_id = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, servo.joint)
            actuator_id = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_ACTUATOR, servo.joint)
            if joint_id < 0 or actuator_id < 0:
                raise ValueError(
                    f"the model has no joint/motor named '{servo.joint}' (see sim_world.yaml)"
                )
            self._qpos_adr.append(int(m.jnt_qposadr[joint_id]))
            self._dof_adr.append(int(m.jnt_dofadr[joint_id]))
            self._actuator.append(actuator_id)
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
        self._payload_body = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "camera_mount")
        self._payload_base_mass = float(m.body_mass[self._payload_body])

        # Arm bodies, for collision reports.
        root = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, ARM_ROOT_BODY)
        self.arm_bodies = {
            b for b in range(m.nbody) if self._is_descendant(b, root) and b != root
        }

        self.set_pose(cfg.initial_pose_deg)

    # ------------------------------------------------------------------ helpers

    @property
    def time_s(self) -> float:
        return float(self.data.time)

    @property
    def joint_names(self) -> list[str]:
        return [s.joint for s in self.cfg.servos]

    def _is_descendant(self, body: int, ancestor: int) -> bool:
        while body > 0:
            if body == ancestor:
                return True
            body = int(self.model.body_parentid[body])
        return ancestor == 0

    def servo_angle(self, index: int) -> float:
        q = float(self.data.qpos[self._qpos_adr[index]])
        return 90.0 + math.degrees(q) - self.cfg.servos[index].horn_offset_deg

    def servo_speed(self, index: int) -> float:
        return math.degrees(float(self.data.qvel[self._dof_adr[index]]))

    def set_pose(self, servo_degrees: tuple[float, ...]) -> None:
        """Place the arm instantly (no physics): used at startup."""
        for i, angle in enumerate(servo_degrees):
            q = math.radians(angle - 90.0 + self.cfg.servos[i].horn_offset_deg)
            self.data.qpos[self._qpos_adr[i]] = q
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
            data.ctrl[self._actuator[i]] = torque + extra
        self.person.step(self.dt)
        position, orientation = self.person.pose()
        data.mocap_pos[self._person_mocap] = position
        data.mocap_quat[self._person_mocap] = orientation
        mujoco.mj_step(self.model, data)

    # ------------------------------------------------------------ fault injection

    def push(self, joint: int, torque_nm: float, seconds: float) -> None:
        """Apply an external torque to one joint for a while (a bump, a hand)."""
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
            pairs.add((n1, n2))
        return pairs

    def camera_ray(self, camera_name: str, length: float = 3.0) -> tuple[np.ndarray, np.ndarray]:
        """Start and end points of the camera's line of sight (for drawing)."""
        cam = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_CAMERA, camera_name)
        start = self.data.cam_xpos[cam].copy()
        # A MuJoCo camera looks along its -z axis (third column of its rotation).
        forward = -self.data.cam_xmat[cam].reshape(3, 3)[:, 2]
        return start, start + forward * length
