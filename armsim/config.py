"""Loads and validates config/sim_world.yaml.

Same philosophy as the robot program's config loader: read once, check
everything, refuse to start with a clear message if something is wrong, and
treat unknown keys as errors so typos can't hide.

The simulator deliberately doesn't import anything from ``robot_arm``: it
plays the part of the physical world, and the code under test shouldn't be
part of its own test rig.
"""

from __future__ import annotations

import re
from dataclasses import MISSING, dataclass, field, fields
from pathlib import Path
from typing import Any

import yaml

from armsim.servo import ServoSpec

PACKAGE_DIR = Path(__file__).resolve().parent
CONFIG_DIR = PACKAGE_DIR.parent / "config"
DEFAULT_CONFIG_PATH = CONFIG_DIR / "sim_world.yaml"
TARGET_MODES = ("patrol", "wander", "stop", "hidden")

#: Object shapes, and how many `size` numbers each takes (MuJoCo's convention:
#: radii and HALF-lengths).
OBJECT_SHAPES = {
    "sphere": 1,     # radius
    "capsule": 2,    # radius, half-length of the straight part
    "cylinder": 2,   # radius, half-height
    "box": 3,        # half-sizes x, y, z
    "ellipsoid": 3,  # radii x, y, z
    "mesh": 0,       # size comes from the mesh file (and `scale`)
}
#: Mesh formats MuJoCo can load. (Convert .dae/.fbx/.step with Blender or similar.)
#: What an object's `size:` numbers mean, per shape (MuJoCo's convention).
SIZE_MEANING = {
    "sphere": "[radius]",
    "capsule": "[radius, half-length]",
    "cylinder": "[radius, half-height]",
    "box": "[half-x, half-y, half-z]",
    "ellipsoid": "[radius-x, radius-y, radius-z]",
}
MESH_FORMATS = (".stl", ".obj", ".msh")


class SimConfigError(ValueError):
    pass


@dataclass(frozen=True)
class BoardConfig:
    baud: int = 115200
    bootloader_s: float = 1.0
    reset_on_connect: bool = True


@dataclass(frozen=True)
class ArmModelConfig:
    """Which arm model to use, and where it stands."""

    model: Path = PACKAGE_DIR / "models" / "builtin_arm.xml"  # MJCF (.xml) or URDF (.urdf)
    mount_pos: tuple[float, float, float] = (0.0, 0.0, 0.75)  # table top
    mount_yaw_deg: float = 0.0
    mesh_dir: Path | None = None   # where meshes are, if the URDF's paths don't resolve
    self_collision: bool = True
    payload_body: str | None = None  # where `payload` hangs mass (default: camera mount)

    @property
    def is_urdf(self) -> bool:
        return self.model.suffix.lower() == ".urdf"


@dataclass(frozen=True)
class ServoConfig:
    joint: str                      # joint name in the arm model
    pin: int
    # How servo degrees map onto the model's joint angle:
    #   servo_deg = zero_deg + direction * joint_deg
    zero_deg: float = 90.0          # servo angle when the model's joint is at 0
    direction: float = 1.0          # -1: a bigger servo angle turns the joint negatively
    stall_torque_nm: float = 1.0
    no_load_speed_dps: float = 400.0
    pulse_at_0_us: float = 500.0
    pulse_at_180_us: float = 2500.0
    deadband_us: float = 4.0
    proportional_band_deg: float = 3.0
    derivative_s: float = 0.02
    # Gearbox, applied to the model's joint (whatever the model file says):
    armature: float = 0.003         # reflected rotor inertia, kg*m^2
    damping: float = 0.02           # N*m per rad/s
    frictionloss: float = 0.15      # N*m needed to back-drive the UNPOWERED servo

    def spec(self) -> ServoSpec:
        return ServoSpec(
            stall_torque_nm=self.stall_torque_nm,
            no_load_speed_dps=self.no_load_speed_dps,
            pulse_at_0_us=self.pulse_at_0_us,
            pulse_at_180_us=self.pulse_at_180_us,
            deadband_us=self.deadband_us,
            proportional_band_deg=self.proportional_band_deg,
            derivative_s=self.derivative_s,
        )


@dataclass(frozen=True)
class CameraConfig:
    enabled: bool = True
    name: str = "wrist_cam"
    # Where the camera is: a body (link) of the arm model, a position in that
    # body's frame, and which way the lens looks / which way is up, also in
    # that body's frame.
    mount_body: str = "camera_mount"
    pos: tuple[float, float, float] = (0.008, 0.0, 0.002)
    forward: tuple[float, float, float] = (1.0, 0.0, 0.0)
    up: tuple[float, float, float] = (0.0, 0.0, 1.0)
    fovy_deg: float = 41.0          # vertical field of view (Camera Module 3: 41)
    width: int = 640
    height: int = 360
    fps: float = 30.0
    segmentation_scale: float = 0.5


@dataclass(frozen=True)
class DetectionConfig:
    objects: dict[str, str] = field(default_factory=lambda: {"person": "person"})
    score: float = 0.88
    score_noise: float = 0.04
    bbox_noise: float = 0.004
    miss_rate: float = 0.03
    min_pixels: int = 40
    seed: int = 1


@dataclass(frozen=True)
class TargetConfig:
    body: str = "person"
    mode: str = "patrol"
    speed_mps: float = 0.6


@dataclass(frozen=True)
class ObjectConfig:
    """A thing in the scene, from the `objects:` list."""

    name: str
    shape: str
    pos: tuple[float, float, float]
    size: tuple[float, ...] = ()
    mesh: Path | None = None
    scale: tuple[float, ...] = (1.0,)
    euler_deg: tuple[float, float, float] = (0.0, 0.0, 0.0)
    rgba: tuple[float, float, float, float] = (0.7, 0.7, 0.7, 1.0)
    mass: float = 0.0               # kg; 0 = fixed in place
    detect_as: str | None = None    # label the simulated detector reports (None = ignored)
    collide: bool = True

    @property
    def movable(self) -> bool:
        return self.mass > 0


@dataclass(frozen=True)
class SimConfig:
    room_path: Path
    sketch_dir: Path
    run_dir: Path
    initial_pose_deg: tuple[float, ...]
    servos: tuple[ServoConfig, ...]
    arm: ArmModelConfig = ArmModelConfig()
    board: BoardConfig = BoardConfig()
    camera: CameraConfig = CameraConfig()
    detection: DetectionConfig = DetectionConfig()
    target: TargetConfig = TargetConfig()
    objects: tuple[ObjectConfig, ...] = ()
    config_path: Path | None = None  # the file this came from (for messages)

    @property
    def serial_link(self) -> Path:
        return self.run_dir / "ttyACM0"

    @property
    def camera_socket(self) -> Path:
        return self.run_dir / "camera.sock"


# =============================================================================
# Parsing
# =============================================================================


def _coerce(kind: str, value: Any, base_dir: Path) -> Any:
    """Convert a YAML value to the dataclass field type ``kind`` (a string,
    thanks to ``from __future__ import annotations``). Raises ValueError."""
    optional = kind.endswith("| None")
    if optional:
        if value is None:
            return None
        kind = kind.removesuffix("| None").strip()
    if kind == "float":
        if isinstance(value, bool):
            raise ValueError
        return float(value)
    if kind == "int":
        if isinstance(value, bool) or int(value) != value:
            raise ValueError
        return int(value)
    if kind == "bool":
        if not isinstance(value, bool):
            raise ValueError
        return value
    if kind == "str":
        if not isinstance(value, (str, int, float)) or isinstance(value, bool):
            raise ValueError
        return str(value)
    if kind == "Path":
        path = Path(str(value)).expanduser()
        return path if path.is_absolute() else (base_dir / path).resolve()
    if kind.startswith("tuple[float"):
        items = value if isinstance(value, (list, tuple)) else [value]
        if not items or any(isinstance(v, bool) for v in items):
            raise ValueError
        numbers = tuple(float(v) for v in items)
        fixed = re.fullmatch(r"tuple\[(float(?:, float)*)\]", kind)
        if fixed and len(numbers) != fixed.group(1).count("float"):
            raise ValueError
        return numbers
    return value  # e.g. dict[str, str]: checked by the caller


def _section(cls: Any, raw: Any, where: str, base_dir: Path = Path(".")) -> Any:
    """Build a dataclass from a mapping, coercing types and rejecting typos."""
    if raw is None:
        raw = {}
    if not isinstance(raw, dict):
        raise SimConfigError(f"{where}: expected a mapping, got {type(raw).__name__}")
    known = {f.name: f for f in fields(cls) if f.init}
    unknown = sorted(set(raw) - set(known))
    if unknown:
        raise SimConfigError(f"{where}: unknown key(s) {unknown}; valid: {sorted(known)}")
    kwargs: dict[str, Any] = {}
    for name, f in known.items():
        if name not in raw:
            if f.default is MISSING and f.default_factory is MISSING:
                raise SimConfigError(f"{where}: missing required key '{name}'")
            continue
        kind = f.type if isinstance(f.type, str) else getattr(f.type, "__name__", "")
        try:
            kwargs[name] = _coerce(kind, raw[name], base_dir)
        except (TypeError, ValueError):
            raise SimConfigError(f"{where}.{name}: expected {kind}, got {raw[name]!r}") from None
    return cls(**kwargs)


def load_sim_config(path: Path | str = DEFAULT_CONFIG_PATH) -> SimConfig:
    path = Path(path)
    try:
        raw = yaml.safe_load(path.read_text()) or {}
    except OSError as exc:
        raise SimConfigError(f"cannot read {path}: {exc}") from exc
    except yaml.YAMLError as exc:
        raise SimConfigError(f"{path} is not valid YAML: {exc}") from exc
    if not isinstance(raw, dict):
        raise SimConfigError(f"{path}: expected a mapping at the top level")
    return sim_config_from_dict(raw, path.resolve().parent, config_path=path.resolve())


def sim_config_from_dict(
    raw: dict[str, Any], base_dir: Path, config_path: Path | None = None
) -> SimConfig:
    allowed = {"room", "arm", "firmware_sketch", "run_dir", "initial_pose_deg", "board",
               "servos", "camera", "detection", "target", "objects"}
    unknown = sorted(set(raw) - allowed)
    if unknown:
        hint = " ('model' is now 'room', plus 'arm: model')" if "model" in unknown else ""
        raise SimConfigError(f"unknown top-level key(s) {unknown}{hint}; valid: {sorted(allowed)}")

    def path_of(key: str, default: Path) -> Path:
        value = raw.get(key)
        if value is None:
            return default
        path: Path = _coerce("Path", value, base_dir)
        return path

    servos_raw = raw.get("servos")
    if not isinstance(servos_raw, list) or not servos_raw:
        raise SimConfigError("servos: expected a non-empty list")
    servos = tuple(
        _section(ServoConfig, s, f"servos[{i}]", base_dir) for i, s in enumerate(servos_raw)
    )

    detection = _section(DetectionConfig, raw.get("detection"), "detection", base_dir)
    if not isinstance(detection.objects, dict) or not all(
        isinstance(k, str) and isinstance(v, str) for k, v in detection.objects.items()
    ):
        raise SimConfigError("detection.objects: expected a mapping of body name -> label")

    objects_raw = raw.get("objects") or []
    if not isinstance(objects_raw, list):
        raise SimConfigError("objects: expected a list")
    objects = tuple(
        _section(ObjectConfig, o, f"objects[{i}]", base_dir) for i, o in enumerate(objects_raw)
    )

    pose_raw = raw.get("initial_pose_deg")
    if pose_raw is None:
        pose = tuple(90.0 for _ in servos)
    elif isinstance(pose_raw, list):
        try:
            pose = tuple(float(v) for v in pose_raw)
        except (TypeError, ValueError):
            raise SimConfigError("initial_pose_deg: expected a list of numbers") from None
    else:
        raise SimConfigError("initial_pose_deg: expected a list of numbers")

    cfg = SimConfig(
        room_path=path_of("room", PACKAGE_DIR / "models" / "room.xml"),
        sketch_dir=path_of("firmware_sketch", PACKAGE_DIR.parent / "firmware" / "arm_firmware"),
        run_dir=path_of("run_dir", Path("/tmp/armsim")),
        initial_pose_deg=pose,
        servos=servos,
        arm=_section(ArmModelConfig, raw.get("arm"), "arm", base_dir),
        board=_section(BoardConfig, raw.get("board"), "board", base_dir),
        camera=_section(CameraConfig, raw.get("camera"), "camera", base_dir),
        detection=detection,
        target=_section(TargetConfig, raw.get("target"), "target", base_dir),
        objects=objects,
        config_path=config_path,
    )
    _validate(cfg)
    return cfg


def _validate(cfg: SimConfig) -> None:
    errors: list[str] = []
    joints = [s.joint for s in cfg.servos]
    pins = [s.pin for s in cfg.servos]
    if len(set(joints)) != len(joints):
        errors.append(f"servos: duplicate joint names {joints}")
    if len(set(pins)) != len(pins):
        errors.append(f"servos: two servos on the same pin {pins}")
    for servo in cfg.servos:
        if servo.stall_torque_nm <= 0 or servo.no_load_speed_dps <= 0:
            errors.append(f"servo '{servo.joint}': torque and speed must be positive")
        if servo.pulse_at_0_us == servo.pulse_at_180_us:
            errors.append(f"servo '{servo.joint}': pulse_at_0_us and pulse_at_180_us must differ")
        if servo.direction not in (1.0, -1.0):
            errors.append(f"servo '{servo.joint}': direction must be 1 or -1")
        if min(servo.armature, servo.damping, servo.frictionloss) < 0:
            errors.append(f"servo '{servo.joint}': armature/damping/frictionloss must be >= 0")
    if len(cfg.initial_pose_deg) != len(cfg.servos):
        errors.append(
            f"initial_pose_deg has {len(cfg.initial_pose_deg)} angles for {len(cfg.servos)} servos"
        )
    if not all(0.0 <= a <= 180.0 for a in cfg.initial_pose_deg):
        errors.append("initial_pose_deg: angles must be within 0..180")

    if not cfg.room_path.exists():
        errors.append(f"room model not found: {cfg.room_path}")
    if not cfg.arm.model.exists():
        errors.append(f"arm model not found: {cfg.arm.model}")
    elif cfg.arm.model.suffix.lower() not in (".xml", ".urdf"):
        errors.append(f"arm.model must be an MJCF .xml or a .urdf file: {cfg.arm.model}")
    if cfg.arm.mesh_dir is not None and not cfg.arm.mesh_dir.is_dir():
        errors.append(f"arm.mesh_dir is not a folder: {cfg.arm.mesh_dir}")

    cam = cfg.camera
    if cam.width <= 0 or cam.height <= 0 or cam.fps <= 0:
        errors.append("camera: width, height and fps must be positive")
    if not 0.0 < cam.segmentation_scale <= 1.0:
        errors.append("camera.segmentation_scale must be in (0, 1]")
    if not 1.0 <= cam.fovy_deg <= 170.0:
        errors.append("camera.fovy_deg must be between 1 and 170")
    if not 0.0 <= cfg.detection.miss_rate < 1.0:
        errors.append("detection.miss_rate must be in [0, 1)")
    if cfg.target.mode not in TARGET_MODES:
        errors.append(f"target.mode must be one of {TARGET_MODES}")

    names = [o.name for o in cfg.objects]
    if len(set(names)) != len(names):
        errors.append(f"objects: duplicate names {names}")
    for obj in cfg.objects:
        errors.extend(f"objects '{obj.name}': {e}" for e in _object_errors(obj))

    if not cfg.sketch_dir.is_dir():
        errors.append(f"firmware sketch folder not found: {cfg.sketch_dir}")
    if errors:
        raise SimConfigError("invalid simulator config:\n  - " + "\n  - ".join(errors))


def _object_errors(obj: ObjectConfig) -> list[str]:
    errors = []
    if obj.shape not in OBJECT_SHAPES:
        return [f"shape must be one of {sorted(OBJECT_SHAPES)}"]
    wanted = OBJECT_SHAPES[obj.shape]
    if obj.shape == "mesh":
        if obj.mesh is None:
            errors.append("shape 'mesh' needs a `mesh:` file")
        elif not obj.mesh.exists():
            errors.append(f"mesh file not found: {obj.mesh}")
        elif obj.mesh.suffix.lower() not in MESH_FORMATS:
            errors.append(f"MuJoCo can't load {obj.mesh.suffix} meshes; convert to STL or OBJ")
        if len(obj.scale) not in (1, 3) or min(obj.scale) <= 0:
            errors.append("scale must be one positive number or three")
    elif len(obj.size) != wanted:
        errors.append(
            f"a {obj.shape} needs size: {SIZE_MEANING[obj.shape]}, got {list(obj.size)}"
        )
    elif min(obj.size) <= 0:
        errors.append("size numbers must be positive")
    if obj.mass < 0:
        errors.append("mass must be >= 0 (0 = fixed in place)")
    if not all(0.0 <= c <= 1.0 for c in obj.rgba):
        errors.append("rgba values must be within 0..1")
    return errors
