"""Loads and validates config/sim_world.yaml.

Same philosophy as the robot program's config loader: read once, check
everything, refuse to start with a clear message if something is wrong, and
treat unknown keys as errors so typos can't hide.

The simulator deliberately doesn't import anything from ``robot_arm``: it
plays the part of the physical world, and the code under test shouldn't be
part of its own test rig.
"""

from __future__ import annotations

from dataclasses import MISSING, dataclass, field, fields
from pathlib import Path
from typing import Any

import yaml

from armsim.servo import ServoSpec

PACKAGE_DIR = Path(__file__).resolve().parent
DEFAULT_CONFIG_PATH = PACKAGE_DIR.parent / "config" / "sim_world.yaml"
TARGET_MODES = ("patrol", "wander", "stop", "hidden")


class SimConfigError(ValueError):
    pass


@dataclass(frozen=True)
class BoardConfig:
    baud: int = 115200
    bootloader_s: float = 1.0
    reset_on_connect: bool = True


@dataclass(frozen=True)
class ServoConfig:
    joint: str
    pin: int
    stall_torque_nm: float = 1.0
    no_load_speed_dps: float = 400.0
    pulse_at_0_us: float = 500.0
    pulse_at_180_us: float = 2500.0
    deadband_us: float = 4.0
    proportional_band_deg: float = 3.0
    derivative_s: float = 0.02
    horn_offset_deg: float = 0.0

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
class SimConfig:
    model_path: Path
    sketch_dir: Path
    run_dir: Path
    initial_pose_deg: tuple[float, ...]
    servos: tuple[ServoConfig, ...]
    board: BoardConfig = BoardConfig()
    camera: CameraConfig = CameraConfig()
    detection: DetectionConfig = DetectionConfig()
    target: TargetConfig = TargetConfig()

    @property
    def serial_link(self) -> Path:
        return self.run_dir / "ttyACM0"

    @property
    def camera_socket(self) -> Path:
        return self.run_dir / "camera.sock"


def _section(cls: Any, raw: Any, where: str) -> Any:
    """Build a dataclass from a mapping, coercing numbers and rejecting typos."""
    if raw is None:
        raw = {}
    if not isinstance(raw, dict):
        raise SimConfigError(f"{where}: expected a mapping, got {type(raw).__name__}")
    known = {f.name: f for f in fields(cls)}
    unknown = sorted(set(raw) - set(known))
    if unknown:
        raise SimConfigError(f"{where}: unknown key(s) {unknown}; valid: {sorted(known)}")
    kwargs: dict[str, Any] = {}
    for name, f in known.items():
        if name not in raw:
            if f.default is MISSING and f.default_factory is MISSING:
                raise SimConfigError(f"{where}: missing required key '{name}'")
            continue
        value = raw[name]
        kind = f.type if isinstance(f.type, str) else getattr(f.type, "__name__", "")
        try:
            if kind == "float":
                value = float(value)
            elif kind == "int":
                if isinstance(value, bool) or int(value) != value:
                    raise ValueError
                value = int(value)
            elif kind == "bool":
                if not isinstance(value, bool):
                    raise ValueError
            elif kind == "str":
                value = str(value)
        except (TypeError, ValueError):
            raise SimConfigError(f"{where}.{name}: expected {kind}, got {value!r}") from None
        kwargs[name] = value
    return cls(**kwargs)


def load_sim_config(path: Path | str = DEFAULT_CONFIG_PATH) -> SimConfig:
    path = Path(path)
    try:
        raw = yaml.safe_load(path.read_text()) or {}
    except OSError as exc:
        raise SimConfigError(f"cannot read {path}: {exc}") from exc
    except yaml.YAMLError as exc:
        raise SimConfigError(f"{path} is not valid YAML: {exc}") from exc
    return sim_config_from_dict(raw, path.resolve().parent)


def sim_config_from_dict(raw: dict[str, Any], base_dir: Path) -> SimConfig:
    allowed = {"model", "firmware_sketch", "run_dir", "initial_pose_deg", "board", "servos",
               "camera", "detection", "target"}
    unknown = sorted(set(raw) - allowed)
    if unknown:
        raise SimConfigError(f"unknown top-level key(s) {unknown}; valid: {sorted(allowed)}")

    def path_of(key: str, default: Path) -> Path:
        value = raw.get(key)
        if value is None:
            return default
        candidate = Path(str(value)).expanduser()
        return candidate if candidate.is_absolute() else (base_dir / candidate).resolve()

    servos_raw = raw.get("servos")
    if not isinstance(servos_raw, list) or not servos_raw:
        raise SimConfigError("servos: expected a non-empty list")
    servos = tuple(_section(ServoConfig, s, f"servos[{i}]") for i, s in enumerate(servos_raw))

    detection = _section(DetectionConfig, raw.get("detection"), "detection")
    if not isinstance(detection.objects, dict) or not all(
        isinstance(k, str) and isinstance(v, str) for k, v in detection.objects.items()
    ):
        raise SimConfigError("detection.objects: expected a mapping of body name -> label")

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
        model_path=path_of("model", PACKAGE_DIR / "models" / "arm_scene.xml"),
        sketch_dir=path_of("firmware_sketch", PACKAGE_DIR.parent / "firmware" / "arm_firmware"),
        run_dir=path_of("run_dir", Path("/tmp/armsim")),
        initial_pose_deg=pose,
        servos=servos,
        board=_section(BoardConfig, raw.get("board"), "board"),
        camera=_section(CameraConfig, raw.get("camera"), "camera"),
        detection=detection,
        target=_section(TargetConfig, raw.get("target"), "target"),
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
    if len(cfg.initial_pose_deg) != len(cfg.servos):
        errors.append(
            f"initial_pose_deg has {len(cfg.initial_pose_deg)} angles for {len(cfg.servos)} servos"
        )
    if not all(0.0 <= a <= 180.0 for a in cfg.initial_pose_deg):
        errors.append("initial_pose_deg: angles must be within 0..180")
    if cfg.camera.width <= 0 or cfg.camera.height <= 0 or cfg.camera.fps <= 0:
        errors.append("camera: width, height and fps must be positive")
    if not 0.0 < cfg.camera.segmentation_scale <= 1.0:
        errors.append("camera.segmentation_scale must be in (0, 1]")
    if not 0.0 <= cfg.detection.miss_rate < 1.0:
        errors.append("detection.miss_rate must be in [0, 1)")
    if cfg.target.mode not in TARGET_MODES:
        errors.append(f"target.mode must be one of {TARGET_MODES}")
    if not cfg.model_path.exists():
        errors.append(f"model file not found: {cfg.model_path}")
    if not cfg.sketch_dir.is_dir():
        errors.append(f"firmware sketch folder not found: {cfg.sketch_dir}")
    if errors:
        raise SimConfigError("invalid simulator config:\n  - " + "\n  - ".join(errors))
