"""Load and validate ``config/arm.yaml`` into typed, immutable objects.

Design notes
------------
* **Dataclasses, not dicts.** After loading, the rest of the code writes
  ``cfg.safety.telemetry_timeout_s`` rather than ``cfg["safety"]["telemetry_timeout_s"]``.
  That gives you VS Code autocomplete, lets mypy catch typos, and documents
  every setting in one place (the class definitions below).
* **frozen=True.** Config is read-only after startup. If any thread could
  change a limit while another thread is using it, you'd have a race you
  would never find. Immutable objects are automatically thread-safe.
* **Fail fast.** ``load_config`` collects *every* problem it can find and
  raises one ``ConfigError`` listing them all, before any hardware is
  touched. It's far better to refuse to start than to discover a bad joint
  limit when the arm hits its own base.
* **Unknown keys are errors.** YAML happily accepts ``max_sped_dps: 30``;
  without this check the typo would be silently ignored and the default
  used instead.
"""

from __future__ import annotations

import math
from collections.abc import Mapping
from dataclasses import dataclass, field, fields
from pathlib import Path
from typing import Any, TypeVar

import yaml

#: Default config location: <repo>/config/arm.yaml
DEFAULT_CONFIG_PATH = Path(__file__).resolve().parent.parent / "config" / "arm.yaml"


class ConfigError(ValueError):
    """Raised when the configuration file is missing, malformed or invalid."""


# ---------------------------------------------------------------------------
# Section dataclasses. Defaults here are used when a key is omitted.
# ---------------------------------------------------------------------------


@dataclass(frozen=True)
class SerialConfig:
    port: str = "/dev/ttyACM0"
    baud: int = 115200
    boot_wait_s: float = 3.0
    command_timeout_s: float = 0.3
    handshake_timeout_s: float = 2.0


@dataclass(frozen=True)
class SafetyConfig:
    telemetry_timeout_s: float = 0.5
    heartbeat_interval_s: float = 0.1
    motion_timeout_margin_s: float = 1.5
    vision_timeout_s: float = 1.0


@dataclass(frozen=True)
class FirmwareConfig:
    expected_major_version: int = 1


@dataclass(frozen=True)
class JointConfig:
    """Limits and speed cap for one joint. Angles are servo degrees."""

    name: str
    min_deg: float
    max_deg: float
    home_deg: float
    max_speed_dps: float

    def contains(self, angle_deg: float) -> bool:
        """True if ``angle_deg`` is within this joint's soft limits."""
        return self.min_deg <= angle_deg <= self.max_deg

    def clamp(self, angle_deg: float) -> float:
        """Nearest angle that is within limits."""
        return min(max(angle_deg, self.min_deg), self.max_deg)


@dataclass(frozen=True)
class MotionConfig:
    default_speed_dps: float = 45.0
    homing_speed_dps: float = 20.0
    min_duration_s: float = 0.05


@dataclass(frozen=True)
class SupervisorConfig:
    rate_hz: float = 50.0


@dataclass(frozen=True)
class ShutdownConfig:
    park_pose: str | None = "park"
    detach_after_park: bool = True
    park_timeout_s: float = 15.0


@dataclass(frozen=True)
class CameraConfig:
    main_size: tuple[int, int] = (1280, 720)
    framerate: int = 30
    hflip: bool = False
    vflip: bool = False
    autofocus: bool = True


@dataclass(frozen=True)
class VisionConfig:
    model_path: str = "/usr/share/hailo-models/yolov8s_h8l.hef"
    labels_path: str = "coco_labels.txt"
    score_threshold: float = 0.5


@dataclass(frozen=True)
class AutonomyConfig:
    rate_hz: float = 15.0
    default_behavior: str | None = None
    # Mapping of behavior name -> keyword arguments for its constructor.
    # (A plain dict inside a frozen dataclass can technically still be
    # mutated; by convention nothing does.)
    behaviors: Mapping[str, Mapping[str, Any]] = field(default_factory=dict)


@dataclass(frozen=True)
class StreamConfig:
    enabled: bool = False
    host: str = "0.0.0.0"
    port: int = 8000
    jpeg_quality: int = 70


@dataclass(frozen=True)
class LoggingConfig:
    directory: str = "../logs"
    file_level: str = "DEBUG"
    console_level: str = "WARNING"


@dataclass(frozen=True)
class ArmConfig:
    """The complete, validated configuration."""

    joints: tuple[JointConfig, ...]
    poses: Mapping[str, tuple[float, ...]]
    serial: SerialConfig = field(default_factory=SerialConfig)
    safety: SafetyConfig = field(default_factory=SafetyConfig)
    firmware: FirmwareConfig = field(default_factory=FirmwareConfig)
    motion: MotionConfig = field(default_factory=MotionConfig)
    supervisor: SupervisorConfig = field(default_factory=SupervisorConfig)
    shutdown: ShutdownConfig = field(default_factory=ShutdownConfig)
    camera: CameraConfig = field(default_factory=CameraConfig)
    vision: VisionConfig = field(default_factory=VisionConfig)
    autonomy: AutonomyConfig = field(default_factory=AutonomyConfig)
    stream: StreamConfig = field(default_factory=StreamConfig)
    logging: LoggingConfig = field(default_factory=LoggingConfig)

    @property
    def num_joints(self) -> int:
        return len(self.joints)

    @property
    def joint_names(self) -> tuple[str, ...]:
        return tuple(j.name for j in self.joints)

    @property
    def home_pose(self) -> tuple[float, ...]:
        return tuple(j.home_deg for j in self.joints)

    def joint_index(self, name_or_index: str | int) -> int:
        """Resolve ``"elbow"`` or ``2`` (or ``"2"``) to a joint index.

        Raises:
            KeyError: if there is no such joint.
        """
        if isinstance(name_or_index, int) or str(name_or_index).isdigit():
            index = int(name_or_index)
            if 0 <= index < self.num_joints:
                return index
            raise KeyError(f"joint index {index} out of range 0..{self.num_joints - 1}")
        try:
            return self.joint_names.index(str(name_or_index))
        except ValueError:
            raise KeyError(
                f"unknown joint {name_or_index!r}; known joints: {', '.join(self.joint_names)}"
            ) from None


# ---------------------------------------------------------------------------
# Loading
# ---------------------------------------------------------------------------

_S = TypeVar("_S")

# Field annotations are strings because of `from __future__ import annotations`.
# YAML may give us `90` where we want `90.0`, or a quoted "90"; coerce numbers.
_NUMERIC_COERCIONS: dict[str, type] = {"float": float, "int": int}


def _build_section(cls: type[_S], raw: Any, section: str, errors: list[str]) -> _S | None:
    """Construct dataclass ``cls`` from a YAML mapping.

    Unknown keys and badly-typed numbers are appended to ``errors``.
    Returns ``None`` if the object couldn't be built at all.
    """
    if raw is None:
        raw = {}
    if not isinstance(raw, Mapping):
        errors.append(f"'{section}' must be a mapping of key: value pairs")
        return None

    known = {f.name: f for f in fields(cls)}  # type: ignore[arg-type]
    unknown = sorted(set(raw) - set(known))
    if unknown:
        errors.append(f"unknown key(s) in '{section}': {', '.join(unknown)}")

    kwargs: dict[str, Any] = {}
    for name, f in known.items():
        if name not in raw:
            continue  # use the dataclass default
        value = raw[name]
        convert = _NUMERIC_COERCIONS.get(f.type) if isinstance(f.type, str) else None
        if convert is not None:
            try:
                value = convert(value)
            except (TypeError, ValueError):
                errors.append(f"'{section}.{name}' must be a number (got {value!r})")
                continue
        kwargs[name] = value

    try:
        return cls(**kwargs)
    except TypeError as exc:  # e.g. a required field is missing
        errors.append(f"'{section}': {exc}")
        return None


def _section(cls: type[_S], raw: Any, section: str, errors: list[str]) -> _S:
    """``_build_section`` for sections whose fields all have defaults."""
    built = _build_section(cls, raw, section, errors)
    return built if built is not None else cls()


def load_config(path: str | Path = DEFAULT_CONFIG_PATH) -> ArmConfig:
    """Read, parse and validate the YAML configuration file.

    Raises:
        ConfigError: listing every problem found.
    """
    path = Path(path).resolve()
    try:
        raw = yaml.safe_load(path.read_text())  # safe_load never executes code from YAML
    except FileNotFoundError:
        raise ConfigError(f"config file not found: {path}") from None
    except yaml.YAMLError as exc:
        raise ConfigError(f"could not parse {path}: {exc}") from None
    if not isinstance(raw, Mapping):
        raise ConfigError(f"{path} must contain a YAML mapping at the top level")
    return config_from_dict(raw, base_dir=path.parent)


def config_from_dict(raw: Mapping[str, Any], base_dir: Path | None = None) -> ArmConfig:
    """Build an ``ArmConfig`` from an already-parsed mapping.

    Split out from ``load_config`` so tests can build configs in code
    without writing temp files.

    Args:
        raw: the parsed YAML document.
        base_dir: folder that relative paths are resolved against.
    """
    errors: list[str] = []
    base_dir = base_dir or DEFAULT_CONFIG_PATH.parent

    top_level_known = {f.name for f in fields(ArmConfig)}
    unknown = sorted(set(raw) - top_level_known)
    if unknown:
        errors.append(f"unknown top-level section(s): {', '.join(unknown)}")

    # --- joints ---
    joints: list[JointConfig] = []
    raw_joints = raw.get("joints") or []
    if not isinstance(raw_joints, list) or not raw_joints:
        errors.append("'joints' must be a non-empty list")
        raw_joints = []
    for i, rj in enumerate(raw_joints):
        joint = _build_section(JointConfig, rj, f"joints[{i}]", errors)
        if joint is not None:
            joints.append(joint)

    # --- simple sections ---
    camera_raw = dict(raw.get("camera") or {})
    if "main_size" in camera_raw:
        camera_raw["main_size"] = tuple(camera_raw["main_size"])

    vision_raw = dict(raw.get("vision") or {})
    if "labels_path" in vision_raw:
        vision_raw["labels_path"] = str((base_dir / vision_raw["labels_path"]).resolve())
    else:
        vision_raw["labels_path"] = str((base_dir / VisionConfig.labels_path).resolve())

    logging_raw = dict(raw.get("logging") or {})
    logging_raw["directory"] = str(
        (base_dir / logging_raw.get("directory", LoggingConfig.directory)).resolve()
    )

    autonomy_raw = dict(raw.get("autonomy") or {})
    autonomy_raw["behaviors"] = dict(autonomy_raw.get("behaviors") or {})

    # --- poses: name -> tuple of angles; "home" comes from the joints ---
    poses: dict[str, tuple[float, ...]] = {}
    for name, angles in (raw.get("poses") or {}).items():
        try:
            poses[str(name)] = tuple(float(a) for a in angles)
        except (TypeError, ValueError):
            errors.append(f"pose '{name}' must be a list of numbers (got {angles!r})")
    if joints:
        poses["home"] = tuple(j.home_deg for j in joints)

    cfg = ArmConfig(
        joints=tuple(joints),
        poses=poses,
        serial=_section(SerialConfig, raw.get("serial"), "serial", errors),
        safety=_section(SafetyConfig, raw.get("safety"), "safety", errors),
        firmware=_section(FirmwareConfig, raw.get("firmware"), "firmware", errors),
        motion=_section(MotionConfig, raw.get("motion"), "motion", errors),
        supervisor=_section(SupervisorConfig, raw.get("supervisor"), "supervisor", errors),
        shutdown=_section(ShutdownConfig, raw.get("shutdown"), "shutdown", errors),
        camera=_section(CameraConfig, camera_raw, "camera", errors),
        vision=_section(VisionConfig, vision_raw, "vision", errors),
        autonomy=_section(AutonomyConfig, autonomy_raw, "autonomy", errors),
        stream=_section(StreamConfig, raw.get("stream"), "stream", errors),
        logging=_section(LoggingConfig, logging_raw, "logging", errors),
    )

    errors.extend(_validate(cfg))
    if errors:
        raise ConfigError("invalid configuration:\n  - " + "\n  - ".join(errors))
    return cfg


def _validate(cfg: ArmConfig) -> list[str]:
    """Cross-field sanity checks. Returns a list of human-readable problems."""
    errors: list[str] = []

    def positive(value: float, name: str) -> None:
        if not (isinstance(value, int | float) and math.isfinite(value) and value > 0):
            errors.append(f"{name} must be a positive number (got {value!r})")

    names = [j.name for j in cfg.joints]
    if len(set(names)) != len(names):
        errors.append(f"joint names must be unique (got {names})")

    for j in cfg.joints:
        where = f"joint '{j.name}'"
        if not j.min_deg < j.max_deg:
            errors.append(f"{where}: min_deg ({j.min_deg}) must be < max_deg ({j.max_deg})")
        if not j.contains(j.home_deg):
            errors.append(f"{where}: home_deg {j.home_deg} is outside [{j.min_deg}, {j.max_deg}]")
        if j.min_deg < 0.0 or j.max_deg > 180.0:
            errors.append(f"{where}: limits must be within the servo range 0..180 degrees")
        positive(j.max_speed_dps, f"{where} max_speed_dps")

    for pose_name, angles in cfg.poses.items():
        if len(angles) != len(cfg.joints):
            errors.append(
                f"pose '{pose_name}' has {len(angles)} angles "
                f"but there are {len(cfg.joints)} joints"
            )
            continue
        for j, angle in zip(cfg.joints, angles, strict=True):
            if not j.contains(angle):
                errors.append(f"pose '{pose_name}': {j.name}={angle} is outside joint limits")

    if cfg.shutdown.park_pose is not None and cfg.shutdown.park_pose not in cfg.poses:
        errors.append(f"shutdown.park_pose '{cfg.shutdown.park_pose}' is not a defined pose")

    positive(cfg.motion.default_speed_dps, "motion.default_speed_dps")
    positive(cfg.motion.homing_speed_dps, "motion.homing_speed_dps")
    positive(cfg.motion.min_duration_s, "motion.min_duration_s")
    positive(cfg.supervisor.rate_hz, "supervisor.rate_hz")
    positive(cfg.autonomy.rate_hz, "autonomy.rate_hz")
    positive(cfg.serial.command_timeout_s, "serial.command_timeout_s")
    positive(cfg.safety.telemetry_timeout_s, "safety.telemetry_timeout_s")
    positive(cfg.safety.heartbeat_interval_s, "safety.heartbeat_interval_s")

    # The heartbeat must be comfortably faster than the firmware watchdog
    # (0.5 s) and our own telemetry timeout, or we'd fault on normal jitter.
    if cfg.safety.heartbeat_interval_s * 3 > cfg.safety.telemetry_timeout_s:
        errors.append("safety.heartbeat_interval_s should be <= 1/3 of telemetry_timeout_s")

    if not 0.0 < cfg.vision.score_threshold < 1.0:
        errors.append("vision.score_threshold must be between 0 and 1")

    if len(cfg.camera.main_size) != 2:
        errors.append("camera.main_size must be [width, height]")

    return errors
