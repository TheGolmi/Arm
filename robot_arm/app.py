"""Application entry point and "composition root".

The composition root is the one place that knows about *every* concrete
class and wires them together::

    config ─► transport (serial, simulated, or the 3-D simulator's port)
                 └─► ArduinoLink
    config ─► vision (Hailo pipeline, simulated, 3-D simulator, or none)
    link + vision + config ─► Supervisor
    Supervisor ─► ArmShell

Every other module receives its collaborators as constructor arguments
("dependency injection") instead of creating them itself. For example the
Supervisor is *given* an ArduinoLink; it doesn't know or care whether a
real cable or the simulator is on the other end. That's why switching to
simulation is a single ``if`` in this file, and why tests can build the
same objects with test doubles.

Startup and shutdown order are deliberate mirror images: things that other
things depend on start first and stop last.
"""

from __future__ import annotations

import argparse
import logging
import signal
import sys
from dataclasses import dataclass
from pathlib import Path
from types import FrameType

from robot_arm import __version__
from robot_arm.config import DEFAULT_CONFIG_PATH, ArmConfig, ConfigError, load_config
from robot_arm.core.supervisor import Supervisor
from robot_arm.hardware.arduino_link import ArduinoLink
from robot_arm.hardware.sim_arduino import SimulatedArduino
from robot_arm.hardware.transport import SerialTransport, Transport
from robot_arm.interface.shell import ArmShell
from robot_arm.interface.video_stream import VideoStreamServer
from robot_arm.logging_setup import setup_logging
from robot_arm.vision.camera import PiCamera
from robot_arm.vision.detector import load_labels
from robot_arm.vision.pipeline import Camera, VisionPipeline, VisionSource, hailo_vision
from robot_arm.vision.sim_camera import SimCameraClient, SimDetector
from robot_arm.vision.sim_vision import SimulatedVision

log = logging.getLogger("robot_arm.app")

#: Where the 3-D simulator (python -m armsim) puts its serial port and camera
#: socket; must match run_dir in config/sim_world.yaml.
DEFAULT_SIM_WORLD_DIR = Path("/tmp/armsim")


@dataclass
class System:
    """Every long-lived object, so they can be started and stopped together."""

    config: ArmConfig
    link: ArduinoLink
    supervisor: Supervisor
    vision: VisionSource | None
    stream: VideoStreamServer | None = None


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        prog="robot_arm",
        description="Control software for the 4-DOF robot arm.",
    )
    parser.add_argument("--config", type=Path, default=DEFAULT_CONFIG_PATH,
                        help="path to arm.yaml (default: %(default)s)")
    parser.add_argument("--sim", action="store_true",
                        help="simulate the Arduino AND vision: no hardware needed")
    parser.add_argument("--sim-arduino", action="store_true",
                        help="simulate only the Arduino (use the real camera/Hailo)")
    parser.add_argument("--sim-vision", action="store_true",
                        help="simulate only vision (use the real Arduino)")
    parser.add_argument("--no-vision", action="store_true",
                        help="run without vision at all (manual control only)")
    parser.add_argument("--sim-world", nargs="?", type=Path, const=DEFAULT_SIM_WORLD_DIR,
                        default=None, metavar="DIR",
                        help="connect to the 3-D simulator (start `python -m armsim` first) "
                             "instead of hardware; DIR is its run_dir (default: %(const)s)")
    parser.add_argument("--log-level", default=None,
                        help="console log level, e.g. INFO or DEBUG (default: from config)")
    parser.add_argument("--version", action="version", version=f"%(prog)s {__version__}")
    args = parser.parse_args(argv)
    if args.sim_world is not None and (args.sim or args.sim_arduino or args.sim_vision):
        parser.error("--sim-world replaces the hardware itself; don't combine it with --sim*")
    return args


def build_system(
    cfg: ArmConfig,
    *,
    sim_arduino: bool,
    sim_vision: bool,
    no_vision: bool,
    sim_world: Path | None = None,
) -> System:
    """Create (but don't start) every component."""
    transport: Transport
    if sim_arduino:
        transport = SimulatedArduino.from_config(cfg)
    elif sim_world is not None:
        # The REAL serial code, pointed at the simulator's virtual port.
        transport = SerialTransport(str(sim_world / "ttyACM0"), cfg.serial.baud)
    else:
        transport = SerialTransport(cfg.serial.port, cfg.serial.baud)
    link = ArduinoLink(transport, command_timeout_s=cfg.serial.command_timeout_s)

    vision: VisionSource | None = None
    if not no_vision:
        if sim_vision:
            vision = _make_sim_vision(cfg, link)
        elif sim_world is not None:
            vision = _sim_world_vision(cfg, sim_world)
        else:
            vision = hailo_vision(cfg.camera, cfg.vision)

    supervisor = Supervisor(cfg, link, vision)
    return System(config=cfg, link=link, supervisor=supervisor, vision=vision)


def _make_sim_vision(cfg: ArmConfig, link: ArduinoLink) -> SimulatedVision:
    """Aim the simulated camera with the same joints the tracking behavior uses."""
    params = cfg.autonomy.behaviors.get("center_on_target", {})

    def joint(name: str, fallback: int) -> int:
        try:
            return cfg.joint_index(name)
        except KeyError:
            return fallback

    def current_angles() -> tuple[float, ...] | None:
        telemetry = link.telemetry.get()
        return telemetry.angles if telemetry is not None else None

    return SimulatedVision(
        joint_angles=current_angles,
        pan_joint=joint(params.get("pan_joint", "base"), 0),
        tilt_joint=joint(params.get("tilt_joint", "wrist"), cfg.num_joints - 1),
        home_pose=cfg.home_pose,
        label=params.get("target_label", "person"),
    )


def _sim_world_vision(cfg: ArmConfig, sim_world: Path) -> VisionPipeline:
    """The real VisionPipeline, fed by the 3-D simulator's camera."""
    camera = SimCameraClient(sim_world / "camera.sock", cfg.camera.hflip, cfg.camera.vflip)

    def make_detector() -> SimDetector:
        labels = load_labels(cfg.vision.labels_path)
        return SimDetector(camera, labels, cfg.vision.score_threshold)

    def make_camera(lores_size: tuple[int, int]) -> Camera:
        return camera  # the simulator renders at its own size

    return VisionPipeline(make_detector, make_camera)


def start_system(system: System) -> None:
    """Start components in dependency order."""
    # Vision first: the camera and model take a moment to warm up. If it
    # fails, carry on: manual control doesn't need vision, and the
    # supervisor refuses vision-based behaviors while it isn't running.
    if system.vision is not None:
        try:
            system.vision.start()
        except Exception as exc:
            log.error("vision failed to start (%s); continuing with manual control only", exc)

    cfg = system.config
    if (
        cfg.stream.enabled
        and isinstance(system.vision, VisionPipeline)
        and system.vision.running
        and isinstance(system.vision.camera, PiCamera)  # the stream needs picamera2
    ):
        try:
            system.stream = VideoStreamServer(
                cfg.stream, system.vision.camera, system.vision.results
            )
            system.stream.start()
        except Exception as exc:
            log.error("video stream failed to start: %s", exc)
            system.stream = None

    system.supervisor.start()


def stop_system(system: System) -> None:
    """Stop components in reverse order. Each step is protected so one
    failure can't prevent the others from cleaning up."""
    try:
        system.supervisor.shutdown()  # parks the arm, then closes the serial link
    except Exception:
        log.exception("error during supervisor shutdown")
    if system.stream is not None:
        try:
            system.stream.stop()
        except Exception:
            log.exception("error stopping video stream")
    if system.vision is not None:
        try:
            system.vision.stop()
        except Exception:
            log.exception("error stopping vision")
    log.info("shutdown complete")


def _install_signal_handlers() -> None:
    """Turn SIGTERM (``kill``, systemd) and SIGHUP (SSH connection dropped)
    into a normal exit, so the ``finally`` in ``main`` parks the arm and
    releases the hardware instead of the process dying mid-motion."""

    def handler(signum: int, frame: FrameType | None) -> None:
        log.warning("received signal %d; shutting down", signum)
        raise SystemExit(128 + signum)

    signal.signal(signal.SIGTERM, handler)
    if hasattr(signal, "SIGHUP"):  # not on Windows
        signal.signal(signal.SIGHUP, handler)


def main(argv: list[str] | None = None) -> int:
    args = parse_args(argv)
    try:
        cfg = load_config(args.config)
    except ConfigError as exc:
        print(exc, file=sys.stderr)
        return 2

    sim_world: Path | None = args.sim_world
    if sim_world is not None and not (sim_world / "ttyACM0").exists():
        print(
            f"No simulator found at {sim_world}. Start it first, in another terminal:\n"
            "    python -m armsim",
            file=sys.stderr,
        )
        return 2

    log_file = setup_logging(cfg.logging, args.log_level)
    sim_arduino = args.sim or args.sim_arduino
    sim_vision = args.sim or args.sim_vision
    log.info(
        "robot_arm %s starting (config=%s, sim_arduino=%s, sim_vision=%s, vision=%s, "
        "sim_world=%s)",
        __version__, args.config, sim_arduino, sim_vision, not args.no_vision, sim_world,
    )
    print(f"Logging to {log_file}")
    if sim_arduino:
        print("SIMULATED ARDUINO: no servos will move.")
    if sim_world is not None:
        print(f"3-D SIMULATOR: using the virtual arm in {sim_world}, not real hardware.")

    system = build_system(
        cfg,
        sim_arduino=sim_arduino,
        sim_vision=sim_vision,
        no_vision=args.no_vision,
        sim_world=sim_world,
    )
    _install_signal_handlers()
    try:
        start_system(system)
        ArmShell(system.supervisor).run()
    except KeyboardInterrupt:
        pass  # Ctrl-C before the shell was up
    finally:
        stop_system(system)
    return 0
