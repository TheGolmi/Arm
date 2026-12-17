"""Command line: ``python -m armsim`` (or ``arm-sim``).

Start the simulator first, then the robot program against it::

    terminal 1:  python -m armsim
    terminal 2:  python -m robot_arm --sim-world

After changing the arm model or the servo mapping, check it first::

    python -m armsim --check
"""

from __future__ import annotations

import argparse
import dataclasses
import logging
import os
import sys
import threading
from pathlib import Path


def parse_args(argv: list[str] | None) -> argparse.Namespace:
    from armsim.config import DEFAULT_CONFIG_PATH

    parser = argparse.ArgumentParser(
        prog="armsim",
        description="3-D simulator for the robot arm: MuJoCo physics + the real Arduino firmware.",
    )
    parser.add_argument("--config", type=Path, default=DEFAULT_CONFIG_PATH,
                        help="simulator config (default: %(default)s)")
    parser.add_argument("--check", action="store_true",
                        help="check the arm model and servo mapping against the robot "
                             "program's arm.yaml, print a report, and exit")
    parser.add_argument("--headless", action="store_true",
                        help="no 3-D window (for SSH sessions and automated tests)")
    parser.add_argument("--no-camera", action="store_true",
                        help="don't render the wrist camera (saves CPU; manual control only)")
    parser.add_argument("--no-console", action="store_true",
                        help="no `sim>` prompt; stop with Ctrl-C")
    parser.add_argument("--run-dir", type=Path, default=None,
                        help="where to create the serial port link and camera socket "
                             "(default: run_dir in the config)")
    parser.add_argument("--log-level", default="WARNING", help="e.g. INFO or DEBUG")
    return parser.parse_args(argv)


def main(argv: list[str] | None = None) -> int:
    args = parse_args(argv)
    logging.basicConfig(level=args.log_level.upper(), format="%(levelname)s %(name)s: %(message)s")

    # Without a display, OpenGL must come from EGL (GPU) or OSMesa (software).
    # This has to be decided BEFORE mujoco is imported.
    if args.headless and not os.environ.get("DISPLAY") and "MUJOCO_GL" not in os.environ:
        os.environ["MUJOCO_GL"] = "egl"

    from armsim.config import SimConfigError, load_sim_config
    from armsim.console import SimConsole
    from armsim.firmware import FirmwareBuildError
    from armsim.simulation import Simulation, SimulationError

    if args.check:
        return run_check(args.config)

    try:
        cfg = load_sim_config(args.config)
        if args.run_dir is not None:
            cfg = dataclasses.replace(cfg, run_dir=args.run_dir)
        print("Compiling the Arduino firmware for the simulator (cached after the first run)...")
        sim = Simulation(cfg, viewer=not args.headless, camera=False if args.no_camera else None)
    except (SimConfigError, FirmwareBuildError, ValueError) as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 2

    scene = sim.world.scene
    print(f"\nArm model: {cfg.arm.model.name}, servos on joints "
          + ", ".join(s.joint for s in cfg.servos))
    for note in scene.notes:
        print(f"  note: {note}")
    if scene.objects:
        print(f"Objects: {', '.join(scene.objects)}")
    print(
        f"\nSimulated arm ready.\n"
        f"  serial port : {cfg.serial_link}\n"
        f"  camera      : {cfg.camera_socket if sim.frames is not None else 'disabled'}\n"
        f"Start the robot program in another terminal:\n"
        f"  python -m robot_arm --sim-world"
        + ("" if cfg.run_dir == Path("/tmp/armsim") else f" {cfg.run_dir}")
        + "\n"
    )

    if not args.no_console:
        console = SimConsole(sim)

        def run_console() -> None:
            sim.ready.wait()
            try:
                console.cmdloop()
            finally:
                sim.stop()

        threading.Thread(target=run_console, name="sim-console", daemon=True).start()

    try:
        sim.run()  # the main thread runs the simulation (OpenGL wants that)
    except SimulationError as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 2
    except KeyboardInterrupt:
        print("\nstopping the simulator")
    return 0


def run_check(config: Path) -> int:
    from armsim.check import run_check as check
    from armsim.config import SimConfigError, load_sim_config

    try:
        report = check(load_sim_config(config))
    except (SimConfigError, ValueError) as exc:  # SceneError is a ValueError
        print(f"error: {exc}", file=sys.stderr)
        return 2
    print(report.text())
    return 1 if report.problems else 0


if __name__ == "__main__":
    raise SystemExit(main())
