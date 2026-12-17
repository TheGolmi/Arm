"""The whole system against the 3-D simulator: the strongest test short of hardware.

Everything here is real except the physical world:

    robot_arm (Supervisor, SerialTransport, VisionPipeline)    <- the code you'll deploy
        │  pty "serial port"            │  camera socket
    armsim (real firmware compiled for the PC, MuJoCo physics, rendered camera)

So these tests check what actually HAPPENS to the arm (where the joints
physically end up, whether it holds position during an e-stop) and not just
what the software believes happened.

They run in real time (the robot program uses the wall clock), so they take
a while. They need MuJoCo and a C++ compiler; the camera tests also need
OpenGL (a display, or MUJOCO_GL=egl) and are skipped without it.
"""

from __future__ import annotations

import dataclasses
import itertools
import shutil
import tempfile
import threading
import time
from collections.abc import Callable, Iterator
from pathlib import Path
from typing import Any

import pytest

pytest.importorskip("mujoco")
if not any(shutil.which(c) for c in ("g++", "clang++", "c++")):
    pytest.skip("needs a C++ compiler", allow_module_level=True)

from armsim.config import CONFIG_DIR, load_sim_config  # noqa: E402
from armsim.simulation import Simulation  # noqa: E402
from robot_arm.app import System, build_system, start_system, stop_system  # noqa: E402
from robot_arm.config import DEFAULT_CONFIG_PATH, load_config  # noqa: E402
from robot_arm.core.faults import FaultCode  # noqa: E402
from robot_arm.core.requests import MoveRequest, ResetRequest, SetModeRequest  # noqa: E402
from robot_arm.core.states import ArmState, ControlMode  # noqa: E402
from robot_arm.core.status import SystemStatus  # noqa: E402
from robot_arm.hardware.arduino_link import ArduinoLink  # noqa: E402
from robot_arm.hardware.protocol import Command  # noqa: E402
from robot_arm.hardware.transport import SerialTransport  # noqa: E402


def _gl_available() -> bool:
    try:
        import mujoco

        model = mujoco.MjModel.from_xml_string("<mujoco><worldbody/></mujoco>")
        mujoco.Renderer(model, 8, 8).close()
        return True
    except Exception:
        return False


needs_gl = pytest.mark.skipif(not _gl_available(), reason="needs OpenGL for camera rendering")


class World:
    """A running simulator, on a background thread."""

    def __init__(self, camera: bool, config: str = "sim_world.yaml") -> None:
        # A short private run_dir (Unix socket paths are limited to ~100 chars).
        self.run_dir = Path(tempfile.mkdtemp(prefix="armsim-"))
        cfg = dataclasses.replace(load_sim_config(CONFIG_DIR / config), run_dir=self.run_dir)
        self.events: list[str] = []
        self.sim = Simulation(cfg, viewer=False, camera=camera, on_event=self.events.append)
        self._thread = threading.Thread(target=self.sim.run, name="sim", daemon=True)
        self._thread.start()
        assert self.sim.ready.wait(15), "simulator did not start"

    def call(self, fn: Callable[[], Any]) -> Any:
        return self.sim.call(fn)

    def actual_angles(self) -> list[float]:
        return self.call(lambda: [j.actual_deg for j in self.sim.world.joint_states()])

    def close(self) -> None:
        self.sim.stop()
        self._thread.join(10)
        shutil.rmtree(self.run_dir, ignore_errors=True)


@pytest.fixture
def world() -> Iterator[World]:
    w = World(camera=False)
    yield w
    w.close()


@pytest.fixture
def world_with_camera() -> Iterator[World]:
    w = World(camera=True)
    yield w
    w.close()


@pytest.fixture
def urdf_world_with_camera() -> Iterator[World]:
    """The example URDF arm (models/example_arm), as your own arm would be set up."""
    w = World(camera=True, config="sim_world_urdf_example.yaml")
    yield w
    w.close()


#: Homing (and parking) at arm.yaml's careful 20 deg/s takes ~4 s each way.
#: Most tests aren't about that, so they use this; the startup test doesn't.
TEST_HOMING_SPEED_DPS = 120.0


def connect_robot(
    world: World, vision: bool, homing_speed_dps: float | None = TEST_HOMING_SPEED_DPS
) -> System:
    cfg = load_config(DEFAULT_CONFIG_PATH)
    if homing_speed_dps is not None:
        motion = dataclasses.replace(cfg.motion, homing_speed_dps=homing_speed_dps)
        cfg = dataclasses.replace(cfg, motion=motion)
    system = build_system(
        cfg, sim_arduino=False, sim_vision=False, no_vision=not vision, sim_world=world.run_dir
    )
    start_system(system)
    assert system.supervisor.wait_for_state(ArmState.READY, 20), "robot never became READY"
    return system


@pytest.fixture
def robot(world: World) -> Iterator[System]:
    system = connect_robot(world, vision=False)
    yield system
    stop_system(system)


def wait_until(predicate: Callable[[], bool], timeout: float) -> bool:
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if predicate():
            return True
        time.sleep(0.05)
    return predicate()


def status(system: System) -> SystemStatus:
    current = system.supervisor.status.get()
    assert current is not None  # published before start_system() returns
    return current


def fault_code(system: System) -> FaultCode | None:
    fault = status(system).fault
    return fault.code if fault is not None else None


# ----------------------------------------------------------------- normal operation


def test_startup_moves_slowly_from_park_to_home(world: World) -> None:
    # The simulated arm starts out resting in the park pose, where shutdown
    # leaves the real one. The firmware assumes exactly that (its rest pose),
    # so ATTACH holds the arm still, and homing is a planned move at
    # motion.homing_speed_dps instead of a full-speed lurch. (Before firmware
    # 2.0 the shoulder and elbow jumped 50 degrees at ~280 deg/s here.)
    samples: list[tuple[float, list[float]]] = []
    sampling = threading.Event()
    sampling.set()

    def sample() -> None:
        sim_world = world.sim.world
        while sampling.is_set():
            samples.append(world.call(
                lambda: (sim_world.time_s, [j.actual_deg for j in sim_world.joint_states()])
            ))
            time.sleep(0.005)

    sampler = threading.Thread(target=sample, daemon=True)
    sampler.start()
    system = connect_robot(world, vision=False, homing_speed_dps=None)
    try:
        at_ready = world.actual_angles()
        sampling.clear()
        sampler.join(2)

        for actual, home in zip(at_ready, system.config.home_pose, strict=True):
            assert actual == pytest.approx(home, abs=1.5)  # READY means really there
        peak = max(
            abs(b - a) / (t1 - t0)
            for (t0, before), (t1, after) in itertools.pairwise(samples)
            if t1 - t0 > 0.002
            for a, b in zip(before, after, strict=True)
        )
        assert peak < 2 * system.config.motion.homing_speed_dps, f"peak {peak:.0f} deg/s"
        assert any("auto-reset" in e for e in world.events)  # opening the port reset the Uno
    finally:
        sampling.clear()
        stop_system(system)


def test_move_puts_the_joints_where_commanded(world: World, robot: System) -> None:
    target = (120.0, 100.0, 80.0, 70.0)
    assert robot.supervisor.request(MoveRequest(target)).ok
    assert robot.supervisor.wait_for_state(ArmState.MOVING, 2)
    assert robot.supervisor.wait_for_state(ArmState.READY, 10)
    time.sleep(0.3)  # let the servos settle
    for actual, wanted in zip(world.actual_angles(), target, strict=True):
        assert actual == pytest.approx(wanted, abs=1.5)


def test_estop_freezes_the_arm_in_place(world: World, robot: System) -> None:
    robot.supervisor.request(MoveRequest((150.0, 90.0, 90.0, 90.0), speed_dps=30.0))
    time.sleep(0.6)
    robot.supervisor.emergency_stop("test")
    assert robot.supervisor.wait_for_state(ArmState.ESTOPPED, 2)
    time.sleep(0.3)
    first = world.actual_angles()
    time.sleep(1.0)
    second = world.actual_angles()
    assert 95.0 < first[0] < 145.0  # stopped part-way...
    assert second[0] == pytest.approx(first[0], abs=0.5)  # ...and stays there
    assert robot.supervisor.request(ResetRequest()).ok
    assert robot.supervisor.wait_for_state(ArmState.READY, 15)


# ---------------------------------------------------------------- injected faults


def test_hung_firmware_is_detected(world: World, robot: System) -> None:
    world.call(lambda: world.sim.freeze_firmware(2.0))
    assert wait_until(lambda: fault_code(robot) == FaultCode.COMM_TIMEOUT, 3)
    time.sleep(2.0)  # the sketch comes back to life
    assert robot.supervisor.request(ResetRequest()).ok
    assert robot.supervisor.wait_for_state(ArmState.READY, 15)


def test_arduino_reset_is_detected(world: World, robot: System) -> None:
    world.call(world.sim.press_reset)
    assert wait_until(lambda: status(robot).state is ArmState.FAULT, 3)
    assert fault_code(robot) in (FaultCode.ARDUINO_RESET, FaultCode.COMM_TIMEOUT)
    assert robot.supervisor.request(ResetRequest()).ok
    assert robot.supervisor.wait_for_state(ArmState.READY, 15)


def test_unplugged_cable_is_detected(world: World, robot: System) -> None:
    world.call(world.sim.unplug_usb)
    assert wait_until(lambda: fault_code(robot) == FaultCode.COMM_LOST, 3)
    world.call(world.sim.plug_usb)
    assert robot.supervisor.request(ResetRequest()).ok
    assert robot.supervisor.wait_for_state(ArmState.READY, 15)


def test_firmware_watchdog_holds_the_arm_if_the_pi_program_dies(world: World) -> None:
    # Talk to the firmware directly, then vanish without a word, like a crashed
    # (or `kill -9`ed) robot program.
    link = ArduinoLink(SerialTransport(str(world.run_dir / "ttyACM0"), 115200), 0.3)
    link.open()
    assert link.wait_for_boot(3.0) is not None
    link.handshake(1.0)
    link.command(Command.ATTACH)
    link.command(Command.MOVE, 110.0, 90.0, 90.0, 90.0, 400)
    time.sleep(0.5)
    link.close()  # no more heartbeats
    time.sleep(1.0)
    assert world.call(lambda: world.sim.board.firmware_state) == "FLT"
    angles = world.actual_angles()
    time.sleep(1.0)
    assert world.actual_angles()[0] == pytest.approx(angles[0], abs=0.5)  # holding, not limp
    assert all(p > 0 for p in world.call(
        lambda: [world.sim.board.pulse_us(s.pin) for s in world.sim.cfg.servos]))


# ----------------------------------------------------------- vision and autonomy


@needs_gl
def test_autonomy_turns_the_arm_toward_the_person(world_with_camera: World) -> None:
    world = world_with_camera
    print(world.call(lambda: world.sim.target(["at", "2.6", "1.0"])))  # standing to the left
    system = connect_robot(world, vision=True)
    try:
        assert system.supervisor.request(SetModeRequest(ControlMode.AUTONOMOUS)).ok

        def centered() -> bool:
            result = system.vision.results.get() if system.vision else None
            best = result.best("person") if result else None
            return best is not None and abs(best.bbox.center[0] - 0.5) < 0.08

        assert wait_until(centered, 15), "never centered on the person"
        assert world.actual_angles()[0] < 85.0  # turned LEFT (smaller base angle)
    finally:
        stop_system(system)


@needs_gl
def test_losing_the_camera_drops_back_to_manual(world_with_camera: World) -> None:
    world = world_with_camera
    system = connect_robot(world, vision=True)
    try:
        assert system.supervisor.request(SetModeRequest(ControlMode.AUTONOMOUS)).ok
        world.call(lambda: world.sim.set_camera(False))
        assert wait_until(
            lambda: status(system).mode is ControlMode.MANUAL, 5
        ), "autonomy kept running without camera frames"
        assert status(system).state is not ArmState.FAULT  # degrade, not fault
    finally:
        stop_system(system)


@needs_gl
def test_the_robot_program_detects_configured_objects(world_with_camera: World) -> None:
    # The cup from sim_world.yaml `objects:` stands on the table, front left.
    world = world_with_camera
    system = connect_robot(world, vision=True)
    try:
        assert system.supervisor.request(MoveRequest((49.0, 90.0, 90.0, 72.0))).ok
        assert system.supervisor.wait_for_state(ArmState.MOVING, 2)
        assert system.supervisor.wait_for_state(ArmState.READY, 10)

        def sees_cup() -> bool:
            result = system.vision.results.get() if system.vision else None
            return result is not None and result.best("cup") is not None

        assert wait_until(sees_cup, 5), "the camera never reported the cup"
    finally:
        stop_system(system)


@needs_gl
def test_urdf_arm_tracks_the_person(urdf_world_with_camera: World) -> None:
    # Same as test_autonomy_turns_the_arm_toward_the_person, with an arm whose
    # joint zeros and axes are CAD-style: proves the servo mapping end to end.
    world = urdf_world_with_camera
    world.call(lambda: world.sim.target(["at", "2.6", "1.0"]))
    system = connect_robot(world, vision=True)
    try:
        for actual, home in zip(world.actual_angles(), (90, 90, 90, 90), strict=True):
            assert actual == pytest.approx(home, abs=1.5)  # homed correctly
        assert system.supervisor.request(SetModeRequest(ControlMode.AUTONOMOUS)).ok

        def centered() -> bool:
            result = system.vision.results.get() if system.vision else None
            best = result.best("person") if result else None
            return best is not None and abs(best.bbox.center[0] - 0.5) < 0.08

        assert wait_until(centered, 15), "never centered on the person"
        assert world.actual_angles()[0] < 85.0  # turned LEFT (smaller base angle)
    finally:
        stop_system(system)
