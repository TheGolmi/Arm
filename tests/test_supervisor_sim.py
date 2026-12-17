"""Integration tests: the real Supervisor + ArduinoLink + protocol, driving a
simulated Arduino. These check the state machine's behavior end to end,
including the failure paths (lost comms, resets, e-stop) that are hard to
provoke safely on real hardware.
"""

from __future__ import annotations

import threading
import time
from collections.abc import Callable

import pytest

from robot_arm.autonomy import Behavior, BehaviorContext, register_behavior
from robot_arm.core import (
    ArmState,
    ControlMode,
    FaultCode,
    GotoPoseRequest,
    JogRequest,
    MoveRequest,
    ResetRequest,
    SelectBehaviorRequest,
    SetModeRequest,
    StopRequest,
)
from robot_arm.hardware import FirmwareState
from robot_arm.motion import MotionCommand
from tests.conftest import RigFactory, SimRig, make_config


def wait_until(predicate: Callable[[], bool], timeout: float = 5.0) -> bool:
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if predicate():
            return True
        time.sleep(0.02)
    return False


# --- startup ------------------------------------------------------------------------


def test_startup_handshakes_attaches_and_homes(rig: SimRig) -> None:
    status = rig.status
    assert status.state is ArmState.READY
    assert status.mode is ControlMode.MANUAL
    assert status.firmware_version == "2.0.0"
    assert status.fault is None
    assert rig.sim.state is FirmwareState.READY
    assert rig.sim.joint_angles == pytest.approx(rig.cfg.home_pose)


def test_wrong_firmware_major_version_is_refused(rig_factory: RigFactory) -> None:
    rig = rig_factory(firmware_version="1.0.0")  # an Arduino that was never re-flashed
    assert rig.wait_state(ArmState.FAULT)
    assert rig.status.fault is not None
    assert rig.status.fault.code is FaultCode.CONFIG_MISMATCH
    assert rig.sim.state is FirmwareState.DETACHED  # servos never powered


def test_config_wider_than_firmware_limits_is_refused(rig_factory: RigFactory) -> None:
    park = (90.0, 140.0, 40.0, 90.0)
    narrow = [(40.0, 140.0, rest) for rest in park]  # tighter limits than arm.yaml
    rig = rig_factory(firmware_limits=narrow)
    assert rig.wait_state(ArmState.FAULT)
    assert rig.status.fault is not None
    assert rig.status.fault.code is FaultCode.CONFIG_MISMATCH
    assert "exceeds firmware hard limits" in rig.status.fault.message


def test_firmware_rest_pose_must_match_the_park_pose(rig_factory: RigFactory) -> None:
    # Firmware built assuming the arm powers up at home, while shutdown leaves
    # it parked: ATTACH would make the shoulder and elbow lurch 50 degrees.
    cfg = make_config()
    at_home = [(j.min_deg, j.max_deg, j.home_deg) for j in cfg.joints]
    rig = rig_factory(cfg, firmware_limits=at_home)
    assert rig.wait_state(ArmState.FAULT)
    assert rig.status.fault is not None
    assert rig.status.fault.code is FaultCode.CONFIG_MISMATCH
    assert "rest angle" in rig.status.fault.message
    assert rig.sim.state is FirmwareState.DETACHED  # refused BEFORE attaching


def test_startup_homes_from_the_rest_pose(rig_factory: RigFactory) -> None:
    # The firmware starts out holding the park pose. Homing must be a planned
    # move from there, not an instant jump.
    cfg = make_config()
    rig = rig_factory(cfg)
    seen: set[tuple[float, ...]] = set()
    deadline = time.monotonic() + 5.0
    while time.monotonic() < deadline and not rig.supervisor.wait_for_state(ArmState.READY, 0):
        seen.add(tuple(round(a) for a in rig.sim.joint_angles))
        time.sleep(0.005)
    assert (90, 140, 40, 90) in seen  # where it started
    assert len(seen) > 3  # and the angles in between: a smooth move
    assert rig.sim.joint_angles == pytest.approx(cfg.home_pose)


# --- manual motion --------------------------------------------------------------------


def test_move_goes_through_moving_back_to_ready(rig: SimRig) -> None:
    target = (100.0, 80.0, 120.0, 70.0)
    result = rig.request(MoveRequest(target))
    assert result.ok, result
    assert rig.status.state is ArmState.MOVING
    assert rig.wait_state(ArmState.READY)
    assert rig.sim.joint_angles == pytest.approx(target)


def test_out_of_limits_move_is_rejected_and_nothing_moves(rig: SimRig) -> None:
    result = rig.request(MoveRequest((200.0, 90.0, 90.0, 90.0)))
    assert not result.ok
    assert "outside" in result.message
    assert rig.status.state is ArmState.READY
    assert rig.sim.joint_angles == pytest.approx(rig.cfg.home_pose)


def test_jog_and_goto(rig: SimRig) -> None:
    assert rig.request(JogRequest("elbow", -15.0)).ok
    assert rig.wait_state(ArmState.READY)
    assert rig.sim.joint_angles[2] == pytest.approx(75.0)

    assert rig.request(GotoPoseRequest("park")).ok
    assert rig.wait_state(ArmState.READY)
    assert rig.sim.joint_angles == pytest.approx(rig.cfg.poses["park"])

    assert not rig.request(GotoPoseRequest("nowhere")).ok
    assert not rig.request(JogRequest("knee", 5.0)).ok


def test_stop_halts_a_move_part_way(rig: SimRig) -> None:
    assert rig.request(MoveRequest((170.0, 90.0, 90.0, 90.0), speed_dps=40.0)).ok
    time.sleep(0.4)
    assert rig.request(StopRequest()).ok
    assert rig.wait_state(ArmState.READY)
    stopped_at = rig.sim.joint_angles[0]
    assert 90.0 < stopped_at < 170.0
    time.sleep(0.3)
    assert rig.sim.joint_angles[0] == pytest.approx(stopped_at)  # really stopped


# --- e-stop and reset ---------------------------------------------------------------


def test_estop_latches_until_reset(rig: SimRig) -> None:
    rig.supervisor.emergency_stop("test")
    assert rig.wait_state(ArmState.ESTOPPED)
    assert rig.sim.state is FirmwareState.ESTOP

    refused = rig.request(MoveRequest((100.0, 90.0, 90.0, 90.0)))
    assert not refused.ok

    assert rig.request(ResetRequest()).ok
    assert rig.wait_state(ArmState.READY)
    assert rig.sim.state is FirmwareState.READY


def test_reset_is_refused_when_nothing_to_reset(rig: SimRig) -> None:
    assert not rig.request(ResetRequest()).ok


# --- communication faults ------------------------------------------------------------


def test_silent_arduino_faults_and_recovers_after_reset(rig: SimRig) -> None:
    rig.sim.set_frozen(True)
    assert rig.wait_state(ArmState.FAULT, timeout=3.0)
    assert rig.status.fault is not None
    assert rig.status.fault.code is FaultCode.COMM_TIMEOUT

    rig.sim.set_frozen(False)
    assert rig.request(ResetRequest()).ok
    assert rig.wait_state(ArmState.READY)
    assert rig.status.fault is None


def test_arduino_reboot_is_detected(rig: SimRig) -> None:
    rig.sim.simulate_reset()
    assert rig.wait_state(ArmState.FAULT)
    assert rig.status.fault is not None
    assert rig.status.fault.code is FaultCode.ARDUINO_RESET


def test_reset_while_the_arduino_bootloader_runs_recovers(rig: SimRig) -> None:
    # A real reboot leaves the board silent for ~1 s while its bootloader
    # runs. Telemetry stops, so the supervisor faults *before* BOOT arrives,
    # and a reset requested right away sends HELLO into the bootloader, which
    # swallows it. The handshake must keep asking until the sketch answers.
    # (Found with the 3-D simulator; see docs/SIMULATION.md.)
    rig.sim.simulate_reset(bootloader_s=1.0)
    assert rig.wait_state(ArmState.FAULT, timeout=3.0)
    assert rig.status.fault is not None
    assert rig.status.fault.code is FaultCode.COMM_TIMEOUT  # still in the bootloader
    assert rig.request(ResetRequest()).ok
    assert rig.wait_state(ArmState.READY, timeout=5.0)


def test_unplugged_usb_is_detected(rig: SimRig) -> None:
    rig.sim.simulate_unplug()
    assert rig.wait_state(ArmState.FAULT)
    assert rig.status.fault is not None
    assert rig.status.fault.code is FaultCode.COMM_LOST
    assert not rig.status.link_connected


def test_first_fault_is_kept(rig: SimRig) -> None:
    rig.sim.simulate_reset()
    assert rig.wait_state(ArmState.FAULT)
    rig.sim.set_frozen(True)  # a second problem while already faulted
    time.sleep(0.8)
    assert rig.status.fault is not None
    assert rig.status.fault.code is FaultCode.ARDUINO_RESET


# --- autonomy ----------------------------------------------------------------------


def test_scan_behavior_runs_and_manual_moves_are_refused(rig: SimRig) -> None:
    assert rig.request(SelectBehaviorRequest("scan")).ok
    assert rig.request(SetModeRequest(ControlMode.AUTONOMOUS)).ok
    assert rig.status.mode is ControlMode.AUTONOMOUS

    refused = rig.request(MoveRequest((100.0, 90.0, 90.0, 90.0)))
    assert not refused.ok and "AUTONOMOUS" in refused.message

    # The base should visit both ends of the sweep.
    seen: set[int] = set()

    def visited_both_ends() -> bool:
        seen.add(round(rig.sim.joint_angles[0]))
        return {60, 120} <= seen

    assert wait_until(visited_both_ends)

    assert rig.request(StopRequest()).ok
    assert rig.status.mode is ControlMode.MANUAL


def test_tracking_needs_vision(rig_factory: RigFactory) -> None:
    rig = rig_factory(with_vision=False)
    assert rig.wait_state(ArmState.READY)
    assert rig.request(SelectBehaviorRequest("center_on_target")).ok
    result = rig.request(SetModeRequest(ControlMode.AUTONOMOUS))
    assert not result.ok and "vision" in result.message


def test_losing_vision_degrades_to_manual_without_faulting(rig: SimRig) -> None:
    assert rig.request(SelectBehaviorRequest("center_on_target")).ok
    assert rig.request(SetModeRequest(ControlMode.AUTONOMOUS)).ok
    assert rig.vision is not None
    rig.vision.stop()
    assert wait_until(lambda: rig.status.mode is ControlMode.MANUAL, timeout=3.0)
    assert rig.status.state is not ArmState.FAULT
    assert rig.status.fault is None


@register_behavior("test_explodes")
class ExplodingBehavior(Behavior):
    """Raises on its second step (test only)."""

    requires_vision = False

    def __init__(self) -> None:
        self.steps = 0

    def step(self, ctx: BehaviorContext) -> MotionCommand | None:
        self.steps += 1
        if self.steps > 1:
            raise RuntimeError("boom")
        return None


def test_behavior_exception_becomes_a_fault_not_a_crash(rig: SimRig) -> None:
    assert rig.request(SelectBehaviorRequest("test_explodes")).ok
    assert rig.request(SetModeRequest(ControlMode.AUTONOMOUS)).ok
    assert rig.wait_state(ArmState.FAULT)
    status = rig.status
    assert status.fault is not None and status.fault.code is FaultCode.BEHAVIOR_ERROR
    assert status.mode is ControlMode.MANUAL
    assert rig.supervisor.running  # the supervisor itself survived


# --- shutdown ------------------------------------------------------------------------


def test_shutdown_parks_and_detaches(rig: SimRig) -> None:
    rig.supervisor.shutdown(timeout=5.0)
    assert not rig.supervisor.running
    assert rig.status.state is ArmState.SHUTTING_DOWN
    assert not rig.link.connected


def test_shutdown_from_fault_does_not_move(rig: SimRig) -> None:
    rig.supervisor.emergency_stop("test")
    assert rig.wait_state(ArmState.ESTOPPED)
    before = rig.sim.joint_angles
    rig.supervisor.shutdown(timeout=5.0)
    assert rig.sim.joint_angles == pytest.approx(before)


def test_shutdown_gives_up_parking_when_the_link_drops(rig_factory: RigFactory) -> None:
    # A slow park (50 degrees at 20 deg/s = 2.5 s), and the USB cable is
    # pulled partway through. Shutdown should notice at once, not sit out
    # the whole park timeout talking to a dead port.
    motion = {"default_speed_dps": 360, "homing_speed_dps": 20, "min_duration_s": 0.05}
    rig = rig_factory(make_config({"motion": motion}))
    assert rig.wait_state(ArmState.READY)
    finished = threading.Thread(target=rig.supervisor.shutdown, kwargs={"timeout": 6.0})
    finished.start()
    time.sleep(0.3)
    unplugged_at = time.monotonic()
    rig.sim.simulate_unplug()
    finished.join(timeout=6.0)
    assert not finished.is_alive()
    assert time.monotonic() - unplugged_at < 1.0
    assert not rig.supervisor.running
