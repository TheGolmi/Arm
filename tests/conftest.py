"""Shared test fixtures.

pytest automatically loads this file and makes its fixtures available to
every test. A fixture is a function that builds something a test needs;
the test asks for it by naming it as a parameter.

The most important fixture here is ``rig``: a complete, running system
(Supervisor + ArduinoLink + simulated Arduino + simulated vision) that
has already initialized and homed. Tests then drive it the same way the
shell does, through requests, and observe it through status snapshots.
These are *integration* tests: every real component except the hardware
is exercised.
"""

from __future__ import annotations

import copy
from collections.abc import Callable, Iterator, Sequence
from dataclasses import dataclass
from typing import Any

import pytest

from robot_arm.config import ArmConfig, config_from_dict
from robot_arm.core import ArmState, CommandResult, Request, Supervisor, SystemStatus
from robot_arm.hardware import ArduinoLink, SimulatedArduino
from robot_arm.hardware.sim_arduino import firmware_limits as sim_firmware_limits
from robot_arm.vision import SimulatedVision

# A config tuned for fast tests: quick moves, short timeouts.
TEST_CONFIG: dict[str, Any] = {
    "serial": {"port": "SIMULATED", "boot_wait_s": 1.0, "command_timeout_s": 0.3},
    "safety": {
        "telemetry_timeout_s": 0.5,
        "heartbeat_interval_s": 0.1,
        "motion_timeout_margin_s": 1.0,
        "vision_timeout_s": 0.5,
    },
    "joints": [
        {"name": "base", "min_deg": 10, "max_deg": 170, "home_deg": 90, "max_speed_dps": 720},
        {"name": "shoulder", "min_deg": 30, "max_deg": 150, "home_deg": 90, "max_speed_dps": 720},
        {"name": "elbow", "min_deg": 20, "max_deg": 160, "home_deg": 90, "max_speed_dps": 720},
        {"name": "wrist", "min_deg": 20, "max_deg": 160, "home_deg": 90, "max_speed_dps": 720},
    ],
    "poses": {"park": [90, 140, 40, 90]},
    "motion": {"default_speed_dps": 360, "homing_speed_dps": 360, "min_duration_s": 0.05},
    "shutdown": {"park_pose": "park", "detach_after_park": True, "park_timeout_s": 5},
    "autonomy": {
        "rate_hz": 20,
        "default_behavior": "scan",
        "behaviors": {
            "scan": {"joint": "base", "low_deg": 60, "high_deg": 120, "speed_dps": 360},
            "center_on_target": {"target_label": "person"},
        },
    },
    "logging": {"directory": "/tmp/robot_arm_test_logs"},
}


def make_config(overrides: dict[str, Any] | None = None) -> ArmConfig:
    """Build the test config, optionally overriding whole sections."""
    raw = copy.deepcopy(TEST_CONFIG)
    raw.update(overrides or {})
    return config_from_dict(raw)


@dataclass
class SimRig:
    """A running system plus handles to its simulated hardware."""

    cfg: ArmConfig
    sim: SimulatedArduino
    link: ArduinoLink
    vision: SimulatedVision | None
    supervisor: Supervisor

    def request(self, request: Request) -> CommandResult:
        return self.supervisor.request(request, timeout=5.0)

    def wait_state(self, state: ArmState, timeout: float = 5.0) -> bool:
        return self.supervisor.wait_for_state(state, timeout)

    @property
    def status(self) -> SystemStatus:
        status = self.supervisor.status.get()
        assert status is not None
        return status


RigFactory = Callable[..., SimRig]


@pytest.fixture
def rig_factory() -> Iterator[RigFactory]:
    """Returns a function that builds and starts a SimRig; cleans up after."""
    rigs: list[SimRig] = []

    def make(
        cfg: ArmConfig | None = None,
        *,
        firmware_limits: Sequence[tuple[float, float, float]] | None = None,
        firmware_version: str = "2.0.0",
        with_vision: bool = True,
    ) -> SimRig:
        cfg = cfg or make_config()
        limits = firmware_limits or sim_firmware_limits(cfg)
        sim = SimulatedArduino(limits, firmware_version=firmware_version, boot_delay_s=0.05)
        link = ArduinoLink(sim, command_timeout_s=cfg.serial.command_timeout_s)
        vision = None
        if with_vision:
            vision = SimulatedVision(
                joint_angles=lambda: t.angles if (t := link.telemetry.get()) else None,
                pan_joint=0,
                tilt_joint=3,
                home_pose=cfg.home_pose,
                label="person",
                hidden_every_s=1000.0,  # never hide the target during tests
            )
            vision.start()
        supervisor = Supervisor(cfg, link, vision)
        supervisor.start()
        rig = SimRig(cfg, sim, link, vision, supervisor)
        rigs.append(rig)
        return rig

    yield make

    for rig in rigs:
        rig.supervisor.shutdown(timeout=5.0)
        if rig.vision is not None:
            rig.vision.stop()


@pytest.fixture
def rig(rig_factory: RigFactory) -> SimRig:
    """A running system that has finished homing and is READY."""
    r = rig_factory()
    assert r.wait_state(ArmState.READY), f"never became READY: {r.status}"
    return r
