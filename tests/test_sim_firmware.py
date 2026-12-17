"""The REAL Arduino firmware, compiled for the PC, driven message by message.

These tests talk to firmware/arm_firmware exactly as the Pi does (using the
Pi's own protocol encoder/decoder), but in simulated time, so a 500 ms
watchdog test takes a few milliseconds. They need a C++ compiler (g++) but
not MuJoCo. If you change the firmware, these tell you whether it still
honors the contract the Pi relies on.
"""

from __future__ import annotations

import shutil
from pathlib import Path

import pytest

from armsim.arduino import BoardState, SimArduino
from armsim.firmware import build_firmware
from robot_arm.hardware.protocol import (
    Ack,
    Command,
    Info,
    LimitInfo,
    Nak,
    Telemetry,
    encode_command,
    parse_line,
)

pytestmark = pytest.mark.skipif(
    not any(shutil.which(c) for c in ("g++", "clang++", "c++")), reason="needs a C++ compiler"
)

SKETCH = Path(__file__).resolve().parents[1] / "firmware" / "arm_firmware"
PINS = (3, 5, 6, 9)  # config.h


@pytest.fixture(scope="module")
def library(tmp_path_factory: pytest.TempPathFactory) -> Path:
    return build_firmware(SKETCH, tmp_path_factory.mktemp("fw"))


class Bench:
    """An Arduino on the bench, with a millisecond clock we control."""

    def __init__(self, library: Path) -> None:
        self.events: list[str] = []
        self.board = SimArduino(library, bootloader_s=0.1, on_event=self.events.append)
        self.now_us = 0
        self.seq = 0
        self.board.power_on(0)
        self.run_ms(150)  # through the bootloader
        self.received: list[object] = []

    def run_ms(self, ms: int) -> list[object]:
        messages: list[object] = []
        buffer = b""
        for _ in range(ms):
            self.now_us += 1000
            self.board.step(self.now_us)
            buffer += self.board.take_output()
        for line in buffer.split(b"\n"):
            if line:
                messages.append(parse_line(line + b"\n"))
        return messages

    def send(self, command: Command, *args: object, wait_ms: int = 20) -> list[object]:
        self.seq += 1
        self.board.host_write(encode_command(command, self.seq, *args))
        return self.run_ms(wait_ms)

    def run_with_heartbeat(self, ms: int) -> list[object]:
        """Run while PINGing every 100 ms, as the Pi's supervisor does."""
        messages: list[object] = []
        for _ in range(ms // 100):
            messages += self.send(Command.PING, wait_ms=100)
        return messages

    def pulses(self) -> list[int]:
        return [self.board.pulse_us(pin) for pin in PINS]

    def telemetry(self, messages: list[object]) -> Telemetry:
        return [m for m in messages if isinstance(m, Telemetry)][-1]


@pytest.fixture
def bench(library: Path) -> Bench:
    return Bench(library)


#: config.h's rest pose (the park pose) and its pulse widths at 500-2500 us.
REST_DEG = (90.0, 140.0, 40.0, 90.0)
REST_PULSES = [1500, 2056, 944, 1500]


def attached(bench: Bench) -> Bench:
    bench.send(Command.HELLO)
    bench.send(Command.ATTACH)
    return bench


def test_boot_message_then_detached_and_limp(bench: Bench) -> None:
    assert any("booted" in e for e in bench.events)
    assert bench.pulses() == [0, 0, 0, 0]  # no pulses until ATTACH
    assert bench.telemetry(bench.run_ms(60)).state.name == "DETACHED"


def test_hello_reports_version_and_limits(bench: Bench) -> None:
    messages = bench.send(Command.HELLO)
    info = next(m for m in messages if isinstance(m, Info))
    limits = [m for m in messages if isinstance(m, LimitInfo)]
    assert info.firmware_version.startswith("2.") and info.num_joints == 4
    assert [(lim.min_deg, lim.max_deg) for lim in limits] == [
        (5.0, 175.0), (25.0, 155.0), (15.0, 165.0), (15.0, 165.0)
    ]
    assert tuple(lim.rest_deg for lim in limits) == REST_DEG
    assert any(isinstance(m, Ack) for m in messages)


def test_attach_holds_the_rest_pose(bench: Bench) -> None:
    # The very first pulses must be the pose the arm is resting in, or the
    # servos would jump there at full speed.
    attached(bench)
    assert bench.pulses() == REST_PULSES
    bench.run_with_heartbeat(200)
    assert bench.pulses() == REST_PULSES  # and it stays there until told to move


def test_move_is_smooth_and_reaches_target(bench: Bench) -> None:
    attached(bench)
    bench.send(Command.MOVE, 120.0, 90.0, 90.0, 90.0, 1000, wait_ms=0)
    move_seq = bench.seq
    halfway = bench.run_with_heartbeat(500)
    assert 1500 < bench.pulses()[0] < 1833  # on its way
    assert bench.telemetry(halfway).moving
    done = bench.run_with_heartbeat(600)
    assert bench.pulses()[0] == 1833  # 120 deg
    tel = bench.telemetry(done)
    assert not tel.moving and tel.last_move_seq == move_seq


def test_out_of_limit_move_is_refused_entirely(bench: Bench) -> None:
    attached(bench)
    messages = bench.send(Command.MOVE, 100.0, 90.0, 90.0, 170.0, 500)  # wrist max is 165
    nak = next(m for m in messages if isinstance(m, Nak))
    assert nak.reason == "LIMIT"
    bench.run_ms(600)
    assert bench.pulses() == REST_PULSES  # not even the valid joints moved


def test_watchdog_holds_position_when_pi_goes_silent(bench: Bench) -> None:
    attached(bench)
    bench.send(Command.MOVE, 100.0, 90.0, 90.0, 90.0, 200)
    messages = bench.run_ms(800)  # no PINGs
    tel = bench.telemetry(messages)
    assert tel.state.name == "FAULT" and tel.fault.name == "WATCHDOG"
    assert all(p > 0 for p in bench.pulses())  # still holding, NOT limp
    nak = next(m for m in bench.send(Command.MOVE, 90.0, 90.0, 90.0, 90.0, 200)
               if isinstance(m, Nak))
    assert nak.reason == "STATE"


def test_estop_latches_until_clear(bench: Bench) -> None:
    attached(bench)
    bench.send(Command.ESTOP)
    assert bench.telemetry(bench.send(Command.PING, wait_ms=60)).state.name == "ESTOP"
    assert all(p > 0 for p in bench.pulses())
    bench.send(Command.CLEAR)
    assert bench.telemetry(bench.send(Command.PING, wait_ms=60)).state.name == "READY"


def test_reset_starts_from_scratch(bench: Bench) -> None:
    attached(bench)
    bench.send(Command.MOVE, 100.0, 90.0, 90.0, 90.0, 100)
    bench.board.reset(bench.now_us)
    assert bench.pulses() == [0, 0, 0, 0]  # limp while in the bootloader
    bench.run_ms(150)
    tel = bench.telemetry(bench.run_ms(60))
    assert tel.state.name == "DETACHED" and tel.last_move_seq == 0  # globals re-initialized


def test_bytes_arriving_while_frozen_overflow_the_64_byte_buffer(bench: Bench) -> None:
    attached(bench)
    bench.board.freeze(bench.now_us, 0.2)
    for _ in range(5):
        bench.board.host_write(encode_command(Command.PING, 99))  # ~11 bytes each
    bench.run_ms(50)
    for _ in range(6):
        bench.board.host_write(encode_command(Command.PING, 99))
    bench.run_ms(100)  # still frozen: the receive buffer fills up
    assert bench.board.rx_overflow_bytes > 0
    bench.run_ms(100)
    assert bench.board.state is BoardState.RUNNING  # thawed again
