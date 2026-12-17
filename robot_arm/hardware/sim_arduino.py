"""A software stand-in for the Arduino, speaking the exact same protocol.

Why simulate at the *byte* level?
    We could have faked ``ArduinoLink`` with a stub that returns canned
    answers, but then the protocol encoder/decoder, the ACK matching, the
    reader thread, the heartbeat and the watchdog would never run off the
    real hardware. Instead this class implements the ``Transport``
    interface and behaves like the firmware on the other end of the cable.
    Everything above the transport is the real production code.

    That's what lets you:
      * develop and debug on a laptop in VS Code with breakpoints,
      * run the automated tests in tests/ with no hardware,
      * try out new behaviors safely before the real arm swings.

This file intentionally mirrors ``firmware/arm_firmware/arm_firmware.ino``
(same states, same command handling, same smoothing curve, same watchdog).
Read them side by side. If you change the firmware's behavior, change this
too, or the simulation will lie to you.

Test hooks (``set_frozen``, ``simulate_reset``, ``simulate_unplug``) let tests
inject the failures the supervisor is supposed to catch.
"""

from __future__ import annotations

import logging
import queue
import threading
import time
from collections.abc import Sequence
from dataclasses import dataclass

from robot_arm.config import ArmConfig
from robot_arm.hardware.protocol import (
    Command,
    FirmwareFault,
    FirmwareState,
    NakReason,
    ProtocolError,
    decode_line,
    encode,
)
from robot_arm.hardware.transport import TransportError

log = logging.getLogger(__name__)


def smoothstep(t: float) -> float:
    """Ease-in/ease-out curve: 0 -> 1 with zero velocity at both ends.

    ``3t^2 - 2t^3``. Its slope peaks at t=0.5 with value 1.5, which is why
    the motion planner multiplies durations by 1.5 to respect speed limits.
    """
    t = min(max(t, 0.0), 1.0)
    return t * t * (3.0 - 2.0 * t)


@dataclass
class _SimJoint:
    """Mirror of the firmware's ``Joint`` class."""

    min_deg: float
    max_deg: float
    rest_deg: float  # where the joint is assumed to be at power-up
    current: float = 0.0
    start: float = 0.0
    target: float = 0.0
    start_time: float = 0.0
    duration: float = 0.0
    moving: bool = False
    attached: bool = False

    def reset(self) -> None:
        self.current = self.start = self.target = self.rest_deg
        self.moving = False
        self.attached = False

    def in_limits(self, deg: float) -> bool:
        return self.min_deg <= deg <= self.max_deg

    def move_to(self, target: float, duration_s: float, now: float) -> None:
        self.start = self.current  # retarget smoothly from wherever we are
        self.target = target
        self.start_time = now
        self.duration = max(duration_s, 0.001)
        self.moving = True

    def stop(self) -> None:
        self.target = self.current
        self.moving = False

    def update(self, now: float) -> None:
        if not self.moving:
            return
        t = (now - self.start_time) / self.duration
        if t >= 1.0:
            self.current = self.target
            self.moving = False
        else:
            self.current = self.start + (self.target - self.start) * smoothstep(t)


def firmware_limits(cfg: ArmConfig) -> list[tuple[float, float, float]]:
    """``(min_deg, max_deg, rest_deg)`` per joint, as a correctly built
    firmware would have them: arm.yaml's limits, and its park pose as the
    rest pose (home, if shutdown doesn't park)."""
    park = cfg.poses[cfg.shutdown.park_pose] if cfg.shutdown.park_pose else cfg.home_pose
    return [(j.min_deg, j.max_deg, rest) for j, rest in zip(cfg.joints, park, strict=True)]


class SimulatedArduino:
    """Implements the ``Transport`` protocol by emulating the firmware."""

    # Same timing constants as firmware/arm_firmware/config.h (converted to seconds).
    MOTION_INTERVAL_S = 0.020
    TELEMETRY_INTERVAL_S = 0.050
    WATCHDOG_TIMEOUT_S = 0.500

    def __init__(
        self,
        limits: Sequence[tuple[float, float, float]],
        firmware_version: str = "2.0.0",
        boot_delay_s: float = 0.3,
    ) -> None:
        """
        Args:
            limits: ``(min_deg, max_deg, rest_deg)`` per joint, i.e. what
                would be compiled into the firmware's config.h.
            firmware_version: reported in BOOT/INFO.
            boot_delay_s: pretend bootloader delay after the port opens.
        """
        self.firmware_version = firmware_version
        self._boot_delay_s = boot_delay_s
        self._joints = [_SimJoint(lo, hi, home) for lo, hi, home in limits]
        self._state = FirmwareState.DETACHED
        self._fault = FirmwareFault.NONE
        self._last_move_seq = 0
        self._last_rx = 0.0

        self._rx = bytearray()
        self._rx_lock = threading.Lock()
        self._tx: queue.Queue[bytes] = queue.Queue()
        self._thread: threading.Thread | None = None
        self._stop = threading.Event()
        self._open = False
        self._frozen = False
        self._unplugged = False
        # While time.monotonic() is before this, the "bootloader" is running:
        # the sketch hasn't started, and bytes we receive are thrown away.
        self._bootloader_until = 0.0
        self._booted = False  # has setup() run since the last reset?

    @classmethod
    def from_config(cls, cfg: ArmConfig, **kwargs: object) -> SimulatedArduino:
        """A simulated board whose "compiled-in" limits and rest pose match arm.yaml."""
        return cls(firmware_limits(cfg), **kwargs)  # type: ignore[arg-type]

    # ------------------------------------------------------------------ Transport interface

    @property
    def is_open(self) -> bool:
        return self._open

    def open(self) -> None:
        if self._unplugged:
            raise TransportError("simulated port not found (unplugged)")
        if self._open:
            return
        self._open = True
        self._stop.clear()
        # Opening the port resets a real Uno, so start from power-on state.
        self._power_on_reset(self._boot_delay_s)
        self._thread = threading.Thread(target=self._run, name="sim-arduino", daemon=True)
        self._thread.start()

    def close(self) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=1.0)
        self._thread = None
        self._open = False

    def write(self, data: bytes) -> None:
        if not self._open or self._unplugged:
            raise TransportError("simulated port is not open")
        with self._rx_lock:
            self._rx.extend(data)

    def readline(self) -> bytes:
        if not self._open or self._unplugged:
            raise TransportError("simulated port is not open")
        try:
            return self._tx.get(timeout=0.1)
        except queue.Empty:
            return b""

    # ------------------------------------------------------------------ test hooks

    def set_frozen(self, frozen: bool) -> None:
        """Simulate a hung board: no telemetry, commands silently dropped."""
        self._frozen = frozen

    def simulate_reset(self, bootloader_s: float = 0.0) -> None:
        """Simulate a brownout: the board reboots and says BOOT again.

        Args:
            bootloader_s: how long the rebooted board stays silent, ignoring
                everything sent to it, before the sketch starts and says
                BOOT. A real Uno's bootloader takes about a second.
        """
        self._power_on_reset(bootloader_s)

    def simulate_unplug(self) -> None:
        """Simulate yanking the USB cable: reads/writes start failing."""
        self._unplugged = True

    @property
    def joint_angles(self) -> tuple[float, ...]:
        return tuple(j.current for j in self._joints)

    @property
    def state(self) -> FirmwareState:
        return self._state

    # ------------------------------------------------------------------ "firmware"

    def _power_on_reset(self, bootloader_s: float) -> None:
        for joint in self._joints:
            joint.reset()
        self._state = FirmwareState.DETACHED
        self._fault = FirmwareFault.NONE
        self._last_move_seq = 0
        with self._rx_lock:
            self._rx.clear()
        # The loop thread sees this, waits it out, then sends BOOT (setup()).
        self._bootloader_until = time.monotonic() + bootloader_s
        self._booted = False

    def _send(self, *fields: object) -> None:
        self._tx.put(encode(list(fields)))

    def _run(self) -> None:
        last_motion = last_telemetry = 0.0
        while not self._stop.is_set():
            now = time.monotonic()
            if now < self._bootloader_until:
                # Bootloader: the sketch isn't running yet, and what we're
                # sent is consumed by the bootloader, not queued for later.
                with self._rx_lock:
                    self._rx.clear()
            elif not self._booted:
                # setup()
                self._booted = True
                self._send("BOOT", self.firmware_version)
                last_motion = last_telemetry = self._last_rx = now
            # loop(): same four jobs, in the same order, as the firmware.
            elif self._frozen:
                with self._rx_lock:
                    self._rx.clear()  # a hung MCU's buffer just overflows
            else:
                for line in self._take_lines():  # 1. commands
                    self._last_rx = now
                    self._handle_line(line, now)
                self._check_watchdog(now)  # 2. watchdog
                if now - last_motion >= self.MOTION_INTERVAL_S:  # 3. motion
                    last_motion = now
                    self._update_motion(now)
                if now - last_telemetry >= self.TELEMETRY_INTERVAL_S:  # 4. telemetry
                    last_telemetry = now
                    self._send_telemetry()
            self._stop.wait(0.002)

    def _take_lines(self) -> list[bytes]:
        with self._rx_lock:
            *complete, rest = self._rx.split(b"\n")
            self._rx = bytearray(rest)
        return [bytes(line) for line in complete if line.strip()]

    def _handle_line(self, line: bytes, now: float) -> None:
        try:
            fields = decode_line(line)
        except ProtocolError:
            return  # firmware silently drops bad lines, and so do we
        if len(fields) < 2 or not fields[1].isdigit():
            return  # can't ACK without a seq
        cmd, seq, args = fields[0], int(fields[1]), fields[2:]

        if cmd == Command.PING.value:
            self._ack(seq)
        elif cmd == Command.HELLO.value:
            self._send("INFO", self.firmware_version, len(self._joints))
            for i, j in enumerate(self._joints):
                self._send("LIM", i, float(j.min_deg), float(j.max_deg), float(j.rest_deg))
            self._ack(seq)
        elif cmd == Command.ATTACH.value:
            if self._state in (FirmwareState.ESTOP, FirmwareState.FAULT):
                self._nak(seq, NakReason.STATE)
                return
            for j in self._joints:
                j.attached = True
            if self._state == FirmwareState.DETACHED:
                self._state = FirmwareState.READY
            self._ack(seq)
        elif cmd == Command.DETACH.value:
            for j in self._joints:
                j.stop()
                j.attached = False
            if self._state not in (FirmwareState.ESTOP, FirmwareState.FAULT):
                self._state = FirmwareState.DETACHED
            self._ack(seq)
        elif cmd == Command.MOVE.value:
            self._handle_move(seq, args, now)
        elif cmd == Command.STOP.value:
            self._stop_all()
            if self._state == FirmwareState.MOVING:
                self._state = FirmwareState.READY
            self._ack(seq)
        elif cmd == Command.ESTOP.value:
            self._stop_all()
            self._state = FirmwareState.ESTOP
            self._ack(seq)
        elif cmd == Command.CLEAR.value:
            if self._state in (FirmwareState.ESTOP, FirmwareState.FAULT):
                self._fault = FirmwareFault.NONE
                attached = any(j.attached for j in self._joints)
                self._state = FirmwareState.READY if attached else FirmwareState.DETACHED
            self._ack(seq)
        else:
            self._nak(seq, NakReason.UNKNOWN)

    def _handle_move(self, seq: int, args: list[str], now: float) -> None:
        if len(args) != len(self._joints) + 1:
            self._nak(seq, NakReason.ARGS)
            return
        if self._state not in (FirmwareState.READY, FirmwareState.MOVING):
            self._nak(seq, NakReason.STATE)
            return
        try:
            targets = [float(a) for a in args[:-1]]
            duration_ms = int(args[-1])
        except ValueError:
            self._nak(seq, NakReason.ARGS)
            return
        # All-or-nothing: check every joint before moving any of them.
        if not all(j.in_limits(t) for j, t in zip(self._joints, targets, strict=True)):
            self._nak(seq, NakReason.LIMIT)
            return
        for joint, target in zip(self._joints, targets, strict=True):
            joint.move_to(target, duration_ms / 1000.0, now)
        self._last_move_seq = seq
        self._state = FirmwareState.MOVING
        self._ack(seq)

    def _check_watchdog(self, now: float) -> None:
        guarded = self._state in (FirmwareState.READY, FirmwareState.MOVING)
        if guarded and now - self._last_rx > self.WATCHDOG_TIMEOUT_S:
            self._stop_all()
            self._state = FirmwareState.FAULT
            self._fault = FirmwareFault.WATCHDOG
            self._send("LOG", "watchdog - no command from Pi - holding position")

    def _update_motion(self, now: float) -> None:
        for joint in self._joints:
            joint.update(now)
        if self._state == FirmwareState.MOVING and not any(j.moving for j in self._joints):
            self._state = FirmwareState.READY

    def _send_telemetry(self) -> None:
        moving = any(j.moving for j in self._joints)
        angles = [round(j.current, 1) for j in self._joints]
        self._send(
            "TEL", self._state, int(self._fault), self._last_move_seq, moving, *angles
        )

    def _stop_all(self) -> None:
        for joint in self._joints:
            joint.stop()

    def _ack(self, seq: int) -> None:
        self._send("ACK", seq)

    def _nak(self, seq: int, reason: NakReason) -> None:
        self._send("NAK", seq, reason)
