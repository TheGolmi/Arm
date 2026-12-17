"""Encode and decode messages on the Pi <-> Arduino serial link.

This module is **pure**: no I/O, no threads, no global state. Bytes in,
objects out (and vice versa). That makes it trivially unit-testable (see
tests/test_protocol.py), and it means the real link, the simulator and the
tests all share exactly the same parsing code.

Wire format (full spec with examples: docs/PROTOCOL.md)
------------------------------------------------------
Every message is one line of printable ASCII::

    $MOVE,17,90.0,45.0,120.0,90.0,800*1D\\n
    │└─────────── body ────────────────┘└┬┘
    start                            checksum: XOR of every body byte, 2 hex digits

* ``$`` marks the start of a message, so a receiver that joins mid-stream
  (or sees line noise) can resynchronise at the next ``$``.
* The checksum catches corrupted bytes. USB serial is pretty reliable, but
  "pretty reliable" isn't good enough when the payload is a joint angle.
* Human-readable ASCII instead of packed binary: you can watch the traffic
  and type commands by hand in the Arduino Serial Monitor. At 115200 baud a
  50-byte message takes about 4 ms, which is plenty fast for this arm.

Pi -> Arduino commands all carry a sequence number (``seq``) and get exactly
one reply: ``ACK,seq`` or ``NAK,seq,REASON``. The ``seq`` lets the Pi match
replies to commands, and lets telemetry say *which* move it's reporting on.
"""

from __future__ import annotations

import time
from collections.abc import Sequence
from dataclasses import dataclass, field
from enum import Enum, IntEnum, StrEnum

START = b"$"
CHECKSUM_SEPARATOR = b"*"
TERMINATOR = b"\n"
MAX_LINE_LENGTH = 120  # anything longer is garbage; the firmware limit is 64


class ProtocolError(ValueError):
    """A received line was malformed, corrupted, or not understood."""


# ---------------------------------------------------------------------------
# Command names (Pi -> Arduino)
# ---------------------------------------------------------------------------


class Command(StrEnum):
    """Commands the Pi can send. Each gets an ACK or NAK carrying its seq."""

    HELLO = "HELLO"  # "who are you?" -> INFO + one LIM per joint, then ACK
    ATTACH = "ATTACH"  # start sending servo pulses (servos hold position)
    DETACH = "DETACH"  # stop pulses: servos go limp!
    MOVE = "MOVE"  # MOVE,seq,a0,a1,...,duration_ms
    STOP = "STOP"  # freeze all joints where they are right now
    ESTOP = "ESTOP"  # STOP + latch: refuse motion until CLEAR
    CLEAR = "CLEAR"  # clear an ESTOP or FAULT latch
    PING = "PING"  # heartbeat: "the Pi is still alive"


class NakReason(StrEnum):
    """Why the firmware refused a command."""

    ARGS = "ARGS"  # wrong number/format of arguments
    STATE = "STATE"  # not allowed in the current firmware state
    LIMIT = "LIMIT"  # an angle is outside the firmware's hard limits
    UNKNOWN = "UNKNOWN"  # unrecognised command name


# ---------------------------------------------------------------------------
# Firmware-side state and fault codes (as reported in telemetry)
# ---------------------------------------------------------------------------


class FirmwareState(StrEnum):
    """The Arduino's own little state machine (see arm_firmware.ino)."""

    DETACHED = "DET"  # no servo pulses; power-on default
    READY = "RDY"  # attached, holding position
    MOVING = "MOV"  # interpolating toward a target
    ESTOP = "EST"  # halted and latched by ESTOP
    FAULT = "FLT"  # halted and latched by the firmware itself (e.g. watchdog)


class FirmwareFault(IntEnum):
    NONE = 0
    WATCHDOG = 1  # no command from the Pi within the watchdog timeout


# ---------------------------------------------------------------------------
# Messages received from the Arduino
# ---------------------------------------------------------------------------


@dataclass(frozen=True)
class Boot:
    """Sent once at power-up/reset. Seeing this unexpectedly = the board reset."""

    firmware_version: str


@dataclass(frozen=True)
class Info:
    """Reply to HELLO: firmware version and joint count."""

    firmware_version: str
    num_joints: int


@dataclass(frozen=True)
class LimitInfo:
    """Reply to HELLO (one per joint): the firmware's hard limits and rest angle.

    ``rest_deg`` is where the firmware assumes the joint is at power-up, so
    the angle its servo holds when first attached (firmware 2.x and later).
    """

    joint: int
    min_deg: float
    max_deg: float
    rest_deg: float


@dataclass(frozen=True)
class Ack:
    seq: int


@dataclass(frozen=True)
class Nak:
    seq: int
    reason: str


@dataclass(frozen=True)
class Telemetry:
    """Periodic status from the Arduino (20 Hz).

    IMPORTANT: hobby servos have no position sensor. ``angles`` are the
    positions the firmware is *commanding* (its interpolated setpoint), not
    measured positions. If a joint is blocked, telemetry will still say it
    arrived. See docs/HARDWARE_SETUP.md for feedback-servo upgrade options.
    """

    state: FirmwareState
    fault: FirmwareFault
    last_move_seq: int  # seq of the most recent MOVE the firmware accepted
    moving: bool
    angles: tuple[float, ...]
    # Stamped by the Pi on arrival (time.monotonic()), not sent by the Arduino.
    received_at: float = field(default_factory=time.monotonic, compare=False)


@dataclass(frozen=True)
class LogMessage:
    """Free-text debug output from the firmware."""

    text: str


Message = Boot | Info | LimitInfo | Ack | Nak | Telemetry | LogMessage


# ---------------------------------------------------------------------------
# Encoding
# ---------------------------------------------------------------------------


def checksum(body: bytes) -> int:
    """XOR of all bytes in ``body`` - simple, and cheap on an 8-bit Arduino."""
    value = 0
    for byte in body:
        value ^= byte
    return value


def _format_field(value: object) -> str:
    if isinstance(value, bool):  # check before int: bool is a subclass of int
        return "1" if value else "0"
    if isinstance(value, float):
        return f"{value:.1f}"  # 0.1 degree resolution is finer than a hobby servo
    if isinstance(value, Enum):
        return str(value.value)
    return str(value)


def encode(fields: Sequence[object]) -> bytes:
    """Build a complete framed line: ``$f0,f1,...*HH\\n``."""
    body = ",".join(_format_field(f) for f in fields).encode("ascii")
    if any(c in body for c in b"$*\n\r"):
        raise ValueError(f"fields may not contain framing characters: {body!r}")
    return START + body + CHECKSUM_SEPARATOR + f"{checksum(body):02X}".encode() + TERMINATOR


def encode_command(command: Command, seq: int, *args: object) -> bytes:
    """Encode a Pi -> Arduino command, e.g. ``encode_command(Command.MOVE, 7, 90.0, ...)``."""
    return encode([command.value, seq, *args])


# ---------------------------------------------------------------------------
# Decoding
# ---------------------------------------------------------------------------


def decode_line(line: bytes) -> list[str]:
    """Validate framing + checksum and split the body into fields.

    Raises:
        ProtocolError: if anything about the line is wrong.
    """
    line = line.strip()
    if not line:
        raise ProtocolError("empty line")
    if len(line) > MAX_LINE_LENGTH:
        raise ProtocolError(f"line too long ({len(line)} bytes)")
    # If noise preceded the frame, resynchronise at the last '$'.
    start = line.rfind(START)
    if start < 0:
        raise ProtocolError(f"no start marker: {line!r}")
    frame = line[start + 1 :]
    body, sep, check = frame.rpartition(CHECKSUM_SEPARATOR)
    if not sep or len(check) != 2:
        raise ProtocolError(f"missing checksum: {line!r}")
    try:
        expected = int(check, 16)
    except ValueError:
        raise ProtocolError(f"bad checksum digits: {line!r}") from None
    if checksum(body) != expected:
        raise ProtocolError(f"checksum mismatch: {line!r}")
    try:
        text = body.decode("ascii")
    except UnicodeDecodeError:
        raise ProtocolError(f"non-ASCII payload: {line!r}") from None
    return text.split(",")


def parse_message(fields: Sequence[str]) -> Message:
    """Turn the fields of an Arduino -> Pi line into a typed message.

    Raises:
        ProtocolError: unknown message type or bad arguments.
    """
    kind, args = fields[0], list(fields[1:])
    try:
        if kind == "TEL":
            # TEL,state,fault,last_move_seq,moving,a0,a1,...
            if len(args) < 5:
                raise ProtocolError(f"TEL needs >= 5 fields, got {len(args)}")
            return Telemetry(
                state=FirmwareState(args[0]),
                fault=FirmwareFault(int(args[1])),
                last_move_seq=int(args[2]),
                moving=args[3] == "1",
                angles=tuple(float(a) for a in args[4:]),
            )
        if kind == "ACK":
            return Ack(seq=int(args[0]))
        if kind == "NAK":
            return Nak(seq=int(args[0]), reason=args[1] if len(args) > 1 else "?")
        if kind == "BOOT":
            return Boot(firmware_version=args[0])
        if kind == "INFO":
            return Info(firmware_version=args[0], num_joints=int(args[1]))
        if kind == "LIM":
            return LimitInfo(
                joint=int(args[0]),
                min_deg=float(args[1]),
                max_deg=float(args[2]),
                rest_deg=float(args[3]),
            )
        if kind == "LOG":
            return LogMessage(text=",".join(args))
    except (IndexError, ValueError) as exc:
        # ValueError also covers unknown enum values, e.g. a bad state code.
        raise ProtocolError(f"bad {kind} message {fields!r}: {exc}") from None
    raise ProtocolError(f"unknown message type {kind!r}")


def parse_line(line: bytes) -> Message:
    """Convenience: ``decode_line`` + ``parse_message``."""
    return parse_message(decode_line(line))
