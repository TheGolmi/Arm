"""Unit tests for the wire protocol (pure functions: fast and deterministic)."""

from __future__ import annotations

import pytest

from robot_arm.hardware.protocol import (
    Ack,
    Boot,
    Command,
    FirmwareFault,
    FirmwareState,
    Info,
    LimitInfo,
    LogMessage,
    Nak,
    ProtocolError,
    Telemetry,
    checksum,
    decode_line,
    encode,
    encode_command,
    parse_line,
)


def test_checksum_is_xor_of_body() -> None:
    assert checksum(b"") == 0
    assert checksum(b"A") == ord("A")
    assert checksum(b"AB") == ord("A") ^ ord("B")


def test_encode_frames_and_checksums() -> None:
    line = encode(["ACK", 17])
    assert line.startswith(b"$ACK,17*")
    assert line.endswith(b"\n")
    body = b"ACK,17"
    assert line == b"$" + body + b"*" + f"{checksum(body):02X}".encode() + b"\n"


def test_move_command_formats_floats_with_one_decimal() -> None:
    line = encode_command(Command.MOVE, 7, 90.0, 45.25, 120.0, 90.0, 800)
    assert decode_line(line) == ["MOVE", "7", "90.0", "45.2", "120.0", "90.0", "800"]


def test_booleans_encode_as_digits() -> None:
    assert decode_line(encode(["X", True, False])) == ["X", "1", "0"]


def test_encode_rejects_framing_characters() -> None:
    with pytest.raises(ValueError):
        encode(["LOG", "bad*text"])


@pytest.mark.parametrize(
    ("fields", "expected"),
    [
        (["ACK", 5], Ack(5)),
        (["NAK", 6, "LIMIT"], Nak(6, "LIMIT")),
        (["BOOT", "1.2.3"], Boot("1.2.3")),
        (["INFO", "1.0.0", 4], Info("1.0.0", 4)),
        (["LIM", 2, 15.0, 165.0, 90.0], LimitInfo(2, 15.0, 165.0, 90.0)),
        (["LOG", "hello"], LogMessage("hello")),
    ],
)
def test_round_trip(fields: list[object], expected: object) -> None:
    assert parse_line(encode(fields)) == expected


def test_telemetry_parses_all_fields() -> None:
    msg = parse_line(encode(["TEL", "MOV", 0, 42, 1, 90.0, 45.5, 120.0, 90.0]))
    assert isinstance(msg, Telemetry)
    assert msg.state is FirmwareState.MOVING
    assert msg.fault is FirmwareFault.NONE
    assert msg.last_move_seq == 42
    assert msg.moving is True
    assert msg.angles == (90.0, 45.5, 120.0, 90.0)


def test_corrupted_byte_is_detected() -> None:
    line = bytearray(encode(["ACK", 17]))
    line[3] ^= 0x01  # flip one bit inside the body
    with pytest.raises(ProtocolError, match="checksum"):
        decode_line(bytes(line))


def test_resynchronises_after_leading_noise() -> None:
    assert parse_line(b"\x00garbage" + encode(["ACK", 3])) == Ack(3)


@pytest.mark.parametrize(
    "line",
    [
        b"",
        b"ACK,1*00\n",  # no '$'
        b"$ACK,1\n",  # no checksum
        b"$ACK,1*G0\n",  # non-hex checksum
        b"$" + b"X" * 200 + b"*00\n",  # absurdly long
    ],
)
def test_malformed_lines_raise(line: bytes) -> None:
    with pytest.raises(ProtocolError):
        decode_line(line)


def test_unknown_message_type_raises() -> None:
    with pytest.raises(ProtocolError, match="unknown message type"):
        parse_line(encode(["WHAT", 1]))


def test_bad_state_code_raises() -> None:
    with pytest.raises(ProtocolError):
        parse_line(encode(["TEL", "ZZZ", 0, 1, 0, 90.0]))
