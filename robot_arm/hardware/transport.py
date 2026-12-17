"""The byte pipe between the Pi and the Arduino, behind a tiny interface.

``ArduinoLink`` doesn't care whether bytes travel over a real USB cable or
into a Python simulation; it only needs something with ``open``, ``write``,
``readline`` and ``close``. That "something" is the ``Transport`` protocol
below.

This is *dependency inversion*: the high-level code depends on an
interface it defines, and the concrete implementations (``SerialTransport``
here, ``SimulatedArduino`` in sim_arduino.py) plug into it. That single
seam is what lets the full stack run on your laptop and in the tests.

``typing.Protocol`` is Python's version of an interface: any class with
matching methods qualifies, no inheritance needed ("structural typing").
"""

from __future__ import annotations

import logging
from typing import Any, Protocol

log = logging.getLogger(__name__)


class TransportError(IOError):
    """The underlying byte channel failed (port missing, unplugged, ...)."""


class Transport(Protocol):
    """Minimal byte-stream interface used by ``ArduinoLink``."""

    def open(self) -> None:
        """Open the channel. Raises ``TransportError`` on failure."""
        ...

    def close(self) -> None:
        """Close the channel. Must be safe to call more than once."""
        ...

    @property
    def is_open(self) -> bool: ...

    def write(self, data: bytes) -> None:
        """Send bytes. Raises ``TransportError`` on failure."""
        ...

    def readline(self) -> bytes:
        """Return one complete line (including ``\\n``), or ``b""`` if none
        arrived within a short timeout (~0.1 s). Never returns partial lines.
        Raises ``TransportError`` if the channel died."""
        ...


class SerialTransport:
    """``Transport`` over a real serial port using pyserial."""

    #: How long readline() waits for data before returning b"" so the reader
    #: thread can check whether it has been asked to stop.
    READ_TIMEOUT_S = 0.1

    def __init__(self, port: str, baud: int) -> None:
        self._port = port
        self._baud = baud
        self._serial: Any = None  # a serial.Serial once opened
        self._buffer = bytearray()

    @property
    def is_open(self) -> bool:
        return self._serial is not None and self._serial.is_open

    def open(self) -> None:
        # Imported here, not at the top of the file, so that the simulator
        # and tests work even on a machine without pyserial installed.
        import serial

        try:
            self._serial = serial.Serial(
                self._port,
                self._baud,
                timeout=self.READ_TIMEOUT_S,
                write_timeout=0.5,
                # Refuse to share the port. Two programs writing to the same
                # Arduino (e.g. this and the Arduino IDE's Serial Monitor)
                # produce baffling behavior.
                exclusive=True,
            )
        except (serial.SerialException, OSError) as exc:
            raise TransportError(f"cannot open {self._port}: {exc}") from exc
        self._buffer.clear()
        log.info("opened serial port %s @ %d baud", self._port, self._baud)

    def close(self) -> None:
        if self._serial is not None:
            try:
                self._serial.close()
            except Exception:  # closing a dead port can raise; we don't care
                log.debug("error while closing serial port", exc_info=True)
            self._serial = None
            log.info("closed serial port %s", self._port)

    def write(self, data: bytes) -> None:
        if self._serial is None:
            raise TransportError("serial port is not open")
        import serial

        try:
            self._serial.write(data)
        except (serial.SerialException, OSError) as exc:
            raise TransportError(f"write failed: {exc}") from exc

    def readline(self) -> bytes:
        # WHY not just pyserial's readline()? When its timeout expires in the
        # middle of a line, it returns the *partial* line, and the rest
        # arrives as a separate "line" next time. Both halves would then fail
        # the checksum. We buffer bytes ourselves and only ever hand out
        # complete lines.
        if self._serial is None:
            raise TransportError("serial port is not open")
        import serial

        while True:
            newline = self._buffer.find(b"\n")
            if newline >= 0:
                line = bytes(self._buffer[: newline + 1])
                del self._buffer[: newline + 1]
                return line
            try:
                # Block for up to READ_TIMEOUT_S for at least 1 byte, then
                # grab everything else that's already waiting.
                chunk = self._serial.read(max(1, self._serial.in_waiting))
            except (serial.SerialException, OSError) as exc:
                raise TransportError(f"read failed: {exc}") from exc
            if not chunk:
                return b""  # timeout, no complete line yet
            self._buffer.extend(chunk)
            if len(self._buffer) > 4096:  # runaway garbage with no newline
                self._buffer.clear()
