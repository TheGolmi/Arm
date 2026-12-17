"""The simulated Arduino board: power, reset, bootloader, UART, running sketch.

``FirmwareInstance`` is just the compiled sketch. This class adds the parts
of the *board* that affect how the system behaves:

* **Reset and bootloader.** After a reset, an Uno spends about a second in
  its bootloader (waiting for a possible upload) before ``setup()`` runs.
  During that time the servo pins send NO pulses, so the servos go limp.
  Opening the USB serial port resets the board (the "DTR auto-reset"),
  which is why the Pi waits for the BOOT message after connecting.
* **The serial line.** Bytes travel at the baud rate (115200 baud is about
  11.5 bytes per millisecond), and the receive buffer holds only 64 bytes.
  If bytes arrive faster than ``loop()`` reads them, the extras are lost,
  just like on the real board. The simulator counts them.
* **Faults to inject**: power off/on, press reset, freeze the sketch (as if
  it were stuck in an infinite loop: no more telemetry, but the Servo
  library's timer interrupt keeps the last pulses going, so the arm holds).

Everything here runs on the simulation thread; nothing is thread-safe.
"""

from __future__ import annotations

import enum
from collections.abc import Callable
from pathlib import Path

from armsim.firmware import FirmwareInstance


class BoardState(enum.Enum):
    OFF = "off"                # no power
    BOOTLOADER = "bootloader"  # just reset; sketch not running yet
    RUNNING = "running"
    FROZEN = "frozen"          # sketch hung (injected fault)


class SimArduino:
    """An Arduino Uno running the compiled firmware."""

    def __init__(
        self,
        library: Path,
        baud: int = 115200,
        bootloader_s: float = 1.0,
        on_event: Callable[[str], None] | None = None,
    ) -> None:
        self._library = library
        # A UART frame is 10 bits per byte (start + 8 data + stop).
        self._bytes_per_us = baud / 10.0 / 1_000_000.0
        self._bootloader_us = int(bootloader_s * 1_000_000)
        self._on_event = on_event or (lambda message: None)

        self.state = BoardState.OFF
        self._fw: FirmwareInstance | None = None
        self._boot_at_us = 0
        self._frozen_until_us = 0
        self._last_us: int | None = None

        # The serial line, in both directions.
        self._to_board = bytearray()   # sent by the host, still "on the wire"
        self._to_host = bytearray()    # arrived at the host side, not yet collected
        self._rx_budget = 0.0          # bytes the line could carry since the last step
        self._tx_budget = 0.0
        self._line = bytearray()       # partial output line (for monitoring)

        # Statistics, shown by the simulator's `status` command.
        self.boots = 0
        self.rx_overflow_bytes = 0
        self.tx_backlog_max = 0
        #: Last firmware state seen in telemetry ("RDY", "MOV", "EST", ...).
        self.firmware_state = "-"
        self.firmware_version = "-"

    # ------------------------------------------------------------------ control

    def power_on(self, now_us: int) -> None:
        self.reset(now_us, reason="power on")

    def power_off(self) -> None:
        self.state = BoardState.OFF
        self._fw = None
        self._to_board.clear()
        self.firmware_state = "-"
        self._on_event("Arduino: power off")

    def reset(self, now_us: int, reason: str = "reset") -> None:
        """Reboot: the sketch stops, the bootloader runs, then setup()."""
        self.state = BoardState.BOOTLOADER
        self._fw = None  # outputs off: no servo pulses until the sketch runs
        self._boot_at_us = now_us + self._bootloader_us
        self._to_board.clear()
        self._line.clear()
        self.firmware_state = "-"
        self._on_event(f"Arduino: {reason} (bootloader, servos limp)")

    def freeze(self, now_us: int, seconds: float) -> None:
        if self.state is BoardState.RUNNING:
            self.state = BoardState.FROZEN
            self._frozen_until_us = now_us + int(seconds * 1_000_000)
            self._on_event(f"Arduino: sketch frozen for {seconds:.1f} s")

    # ----------------------------------------------------------------- serial I/O

    def host_write(self, data: bytes) -> None:
        """Bytes sent by the host (the Pi) start travelling to the board."""
        if self.state is not BoardState.OFF:
            self._to_board.extend(data)

    def take_output(self) -> bytes:
        """Bytes that have finished travelling to the host."""
        data = bytes(self._to_host)
        self._to_host.clear()
        return data

    # ---------------------------------------------------------------- simulation

    def pulse_us(self, pin: int) -> int:
        """What the board is sending on a servo pin right now (0 = nothing)."""
        if self._fw is None or self.state not in (BoardState.RUNNING, BoardState.FROZEN):
            return 0
        return self._fw.pin_pulse_us(pin)

    def step(self, now_us: int) -> None:
        """Advance the board to ``now_us`` (call every simulated millisecond)."""
        elapsed = 0 if self._last_us is None else max(0, now_us - self._last_us)
        self._last_us = now_us
        # The line can't carry more than a few bytes' worth of slack.
        self._rx_budget = min(self._rx_budget + elapsed * self._bytes_per_us, 64.0)
        self._tx_budget = min(self._tx_budget + elapsed * self._bytes_per_us, 64.0)

        if self.state is BoardState.OFF:
            return
        if self.state is BoardState.BOOTLOADER:
            self._to_board.clear()  # the bootloader ignores ordinary traffic
            if now_us >= self._boot_at_us:
                self._start_sketch(now_us)
            return

        assert self._fw is not None
        self._fw.set_time_us(now_us)
        self._deliver_received_bytes()
        if self.state is BoardState.FROZEN:
            if now_us >= self._frozen_until_us:
                self.state = BoardState.RUNNING
                self._on_event("Arduino: sketch running again")
        else:
            self._fw.loop()
        self._transmit()

    def _start_sketch(self, now_us: int) -> None:
        self._fw = FirmwareInstance(self._library)
        self._fw.set_time_us(now_us)
        self.state = BoardState.RUNNING
        self.boots += 1
        self._fw.setup()

    def _deliver_received_bytes(self) -> None:
        assert self._fw is not None
        count = min(int(self._rx_budget), len(self._to_board))
        if count <= 0:
            return
        chunk = bytes(self._to_board[:count])
        del self._to_board[:count]
        self._rx_budget -= count
        accepted = self._fw.rx_push(chunk)
        if accepted < count:
            lost = count - accepted
            self.rx_overflow_bytes += lost
            self._on_event(f"Arduino: receive buffer full, {lost} byte(s) lost")

    def _transmit(self) -> None:
        assert self._fw is not None
        self.tx_backlog_max = max(self.tx_backlog_max, self._fw.tx_pending())
        count = int(self._tx_budget)
        if count <= 0:
            return
        data = self._fw.tx_pop(count)
        self._tx_budget -= len(data)
        if data:
            self._to_host.extend(data)
            self._watch_output(data)

    def _watch_output(self, data: bytes) -> None:
        """Peek at the firmware's messages for the status display and events.

        Deliberately minimal parsing: the simulator is the "physical world" and
        shouldn't share code with the Pi program it's testing.
        """
        for byte in data:
            if byte != ord("\n"):
                if len(self._line) < 200:
                    self._line.append(byte)
                continue
            line = self._line.decode("ascii", errors="replace").strip()
            self._line.clear()
            body = line[1:].split("*", 1)[0] if line.startswith("$") else ""
            fields = body.split(",")
            if fields[0] == "TEL" and len(fields) > 1:
                self.firmware_state = fields[1]
            elif fields[0] == "BOOT" and len(fields) > 1:
                self.firmware_version = fields[1]
                self._on_event(f"Arduino: firmware {fields[1]} booted")
            elif fields[0] == "LOG":
                self._on_event(f"Arduino says: {','.join(fields[1:])}")
