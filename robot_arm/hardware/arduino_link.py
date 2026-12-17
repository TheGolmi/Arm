"""Talks to the Arduino: sends commands, matches replies, tracks telemetry.

Threads and data flow
---------------------
::

    caller threads                    serial-rx thread (owned by this class)
    ──────────────                    ──────────────────────────────────────
    send()/command() ──write──► USB ──► readline() -> parse
         │                                   │
         │  Future (per seq) ◄─── ACK/NAK ───┤
         │                                   ├── TEL  ──► self.telemetry (LatestValue)
         ▼                                   ├── BOOT ──► boot-event queue
    wait on Future                           ├── INFO/LIM ──► handshake queue
                                             └── LOG  ──► Python log

* **Writes** happen on the caller's thread under a lock, so the e-stop
  path can write immediately from whatever thread notices the emergency,
  without waiting in anyone's queue.
* **Reads** happen on one dedicated thread that never blocks on anything
  but the port, so telemetry and ACKs are processed promptly no matter
  what the rest of the program is doing.
* **Replies are matched by sequence number.** Every command gets a fresh
  ``seq`` and a ``concurrent.futures.Future``. When ``ACK,seq`` arrives the
  reader thread completes that future; ``NAK,seq,reason`` fails it with
  ``CommandRejected``. The caller chooses whether to wait (``command()``)
  or not (``send()``, used for heartbeats).

A Future is a placeholder for "a result that will exist later". One thread
waits on it with ``future.result(timeout)`` while another fills it in with
``future.set_result(...)``. It's a clean way to hand one answer across
threads without shared variables and flags.
"""

from __future__ import annotations

import logging
import queue
import threading
import time
from concurrent.futures import Future
from dataclasses import dataclass

from robot_arm.hardware.protocol import (
    Ack,
    Boot,
    Command,
    Info,
    LimitInfo,
    LogMessage,
    Message,
    Nak,
    ProtocolError,
    Telemetry,
    encode_command,
    parse_line,
)
from robot_arm.hardware.transport import Transport, TransportError
from robot_arm.util.latest_value import LatestValue

log = logging.getLogger(__name__)


class LinkError(Exception):
    """Base class for communication failures."""


class CommandTimeout(LinkError):
    """No ACK/NAK arrived in time."""


class CommandRejected(LinkError):
    """The firmware answered NAK."""

    def __init__(self, command: Command, reason: str) -> None:
        super().__init__(f"{command.value} rejected by firmware: {reason}")
        self.command = command
        self.reason = reason


@dataclass(frozen=True)
class HandshakeInfo:
    """Everything the firmware told us in reply to HELLO."""

    firmware_version: str
    num_joints: int
    limits: tuple[LimitInfo, ...]


@dataclass
class _Pending:
    command: Command
    future: Future[None]
    sent_at: float


class ArduinoLink:
    """High-level, thread-safe interface to the Arduino firmware."""

    #: Fire-and-forget commands whose reply never came are forgotten after this.
    PENDING_EXPIRY_S = 5.0

    def __init__(self, transport: Transport, command_timeout_s: float = 0.3) -> None:
        self._transport = transport
        self._command_timeout_s = command_timeout_s

        #: Newest telemetry frame. Read by the supervisor every tick.
        self.telemetry: LatestValue[Telemetry] = LatestValue()
        #: Count of corrupted/unparseable lines (a rising number = wiring or
        #: baud-rate problem).
        self.bad_lines = 0

        self._write_lock = threading.Lock()  # keeps seq order == wire order
        self._pending_lock = threading.Lock()
        self._pending: dict[int, _Pending] = {}
        self._next_seq = 1

        self._boot_events: queue.Queue[Boot] = queue.Queue()
        self._handshake_messages: queue.Queue[Info | LimitInfo] = queue.Queue()

        self._reader: threading.Thread | None = None
        self._stop_reader = threading.Event()
        self._failure: str | None = None

    # ------------------------------------------------------------------ lifecycle

    @property
    def connected(self) -> bool:
        """True while the port is open and the reader thread is healthy."""
        return (
            self._failure is None
            and self._transport.is_open
            and self._reader is not None
            and self._reader.is_alive()
        )

    @property
    def failure_reason(self) -> str | None:
        """Why the link died, if it did."""
        return self._failure

    def open(self) -> None:
        """Open the transport and start the reader thread.

        Raises:
            LinkError: if the port can't be opened.
        """
        if self.connected:
            return
        self.close()
        self._failure = None
        self._stop_reader.clear()
        try:
            self._transport.open()
        except TransportError as exc:
            raise LinkError(str(exc)) from exc
        self._reader = threading.Thread(target=self._read_loop, name="serial-rx", daemon=True)
        self._reader.start()

    def close(self) -> None:
        """Stop the reader thread and close the port. Safe to call repeatedly."""
        self._stop_reader.set()
        if self._reader is not None and self._reader is not threading.current_thread():
            self._reader.join(timeout=1.0)
        self._reader = None
        self._transport.close()
        self._fail_all_pending("link closed")

    # ------------------------------------------------------------------ sending

    def send(self, command: Command, *args: object) -> tuple[int, Future[None]]:
        """Send a command without waiting for its reply.

        Returns:
            ``(seq, future)``. The future completes on ACK, or raises
            ``CommandRejected`` on NAK.

        Raises:
            LinkError: if the write itself fails.
        """
        with self._write_lock:
            seq = self._next_seq
            self._next_seq += 1
            future: Future[None] = Future()
            now = time.monotonic()
            # WHY register *before* writing: the Arduino can reply faster
            # than this thread gets scheduled again. If we wrote first, the
            # ACK could arrive before its future existed and be dropped.
            with self._pending_lock:
                self._purge_expired(now)
                self._pending[seq] = _Pending(command, future, now)
            try:
                self._transport.write(encode_command(command, seq, *args))
            except TransportError as exc:
                with self._pending_lock:
                    self._pending.pop(seq, None)
                self._failure = str(exc)
                raise LinkError(f"failed to send {command.value}: {exc}") from exc
        log.debug("TX %s seq=%d %s", command.value, seq, args if args else "")
        return seq, future

    def command(self, command: Command, *args: object, timeout: float | None = None) -> int:
        """Send a command and block until it is acknowledged.

        Returns:
            The command's ``seq``.

        Raises:
            CommandRejected: the firmware sent NAK.
            CommandTimeout: no reply in time.
            LinkError: the link failed.
        """
        seq, future = self.send(command, *args)
        wait = self._command_timeout_s if timeout is None else timeout
        try:
            future.result(timeout=wait)  # re-raises CommandRejected/LinkError
        except TimeoutError:
            raise CommandTimeout(
                f"no reply to {command.value} (seq {seq}) within {wait:.2f}s"
            ) from None
        finally:
            with self._pending_lock:
                self._pending.pop(seq, None)
        return seq

    # ------------------------------------------------------------------ handshake helpers

    def wait_for_boot(self, timeout: float) -> Boot | None:
        """Wait for the firmware's BOOT message (sent after every reset)."""
        try:
            return self._boot_events.get(timeout=timeout)
        except queue.Empty:
            return None

    def pop_boot_event(self) -> Boot | None:
        """Non-blocking: return a BOOT seen since the last call, if any."""
        try:
            return self._boot_events.get_nowait()
        except queue.Empty:
            return None

    def discard_boot_events(self) -> None:
        while self.pop_boot_event() is not None:
            pass

    #: How long to wait for a reply to one HELLO before sending another.
    HELLO_RETRY_S = 0.5

    def handshake(self, timeout: float) -> HandshakeInfo:
        """Send HELLO and collect the INFO + LIM replies.

        The firmware answers with ``INFO``, then one ``LIM`` per joint, then
        ``ACK``. Serial is ordered, so by the time the ACK completes our
        future, the reader thread has already queued the INFO and LIM lines.

        HELLO is re-sent every ``HELLO_RETRY_S`` until ``timeout``: if the
        Arduino has just reset (power glitch, reset button), its bootloader
        silently swallows everything for about a second, and a single HELLO
        sent in that window would never be answered. (Found with the 3-D
        simulator: `reset` on the sim console, then `reset` in the shell.)

        Raises:
            LinkError: on timeout, NAK, or incomplete information.
        """
        while not self._handshake_messages.empty():  # discard anything stale
            self._handshake_messages.get_nowait()

        deadline = time.monotonic() + timeout
        while True:
            remaining = deadline - time.monotonic()
            try:
                self.command(Command.HELLO, timeout=max(0.05, min(self.HELLO_RETRY_S, remaining)))
                break
            except CommandRejected:
                raise  # a NAK is a real answer; asking again won't change it
            except LinkError:
                # No reply yet, or the HELLO was lost when the board rebooted.
                if time.monotonic() >= deadline:
                    raise
                log.debug("no reply to HELLO yet (Arduino still booting?); asking again")

        info: Info | None = None
        limits: dict[int, LimitInfo] = {}
        while True:
            try:
                msg = self._handshake_messages.get_nowait()
            except queue.Empty:
                break
            if isinstance(msg, Info):
                info = msg
            else:
                limits[msg.joint] = msg

        if info is None:
            raise LinkError("HELLO was acknowledged but no INFO message arrived")
        expected = list(range(info.num_joints))
        if sorted(limits) != expected:
            raise LinkError(f"expected LIM for joints {expected}, got {sorted(limits)}")
        return HandshakeInfo(
            firmware_version=info.firmware_version,
            num_joints=info.num_joints,
            limits=tuple(limits[i] for i in expected),
        )

    # ------------------------------------------------------------------ reader thread

    def _read_loop(self) -> None:
        while not self._stop_reader.is_set():
            try:
                line = self._transport.readline()
            except TransportError as exc:
                if not self._stop_reader.is_set():
                    self._failure = str(exc)
                    log.error("serial link failed: %s", exc)
                break
            if not line:
                continue  # read timeout; loop to re-check the stop flag
            try:
                message = parse_line(line)
            except ProtocolError as exc:
                # Expected occasionally, e.g. bootloader noise right after the
                # port opens. A steadily rising count means a real problem.
                self.bad_lines += 1
                log.debug("ignored bad line (%d total): %s", self.bad_lines, exc)
                continue
            self._dispatch(message)
        self._fail_all_pending("serial reader stopped")

    def _dispatch(self, message: Message) -> None:
        # Structural pattern matching (Python 3.10+): pick a branch by the
        # message's type and pull out fields in one step.
        match message:
            case Telemetry():
                self.telemetry.set(message)
            case Ack(seq=seq):
                self._resolve(seq, nak_reason=None)
            case Nak(seq=seq, reason=reason):
                self._resolve(seq, nak_reason=reason)
            case Boot(firmware_version=version):
                log.info("Arduino BOOT (firmware %s)", version)
                # Anything in flight was lost when the board reset.
                self._fail_all_pending("Arduino rebooted")
                self._boot_events.put(message)
            case Info() | LimitInfo():
                self._handshake_messages.put(message)
            case LogMessage(text=text):
                log.info("[arduino] %s", text)

    def _resolve(self, seq: int, nak_reason: str | None) -> None:
        with self._pending_lock:
            pending = self._pending.pop(seq, None)
        if pending is None:
            return  # late reply to a command whose caller already gave up
        if nak_reason is None:
            pending.future.set_result(None)
        else:
            log.debug("NAK seq=%d %s: %s", seq, pending.command.value, nak_reason)
            pending.future.set_exception(CommandRejected(pending.command, nak_reason))

    def _fail_all_pending(self, reason: str) -> None:
        with self._pending_lock:
            pending, self._pending = self._pending, {}
        for p in pending.values():
            if not p.future.done():
                p.future.set_exception(LinkError(f"{p.command.value} aborted: {reason}"))

    def _purge_expired(self, now: float) -> None:
        """Forget fire-and-forget commands whose reply never came (caller holds lock)."""
        expired = [s for s, p in self._pending.items() if now - p.sent_at > self.PENDING_EXPIRY_S]
        for seq in expired:
            del self._pending[seq]
