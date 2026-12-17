"""A virtual serial port, so the Pi program talks to the simulator unmodified.

A *pseudo-terminal* (pty) is a pair of connected devices that Linux and
macOS provide: whatever is written to one end comes out of the other. The
"slave" end (``/dev/pts/N``) behaves like a real serial port, so pyserial,
``screen``, ``picocom`` (and the Pi program's ``SerialTransport``) can open it
like ``/dev/ttyACM0``. The simulator holds the "master" end.

    robot program ──SerialTransport──► /dev/pts/N ══pty══ master ──► SimArduino
                                          ▲
                        <run_dir>/ttyACM0 (stable symlink)

``/dev/pts/N`` changes every run, so we also maintain a fixed symlink
(``<run_dir>/ttyACM0``) for the Pi program to open.

Connection detection: when no program has the slave end open, ``poll()`` on
the master reports a hang-up (POLLHUP). The simulator uses that to emulate
the Uno's auto-reset: opening the port resets the board.
"""

from __future__ import annotations

import errno
import os
import pty
import select
import tty
from pathlib import Path


class VirtualSerialPort:
    """The simulator's end of a pty, plus the stable symlink to the other end."""

    def __init__(self, link_path: Path) -> None:
        self.link_path = link_path
        self.device: str | None = None  # /dev/pts/N while plugged in
        self._master: int | None = None
        self._poll = select.poll()
        self.dropped_bytes = 0

    @property
    def plugged_in(self) -> bool:
        return self._master is not None

    def plug_in(self) -> None:
        """Create a fresh pty and point the symlink at it (like plugging in USB)."""
        if self._master is not None:
            return
        master, slave = pty.openpty()
        # Raw mode: bytes pass through untouched (no echo, no newline
        # translation, no Ctrl-C handling). pyserial sets this too, but other
        # tools you might connect (screen, picocom) rely on it.
        tty.setraw(slave)
        self.device = os.ttyname(slave)
        # Close our copy of the slave end: the hang-up signal only works if
        # the ONLY opener of the slave is the client program.
        os.close(slave)
        os.set_blocking(master, False)
        self._master = master
        self._poll = select.poll()
        self._poll.register(master, select.POLLIN | select.POLLHUP)
        self._update_symlink(self.device)

    def unplug(self) -> None:
        """Destroy the pty: an open client gets an I/O error, like a yanked cable."""
        if self._master is None:
            return
        os.close(self._master)
        self._master = None
        self.device = None
        self.link_path.unlink(missing_ok=True)

    def close(self) -> None:
        self.unplug()

    @property
    def client_connected(self) -> bool:
        """True while some program has the port open."""
        if self._master is None:
            return False
        # POLLHUP on the master = nobody has the other end open.
        return not any(events & select.POLLHUP for _fd, events in self._poll.poll(0))

    def read(self) -> bytes:
        """Everything the client has sent since the last call (non-blocking)."""
        if self._master is None:
            return b""
        chunks = []
        while True:
            try:
                chunk = os.read(self._master, 4096)
            except BlockingIOError:
                break
            except OSError as exc:
                if exc.errno == errno.EIO:  # no client: nothing to read
                    break
                raise
            if not chunk:
                break
            chunks.append(chunk)
        return b"".join(chunks)

    def write(self, data: bytes) -> None:
        """Send to the client; dropped if nobody is listening (like a real UART)."""
        if not data:
            return
        if self._master is None or not self.client_connected:
            self.dropped_bytes += len(data)
            return
        try:
            written = os.write(self._master, data)
        except (BlockingIOError, OSError):
            written = 0
        self.dropped_bytes += len(data) - written

    def _update_symlink(self, target: str) -> None:
        # Write a temporary link, then rename it over the old one: the rename is
        # atomic, so a client never sees a missing or half-made link.
        self.link_path.parent.mkdir(parents=True, exist_ok=True)
        tmp = self.link_path.with_name(self.link_path.name + ".tmp")
        tmp.unlink(missing_ok=True)
        tmp.symlink_to(target)
        os.replace(tmp, self.link_path)
