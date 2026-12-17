"""Serves camera frames to the robot program over a Unix domain socket.

The protocol is deliberately simple (and easy to watch with a debugger):

    client:  next\\n
    server:  {"seq": 812, "time": 27.03, "width": 640, "height": 360,
              "detections": [{"label": "person", "score": 0.9,
                              "bbox": [x0, y0, x1, y1]}]}\\n
             <width * height * 3 bytes of R,G,B pixels>

Each ``next`` request is answered with the first frame NEWER than the last
one this client received, waiting if necessary. That matches the real
camera's "block until the next frame" behavior, and a slow client always
gets the latest frame instead of a growing backlog.

A Unix socket is a file-system path (``/tmp/armsim/camera.sock``) that works
like a network socket between programs on the same machine, with no ports or
firewalls involved.
"""

from __future__ import annotations

import json
import logging
import socketserver
import threading
from pathlib import Path
from typing import Any

from armsim.camera import Frame

log = logging.getLogger(__name__)


class _Handler(socketserver.StreamRequestHandler):
    server: _Server

    def handle(self) -> None:
        owner = self.server.owner
        owner._client_count(+1)
        last_seq = 0
        try:
            while self.rfile.readline():
                item = owner._wait_newer(last_seq)
                if item is None:  # server shutting down
                    break
                last_seq, packet = item
                self.wfile.write(packet)
        except (BrokenPipeError, ConnectionResetError):
            pass  # the client went away; that's fine
        finally:
            owner._client_count(-1)


class _Server(socketserver.ThreadingMixIn, socketserver.UnixStreamServer):
    daemon_threads = True
    owner: FrameServer


class FrameServer:
    def __init__(self, socket_path: Path) -> None:
        self.socket_path = socket_path
        #: False = camera "unplugged": no new frames are published.
        self.enabled = True
        self.clients = 0
        self._cond = threading.Condition()
        self._latest: tuple[int, bytes] | None = None
        self._closing = False
        self._server: _Server | None = None
        self._thread: threading.Thread | None = None

    def start(self) -> None:
        self.socket_path.parent.mkdir(parents=True, exist_ok=True)
        self.socket_path.unlink(missing_ok=True)  # left over from a crashed run
        server = _Server(str(self.socket_path), _Handler)
        server.owner = self
        self._server = server
        self._thread = threading.Thread(target=server.serve_forever, name="frame-server",
                                        daemon=True)
        self._thread.start()

    def stop(self) -> None:
        with self._cond:
            self._closing = True
            self._cond.notify_all()
        if self._server is not None:
            self._server.shutdown()
            self._server.server_close()
        self.socket_path.unlink(missing_ok=True)

    def publish(self, frame: Frame) -> None:
        """Make a frame available to clients (called by the simulation thread)."""
        if not self.enabled:
            return
        height, width = frame.rgb.shape[:2]
        header: dict[str, Any] = {
            "seq": frame.seq,
            "time": round(frame.sim_time, 4),
            "width": width,
            "height": height,
            "detections": frame.detections,
        }
        packet = json.dumps(header).encode() + b"\n" + frame.rgb.tobytes()
        with self._cond:
            self._latest = (frame.seq, packet)
            self._cond.notify_all()

    def _wait_newer(self, seq: int) -> tuple[int, bytes] | None:
        with self._cond:
            while not self._closing:
                if self._latest is not None and self._latest[0] > seq:
                    return self._latest
                self._cond.wait(0.5)
        return None

    def _client_count(self, delta: int) -> None:
        with self._cond:
            self.clients += delta
