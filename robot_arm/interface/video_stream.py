"""Optional live video preview in a web browser (MJPEG over HTTP).

While you drive the arm from an SSH terminal, it's very useful to *see*
what the camera and the Hailo model see. Enable ``stream.enabled`` in
arm.yaml and open ``http://<pi-address>:8000`` on any device on your network.

How it works
------------
* picamera2's ``JpegEncoder`` compresses every frame of the camera's
  ``main`` stream and writes it into ``_FrameBuffer``.
* Before encoding, a ``pre_callback`` draws the latest detection boxes
  straight onto the frame (with OpenCV).
* A tiny standard-library HTTP server sends each new JPEG to connected
  browsers as a ``multipart/x-mixed-replace`` response (MJPEG). Browsers
  display this natively as a moving picture in an ``<img>`` tag.

Costs and caveats:
* The Pi 5 has no hardware JPEG encoder, so this uses CPU (roughly 10-20%
  of one core at 720p/30fps). That's why it's off by default.
* There is **no authentication**. Anyone on your network can watch. Don't
  expose this port to the internet.

This only works with the real camera; in simulation there are no pixels.
"""

from __future__ import annotations

import io
import logging
import threading
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from typing import Any

from robot_arm.config import StreamConfig
from robot_arm.util.latest_value import LatestValue
from robot_arm.vision.camera import PiCamera
from robot_arm.vision.types import VisionResult

log = logging.getLogger(__name__)

_PAGE = b"""<!doctype html>
<html><head><title>Robot arm camera</title>
<style>body{margin:0;background:#111;display:flex;justify-content:center}
img{max-width:100vw;max-height:100vh}</style></head>
<body><img src="/stream.mjpg" alt="camera stream"></body></html>
"""


class _FrameBuffer(io.BufferedIOBase):
    """Receives JPEGs from the encoder; wakes HTTP clients on each new frame."""

    def __init__(self) -> None:
        self.frame: bytes | None = None
        self.condition = threading.Condition()

    def write(self, buf: Any) -> int:  # called by picamera2's encoder thread
        with self.condition:
            self.frame = bytes(buf)
            self.condition.notify_all()
        return len(buf)


class VideoStreamServer:
    """Serves the annotated camera feed to web browsers."""

    def __init__(
        self,
        cfg: StreamConfig,
        camera: PiCamera,
        results: LatestValue[VisionResult],
    ) -> None:
        self._cfg = cfg
        self._camera = camera
        self._results = results
        self._buffer = _FrameBuffer()
        self._server: ThreadingHTTPServer | None = None
        self._thread: threading.Thread | None = None

    def start(self) -> None:
        from picamera2.encoders import JpegEncoder
        from picamera2.outputs import FileOutput

        picam2 = self._camera.picam2
        picam2.pre_callback = self._draw_overlay
        picam2.start_encoder(JpegEncoder(q=self._cfg.jpeg_quality), FileOutput(self._buffer))

        self._server = ThreadingHTTPServer((self._cfg.host, self._cfg.port), self._make_handler())
        self._server.daemon_threads = True
        self._thread = threading.Thread(
            target=self._server.serve_forever, name="video-http", daemon=True
        )
        self._thread.start()
        log.info("video stream on http://%s:%d/", self._cfg.host, self._cfg.port)

    def stop(self) -> None:
        if self._server is not None:
            self._server.shutdown()
            self._server.server_close()
            self._server = None
        try:
            self._camera.picam2.stop_encoder()
            self._camera.picam2.pre_callback = None
        except Exception:  # camera may already be closed
            log.debug("error stopping encoder", exc_info=True)

    # ---------------------------------------------------------------- overlay

    def _draw_overlay(self, request: Any) -> None:
        """Draw detection boxes on the main stream (runs in the camera thread).

        Keep this fast: it runs for every frame and delays the frame until it
        returns.
        """
        import cv2
        from picamera2 import MappedArray

        result = self._results.get()
        if result is None:
            return
        with MappedArray(request, "main") as mapped:
            image = mapped.array
            height, width = image.shape[:2]
            for det in result.detections:
                b = det.bbox
                p0 = (int(b.x_min * width), int(b.y_min * height))
                p1 = (int(b.x_max * width), int(b.y_max * height))
                cv2.rectangle(image, p0, p1, (0, 255, 0, 0), 2)
                cv2.putText(image, f"{det.label} {det.score:.2f}", (p0[0], max(p0[1] - 6, 12)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0, 0), 2)
            cv2.putText(image, f"{result.fps:.1f} fps", (10, 24),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255, 0), 2)

    # ---------------------------------------------------------------- HTTP

    def _make_handler(self) -> type[BaseHTTPRequestHandler]:
        buffer = self._buffer

        class Handler(BaseHTTPRequestHandler):
            def do_GET(self) -> None:  # noqa: N802 - name required by http.server
                if self.path in ("/", "/index.html"):
                    self.send_response(HTTPStatus.OK)
                    self.send_header("Content-Type", "text/html")
                    self.send_header("Content-Length", str(len(_PAGE)))
                    self.end_headers()
                    self.wfile.write(_PAGE)
                elif self.path == "/stream.mjpg":
                    self._stream()
                else:
                    self.send_error(HTTPStatus.NOT_FOUND)

            def _stream(self) -> None:
                self.send_response(HTTPStatus.OK)
                self.send_header("Cache-Control", "no-cache, private")
                self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=FRAME")
                self.end_headers()
                try:
                    while True:
                        with buffer.condition:
                            # Timeout so this thread notices if the encoder stops.
                            if not buffer.condition.wait(timeout=2.0):
                                continue
                            frame = buffer.frame
                        if frame is None:
                            continue
                        self.wfile.write(b"--FRAME\r\n")
                        self.wfile.write(b"Content-Type: image/jpeg\r\n")
                        self.wfile.write(f"Content-Length: {len(frame)}\r\n\r\n".encode())
                        self.wfile.write(frame)
                        self.wfile.write(b"\r\n")
                except (BrokenPipeError, ConnectionResetError):
                    pass  # browser tab closed

            def log_message(self, format: str, *args: Any) -> None:
                log.debug("http: " + format, *args)

        return Handler
