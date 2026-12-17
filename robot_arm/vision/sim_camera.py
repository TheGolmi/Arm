"""Camera and detector stand-ins that connect to the 3-D simulator (armsim).

With ``--sim-world``, the vision pipeline is the REAL ``VisionPipeline``
(same thread, same timing, same ``VisionResult``s), fed by:

* ``SimCameraClient`` instead of ``PiCamera``: receives the frames the
  simulator renders from the arm-mounted camera, over a Unix socket.
* ``SimDetector`` instead of ``HailoDetector``: returns the detections the
  simulator computed for that same frame (it knows exactly where every
  object is, then adds realistic noise; see armsim/camera.py).

Both implement the same small interfaces as the real classes (``Camera`` in
pipeline.py, ``Detector`` in detector.py), which is the whole trick: nothing
downstream can tell it isn't talking to the Pi Camera and the Hailo.

The wire format is described in armsim/frame_server.py.
"""

from __future__ import annotations

import json
import logging
import socket
from collections.abc import Sequence
from pathlib import Path
from typing import Any, BinaryIO

import numpy as np

from robot_arm.vision.types import BoundingBox, Detection

log = logging.getLogger(__name__)


class SimCameraClient:
    """Receives rendered camera frames from the simulator."""

    #: A real camera delivers a frame every 33 ms; this long without one
    #: means the simulator's camera is off, or the simulator has gone.
    FRAME_TIMEOUT_S = 2.0

    def __init__(self, socket_path: Path, hflip: bool = False, vflip: bool = False) -> None:
        self._path = socket_path
        self._hflip = hflip
        self._vflip = vflip
        self._sock: socket.socket | None = None
        self._file: BinaryIO | None = None
        #: Detections that came with the most recent frame (see SimDetector).
        self.detections: list[Detection] = []
        self.frame_size: tuple[int, int] | None = None

    def start(self) -> None:
        self._connect()
        log.info("connected to the simulator's camera at %s", self._path)

    def stop(self) -> None:
        self._disconnect()

    def capture_lores(self) -> np.ndarray:
        """Block until the simulator's next frame; return it as R,G,B numpy."""
        if self._sock is None:
            self._connect()  # reconnect after an earlier timeout
        assert self._sock is not None and self._file is not None
        try:
            self._sock.sendall(b"next\n")
            header_line = self._file.readline()
            if not header_line:
                raise ConnectionError("the simulator closed the camera connection")
            header = json.loads(header_line)
            width, height = int(header["width"]), int(header["height"])
            payload = self._file.read(width * height * 3)
            if len(payload) != width * height * 3:
                raise ConnectionError("incomplete frame from the simulator")
        except TimeoutError:
            # Start afresh next time: half a reply may still be in flight.
            self._disconnect()
            raise TimeoutError(
                f"no camera frame from the simulator for {self.FRAME_TIMEOUT_S:.0f} s "
                "(is its camera switched off?)"
            ) from None
        except (OSError, ValueError, KeyError):
            self._disconnect()
            raise

        frame = np.frombuffer(payload, dtype=np.uint8).reshape(height, width, 3)
        detections = [_detection(d) for d in header.get("detections", [])]
        # Apply arm.yaml's camera flips the way libcamera would: to the image
        # AND, since the detector would see the flipped image, to the boxes.
        if self._hflip:
            frame = frame[:, ::-1]
            detections = [_flip(d, horizontal=True) for d in detections]
        if self._vflip:
            frame = frame[::-1, :]
            detections = [_flip(d, horizontal=False) for d in detections]
        self.detections = detections
        self.frame_size = (width, height)
        return frame

    def _connect(self) -> None:
        sock = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        sock.settimeout(self.FRAME_TIMEOUT_S)
        try:
            sock.connect(str(self._path))
        except OSError as exc:
            sock.close()
            raise ConnectionError(
                f"cannot reach the simulator's camera at {self._path} ({exc}). "
                "Is `python -m armsim` running?"
            ) from exc
        self._sock = sock
        self._file = sock.makefile("rb")

    def _disconnect(self) -> None:
        if self._file is not None:
            self._file.close()
            self._file = None
        if self._sock is not None:
            self._sock.close()
            self._sock = None


class SimDetector:
    """Stands in for ``HailoDetector``: returns the detections the simulator
    sent along with the frame the pipeline just captured."""

    def __init__(
        self, camera: SimCameraClient, labels: Sequence[str], score_threshold: float
    ) -> None:
        self._camera = camera
        self._labels = list(labels)
        self._threshold = score_threshold

    @property
    def input_size(self) -> tuple[int, int]:
        # A Hailo YOLOv8 model's input size. The simulator renders at its own
        # size (sim_world.yaml), so this is only nominal.
        return (640, 640)

    def detect(self, frame: Any) -> list[Detection]:
        detections = []
        for det in self._camera.detections:
            if det.score < self._threshold:
                continue
            class_id = self._labels.index(det.label) if det.label in self._labels else -1
            detections.append(Detection(det.label, class_id, det.score, det.bbox))
        return detections

    def close(self) -> None:
        pass


def _detection(raw: dict[str, Any]) -> Detection:
    x0, y0, x1, y1 = (float(v) for v in raw["bbox"])
    return Detection(str(raw["label"]), -1, float(raw["score"]), BoundingBox(x0, y0, x1, y1))


def _flip(det: Detection, horizontal: bool) -> Detection:
    b = det.bbox
    if horizontal:
        box = BoundingBox(1.0 - b.x_max, b.y_min, 1.0 - b.x_min, b.y_max)
    else:
        box = BoundingBox(b.x_min, 1.0 - b.y_max, b.x_max, 1.0 - b.y_min)
    return Detection(det.label, det.class_id, det.score, box)
