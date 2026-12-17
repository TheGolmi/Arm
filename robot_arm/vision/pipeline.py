"""The real-time vision loop: camera -> Hailo -> latest result.

Runs on its own thread so that neural-network inference (tens of ms) never
delays the supervisor's 50 Hz control loop, and vice versa.

    ┌──────────── vision thread ─────────────┐
    │ capture lores frame  (blocks for next) │
    │ run Hailo inference                    │
    │ publish VisionResult ──────────────────┼──► results (LatestValue)
    └────────────────────────────────────────┘        │
                                         supervisor reads the newest
                                         result whenever it wants

Nothing is queued: if the supervisor is slower than the camera it simply
sees fewer frames, never old ones (see util/latest_value.py for why).

``VisionSource`` is the small interface the supervisor depends on. Both
``VisionPipeline`` (real) and ``SimulatedVision`` (fake) implement it, so
the supervisor can't tell them apart.
"""

from __future__ import annotations

import logging
import threading
import time
from typing import Protocol

from robot_arm.config import CameraConfig, VisionConfig
from robot_arm.util.latest_value import LatestValue
from robot_arm.vision.camera import PiCamera
from robot_arm.vision.detector import HailoDetector, load_labels
from robot_arm.vision.types import VisionResult

log = logging.getLogger(__name__)


class VisionSource(Protocol):
    """What the rest of the system needs from "vision"."""

    #: Newest result. ``result.timestamp`` tells consumers how fresh it is.
    results: LatestValue[VisionResult]

    def start(self) -> None: ...

    def stop(self) -> None: ...

    @property
    def running(self) -> bool: ...


class FpsMeter:
    """Exponentially smoothed frames-per-second.

    ``alpha`` controls smoothing: each new sample contributes 10%, so the
    reading is steady but still reacts within a second or so.
    """

    def __init__(self, alpha: float = 0.1) -> None:
        self._alpha = alpha
        self._last: float | None = None
        self.fps = 0.0

    def tick(self, now: float) -> float:
        if self._last is not None and now > self._last:
            instant = 1.0 / (now - self._last)
            self.fps = instant if self.fps == 0.0 else (
                self._alpha * instant + (1 - self._alpha) * self.fps
            )
        self._last = now
        return self.fps


class VisionPipeline:
    """Pi Camera 3 + Hailo detection on a background thread."""

    #: After an error, wait this long before trying the next frame, so a
    #: persistent failure doesn't spin the CPU and flood the log.
    ERROR_BACKOFF_S = 0.5

    def __init__(self, camera_cfg: CameraConfig, vision_cfg: VisionConfig) -> None:
        self._camera_cfg = camera_cfg
        self._vision_cfg = vision_cfg
        self.results: LatestValue[VisionResult] = LatestValue()
        self._detector: HailoDetector | None = None
        self._camera: PiCamera | None = None
        self._thread: threading.Thread | None = None
        self._stop = threading.Event()

    @property
    def running(self) -> bool:
        return self._thread is not None and self._thread.is_alive()

    @property
    def camera(self) -> PiCamera | None:
        """Exposed so the optional video stream can attach to the same camera."""
        return self._camera

    def start(self) -> None:
        """Load the model, start the camera, start the thread.

        Order matters: the model tells us its input size, and the camera's
        lores stream must be configured to exactly that size.
        """
        labels = load_labels(self._vision_cfg.labels_path)
        self._detector = HailoDetector(
            self._vision_cfg.model_path, labels, self._vision_cfg.score_threshold
        )
        self._camera = PiCamera(self._camera_cfg, lores_size=self._detector.input_size)
        try:
            self._camera.start()
        except Exception:
            self._detector.close()
            raise
        self._stop.clear()
        self._thread = threading.Thread(target=self._run, name="vision", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=2.0)
        if self._camera is not None:
            self._camera.stop()
        if self._detector is not None:
            self._detector.close()

    def _run(self) -> None:
        assert self._camera is not None and self._detector is not None
        fps = FpsMeter()
        frame_id = 0
        while not self._stop.is_set():
            try:
                frame = self._camera.capture_lores()
                captured_at = time.monotonic()
                detections = self._detector.detect(frame)
                inference_ms = (time.monotonic() - captured_at) * 1000.0
            except Exception:
                # Log and keep going: a single bad frame shouldn't kill
                # vision. If failures persist, results stop updating, and the
                # supervisor notices the stale timestamp and reacts.
                log.exception("vision frame failed")
                self._stop.wait(self.ERROR_BACKOFF_S)
                continue
            frame_id += 1
            self.results.set(
                VisionResult(
                    frame_id=frame_id,
                    timestamp=captured_at,
                    detections=tuple(detections),
                    inference_ms=inference_ms,
                    fps=fps.tick(captured_at),
                )
            )
