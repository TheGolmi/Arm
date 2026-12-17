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
``VisionPipeline`` (camera + detector) and ``SimulatedVision`` (fake
detections, no images) implement it, so the supervisor can't tell them apart.

``VisionPipeline`` itself doesn't care which camera and detector it drives:
on the Pi it's the Camera Module 3 and the Hailo (``hailo_vision`` below);
against the 3-D simulator it's rendered frames with simulated detections
(``robot_arm/vision/sim_camera.py``). Same loop, same timing, same results.
"""

from __future__ import annotations

import logging
import threading
import time
from collections.abc import Callable
from typing import Any, Protocol

from robot_arm.config import CameraConfig, VisionConfig
from robot_arm.util.latest_value import LatestValue
from robot_arm.vision.camera import PiCamera
from robot_arm.vision.detector import Detector, HailoDetector, load_labels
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


class Camera(Protocol):
    """What the pipeline needs from a camera (``PiCamera``, ``SimCameraClient``)."""

    def start(self) -> None: ...

    def capture_lores(self) -> Any:
        """Block until the next frame; return it as an RGB numpy array."""
        ...

    def stop(self) -> None: ...


#: Builds the detector. Called inside ``start()``, see ``VisionPipeline``.
DetectorFactory = Callable[[], Detector]
#: Builds the camera, given the detector's input size (width, height).
CameraFactory = Callable[[tuple[int, int]], Camera]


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


def hailo_vision(camera_cfg: CameraConfig, vision_cfg: VisionConfig) -> VisionPipeline:
    """The real thing: Pi Camera Module 3 + Hailo object detection."""

    def make_detector() -> Detector:
        labels = load_labels(vision_cfg.labels_path)
        return HailoDetector(vision_cfg.model_path, labels, vision_cfg.score_threshold)

    def make_camera(lores_size: tuple[int, int]) -> Camera:
        return PiCamera(camera_cfg, lores_size=lores_size)

    return VisionPipeline(make_detector, make_camera)


class VisionPipeline:
    """Camera frames -> detector -> ``results``, on a background thread.

    It receives *factories* (functions that build the detector and camera)
    rather than ready-made objects. Why: building them is slow and can fail
    (loading a model, opening the camera), and it should happen in
    ``start()``, where the app treats a failure as "carry on without
    vision", not while the app is still being assembled.
    """

    #: After an error, wait this long before trying the next frame, so a
    #: persistent failure doesn't spin the CPU and flood the log.
    ERROR_BACKOFF_S = 0.5

    def __init__(self, make_detector: DetectorFactory, make_camera: CameraFactory) -> None:
        self._make_detector = make_detector
        self._make_camera = make_camera
        self.results: LatestValue[VisionResult] = LatestValue()
        self._detector: Detector | None = None
        self._camera: Camera | None = None
        self._thread: threading.Thread | None = None
        self._stop = threading.Event()

    @property
    def running(self) -> bool:
        return self._thread is not None and self._thread.is_alive()

    @property
    def camera(self) -> Camera | None:
        """Exposed so the optional video stream can attach to the same camera."""
        return self._camera

    def start(self) -> None:
        """Load the model, start the camera, start the thread.

        Order matters: the model tells us its input size, and the camera's
        lores stream must be configured to exactly that size.
        """
        self._detector = self._make_detector()
        self._camera = self._make_camera(self._detector.input_size)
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
        failures = 0  # consecutive failed frames
        while not self._stop.is_set():
            try:
                frame = self._camera.capture_lores()
                captured_at = time.monotonic()
                detections = self._detector.detect(frame)
                inference_ms = (time.monotonic() - captured_at) * 1000.0
            except TimeoutError as exc:
                # No frame arrived in time (camera stalled or disconnected).
                # Expected and self-explanatory, so no traceback. Results stop
                # updating, and the supervisor reacts to the stale timestamp.
                log.warning("vision: %s", exc)
                continue
            except Exception as exc:
                # Log and keep going: a single bad frame shouldn't kill
                # vision. If failures persist, results stop updating, and the
                # supervisor notices the stale timestamp and reacts.
                # The full traceback is logged once. Repeats get one line, at
                # 2, 4, 8, 16... failures, so a dead camera doesn't bury the
                # operator's shell in tracebacks.
                failures += 1
                if failures == 1:
                    log.exception("vision frame failed")
                elif failures & (failures - 1) == 0:  # a power of two
                    log.warning("vision still failing (%d frames in a row): %s", failures, exc)
                self._stop.wait(self.ERROR_BACKOFF_S)
                continue
            if failures:
                log.info("vision recovered after %d failed frame(s)", failures)
                failures = 0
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
