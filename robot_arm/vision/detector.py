"""Object detection on the Hailo NPU.

The Hailo AI HAT is a neural-network accelerator ("NPU") on the Pi 5's PCIe
bus. It runs models compiled into ``.hef`` files (Hailo Executable Format).
The Pi's CPU just hands it an image and gets detections back, so inference
costs almost no CPU and runs at camera frame rate.

We use the ``Hailo`` helper that ships with picamera2 (installed by
``sudo apt install hailo-all``), which hides the lower-level HailoRT API
behind ``run(frame)``. If you later need more control (async batches,
multiple models), HailoRT's Python API (``hailo_platform``) is the next
step down.

Output format of the YOLOv8 ``.hef`` models
-------------------------------------------
These models include NMS (non-maximum suppression, which merges duplicate
overlapping boxes) on the chip. The output is a list with one entry per
class; each entry is an array of that class's detections::

    output[class_id] = [[y_min, x_min, y_max, x_max, score], ...]

The coordinates are already normalized to 0..1. Note the order: **y before
x**. ``parse_nms_output`` converts that into our ``Detection`` objects, and
is kept as a separate pure function so it can be unit-tested without a Hailo.
"""

from __future__ import annotations

import logging
from collections.abc import Sequence
from pathlib import Path
from typing import Any, Protocol

from robot_arm.vision.types import BoundingBox, Detection

log = logging.getLogger(__name__)


class Detector(Protocol):
    """Anything that turns an image into detections."""

    @property
    def input_size(self) -> tuple[int, int]:
        """(width, height) the model expects."""
        ...

    def detect(self, frame: Any) -> list[Detection]: ...

    def close(self) -> None: ...


def load_labels(path: str | Path) -> list[str]:
    """Read class names, one per line, in model output order."""
    lines = Path(path).read_text().splitlines()
    return [line.strip() for line in lines if line.strip()]


def parse_nms_output(
    output: Sequence[Sequence[Sequence[float]]],
    labels: Sequence[str],
    score_threshold: float,
) -> list[Detection]:
    """Convert per-class NMS output into ``Detection`` objects (see module doc)."""
    detections: list[Detection] = []
    for class_id, class_detections in enumerate(output):
        label = labels[class_id] if class_id < len(labels) else f"class_{class_id}"
        for det in class_detections:
            y_min, x_min, y_max, x_max, score = (float(v) for v in det[:5])
            if score < score_threshold:
                continue
            # Clamp: boxes can poke slightly outside the frame.
            bbox = BoundingBox(
                x_min=min(max(x_min, 0.0), 1.0),
                y_min=min(max(y_min, 0.0), 1.0),
                x_max=min(max(x_max, 0.0), 1.0),
                y_max=min(max(y_max, 0.0), 1.0),
            )
            detections.append(Detection(label, class_id, score, bbox))
    return detections


class HailoDetector:
    """Runs a YOLO-style ``.hef`` detection model on the Hailo accelerator."""

    def __init__(self, model_path: str, labels: Sequence[str], score_threshold: float) -> None:
        # Lazy import: this module must be importable on a laptop without
        # the Hailo software installed (sim mode, tests, type-checking).
        from picamera2.devices import Hailo

        if not Path(model_path).exists():
            raise FileNotFoundError(
                f"Hailo model not found: {model_path} (try `ls /usr/share/hailo-models/`)"
            )
        self._hailo = Hailo(model_path)
        self._labels = list(labels)
        self._threshold = score_threshold
        height, width, _channels = self._hailo.get_input_shape()
        self._input_size = (int(width), int(height))
        log.info("Hailo model %s loaded, input %dx%d", model_path, width, height)

    @property
    def input_size(self) -> tuple[int, int]:
        return self._input_size

    def detect(self, frame: Any) -> list[Detection]:
        """Run inference on one RGB frame of exactly ``input_size``."""
        output = self._hailo.run(frame)
        return parse_nms_output(output, self._labels, self._threshold)

    def close(self) -> None:
        self._hailo.close()
