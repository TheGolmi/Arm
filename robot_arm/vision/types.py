"""Plain data types produced by the vision system.

Coordinates are **normalized**: 0.0 to 1.0 across the image, origin at the
top-left, x to the right, y *down* (the usual image convention).

WHY normalized? The Hailo model sees a 640x640 image, the camera's main
stream might be 1280x720, and the simulator has no image at all. Normalized
coordinates mean the same ``Detection`` makes sense to all of them and to
any behavior, with no resolution bookkeeping. "The target is at x=0.7"
means "70% of the way across", whatever the pixel size.
"""

from __future__ import annotations

from dataclasses import dataclass


@dataclass(frozen=True)
class BoundingBox:
    """Axis-aligned box in normalized image coordinates."""

    x_min: float
    y_min: float
    x_max: float
    y_max: float

    @property
    def center(self) -> tuple[float, float]:
        return (self.x_min + self.x_max) / 2.0, (self.y_min + self.y_max) / 2.0

    @property
    def width(self) -> float:
        return self.x_max - self.x_min

    @property
    def height(self) -> float:
        return self.y_max - self.y_min

    @property
    def area(self) -> float:
        """Fraction of the image covered (0..1). A rough proxy for distance."""
        return self.width * self.height


@dataclass(frozen=True)
class Detection:
    """One object found in one frame."""

    label: str  # e.g. "person", "cup"
    class_id: int  # index into the model's label list
    score: float  # confidence 0..1
    bbox: BoundingBox


@dataclass(frozen=True)
class VisionResult:
    """Everything the vision system knows about one camera frame."""

    frame_id: int  # increments every frame; gaps = dropped frames
    timestamp: float  # time.monotonic() when the frame was captured
    detections: tuple[Detection, ...]
    inference_ms: float  # time spent in the neural network
    fps: float  # smoothed processing rate

    def best(self, label: str | None = None, min_score: float = 0.0) -> Detection | None:
        """Highest-confidence detection, optionally only of one label."""
        candidates = [
            d
            for d in self.detections
            if (label is None or d.label == label) and d.score >= min_score
        ]
        return max(candidates, key=lambda d: d.score, default=None)
