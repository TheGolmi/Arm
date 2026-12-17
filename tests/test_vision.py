"""Tests for vision data handling (no camera or Hailo needed)."""

from __future__ import annotations

import logging
import time
from typing import Any

import pytest

from robot_arm.vision.detector import parse_nms_output
from robot_arm.vision.pipeline import VisionPipeline
from robot_arm.vision.types import BoundingBox, Detection, VisionResult

LABELS = ["person", "bicycle", "car"]


def test_parse_nms_output_handles_y_before_x_and_threshold() -> None:
    output = [
        [[0.1, 0.2, 0.5, 0.6, 0.9], [0.0, 0.0, 0.1, 0.1, 0.2]],  # class 0: one kept, one too weak
        [],  # class 1: nothing
        [[0.4, 0.3, 0.8, 0.7, 0.75]],  # class 2
    ]
    detections = parse_nms_output(output, LABELS, score_threshold=0.5)

    assert [d.label for d in detections] == ["person", "car"]
    person = detections[0]
    assert person.bbox == BoundingBox(x_min=0.2, y_min=0.1, x_max=0.6, y_max=0.5)
    assert person.bbox.center == pytest.approx((0.4, 0.3))
    assert person.score == pytest.approx(0.9)


def test_parse_nms_output_clamps_boxes_and_names_unknown_classes() -> None:
    output = [[], [], [], [[-0.1, -0.2, 1.3, 0.5, 0.99]]]
    (det,) = parse_nms_output(output, LABELS, score_threshold=0.5)
    assert det.label == "class_3"
    assert det.bbox == BoundingBox(0.0, 0.0, 0.5, 1.0)


def _det(label: str, score: float) -> Detection:
    return Detection(label, 0, score, BoundingBox(0, 0, 1, 1))


def test_best_detection_filters_by_label_and_score() -> None:
    result = VisionResult(
        frame_id=1, timestamp=0.0, inference_ms=5.0, fps=30.0,
        detections=(_det("person", 0.6), _det("cup", 0.95), _det("person", 0.8)),
    )
    assert result.best().label == "cup"  # type: ignore[union-attr]
    assert result.best("person").score == 0.8  # type: ignore[union-attr]
    assert result.best("person", min_score=0.9) is None
    assert result.best("dog") is None


class _DeadCamera:
    """A camera that fails every frame, like an unplugged ribbon cable."""

    def start(self) -> None: ...

    def capture_lores(self) -> Any:
        raise RuntimeError("camera unplugged")

    def stop(self) -> None: ...


class _NullDetector:
    input_size = (640, 640)

    def detect(self, frame: Any) -> list[Detection]:
        return []

    def close(self) -> None: ...


def test_a_dead_camera_logs_one_traceback_not_one_per_frame(
    caplog: pytest.LogCaptureFixture, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.setattr(VisionPipeline, "ERROR_BACKOFF_S", 0.01)
    pipeline = VisionPipeline(_NullDetector, lambda size: _DeadCamera())
    with caplog.at_level(logging.WARNING, logger="robot_arm.vision.pipeline"):
        pipeline.start()
        time.sleep(0.4)  # dozens of failed frames
        pipeline.stop()

    tracebacks = [r for r in caplog.records if r.exc_info]
    one_liners = [r for r in caplog.records if not r.exc_info]
    assert len(tracebacks) == 1
    assert 2 <= len(one_liners) <= 8  # at 2, 4, 8, 16, 32... failures
    assert pipeline.results.get() is None
