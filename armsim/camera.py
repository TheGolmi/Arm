"""The simulated Pi Camera and object detector.

Every frame we render the wrist camera's view twice:

* a normal **color image** (what the Pi Camera would capture), and
* a **segmentation image**, where each pixel holds the ID of the object
  that's visible there instead of a color.

From the segmentation image, finding objects is exact: collect the pixels of
each labelled body (person, cup, ...) and take their bounding box. Hidden
parts are excluded automatically, so an object behind the cabinet really
disappears, and a half-hidden one gets a smaller box.

A real detector isn't exact, so the boxes are then roughened: jittered
edges, varying confidence, occasional missed frames, and nothing at all for
objects too small to recognize. That exercises your behaviors' handling of
noisy, flickering detections, which real ones are.

What this does NOT test: the Hailo model itself (whether YOLO recognizes
YOUR scene). That needs the real camera; see docs/SIMULATION.md.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Any

import mujoco
import numpy as np

from armsim.config import CameraConfig, DetectionConfig


@dataclass
class Frame:
    seq: int
    sim_time: float
    rgb: np.ndarray                                    # (height, width, 3) uint8, R,G,B
    detections: list[dict[str, Any]] = field(default_factory=list)


class CameraSensor:
    """Renders camera frames and their (simulated) detections.

    Rendering uses OpenGL, so it must happen on the thread that created this
    object (an OpenGL context belongs to one thread).
    """

    def __init__(
        self,
        model: mujoco.MjModel,
        cfg: CameraConfig,
        det: DetectionConfig,
        labels: dict[str, str] | None = None,
    ) -> None:
        """``labels`` maps body name -> detector label (the scene builder
        collects them from detection.objects and each object's detect_as).
        Defaults to detection.objects alone."""
        self.cfg = cfg
        self._det = det
        self._model = model
        if mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_CAMERA, cfg.name) < 0:
            raise ValueError(f"the model has no camera named '{cfg.name}'")
        self._color = mujoco.Renderer(model, cfg.height, cfg.width)
        seg_h = max(8, round(cfg.height * cfg.segmentation_scale))
        seg_w = max(8, round(cfg.width * cfg.segmentation_scale))
        self._seg = mujoco.Renderer(model, seg_h, seg_w)
        self._seg.enable_segmentation_rendering()
        self._rng = np.random.default_rng(det.seed)

        # Lookup table: geom ID -> index into self._labels (-1 = not an object
        # of interest). A geom counts if its body, or any ancestor body, is
        # one with a label.
        labels = dict(det.objects) if labels is None else labels
        self._labels = list(labels.values())
        body_index = {}
        for i, body_name in enumerate(labels):
            body = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, body_name)
            if body < 0:
                raise ValueError(f"cannot detect '{body_name}': the model has no body by that name")
            body_index[body] = i
        self._geom_object = np.full(model.ngeom, -1, dtype=np.int32)
        for geom in range(model.ngeom):
            body = int(model.geom_bodyid[geom])
            while body > 0 and body not in body_index:
                body = int(model.body_parentid[body])
            self._geom_object[geom] = body_index.get(body, -1)

    def close(self) -> None:
        self._color.close()
        self._seg.close()

    def capture(self, data: mujoco.MjData, seq: int) -> Frame:
        self._color.update_scene(data, camera=self.cfg.name)
        rgb = self._color.render()
        self._seg.update_scene(data, camera=self.cfg.name)
        seg = self._seg.render()
        return Frame(seq=seq, sim_time=float(data.time), rgb=rgb, detections=self._detect(seg))

    def _detect(self, seg: np.ndarray) -> list[dict[str, Any]]:
        det = self._det
        ids, types = seg[..., 0], seg[..., 1]
        is_geom = (types == int(mujoco.mjtObj.mjOBJ_GEOM)) & (ids >= 0)
        objects = np.full(ids.shape, -1, dtype=np.int32)
        objects[is_geom] = self._geom_object[ids[is_geom]]
        height, width = objects.shape

        detections: list[dict[str, Any]] = []
        for index, label in enumerate(self._labels):
            ys, xs = np.nonzero(objects == index)
            if xs.size < det.min_pixels or self._rng.random() < det.miss_rate:
                continue
            box = np.array([
                xs.min() / width, ys.min() / height,
                (xs.max() + 1) / width, (ys.max() + 1) / height,
            ])
            box += self._rng.normal(0.0, det.bbox_noise, size=4)
            box = np.clip(box, 0.0, 1.0)
            if box[2] <= box[0] or box[3] <= box[1]:
                continue
            # Small objects are harder to recognize: lower confidence.
            size_factor = min(1.0, xs.size / (det.min_pixels * 10))
            score = det.score * (0.75 + 0.25 * size_factor)
            score = float(np.clip(score + self._rng.normal(0.0, det.score_noise), 0.05, 0.99))
            bbox = [round(float(v), 4) for v in box]
            detections.append({"label": label, "score": round(score, 3), "bbox": bbox})
        return detections


def draw_preview(frame: Frame, width: int, height: int) -> np.ndarray:
    """Downscaled copy of the frame with the detection boxes drawn, for the viewer."""
    src_h, src_w = frame.rgb.shape[:2]
    rows = np.linspace(0, src_h - 1, height).astype(int)
    cols = np.linspace(0, src_w - 1, width).astype(int)
    image = frame.rgb[rows][:, cols].copy()
    green = np.array([40, 230, 80], dtype=np.uint8)
    for det in frame.detections:
        x0, y0, x1, y1 = det["bbox"]
        c0, c1 = int(x0 * (width - 1)), int(x1 * (width - 1))
        r0, r1 = int(y0 * (height - 1)), int(y1 * (height - 1))
        image[r0:r0 + 2, c0:c1 + 1] = green
        image[max(r1 - 1, 0):r1 + 1, c0:c1 + 1] = green
        image[r0:r1 + 1, c0:c0 + 2] = green
        image[r0:r1 + 1, max(c1 - 1, 0):c1 + 1] = green
    # Crosshair at the image center: where center_on_target steers toward.
    cy, cx = height // 2, width // 2
    image[cy, cx - 6:cx + 7] = 255
    image[cy - 6:cy + 7, cx] = 255
    return image
