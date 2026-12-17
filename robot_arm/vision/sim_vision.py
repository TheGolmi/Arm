"""Fake camera + detector for development without the Pi hardware.

This is a tiny *closed-loop* simulation, not just random boxes: it reads the
arm's current joint angles, works out where the (arm-mounted) camera is
pointing, and reports where a moving virtual target would appear in the
image. So if an autonomous behavior turns the base toward the target, the
simulated detection really does move toward the image center. You can
develop and tune tracking behaviors on your laptop.

Deliberate simplifications (it's a teaching tool, not a physics engine):

* Only two joints steer the camera: ``pan_joint`` (base, left/right) and
  ``tilt_joint`` (wrist, up/down). Shoulder and elbow are ignored.
* Pinhole-ish mapping: an angle error of one field-of-view equals a shift of
  one image width. Real lenses aren't linear at the edges.
* The target periodically disappears for a moment, so you can test "target
  lost" handling.

Sign convention (matches the default ``pan_sign``/``tilt_sign`` = +1 in
arm.yaml): increasing the pan joint angle moves the view toward targets
that were on the right of the image; increasing the tilt joint moves it
toward targets that were above center. On the real arm this depends on how
the servos are mounted, which is why those signs are configurable.
"""

from __future__ import annotations

import math
import threading
import time
from collections.abc import Callable

from robot_arm.util.latest_value import LatestValue
from robot_arm.vision.pipeline import FpsMeter
from robot_arm.vision.types import BoundingBox, Detection, VisionResult

#: Camera Module 3 (standard lens) field of view in degrees.
HFOV_DEG = 66.0
VFOV_DEG = 41.0


class SimulatedVision:
    """Publishes synthetic ``VisionResult``s at camera rate."""

    def __init__(
        self,
        joint_angles: Callable[[], tuple[float, ...] | None],
        pan_joint: int,
        tilt_joint: int,
        home_pose: tuple[float, ...],
        label: str = "person",
        fps: float = 30.0,
        hidden_every_s: float = 15.0,
        hidden_for_s: float = 1.5,
    ) -> None:
        """
        Args:
            joint_angles: callable returning the arm's current angles
                (the app passes a lambda reading the link's telemetry).
            pan_joint, tilt_joint: indexes of the joints that aim the camera.
            home_pose: at these angles the camera looks straight at the
                center of the target's path.
            label: class name to report for the target.
        """
        self.results: LatestValue[VisionResult] = LatestValue()
        self._joint_angles = joint_angles
        self._pan = pan_joint
        self._tilt = tilt_joint
        self._home = home_pose
        self._label = label
        self._period = 1.0 / fps
        self._hidden_every_s = hidden_every_s
        self._hidden_for_s = hidden_for_s
        self._thread: threading.Thread | None = None
        self._stop = threading.Event()

    @property
    def running(self) -> bool:
        return self._thread is not None and self._thread.is_alive()

    def start(self) -> None:
        self._stop.clear()
        self._thread = threading.Thread(target=self._run, name="sim-vision", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=1.0)

    def target_direction(self, t: float) -> tuple[float, float]:
        """Target's (azimuth, elevation) in degrees relative to the home view.

        A slow Lissajous figure: wanders ±40° left/right and ±15° up/down.
        """
        return 40.0 * math.sin(0.25 * t), 15.0 * math.sin(0.17 * t + 1.0)

    def _run(self) -> None:
        start = time.monotonic()
        fps = FpsMeter()
        frame_id = 0
        while not self._stop.wait(self._period):
            now = time.monotonic()
            t = now - start
            frame_id += 1
            detections: tuple[Detection, ...] = ()
            angles = self._joint_angles()
            hidden = (t % self._hidden_every_s) > (self._hidden_every_s - self._hidden_for_s)
            if angles is not None and not hidden:
                detection = self._project(angles, t)
                if detection is not None:
                    detections = (detection,)
            self.results.set(
                VisionResult(
                    frame_id=frame_id,
                    timestamp=now,
                    detections=detections,
                    inference_ms=8.0,  # a plausible Hailo-8L number
                    fps=fps.tick(now),
                )
            )

    def _project(self, angles: tuple[float, ...], t: float) -> Detection | None:
        azimuth, elevation = self.target_direction(t)
        camera_pan = angles[self._pan] - self._home[self._pan]
        camera_tilt = angles[self._tilt] - self._home[self._tilt]
        cx = 0.5 + (azimuth - camera_pan) / HFOV_DEG
        cy = 0.5 - (elevation - camera_tilt) / VFOV_DEG  # image y points down
        if not (0.0 < cx < 1.0 and 0.0 < cy < 1.0):
            return None  # outside the field of view
        half_w, half_h = 0.08, 0.18
        bbox = BoundingBox(
            max(cx - half_w, 0.0), max(cy - half_h, 0.0),
            min(cx + half_w, 1.0), min(cy + half_h, 1.0),
        )
        return Detection(label=self._label, class_id=0, score=0.87, bbox=bbox)
