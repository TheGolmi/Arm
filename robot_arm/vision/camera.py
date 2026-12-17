"""Raspberry Pi Camera Module 3 via picamera2 / libcamera.

We ask the camera for **two simultaneous streams** from the same sensor
readout, scaled by the Pi's ISP hardware at no CPU cost:

* ``main``  - full resolution (e.g. 1280x720). Only used for the optional
  browser preview, where people want a nice picture.
* ``lores`` - exactly the neural network's input size (e.g. 640x640).
  Scaling in hardware saves resizing each frame in Python.

Both streams cover the same field of view, so a normalized coordinate means
the same point in either. (The 640x640 lores image is squashed horizontally
compared with 16:9 main. YOLO copes fine, and normalized coordinates map
back correctly.)

Color-order gotcha: picamera2 names formats by libcamera's convention,
which is the reverse of numpy's byte order. ``"BGR888"`` gives numpy
arrays in **R, G, B** order, which is what the Hailo YOLO models expect.
(Some official examples use ``"RGB888"``, i.e. B,G,R bytes; detection still
mostly works because red/blue swaps matter little for most classes.)
"""

from __future__ import annotations

import logging
from typing import Any

from robot_arm.config import CameraConfig

log = logging.getLogger(__name__)

#: Main stream: 32-bit with padding byte - what the JPEG encoder and
#: OpenCV drawing are happiest with.
MAIN_FORMAT = "XRGB8888"
#: lores stream: numpy R,G,B order (see module docstring).
LORES_FORMAT = "BGR888"


class PiCamera:
    """Owns the Picamera2 instance and its configuration."""

    def __init__(self, cfg: CameraConfig, lores_size: tuple[int, int]) -> None:
        self._cfg = cfg
        self._lores_size = lores_size
        self._picam2: Any = None

    @property
    def picam2(self) -> Any:
        """The underlying ``Picamera2`` object (for the video stream)."""
        if self._picam2 is None:
            raise RuntimeError("camera not started")
        return self._picam2

    def start(self) -> None:
        # Lazy imports: only available on the Pi (apt: python3-picamera2).
        from libcamera import Transform, controls
        from picamera2 import Picamera2

        picam2 = Picamera2()
        config = picam2.create_video_configuration(
            main={"size": tuple(self._cfg.main_size), "format": MAIN_FORMAT},
            lores={"size": self._lores_size, "format": LORES_FORMAT},
            transform=Transform(hflip=self._cfg.hflip, vflip=self._cfg.vflip),
            controls={"FrameRate": self._cfg.framerate},
        )
        picam2.configure(config)
        if self._cfg.autofocus:
            try:
                # The camera is on a moving arm, so distance changes constantly.
                picam2.set_controls({"AfMode": controls.AfModeEnum.Continuous})
            except Exception:  # older cameras (v1/v2/HQ) have no autofocus
                log.warning("camera does not support autofocus; continuing without it")
        picam2.start()
        self._picam2 = picam2
        log.info(
            "camera started: main %s, lores %s @ %d fps",
            self._cfg.main_size, self._lores_size, self._cfg.framerate,
        )

    def capture_lores(self) -> Any:
        """Block until the next frame and return the lores image as numpy."""
        return self.picam2.capture_array("lores")

    def stop(self) -> None:
        if self._picam2 is not None:
            try:
                self._picam2.stop()
                self._picam2.close()
            finally:
                self._picam2 = None
                log.info("camera stopped")
