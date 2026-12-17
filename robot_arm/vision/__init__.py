"""Camera capture and object detection.

Hardware-specific modules (``camera``, ``detector``) import picamera2 lazily
inside functions, so everything here can be imported on any machine.
"""

from robot_arm.vision.pipeline import VisionPipeline, VisionSource
from robot_arm.vision.sim_vision import SimulatedVision
from robot_arm.vision.types import BoundingBox, Detection, VisionResult

__all__ = [
    "BoundingBox",
    "Detection",
    "SimulatedVision",
    "VisionPipeline",
    "VisionResult",
    "VisionSource",
]
