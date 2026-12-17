"""Scripted motion for the person walking around the room.

The person is a MuJoCo *mocap* body: physics doesn't push it around; we set
its position every step. Each mode is a tiny state machine of its own.

* ``patrol``  walk left and right across the room, pausing at each end. One
  end is behind the cabinet, so the camera loses sight of the person there.
* ``wander``  stroll between random points in front of the arm.
* ``stop``    stand still wherever they are.
* ``hidden``  step out of the room entirely (nothing to detect).
"""

from __future__ import annotations

import math
import random

#: Where the person may walk (x forward from the arm, y to its left), metres.
AREA_X = (1.8, 3.4)
AREA_Y = (-1.9, 1.9)
PATROL_X = 2.6
PATROL_Y = (-2.2, 1.7)
PATROL_PAUSE_S = 1.5
HIDDEN_POSITION = (0.0, 0.0, -10.0)  # under the floor: invisible to the camera


class PersonMover:
    def __init__(self, mode: str = "patrol", speed_mps: float = 0.6, seed: int = 1) -> None:
        self.mode = mode
        self.speed_mps = speed_mps
        self.x, self.y = PATROL_X, 0.0
        self._goal: tuple[float, float] = (PATROL_X, PATROL_Y[1])
        self._pause_left_s = 0.0
        self._rng = random.Random(seed)

    def set_mode(self, mode: str) -> None:
        self.mode = mode
        self._pause_left_s = 0.0
        if mode == "patrol":
            self._goal = (PATROL_X, PATROL_Y[1] if self.y < 0 else PATROL_Y[0])
        elif mode == "wander":
            self._goal = self._random_point()

    def place(self, x: float, y: float) -> None:
        """Teleport and stand still (``target at X Y``)."""
        self.x, self.y = x, y
        self.mode = "stop"

    def step(self, dt: float) -> None:
        if self.mode in ("stop", "hidden"):
            return
        if self._pause_left_s > 0.0:
            self._pause_left_s -= dt
            return
        gx, gy = self._goal
        dx, dy = gx - self.x, gy - self.y
        distance = math.hypot(dx, dy)
        stride = self.speed_mps * dt
        if distance <= stride:
            self.x, self.y = gx, gy
            self._next_goal()
        else:
            self.x += dx / distance * stride
            self.y += dy / distance * stride

    def pose(self) -> tuple[tuple[float, float, float], tuple[float, float, float, float]]:
        """MuJoCo position and orientation (w, x, y, z quaternion), facing the arm."""
        if self.mode == "hidden":
            return HIDDEN_POSITION, (1.0, 0.0, 0.0, 0.0)
        # The model faces -x at zero rotation; turning it by atan2(y, x) about
        # z makes it face the arm at the origin.
        yaw = math.atan2(self.y, self.x)
        return (self.x, self.y, 0.0), (math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2))

    def describe(self) -> str:
        if self.mode == "hidden":
            return "hidden"
        return f"{self.mode} at x={self.x:.2f} y={self.y:+.2f} m"

    def _next_goal(self) -> None:
        if self.mode == "patrol":
            self._pause_left_s = PATROL_PAUSE_S
            self._goal = (PATROL_X, PATROL_Y[0] if self._goal[1] > 0 else PATROL_Y[1])
        else:
            self._pause_left_s = self._rng.uniform(0.0, 2.0)
            self._goal = self._random_point()

    def _random_point(self) -> tuple[float, float]:
        return self._rng.uniform(*AREA_X), self._rng.uniform(*AREA_Y)
