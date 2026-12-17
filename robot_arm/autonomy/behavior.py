"""The plug-in interface for autonomous behaviors.

A *behavior* is the "brain" in autonomous mode: several times a second the
supervisor hands it a snapshot of the world (``BehaviorContext``) and asks
"what should the arm do next?". The behavior answers with a
``MotionCommand`` (go here) or ``None`` (do nothing this time).

The key design rule: **behaviors decide, they never act.**
    A behavior never touches the serial link, the state machine or the
    camera. It returns an *intention*, and the supervisor validates it
    (limits, speed, state, mode) and carries it out. So:

    * Safety lives in one place. A buggy behavior can't bypass the limits,
      can't move the arm while it's faulted, and can't keep moving after an
      e-stop, because it has no way to talk to the hardware.
    * Behaviors are easy to test: build a context, call ``step()``, assert
      on the returned command. No threads, hardware or sleeps.
    * If ``step()`` raises, the supervisor catches it and faults cleanly
      (BEHAVIOR_ERROR) instead of crashing the program.

Writing your own behavior (the whole recipe)
--------------------------------------------
1. Create ``robot_arm/autonomy/behaviors/my_behavior.py``::

       @register_behavior("my_behavior")
       class MyBehavior(Behavior):
           requires_vision = True

           def __init__(self, speed_dps: float = 30.0) -> None:
               self.speed_dps = speed_dps

           def step(self, ctx: BehaviorContext) -> MotionCommand | None:
               ...

2. Import it in ``robot_arm/autonomy/behaviors/__init__.py``.
3. (Optional) add parameters under ``autonomy.behaviors.my_behavior`` in
   arm.yaml. They're passed to ``__init__`` as keyword arguments.
4. In the shell: ``behavior my_behavior`` then ``mode auto``.

The ``@register_behavior`` decorator is the "plugin registry" pattern: each
behavior adds itself to a lookup table when its module is imported, so no
central list needs editing.
"""

from __future__ import annotations

import inspect
from abc import ABC, abstractmethod
from collections.abc import Callable, Mapping, Sequence
from dataclasses import dataclass
from typing import Any, ClassVar, TypeVar

from robot_arm.config import JointConfig
from robot_arm.motion.planner import MotionCommand
from robot_arm.vision.types import VisionResult


class BehaviorError(Exception):
    """A behavior couldn't be created or failed while running."""


@dataclass(frozen=True)
class BehaviorContext:
    """Read-only snapshot of the world, given to ``Behavior.step()``.

    Everything a behavior may base its decision on is in here. Because it's
    a frozen snapshot, the world can't change halfway through a decision.
    """

    now: float  # time.monotonic() of this step
    dt: float  # seconds since the previous step (0 on the first)
    joint_angles: tuple[float, ...]  # current commanded angles, from telemetry
    commanded_target: tuple[float, ...] | None  # where the last move is heading
    is_moving: bool  # a move is still in progress
    vision: VisionResult | None  # newest vision result (may be None)
    vision_is_new: bool  # True if ``vision`` hasn't been seen by a previous step
    joints: Sequence[JointConfig]  # names, limits, speeds

    def joint_index(self, name: str) -> int:
        for i, joint in enumerate(self.joints):
            if joint.name == name:
                return i
        raise BehaviorError(f"unknown joint {name!r}")


class Behavior(ABC):
    """Base class for autonomous behaviors.

    Lifecycle (all called on the supervisor thread)::

        __init__(**params)    when the operator enters autonomous mode
        on_start(ctx)         once, just before the first step
        step(ctx)             repeatedly, at autonomy.rate_hz
        on_stop()             once, when leaving autonomous mode for any
                              reason (operator, fault, e-stop, shutdown)
    """

    #: Registry name, filled in by ``@register_behavior``.
    name: ClassVar[str] = "unnamed"

    #: If True, the supervisor refuses to start this behavior without a
    #: working vision system, and stops it if vision goes stale.
    requires_vision: ClassVar[bool] = True

    def on_start(self, ctx: BehaviorContext) -> None:  # noqa: B027 - optional hook
        """Optional: initialise state from the first context."""

    @abstractmethod
    def step(self, ctx: BehaviorContext) -> MotionCommand | None:
        """Decide what to do now. Return ``None`` to leave the arm alone."""

    def on_stop(self) -> None:  # noqa: B027 - optional hook
        """Optional: clean up."""


# ---------------------------------------------------------------------------
# Registry
# ---------------------------------------------------------------------------

_REGISTRY: dict[str, type[Behavior]] = {}

B = TypeVar("B", bound=type[Behavior])


def register_behavior(name: str) -> Callable[[B], B]:
    """Class decorator that makes a behavior available by ``name``."""

    def decorator(cls: B) -> B:
        if name in _REGISTRY and _REGISTRY[name] is not cls:
            raise BehaviorError(f"two behaviors registered as {name!r}")
        cls.name = name
        _REGISTRY[name] = cls
        return cls

    return decorator


def available_behaviors() -> dict[str, str]:
    """Registered behavior names -> first line of their docstring."""
    summaries: dict[str, str] = {}
    for name, cls in sorted(_REGISTRY.items()):
        doc = inspect.getdoc(cls) or ""
        summaries[name] = doc.splitlines()[0] if doc else ""
    return summaries


def behavior_class(name: str) -> type[Behavior]:
    try:
        return _REGISTRY[name]
    except KeyError:
        known = ", ".join(sorted(_REGISTRY)) or "(none)"
        raise BehaviorError(f"unknown behavior {name!r}; available: {known}") from None


def create_behavior(name: str, params: Mapping[str, Any] | None = None) -> Behavior:
    """Instantiate a registered behavior with parameters from the config.

    Raises:
        BehaviorError: unknown name, or parameters the constructor rejects
            (e.g. a typo in arm.yaml).
    """
    cls = behavior_class(name)
    try:
        return cls(**dict(params or {}))
    except TypeError as exc:
        raise BehaviorError(f"bad parameters for behavior {name!r}: {exc}") from exc
