"""Autonomous behaviors and the framework that runs them."""

from robot_arm.autonomy import behaviors  # noqa: F401 - registers built-in behaviors
from robot_arm.autonomy.behavior import (
    Behavior,
    BehaviorContext,
    BehaviorError,
    available_behaviors,
    create_behavior,
    register_behavior,
)

__all__ = [
    "Behavior",
    "BehaviorContext",
    "BehaviorError",
    "available_behaviors",
    "create_behavior",
    "register_behavior",
]
