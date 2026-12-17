"""Built-in behaviors.

Importing a behavior module runs its ``@register_behavior`` decorator, which
is what makes it available by name. **When you add a behavior file, import
it here.**
"""

from robot_arm.autonomy.behaviors import center_on_target, scan

__all__ = ["center_on_target", "scan"]
