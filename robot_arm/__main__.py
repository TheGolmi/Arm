"""Allows ``python -m robot_arm``. All the real work is in ``app.main``."""

from robot_arm.app import main

raise SystemExit(main())
