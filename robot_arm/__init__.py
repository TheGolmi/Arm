"""Control software for a 4-DOF servo robot arm.

System overview (see docs/ARCHITECTURE.md for the full picture)::

    Raspberry Pi 5 (this package)                     Arduino (firmware/)
    ┌──────────────────────────────────────┐          ┌────────────────────────┐
    │ interface/  shell over SSH           │          │ smooth servo motion    │
    │ core/       supervisor + state mach. │  USB     │ hard joint limits      │
    │ motion/     limit + speed checks     │◄────────►│ watchdog               │
    │ hardware/   serial protocol + link   │  serial  │ telemetry @ 20 Hz      │
    │ vision/     Pi Cam 3 + Hailo NPU     │          └────────────────────────┘
    │ autonomy/   pluggable behaviors      │
    └──────────────────────────────────────┘

Sub-packages are layered: lower layers (util, hardware, vision, motion) never
import from higher ones (core, autonomy, interface). That keeps each piece
testable on its own and prevents circular imports.
"""

__version__ = "0.1.0"
