"""A physics model of a hobby servo: pulse width in, torque out.

A hobby servo is a small DC motor, a gearbox, a potentiometer that measures
the output angle, and a control chip. Every 20 ms it receives a pulse; the
pulse WIDTH says which angle to hold (e.g. 500 us = 0 deg, 2500 us = 180 deg).
The chip compares that with the potentiometer and drives the motor toward it.

Two things about real servos shape the arm's behavior, and both are modeled:

1. **It's a closed loop inside the servo, but open loop for the Arduino.**
   The Arduino never learns the actual angle. Telemetry reports what it
   *commanded*; if the arm is blocked or overloaded, the real angle differs
   and nobody on the Arduino or the Pi can tell. The simulator CAN tell (it
   knows the physics), and shows the difference in its ``status`` command.

2. **A DC motor's torque falls as it speeds up.** At stall (not moving) it
   gives its full rated torque; at its "no-load speed" it gives none. So a
   servo has a top speed (an MG996R does about 60 deg in 0.15 s) and slows
   down under load. Modeled as the classic motor line::

        torque = stall_torque * (drive - speed / no_load_speed)

   where ``drive`` (-1..1) is how hard the control chip pushes: proportional
   to the angle error within a few degrees of the target, full power beyond,
   with a little derivative braking so it settles without ringing.

With no pulses (detached, or the Arduino resetting) the motor is off and the
servo is limp: only the gearbox friction (``frictionloss`` in the MJCF)
resists gravity.
"""

from __future__ import annotations

import math
from dataclasses import dataclass


@dataclass(frozen=True)
class ServoSpec:
    """Physical properties of one servo. Defaults: MG996R-class at 6 V."""

    stall_torque_nm: float = 1.0
    no_load_speed_dps: float = 400.0
    #: The pulse widths at which THIS servo actually sits at 0 and 180 degrees.
    #: If these differ from the firmware's calibration (config.h), the arm
    #: ends up slightly off target, as with a real uncalibrated servo.
    pulse_at_0_us: float = 500.0
    pulse_at_180_us: float = 2500.0
    #: Pulse-width changes smaller than this are ignored (servo spec sheet).
    deadband_us: float = 4.0
    #: Angle error (degrees) at which the control chip reaches full power.
    proportional_band_deg: float = 3.0
    #: Derivative braking: degrees of "virtual error" per deg/s of speed.
    derivative_s: float = 0.02


class ServoModel:
    """Turns the pulse an Arduino pin sends into a joint torque."""

    def __init__(self, spec: ServoSpec) -> None:
        self.spec = spec
        self._us_per_deg = (spec.pulse_at_180_us - spec.pulse_at_0_us) / 180.0
        self._deadband_deg = spec.deadband_us / abs(self._us_per_deg)
        #: Latest values, for display: commanded angle and motor drive (-1..1).
        self.commanded_deg: float | None = None
        self.drive = 0.0

    def commanded_angle(self, pulse_us: float) -> float:
        """The angle a pulse asks this servo for."""
        return (pulse_us - self.spec.pulse_at_0_us) / self._us_per_deg

    def torque(self, pulse_us: float, angle_deg: float, speed_dps: float) -> float:
        """Output torque in N*m for the current pulse, angle and speed.

        Args:
            pulse_us: pulse width the Arduino is sending; 0 = no pulses.
            angle_deg: the servo's actual angle (from the physics).
            speed_dps: the servo's actual speed in degrees per second.
        """
        spec = self.spec
        if pulse_us <= 0.0:
            # No signal: the chip switches the motor off and the servo goes limp.
            self.commanded_deg = None
            self.drive = 0.0
            return 0.0

        target_deg = self.commanded_angle(pulse_us)
        self.commanded_deg = target_deg
        error = target_deg - angle_deg
        if abs(error) <= self._deadband_deg / 2:
            error = 0.0  # "close enough": the chip stops pushing
        drive = (error - spec.derivative_s * speed_dps) / spec.proportional_band_deg
        drive = max(-1.0, min(1.0, drive))
        self.drive = drive

        torque = spec.stall_torque_nm * (drive - speed_dps / spec.no_load_speed_dps)
        # The motor current, and so the torque, can't exceed the stall value.
        return max(-spec.stall_torque_nm, min(spec.stall_torque_nm, torque))


def deg_to_rad(value: float) -> float:
    return value * math.pi / 180.0
