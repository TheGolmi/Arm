"""Everything that talks to (or pretends to be) the Arduino.

* ``protocol``      - pure message encoding/decoding (no I/O)
* ``transport``     - the byte pipe interface + the real serial implementation
* ``arduino_link``  - threads, sequence numbers, ACK matching, telemetry
* ``sim_arduino``   - a software Arduino for laptop development and tests
"""

from robot_arm.hardware.arduino_link import (
    ArduinoLink,
    CommandRejected,
    CommandTimeout,
    HandshakeInfo,
    LinkError,
)
from robot_arm.hardware.protocol import Command, FirmwareFault, FirmwareState, Telemetry
from robot_arm.hardware.sim_arduino import SimulatedArduino
from robot_arm.hardware.transport import SerialTransport, Transport, TransportError

__all__ = [
    "ArduinoLink",
    "Command",
    "CommandRejected",
    "CommandTimeout",
    "FirmwareFault",
    "FirmwareState",
    "HandshakeInfo",
    "LinkError",
    "SerialTransport",
    "SimulatedArduino",
    "Telemetry",
    "Transport",
    "TransportError",
]
