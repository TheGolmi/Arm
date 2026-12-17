"""Compile the real Arduino firmware for the PC and load it into the simulator.

This is "firmware in the loop": the simulator runs *your* sketch
(``firmware/arm_firmware``), not a Python imitation of it. Any bug in the
sketch's parsing, state machine, limits or watchdog shows up in simulation
exactly as it would on the Uno (minus the AVR-specific differences listed in
``firmware_host/Arduino.h``).

How it works:

1. ``build_firmware`` compiles the sketch + the shim headers in
   ``firmware_host/`` into a shared library with the PC's C++ compiler. The
   result is cached by a hash of every source file, so it only rebuilds when
   you edit the firmware.
2. ``FirmwareInstance`` loads a private copy of that library with ``ctypes``.
   Each copy has its own global variables, so a new instance is a genuine
   power-on reset (every global back to its initial value).
"""

from __future__ import annotations

import ctypes
import hashlib
import logging
import os
import shutil
import subprocess
import tempfile
import uuid
from pathlib import Path

log = logging.getLogger(__name__)

SHIM_DIR = Path(__file__).resolve().parent / "firmware_host"

#: Flags shared by every build. ``-include Arduino.h`` mimics the Arduino IDE,
#: which silently adds that include to the top of every .ino file.
#: ``-fvisibility=hidden`` keeps the sketch's own functions private, so only
#: the ``fw_*`` API in sim_bridge.cpp is visible to Python.
CXXFLAGS = (
    "-std=gnu++11", "-O1", "-g", "-fPIC", "-shared", "-fvisibility=hidden",
    "-Wall", "-Wextra", "-include", "Arduino.h",
)


class FirmwareBuildError(RuntimeError):
    """The sketch didn't compile (the message includes the compiler output)."""


def find_compiler() -> str:
    """The C++ compiler to use: ``$CXX``, else g++, else clang++."""
    for candidate in (os.environ.get("CXX"), "g++", "clang++", "c++"):
        if candidate and shutil.which(candidate):
            return candidate
    raise FirmwareBuildError(
        "no C++ compiler found. The simulator compiles the real Arduino firmware "
        "for your PC; install one with:  sudo apt install g++"
    )


def default_cache_dir() -> Path:
    base = os.environ.get("XDG_CACHE_HOME") or str(Path.home() / ".cache")
    return Path(base) / "armsim"


def sketch_files(sketch_dir: Path) -> tuple[Path, list[Path], list[Path]]:
    """Return (the .ino, the .cpp files, the .h files) of a sketch folder.

    Mirrors what the Arduino IDE compiles: the one .ino plus every .cpp in
    the same folder.
    """
    inos = sorted(sketch_dir.glob("*.ino"))
    if len(inos) != 1:
        raise FirmwareBuildError(
            f"expected exactly one .ino file in {sketch_dir}, found {len(inos)}"
        )
    return inos[0], sorted(sketch_dir.glob("*.cpp")), sorted(sketch_dir.glob("*.h"))


def build_firmware(
    sketch_dir: Path, cache_dir: Path | None = None, compiler: str | None = None
) -> Path:
    """Compile the sketch into a shared library (cached); return its path."""
    sketch_dir = sketch_dir.resolve()
    ino, cpps, headers = sketch_files(sketch_dir)
    bridge = SHIM_DIR / "sim_bridge.cpp"
    shim_headers = sorted(SHIM_DIR.glob("*.h"))
    compiler = compiler or find_compiler()

    # Cache key: everything that affects the output.
    digest = hashlib.sha256()
    digest.update(compiler.encode())
    digest.update(" ".join(CXXFLAGS).encode())
    for path in [ino, *cpps, *headers, bridge, *shim_headers]:
        digest.update(path.name.encode())
        digest.update(path.read_bytes())
    cache_dir = cache_dir or default_cache_dir()
    output = cache_dir / f"libarmfw-{digest.hexdigest()[:16]}.so"
    if output.exists():
        return output

    cache_dir.mkdir(parents=True, exist_ok=True)
    tmp = output.with_suffix(f".{os.getpid()}.tmp")
    cmd = [
        compiler, *CXXFLAGS, "-I", str(SHIM_DIR), "-I", str(sketch_dir),
        "-x", "c++", str(ino), *map(str, cpps), str(bridge), "-o", str(tmp),
    ]
    log.info("compiling firmware for the simulator: %s", " ".join(cmd))
    result = subprocess.run(cmd, capture_output=True, text=True)
    if result.returncode != 0:
        raise FirmwareBuildError(
            f"the firmware in {sketch_dir} did not compile:\n{result.stderr.strip()}"
        )
    if result.stderr.strip():
        # Warnings matter in firmware; show them instead of hiding them in a log.
        log.warning("compiler warnings for the firmware:\n%s", result.stderr.strip())
    os.replace(tmp, output)  # atomic: a half-written library is never used
    return output


class FirmwareInstance:
    """One running copy of the firmware ("one power-on").

    All calls must come from the simulation thread; the firmware, like a real
    microcontroller, is single-threaded.
    """

    TX_CHUNK = 4096

    def __init__(self, library: Path) -> None:
        # Load a private COPY. Loading the same file twice would return the
        # already-loaded library, globals and all, which is no reset at all.
        fd, copy = tempfile.mkstemp(prefix=f"armfw-{uuid.uuid4().hex[:8]}-", suffix=".so")
        os.close(fd)
        try:
            shutil.copyfile(library, copy)
            self._lib = ctypes.CDLL(copy)
        finally:
            os.unlink(copy)  # the loaded mapping stays valid after unlinking

        lib = self._lib
        lib.fw_set_micros.argtypes = [ctypes.c_ulonglong]
        lib.fw_set_micros.restype = None
        lib.fw_setup.restype = None
        lib.fw_loop.restype = None
        lib.fw_rx_push.argtypes = [ctypes.c_char_p, ctypes.c_int]
        lib.fw_rx_push.restype = ctypes.c_int
        lib.fw_rx_space.restype = ctypes.c_int
        lib.fw_tx_pending.restype = ctypes.c_int
        lib.fw_tx_dropped.restype = ctypes.c_ulong
        lib.fw_tx_pop.argtypes = [ctypes.c_char_p, ctypes.c_int]
        lib.fw_tx_pop.restype = ctypes.c_int
        lib.fw_pin_pulse_us.argtypes = [ctypes.c_int]
        lib.fw_pin_pulse_us.restype = ctypes.c_int
        lib.fw_num_pins.restype = ctypes.c_int
        self._tx_buffer = ctypes.create_string_buffer(self.TX_CHUNK)
        self.num_pins = int(lib.fw_num_pins())

    def set_time_us(self, micros: int) -> None:
        self._lib.fw_set_micros(micros)

    def setup(self) -> None:
        self._lib.fw_setup()

    def loop(self) -> None:
        self._lib.fw_loop()

    def rx_push(self, data: bytes) -> int:
        """Put bytes into the 64-byte receive buffer; returns how many fit."""
        return int(self._lib.fw_rx_push(data, len(data))) if data else 0

    def rx_space(self) -> int:
        return int(self._lib.fw_rx_space())

    def tx_pending(self) -> int:
        """Bytes the firmware has written that haven't gone out yet."""
        return int(self._lib.fw_tx_pending())

    def tx_pop(self, max_bytes: int) -> bytes:
        count = int(self._lib.fw_tx_pop(self._tx_buffer, min(max_bytes, self.TX_CHUNK)))
        return self._tx_buffer.raw[:count]

    def pin_pulse_us(self, pin: int) -> int:
        """Pulse width the firmware is sending on ``pin`` (0 = no pulses)."""
        return int(self._lib.fw_pin_pulse_us(pin))
