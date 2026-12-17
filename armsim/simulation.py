"""The simulator's main loop: runs the world in real time and wires it up.

    robot program                                simulator (this process)
    ─────────────                                ────────────────────────
    SerialTransport ── /tmp/armsim/ttyACM0 ──► VirtualSerialPort ─► SimArduino (real firmware)
                                                                         │ servo pulses
                                                                         ▼
                                                                  World (MuJoCo physics)
                                                                         │ rendered frames
    SimCameraClient ◄── /tmp/armsim/camera.sock ── FrameServer ◄── CameraSensor

Why one thread does almost everything
-------------------------------------
Physics, the firmware, the serial port and rendering all run on the thread
that calls ``run()``. Like the robot program's Supervisor, this is the
"single writer" design: only one thread ever touches the simulation state,
so there are no locks to forget. Other threads (the console, socket
clients) ask for things through ``call()``, which runs a function on the
simulation thread between steps. OpenGL also requires it: a rendering
context belongs to the thread that created it.

Real time
---------
The robot program measures time with the wall clock (timeouts, heartbeats),
so the simulation must keep pace with it: each pass of the loop runs as many
1 ms physics steps as wall-clock time has passed. If a pass takes too long
(slow rendering, say), the next pass runs extra steps to catch up. If the
computer can't keep up at all, the simulator skips camera frames first, and
as a last resort lets simulated time fall behind (counted as a "slip").
"""

from __future__ import annotations

import fcntl
import logging
import queue
import threading
import time
from collections.abc import Callable
from concurrent.futures import Future
from typing import Any, TypeVar

import mujoco
import numpy as np

from armsim.arduino import BoardState, SimArduino
from armsim.camera import CameraSensor, Frame, draw_preview
from armsim.config import TARGET_MODES, SimConfig
from armsim.firmware import build_firmware
from armsim.frame_server import FrameServer
from armsim.serial_port import VirtualSerialPort
from armsim.world import World

log = logging.getLogger(__name__)
T = TypeVar("T")

#: If the simulation falls this far behind the wall clock, give up catching up.
MAX_LAG_US = 250_000
#: Render a camera frame only if the simulation is at most this far behind.
CAMERA_LAG_BUDGET_US = 30_000
VIEWER_HZ = 60.0
MONITOR_PERIOD_US = 50_000
#: A servo this far from its commanded angle for this long gets reported.
STALL_ERROR_DEG = 5.0
STALL_TIME_S = 0.5
PREVIEW_SIZE = (320, 180)


class SimulationError(RuntimeError):
    pass


class Simulation:
    def __init__(
        self,
        cfg: SimConfig,
        *,
        viewer: bool = True,
        camera: bool | None = None,
        on_event: Callable[[str], None] | None = None,
    ) -> None:
        self.cfg = cfg
        self._use_viewer = viewer
        self._use_camera = cfg.camera.enabled if camera is None else camera
        self._print = on_event or print
        self._commands: queue.Queue[tuple[Callable[[], Any], Future[Any]]] = queue.Queue()
        self._stop = threading.Event()
        #: Set once the loop is running (tests wait for it).
        self.ready = threading.Event()

        # Fail fast, before opening any window: compile the firmware, load the model.
        library = build_firmware(cfg.sketch_dir)
        self.world = World(cfg)
        self.board = SimArduino(library, cfg.board.baud, cfg.board.bootloader_s, self.event)
        self.port = VirtualSerialPort(cfg.serial_link)
        self.frames = FrameServer(cfg.camera_socket) if self._use_camera else None

        self.sim_us = 0
        self.slips = 0
        self.real_time_factor = 1.0
        self.camera_fps = 0.0
        self._last_frame: Frame | None = None
        self._connected = False
        self._contacts: set[tuple[str, str]] = set()
        self._stall_since: dict[int, float] = {}
        self._stall_reported: set[int] = set()
        self._lock_file: Any = None

    # ------------------------------------------------------------- thread-safe API

    def call(self, fn: Callable[[], T], timeout: float = 5.0) -> T:
        """Run ``fn`` on the simulation thread and return its result."""
        future: Future[T] = Future()
        self._commands.put((fn, future))
        return future.result(timeout)

    def stop(self) -> None:
        self._stop.set()

    def event(self, message: str) -> None:
        """Report something that happened (printed above the console prompt)."""
        log.debug(message)
        self._print(f"[{self.sim_us / 1e6:8.2f} s] {message}")

    # -------------------------------------------------------------------- main loop

    def run(self) -> None:
        """Run until ``stop()`` (or the viewer window is closed). Blocks."""
        self._acquire_run_dir()
        camera: CameraSensor | None = None
        viewer: Any = None
        try:
            if self._use_camera:
                camera = self._make_camera()
            if self._use_viewer:
                viewer = self._make_viewer()
            self.port.plug_in()
            if self.frames is not None:
                self.frames.start()
            self.board.power_on(0)
            self.ready.set()
            self._loop(camera, viewer)
        finally:
            if viewer is not None:
                viewer.close()
            if camera is not None:
                camera.close()
            if self.frames is not None:
                self.frames.stop()
            self.port.close()
            self._release_run_dir()

    def _loop(self, camera: CameraSensor | None, viewer: Any) -> None:
        world, board, port = self.world, self.board, self.port
        pins = [servo.pin for servo in self.cfg.servos]
        dt_us = round(world.dt * 1_000_000)
        frame_period_us = round(1_000_000 / self.cfg.camera.fps)
        next_frame_us = 0
        next_monitor_us = 0
        next_viewer_wall = 0.0
        frame_seq = 0
        frames_this_second = 0
        rtf_wall, rtf_sim = time.monotonic(), 0

        wall_start = time.monotonic()
        while not self._stop.is_set():
            if viewer is not None and not viewer.is_running():
                self.event("viewer closed; stopping the simulation")
                break
            self._run_commands()

            # How far should simulated time have got by now?
            target_us = round((time.monotonic() - wall_start) * 1_000_000)
            if target_us - self.sim_us > MAX_LAG_US:
                # Can't keep up (or the process was paused): let time slip.
                wall_start += (target_us - self.sim_us) / 1_000_000
                target_us = self.sim_us
                self.slips += 1
                if self.slips in (1, 10, 100) or self.slips % 1000 == 0:
                    self.event(f"simulation fell behind real time (slip #{self.slips})")

            self._check_connection()
            incoming = port.read()
            if incoming:
                board.host_write(incoming)

            # Physics + firmware, one millisecond at a time.
            while self.sim_us + dt_us <= target_us:
                self.sim_us += dt_us
                board.step(self.sim_us)
                world.step([board.pulse_us(pin) for pin in pins])
            port.write(board.take_output())

            # Camera.
            if camera is not None and self.sim_us >= next_frame_us:
                next_frame_us = max(next_frame_us + frame_period_us, self.sim_us)
                if target_us - self.sim_us <= CAMERA_LAG_BUDGET_US:
                    frame_seq += 1
                    frame = camera.capture(world.data, frame_seq)
                    self._last_frame = frame
                    if self.frames is not None:
                        self.frames.publish(frame)
                    frames_this_second += 1

            if self.sim_us >= next_monitor_us:
                next_monitor_us = self.sim_us + MONITOR_PERIOD_US
                self._monitor()

            now = time.monotonic()
            if now - rtf_wall >= 1.0:
                self.real_time_factor = (self.sim_us - rtf_sim) / 1e6 / (now - rtf_wall)
                self.camera_fps = frames_this_second / (now - rtf_wall)
                rtf_wall, rtf_sim, frames_this_second = now, self.sim_us, 0

            if viewer is not None and now >= next_viewer_wall:
                next_viewer_wall = now + 1.0 / VIEWER_HZ
                self._update_viewer(viewer)

            # Sleep until the next physics step is due.
            due = wall_start + (self.sim_us + dt_us) / 1_000_000
            pause = due - time.monotonic()
            if pause > 0:
                time.sleep(min(pause, 0.002))

    def _run_commands(self) -> None:
        while True:
            try:
                fn, future = self._commands.get_nowait()
            except queue.Empty:
                return
            if not future.set_running_or_notify_cancel():
                continue
            try:
                future.set_result(fn())
            except Exception as exc:
                future.set_exception(exc)

    def _check_connection(self) -> None:
        connected = self.port.client_connected
        if connected == self._connected:
            return
        self._connected = connected
        if connected:
            self.event("robot program opened the serial port")
            if self.cfg.board.reset_on_connect and self.board.state is not BoardState.OFF:
                self.board.reset(self.sim_us, reason="auto-reset (serial port opened)")
        else:
            self.event("robot program closed the serial port")

    # ---------------------------------------------------------------- monitoring

    def _monitor(self) -> None:
        """Report collisions and servos that can't reach their targets."""
        contacts = self.world.arm_contacts()
        for a, b in sorted(contacts - self._contacts):
            self.event(f"CONTACT: {a} touches {b}")
        for a, b in sorted(self._contacts - contacts):
            self.event(f"contact ended: {a} / {b}")
        self._contacts = contacts

        now = self.world.time_s
        for i, joint in enumerate(self.world.joint_states()):
            error = (
                abs(joint.commanded_deg - joint.actual_deg)
                if joint.commanded_deg is not None else 0.0
            )
            if error > STALL_ERROR_DEG:
                since = self._stall_since.setdefault(i, now)
                if now - since >= STALL_TIME_S and i not in self._stall_reported:
                    self._stall_reported.add(i)
                    self.event(
                        f"SERVO '{joint.name}' is {error:.1f} deg away from its commanded angle "
                        f"(blocked or overloaded? load {joint.load:.0%})"
                    )
            elif error < STALL_ERROR_DEG / 2:
                self._stall_since.pop(i, None)
                if i in self._stall_reported:
                    self._stall_reported.discard(i)
                    self.event(f"servo '{joint.name}' reached its commanded angle again")

    # -------------------------------------------------------------- fault injection
    # These run on the simulation thread: call them through ``call()``.

    def press_reset(self) -> None:
        self.board.reset(self.sim_us, reason="reset button pressed")

    def unplug_usb(self) -> None:
        """Pull the USB cable: the port disappears and the Uno loses power."""
        self.port.unplug()
        self.board.power_off()
        self.event("USB cable unplugged")

    def plug_usb(self) -> None:
        self.port.plug_in()
        self.board.power_on(self.sim_us)
        self.event(f"USB cable plugged in: {self.cfg.serial_link} -> {self.port.device}")

    def freeze_firmware(self, seconds: float) -> None:
        self.board.freeze(self.sim_us, seconds)

    def set_camera(self, on: bool) -> None:
        if self.frames is None:
            raise SimulationError("the camera is disabled (--no-camera)")
        self.frames.enabled = on
        self.event(f"camera {'on' if on else 'OFF: no more frames'}")

    def push(self, joint: str, torque_nm: float, seconds: float) -> None:
        names = self.world.joint_names
        if joint not in names:
            raise SimulationError(f"no joint '{joint}'; joints: {', '.join(names)}")
        self.world.push(names.index(joint), torque_nm, seconds)
        self.event(f"pushing {joint} with {torque_nm:+.2f} N*m for {seconds:.1f} s")

    def set_payload(self, kilograms: float) -> None:
        self.world.set_payload(kilograms)
        link = self.cfg.arm.payload_body or self.cfg.camera.mount_body
        self.event(f"payload on {link}: {kilograms:.3f} kg")

    def target(self, words: list[str]) -> str:
        person = self.world.person
        if not words:
            return person.describe()
        if words[0] in TARGET_MODES:
            person.set_mode(words[0])
        elif words[0] == "at" and len(words) == 3:
            person.place(float(words[1]), float(words[2]))
        elif words[0] == "speed" and len(words) == 2:
            person.speed_mps = float(words[1])
        else:
            raise SimulationError(
                f"usage: target [{'|'.join(TARGET_MODES)}] | target at X Y | target speed M_PER_S"
            )
        return person.describe()

    def objects_report(self) -> str:
        """The configured objects and where they are now (`objects` command)."""
        states = self.world.object_states()
        if not states:
            return "No objects configured (add them under `objects:` in sim_world.yaml)."
        lines = ["Object        detected as     where (x, y, z in metres)"]
        for o in states:
            x, y, z = o.position
            kind = "" if o.movable else "  (fixed)"
            lines.append(f"{o.name:<13} {o.label or '-':<15} {x:6.2f} {y:6.2f} {z:6.2f}{kind}")
        return "\n".join(lines)

    def place_object(self, name: str, x: float, y: float, z: float | None = None) -> None:
        try:
            self.world.place(name, x, y, z)
        except ValueError as exc:
            raise SimulationError(str(exc)) from None
        where = f"({x:.2f}, {y:.2f}" + (f", {z:.2f})" if z is not None else ")")
        self.event(f"placed {name} at {where}")

    def describe(self) -> str:
        """Multi-line status report (the console's `status` command)."""
        cfg, board, port = self.cfg, self.board, self.port
        lines = [
            f"Simulation  t={self.sim_us / 1e6:.1f} s, {self.real_time_factor:.2f}x real time, "
            f"{self.slips} slip(s)",
            f"Serial      {cfg.serial_link} -> {port.device or '(unplugged)'}, robot program "
            f"{'CONNECTED' if self._connected else 'not connected'}",
            f"Arduino     {board.state.value}, firmware {board.firmware_version} state "
            f"{board.firmware_state}, {board.boots} boot(s), {board.rx_overflow_bytes} byte(s) "
            f"lost to RX overflow, deepest TX backlog {board.tx_backlog_max} B",
        ]
        if self.frames is not None:
            lines.append(
                f"Camera      {'on' if self.frames.enabled else 'OFF'}, {self.camera_fps:.1f} fps, "
                f"{self.frames.clients} client(s)"
            )
        else:
            lines.append("Camera      disabled")
        lines.append(f"Person      {self.world.person.describe()}")
        if self.world.object_states():
            where = ", ".join(
                f"{o.name} ({o.position[0]:.2f}, {o.position[1]:.2f}, {o.position[2]:.2f})"
                for o in self.world.object_states()
            )
            lines.append(f"Objects     {where}")
        if self.world.payload_kg:
            lines.append(f"Payload     {self.world.payload_kg:.3f} kg")
        joints = self.world.joint_states()
        w = max(10, *(len(j.name) for j in joints))  # URDF joint names can be long
        lines.append(f"{'Joint':<{w}} pin  pulse    commanded  actual   error   load")
        for j in joints:
            if j.commanded_deg is None:
                lines.append(f"{j.name:<{w}} {j.pin:>3}  (none)   limp       {j.actual_deg:6.1f}")
            else:
                lines.append(
                    f"{j.name:<{w}} {j.pin:>3}  {j.pulse_us:4d} us  {j.commanded_deg:7.1f}  "
                    f"{j.actual_deg:7.1f}  {j.actual_deg - j.commanded_deg:+6.1f}  {j.load:5.0%}"
                )
        contacts = ", ".join(f"{a}/{b}" for a, b in sorted(self._contacts)) or "none"
        lines.append(f"Contacts    {contacts}")
        if self._last_frame is not None:
            seen = ", ".join(
                f"{d['label']} {d['score']:.2f}" for d in self._last_frame.detections
            ) or "nothing"
            lines.append(f"Detections  {seen}")
        return "\n".join(lines)

    # --------------------------------------------------------------- setup helpers

    def _acquire_run_dir(self) -> None:
        """Refuse to run twice on the same run_dir (both would fight over it)."""
        self.cfg.run_dir.mkdir(parents=True, exist_ok=True)
        lock = open(self.cfg.run_dir / ".lock", "w")  # noqa: SIM115 (held for the whole run)
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            lock.close()
            raise SimulationError(
                f"another simulator is already running with run_dir {self.cfg.run_dir}"
            ) from None
        self._lock_file = lock

    def _release_run_dir(self) -> None:
        if self._lock_file is not None:
            self._lock_file.close()
            self._lock_file = None

    def _make_camera(self) -> CameraSensor:
        try:
            return CameraSensor(
                self.world.model, self.cfg.camera, self.cfg.detection, self.world.scene.labels
            )
        except Exception as exc:
            raise SimulationError(
                f"could not create an OpenGL context to render the camera ({exc}).\n"
                "Without a display (e.g. over SSH) run with MUJOCO_GL=egl, or start with "
                "--no-camera for manual control only."
            ) from exc

    def _make_viewer(self) -> Any:
        import mujoco.viewer  # needs a display; imported only when used

        try:
            viewer = mujoco.viewer.launch_passive(
                self.world.model, self.world.data, show_left_ui=False, show_right_ui=False
            )
        except Exception as exc:
            raise SimulationError(
                f"could not open the 3-D viewer window ({exc}). Use --headless without a display."
            ) from exc
        with viewer.lock():
            # Start behind and to the left of the arm, looking out into the room.
            viewer.cam.lookat[:] = (0.9, -0.1, 0.95)
            viewer.cam.distance = 2.2
            viewer.cam.azimuth = 330.0
            viewer.cam.elevation = -18.0
        return viewer

    def _update_viewer(self, viewer: Any) -> None:
        board = self.board
        program = "connected" if self._connected else "not connected"
        state = board.state.value
        if board.state is BoardState.RUNNING:
            state += f" ({board.firmware_state})"
        labels = "Arduino\nRobot program\nSim time\nCamera"
        camera = (
            f"{self.camera_fps:.0f} fps" if self.frames is not None and self.frames.enabled
            else "off"
        )
        values = (
            f"{state}\n{program}\n{self.sim_us / 1e6:.1f} s ({self.real_time_factor:.2f}x)\n"
            f"{camera}"
        )
        viewer.set_texts(
            (mujoco.mjtFontScale.mjFONTSCALE_150, mujoco.mjtGridPos.mjGRID_TOPLEFT, labels, values)
        )
        # Picture-in-picture: what the arm's camera sees, with detection boxes.
        # Bottom-left, where the default view shows only floor.
        viewport = viewer.viewport
        if self._last_frame is not None and viewport is not None:
            w, h = PREVIEW_SIZE
            if viewport.width > w + 20 and viewport.height > h + 20:
                rect = mujoco.MjrRect(10, 10, w, h)
                viewer.set_images((rect, draw_preview(self._last_frame, w, h)))
        # Draw the camera's line of sight into the 3-D scene.
        start, end = self.world.camera_ray(self.cfg.camera.name, 3.0)
        with viewer.lock():
            scene = viewer.user_scn
            scene.ngeom = 0
            geom = scene.geoms[0]
            mujoco.mjv_initGeom(
                geom, mujoco.mjtGeom.mjGEOM_LINE, np.zeros(3), np.zeros(3), np.eye(3).ravel(),
                np.array([1.0, 0.2, 0.2, 0.6], dtype=np.float32),
            )
            mujoco.mjv_connector(geom, mujoco.mjtGeom.mjGEOM_LINE, 2.0, start, end)
            scene.ngeom = 1
        viewer.sync()
