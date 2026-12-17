"""The Supervisor: the one place where decisions about the arm are made.

If you read one file in this project, read this one.

What it does
------------
The supervisor runs a fixed-rate loop (50 Hz by default). Every tick:

    1. process requests       operator commands from the shell (queue)
    2. check health           telemetry fresh? Arduino OK? move overdue? vision alive?
    3. run the state handler  e.g. _tick_moving: "has the move finished?"
    4. run autonomy           if AUTONOMOUS: ask the behavior what to do next
    5. send heartbeat         PING so the Arduino's watchdog knows we're alive
    6. publish status         frozen SystemStatus snapshot for other threads

The single-writer rule
----------------------
The state machine, the control mode, the active move and the active
behavior are only ever read or changed **on this thread**. Other threads
talk to the supervisor through exactly three doors:

* ``submit(request)``: queue a request; receive a Future of a CommandResult.
* ``emergency_stop()``: the one exception, see below.
* ``status``: read the latest published ``SystemStatus`` snapshot.

With one writer there are no data races on state, and no locks in the
decision logic. Every decision is made from a consistent view of the world.

Emergency stop takes a shortcut
-------------------------------
A normal request waits in the queue until the next tick (up to 20 ms), and
initialization can block the thread for seconds. For an e-stop that's too
slow, so ``emergency_stop()`` writes ESTOP to the serial port *immediately
from the calling thread*. The Arduino halts right away, and the state
bookkeeping follows through the queue in the normal way. The safety action
comes first; the paperwork can wait.

Heartbeats prove the right thing
--------------------------------
The Arduino stops the arm if it hears nothing from the Pi for 0.5 s. The
PING that feeds that watchdog is sent *from this loop*, not from a separate
timer thread. If the supervisor hangs (deadlock, infinite loop), the
heartbeats stop and the arm stops. A dedicated heartbeat thread would keep
reporting "all is well" while the brain was frozen.
"""

from __future__ import annotations

import logging
import queue
import threading
import time
from collections.abc import Callable
from concurrent.futures import Future
from dataclasses import dataclass

from robot_arm.autonomy.behavior import (
    Behavior,
    BehaviorContext,
    BehaviorError,
    behavior_class,
    create_behavior,
)
from robot_arm.config import ArmConfig
from robot_arm.core.faults import Fault, FaultCode
from robot_arm.core.requests import (
    CommandResult,
    GotoPoseRequest,
    JogRequest,
    MoveRequest,
    Request,
    ResetRequest,
    SelectBehaviorRequest,
    SetModeRequest,
    ShutdownRequest,
    StopRequest,
)
from robot_arm.core.state_machine import StateMachine
from robot_arm.core.states import (
    ACTIVE_STATES,
    ALLOWED_TRANSITIONS,
    LATCHED_STATES,
    MOTION_STATES,
    ArmState,
    ControlMode,
)
from robot_arm.core.status import SystemStatus
from robot_arm.hardware.arduino_link import ArduinoLink, CommandRejected, HandshakeInfo, LinkError
from robot_arm.hardware.protocol import Command, FirmwareFault, FirmwareState, Telemetry
from robot_arm.motion.planner import MotionError, MotionPlanner, PlannedMove
from robot_arm.util.latest_value import LatestValue
from robot_arm.util.loop_timer import LoopTimer
from robot_arm.vision.pipeline import VisionSource

log = logging.getLogger(__name__)


# ---------------------------------------------------------------------------
# Internal helper types
# ---------------------------------------------------------------------------


class _InitError(Exception):
    """Initialization failed; carries the fault code to latch."""

    def __init__(self, code: FaultCode, message: str) -> None:
        super().__init__(message)
        self.code = code
        self.message = message


class _InitAbortedByEStop(Exception):
    """An e-stop arrived while initialization was blocking."""


@dataclass(frozen=True)
class _EmergencyStop:
    """Queued by ``emergency_stop()`` after the ESTOP was already sent."""

    reason: str


@dataclass
class _QueuedRequest:
    request: Request | _EmergencyStop
    future: Future[CommandResult]


@dataclass(frozen=True)
class _ActiveMove:
    """The move we're waiting on, and when to give up waiting."""

    seq: int
    plan: PlannedMove
    deadline: float  # time.monotonic() after which -> MOTION_TIMEOUT


# ---------------------------------------------------------------------------
# The Supervisor
# ---------------------------------------------------------------------------


class Supervisor:
    """Owns the arm's state machine and runs the main control loop."""

    def __init__(
        self,
        config: ArmConfig,
        link: ArduinoLink,
        vision: VisionSource | None = None,
    ) -> None:
        self._cfg = config
        self._link = link
        self._vision = vision
        self._planner = MotionPlanner(config.joints, config.motion)

        # --- state owned by the supervisor thread (single writer) ---
        self._fsm: StateMachine[ArmState] = StateMachine(
            ArmState.INITIALIZING, ALLOWED_TRANSITIONS
        )
        self._mode = ControlMode.MANUAL
        self._fault: Fault | None = None
        self._firmware: HandshakeInfo | None = None
        self._active_move: _ActiveMove | None = None
        self._commanded_target: tuple[float, ...] | None = None
        self._selected_behavior: str | None = config.autonomy.default_behavior
        self._behavior: Behavior | None = None
        self._last_behavior_step = 0.0
        self._last_vision_version = 0
        self._last_heartbeat = 0.0

        # --- cross-thread plumbing ---
        self._requests: queue.Queue[_QueuedRequest] = queue.Queue()
        #: Set the instant emergency_stop() is called (from any thread) so
        #: long-running work on this thread can bail out early.
        self._estop_flag = threading.Event()
        self._stop = threading.Event()
        self._timer = LoopTimer(config.supervisor.rate_hz, name="supervisor")
        self._thread = threading.Thread(target=self._run, name="supervisor", daemon=True)

        #: Newest status snapshot. Read this from any thread.
        self.status: LatestValue[SystemStatus] = LatestValue()

        # "What do I do each tick in state X?" Using a dict instead of a long
        # if/elif chain makes it obvious that every state has exactly one
        # handler (and a missing one fails loudly with a KeyError).
        self._state_handlers: dict[ArmState, Callable[[float], None]] = {
            ArmState.INITIALIZING: self._tick_initializing,
            ArmState.HOMING: self._tick_homing,
            ArmState.READY: self._tick_ready,
            ArmState.MOVING: self._tick_moving,
            ArmState.FAULT: self._tick_latched,
            ArmState.ESTOPPED: self._tick_latched,
            ArmState.SHUTTING_DOWN: self._tick_latched,
        }

    # =====================================================================
    # Public API: safe to call from any thread
    # =====================================================================

    @property
    def config(self) -> ArmConfig:
        return self._cfg

    @property
    def running(self) -> bool:
        return self._thread.is_alive()

    def start(self) -> None:
        """Start the control loop. The first tick begins INITIALIZING."""
        self._publish_status()
        self._thread.start()

    def submit(self, request: Request) -> Future[CommandResult]:
        """Queue a request. The returned Future resolves to a CommandResult."""
        future: Future[CommandResult] = Future()
        if not self._thread.is_alive():
            future.set_result(CommandResult.rejected("supervisor is not running"))
        else:
            self._requests.put(_QueuedRequest(request, future))
        return future

    def request(self, request: Request, timeout: float = 10.0) -> CommandResult:
        """``submit()`` and wait for the answer (convenience for the shell)."""
        try:
            return self.submit(request).result(timeout=timeout)
        except TimeoutError:
            return CommandResult.rejected("no answer from the supervisor (busy initializing?)")

    def emergency_stop(self, reason: str = "operator e-stop") -> None:
        """Halt the arm immediately. Callable from any thread, at any time."""
        self._estop_flag.set()
        try:
            self._link.send(Command.ESTOP)  # straight to the hardware
        except LinkError as exc:
            log.error("could not send ESTOP to the Arduino: %s", exc)
        log.warning("EMERGENCY STOP: %s", reason)
        # Now let the supervisor thread do the state bookkeeping.
        self._requests.put(_QueuedRequest(_EmergencyStop(reason), Future()))

    def wait_for_state(self, state: ArmState, timeout: float) -> bool:
        """Block until the published status shows ``state`` (used by tests)."""
        deadline = time.monotonic() + timeout
        version = 0
        while True:
            status, version = self.status.wait_newer(
                version, max(0.0, deadline - time.monotonic())
            )
            if status is not None and status.state is state:
                return True
            if time.monotonic() >= deadline:
                return False

    def shutdown(self, timeout: float | None = None) -> None:
        """Park the arm, stop the loop, close the link. Blocks until done."""
        if timeout is None:
            timeout = self._cfg.shutdown.park_timeout_s + 5.0
        if self._thread.is_alive():
            self.submit(ShutdownRequest())
            self._thread.join(timeout)
            if self._thread.is_alive():
                log.error("supervisor did not stop within %.0f s; forcing e-stop", timeout)
                self.emergency_stop("shutdown timed out")
                self._stop.set()
                self._thread.join(2.0)
        self._link.close()

    # =====================================================================
    # The loop
    # =====================================================================

    def _run(self) -> None:
        log.info("supervisor running at %.0f Hz", self._cfg.supervisor.rate_hz)
        while not self._stop.is_set():
            try:
                self._tick()
            except Exception as exc:
                # A bug in our own code must not leave the arm uncontrolled.
                # Latch a fault (which stops motion) and keep the loop alive
                # so heartbeats, status and `reset` keep working.
                log.exception("unexpected error in supervisor tick")
                self._enter_fault(FaultCode.INTERNAL_ERROR, f"{type(exc).__name__}: {exc}")
            self._publish_status()
            if self._stop.is_set():
                break  # don't count the (deliberately slow) shutdown tick as an overrun
            self._timer.sleep(self._stop)

        self._reject_queued_requests("supervisor has shut down")
        self._publish_status()
        log.info("supervisor stopped")

    def _tick(self) -> None:
        now = time.monotonic()
        self._process_requests(now)
        if self._stop.is_set():
            return  # a ShutdownRequest was just handled

        if self._fsm.state in ACTIVE_STATES:
            self._check_health(now)

        # Look the state up again: requests or health checks may have changed it.
        self._state_handlers[self._fsm.state](now)
        self._send_heartbeat(now)

    # =====================================================================
    # State handlers (one per state, called every tick)
    # =====================================================================

    def _tick_initializing(self, now: float) -> None:
        # Initialization *blocks* this thread for up to a few seconds
        # (waiting for the Arduino to boot, the handshake...). That's a
        # deliberate trade-off: written as straight-line code, the sequence
        # is easy to read. It's safe because nothing can move during it: no
        # MOVE is sent until HOMING, and e-stop has its own fast path.
        try:
            self._initialize()
        except _InitAbortedByEStop:
            return  # the queued e-stop request is handled on the next tick
        except _InitError as exc:
            self._enter_fault(exc.code, exc.message)
            return
        except LinkError as exc:
            self._enter_fault(FaultCode.HANDSHAKE_FAILED, str(exc))
            return
        finally:
            self._timer.reset()  # the long pause was intentional, not an overrun

        assert self._firmware is not None
        self._fsm.transition(ArmState.HOMING, f"firmware {self._firmware.firmware_version} OK")
        try:
            self._start_move(
                self._cfg.home_pose,
                self._cfg.motion.homing_speed_dps,
                clamp=False,
                now=time.monotonic(),
                reason="homing",
            )
        except (MotionError, LinkError) as exc:
            self._enter_fault(self._fault_code_for_link(exc), f"could not start homing: {exc}")

    def _tick_homing(self, now: float) -> None:
        if self._move_finished():
            self._clear_move()
            self._fsm.transition(ArmState.READY, "home pose reached")

    def _tick_ready(self, now: float) -> None:
        if self._mode is ControlMode.AUTONOMOUS:
            self._step_behavior(now)

    def _tick_moving(self, now: float) -> None:
        if self._move_finished():
            self._clear_move()
            self._fsm.transition(ArmState.READY, "move complete")
        if self._mode is ControlMode.AUTONOMOUS:
            self._step_behavior(now)

    def _tick_latched(self, now: float) -> None:
        """FAULT / ESTOPPED: hold still and wait for an operator ``reset``."""

    # =====================================================================
    # Initialization
    # =====================================================================

    def _initialize(self) -> None:
        """Connect, verify the firmware and attach the servos.

        Raises:
            _InitError / LinkError on failure, _InitAbortedByEStop on e-stop.
        """
        cfg, link = self._cfg, self._link
        self._firmware = None
        self._clear_move()

        if not link.connected:
            log.info("opening serial link to %s", cfg.serial.port)
            try:
                link.open()
            except LinkError as exc:
                raise _InitError(FaultCode.COMM_LOST, f"cannot open serial port: {exc}") from exc
            # Opening the port toggles the DTR line, which resets an Uno.
            # Its bootloader then listens for ~1-2 s before our sketch runs,
            # and anything we send in that window is swallowed. So wait for
            # the sketch's BOOT line before saying HELLO.
            if link.wait_for_boot(cfg.serial.boot_wait_s) is None:
                log.info("no BOOT within %.1f s (board may not auto-reset); continuing",
                         cfg.serial.boot_wait_s)
        link.discard_boot_events()  # a BOOT from before this point isn't "unexpected"

        try:
            info = link.handshake(cfg.serial.handshake_timeout_s)
        except LinkError as exc:
            raise _InitError(FaultCode.HANDSHAKE_FAILED, f"no valid reply to HELLO: {exc}") from exc
        # A BOOT that arrived before the handshake's reply came from the very
        # boot we just shook hands with, so it isn't an "unexpected reset".
        # (Serial is ordered: BOOT is sent at startup, before any reply.)
        link.discard_boot_events()
        self._verify_firmware(info)
        self._firmware = info
        log.info("firmware %s, %d joints, limits verified", info.firmware_version, info.num_joints)

        # CLEAR removes a latched ESTOP/FAULT inside the firmware, which is
        # exactly what must NOT happen if the operator just hit e-stop.
        # Check right before (and the e-stop handler re-sends ESTOP to close
        # the tiny window in between).
        self._abort_if_estopped()
        link.command(Command.CLEAR)
        self._abort_if_estopped()

        version_before = link.telemetry.version
        link.command(Command.ATTACH)
        # Wait until telemetry *from after the ATTACH* confirms the servos
        # are live. An older frame (still saying DETACHED) could otherwise
        # trip the health check on the very first HOMING tick.
        if not self._wait_for_telemetry(
            version_before,
            lambda t: t.state in (FirmwareState.READY, FirmwareState.MOVING),
            timeout=cfg.safety.telemetry_timeout_s * 2,
        ):
            raise _InitError(FaultCode.COMM_TIMEOUT, "no telemetry confirming ATTACH")

    def _verify_firmware(self, info: HandshakeInfo) -> None:
        """Refuse to run against firmware that disagrees with arm.yaml."""
        cfg = self._cfg
        try:
            major = int(info.firmware_version.split(".")[0])
        except ValueError:
            raise _InitError(
                FaultCode.CONFIG_MISMATCH, f"unparseable firmware version {info.firmware_version!r}"
            ) from None
        if major != cfg.firmware.expected_major_version:
            raise _InitError(
                FaultCode.CONFIG_MISMATCH,
                f"firmware {info.firmware_version} is major version {major}, "
                f"expected {cfg.firmware.expected_major_version}: re-flash the Arduino",
            )
        if info.num_joints != cfg.num_joints:
            raise _InitError(
                FaultCode.CONFIG_MISMATCH,
                f"firmware has {info.num_joints} joints, arm.yaml has {cfg.num_joints}",
            )
        tolerance = 0.05
        for joint, limit in zip(cfg.joints, info.limits, strict=True):
            too_wide = (
                joint.min_deg < limit.min_deg - tolerance
                or joint.max_deg > limit.max_deg + tolerance
            )
            if too_wide:
                raise _InitError(
                    FaultCode.CONFIG_MISMATCH,
                    f"joint '{joint.name}': arm.yaml range [{joint.min_deg}, {joint.max_deg}] "
                    f"exceeds firmware hard limits [{limit.min_deg}, {limit.max_deg}]",
                )
        self._verify_rest_pose(info)

    def _verify_rest_pose(self, info: HandshakeInfo) -> None:
        """Check the firmware's power-up pose is where shutdown leaves the arm.

        ATTACH makes each servo hold the firmware's rest angle, and a hobby
        servo gets there at FULL speed from wherever it really is. Shutdown
        parks the arm and lets it go limp, so the next power-up finds it in
        the park pose. If the firmware's rest pose differs, the arm would
        lurch on every startup, so refuse to attach rather than lurch.
        """
        cfg = self._cfg
        rest = tuple(limit.rest_deg for limit in info.limits)
        if cfg.shutdown.park_pose is None:
            log.info("no park pose configured; the firmware assumes the arm powers up at %s", rest)
            return
        park = cfg.poses[cfg.shutdown.park_pose]
        for joint, park_deg, rest_deg in zip(cfg.joints, park, rest, strict=True):
            if abs(park_deg - rest_deg) > 0.5:
                raise _InitError(
                    FaultCode.CONFIG_MISMATCH,
                    f"joint '{joint.name}': the firmware's rest angle ({rest_deg:.1f}, restDeg "
                    f"in config.h) differs from the park pose in arm.yaml ({park_deg:.1f}); "
                    "the arm would jump at startup. Make them match and re-flash.",
                )

    def _abort_if_estopped(self) -> None:
        if self._estop_flag.is_set():
            raise _InitAbortedByEStop()

    def _wait_for_telemetry(
        self, after_version: int, predicate: Callable[[Telemetry], bool], timeout: float
    ) -> bool:
        deadline = time.monotonic() + timeout
        version = after_version
        while (remaining := deadline - time.monotonic()) > 0:
            telemetry, version = self._link.telemetry.wait_newer(version, remaining)
            if telemetry is not None and version > after_version and predicate(telemetry):
                return True
        return False

    # =====================================================================
    # Health monitoring
    # =====================================================================

    def _check_health(self, now: float) -> None:
        """Detect problems while the arm is active. The first problem found wins.

        Order matters: we check the most fundamental things first. If the
        link is dead, every later check would fail too, and we want the
        fault to name the root cause, not a symptom.
        """
        link = self._link
        if not link.connected:
            self._enter_fault(FaultCode.COMM_LOST, link.failure_reason or "serial link closed")
            return

        if link.pop_boot_event() is not None:
            self._enter_fault(
                FaultCode.ARDUINO_RESET,
                "Arduino rebooted unexpectedly (usually a servo power brownout). Its servos "
                "are limp: move the arm to its park pose by hand before 'reset', or it will "
                "jump there",
            )
            return

        telemetry = link.telemetry.get()
        age = now - telemetry.received_at if telemetry is not None else float("inf")
        if telemetry is None or age > self._cfg.safety.telemetry_timeout_s:
            self._enter_fault(FaultCode.COMM_TIMEOUT, f"no telemetry for {age:.2f} s")
            return

        if telemetry.state is FirmwareState.ESTOP:
            # We didn't ask for this, so something else stopped the arm, e.g.
            # a hardware e-stop button you might wire to the Arduino later.
            self._handle_estop("Arduino reported ESTOP")
            return
        if telemetry.state is FirmwareState.FAULT or telemetry.fault is not FirmwareFault.NONE:
            self._enter_fault(FaultCode.ARDUINO_FAULT, f"firmware fault: {telemetry.fault.name}")
            return
        if telemetry.state is FirmwareState.DETACHED:
            self._enter_fault(FaultCode.ARDUINO_FAULT, "servos detached unexpectedly")
            return

        move = self._active_move
        if move is not None and now > move.deadline:
            self._enter_fault(
                FaultCode.MOTION_TIMEOUT,
                f"move seq {move.seq} planned for {move.plan.duration_s:.1f} s hasn't finished",
            )
            return

        # Not a fault: losing vision makes autonomy unsafe, but the arm
        # itself is fine. Degrade gracefully instead of latching a fault
        # that would need a reset and a re-home.
        behavior = self._behavior
        if behavior is not None and behavior.requires_vision and not self._vision_healthy(now):
            log.warning("vision lost: leaving AUTONOMOUS mode")
            self._stop_behavior("vision lost")
            self._halt_motion()

    def _vision_healthy(self, now: float) -> bool:
        if self._vision is None or not self._vision.running:
            return False
        result = self._vision.results.get()
        return result is not None and now - result.timestamp < self._cfg.safety.vision_timeout_s

    # =====================================================================
    # Faults and stops
    # =====================================================================

    def _enter_fault(self, code: FaultCode, message: str) -> None:
        """Stop everything and latch a fault until the operator resets."""
        fault = Fault(code, message)
        state = self._fsm.state
        if state in (ArmState.FAULT, ArmState.ESTOPPED, ArmState.SHUTTING_DOWN):
            # Keep the FIRST fault. The first one is usually the root cause
            # and the rest are side effects; overwriting it would hide the
            # real problem.
            log.warning("additional problem while %s (not latched): %s", state, fault)
            return
        log.error("FAULT %s", fault)
        self._try_send(Command.STOP)  # best effort; the link may be what failed
        self._stop_behavior("fault")
        self._clear_move()
        self._fault = fault
        self._fsm.transition(ArmState.FAULT, str(fault))

    def _handle_estop(self, reason: str) -> CommandResult:
        if self._fsm.state is ArmState.SHUTTING_DOWN:
            return CommandResult.accepted("already shutting down")
        self._estop_flag.set()
        # Send again: if initialization sent CLEAR just after the first
        # ESTOP went out, this re-latches it.
        self._try_send(Command.ESTOP)
        self._stop_behavior("e-stop")
        self._clear_move()
        if self._fsm.state is not ArmState.ESTOPPED:
            self._fsm.transition(ArmState.ESTOPPED, reason)
        return CommandResult.accepted("EMERGENCY STOP engaged; use 'reset' to recover")

    def _halt_motion(self) -> None:
        """Ask the firmware to freeze in place, and confirm it heard us."""
        if self._active_move is None:
            return
        try:
            self._link.command(Command.STOP)
        except LinkError as exc:
            self._enter_fault(FaultCode.COMM_TIMEOUT, f"STOP was not acknowledged: {exc}")
        # On success the firmware reports moving=0 for the same seq, so the
        # normal completion check returns us to READY on the next tick.

    def _try_send(self, command: Command) -> None:
        """Fire-and-forget; used when we're already handling a failure."""
        try:
            self._link.send(command)
        except LinkError as exc:
            log.debug("could not send %s: %s", command.value, exc)

    @staticmethod
    def _fault_code_for_link(exc: Exception) -> FaultCode:
        if isinstance(exc, CommandRejected):
            return FaultCode.ARDUINO_FAULT
        if isinstance(exc, LinkError):
            return FaultCode.COMM_TIMEOUT
        return FaultCode.INTERNAL_ERROR

    # =====================================================================
    # Motion
    # =====================================================================

    def _start_move(
        self,
        target: tuple[float, ...],
        speed_dps: float | None,
        *,
        clamp: bool,
        now: float,
        reason: str,
    ) -> PlannedMove:
        """Validate, plan and send a move, then track it until it finishes.

        Every move in the system (manual, autonomous, homing, parking) comes
        through here.

        Raises:
            MotionError: the request itself is invalid.
            LinkError: the Arduino refused it (CommandRejected) or didn't answer.
        """
        telemetry = self._link.telemetry.get()
        if telemetry is None:
            raise MotionError("no telemetry from the Arduino yet")
        plan = self._planner.plan(telemetry.angles, target, speed_dps, clamp=clamp)
        seq = self._link.command(Command.MOVE, *plan.target, plan.duration_ms)

        self._active_move = _ActiveMove(
            seq=seq,
            plan=plan,
            deadline=now + plan.duration_s + self._cfg.safety.motion_timeout_margin_s,
        )
        self._commanded_target = plan.target
        if plan.clamped_joints:
            log.debug("clamped %s to joint limits", ", ".join(plan.clamped_joints))
        if self._fsm.state is ArmState.READY:
            self._fsm.transition(ArmState.MOVING, reason)
        # (In MOVING this is a retarget; in HOMING/SHUTTING_DOWN the state stays.)
        return plan

    def _move_finished(self) -> bool:
        """True once the firmware reports our latest move as done.

        WHY compare sequence numbers? Right after we send MOVE, the newest
        telemetry frame may have been sent *before* the Arduino processed it,
        and would say ``moving=0``. Trusting that frame alone, we'd declare
        the move finished before it began. Requiring ``last_move_seq`` to
        equal *our* seq means the frame is guaranteed to describe our move.
        """
        move = self._active_move
        if move is None:
            return True
        telemetry = self._link.telemetry.get()
        return (
            telemetry is not None
            and telemetry.last_move_seq == move.seq
            and not telemetry.moving
        )

    def _clear_move(self) -> None:
        """Forget the active move (it finished, was stopped, or was abandoned)."""
        self._active_move = None
        self._commanded_target = None

    # =====================================================================
    # Autonomy
    # =====================================================================

    def _make_context(self, now: float, dt: float) -> BehaviorContext | None:
        telemetry = self._link.telemetry.get()
        if telemetry is None:
            return None
        vision, version = (
            self._vision.results.get_with_version() if self._vision is not None else (None, 0)
        )
        is_new = version != self._last_vision_version
        self._last_vision_version = version
        return BehaviorContext(
            now=now,
            dt=dt,
            joint_angles=telemetry.angles,
            commanded_target=self._commanded_target,
            is_moving=self._fsm.state is ArmState.MOVING,
            vision=vision,
            vision_is_new=is_new,
            joints=self._cfg.joints,
        )

    def _step_behavior(self, now: float) -> None:
        behavior = self._behavior
        if behavior is None:
            return
        if now - self._last_behavior_step < 1.0 / self._cfg.autonomy.rate_hz:
            return  # autonomy runs slower than the supervisor loop
        dt = now - self._last_behavior_step if self._last_behavior_step else 0.0
        self._last_behavior_step = now

        ctx = self._make_context(now, dt)
        if ctx is None:
            return
        try:
            command = behavior.step(ctx)
        except Exception as exc:
            log.exception("behavior '%s' raised", behavior.name)
            self._enter_fault(
                FaultCode.BEHAVIOR_ERROR, f"'{behavior.name}' raised {type(exc).__name__}: {exc}"
            )
            return
        if command is None:
            return
        try:
            # clamp=True: autonomy is kept inside the limits rather than faulted.
            self._start_move(
                command.target, command.speed_dps,
                clamp=True, now=now, reason=f"behavior '{behavior.name}'",
            )
        except MotionError as exc:
            self._enter_fault(
                FaultCode.BEHAVIOR_ERROR, f"'{behavior.name}' produced an invalid command: {exc}"
            )
        except LinkError as exc:
            self._enter_fault(self._fault_code_for_link(exc), f"autonomous move failed: {exc}")

    def _stop_behavior(self, reason: str) -> None:
        """Stop the active behavior (if any) and return to MANUAL mode."""
        behavior, self._behavior = self._behavior, None
        self._mode = ControlMode.MANUAL
        if behavior is None:
            return
        try:
            behavior.on_stop()
        except Exception:
            log.exception("behavior '%s' on_stop() failed", behavior.name)
        log.info("behavior '%s' stopped (%s); mode is MANUAL", behavior.name, reason)

    # =====================================================================
    # Request handling
    # =====================================================================

    def _process_requests(self, now: float) -> None:
        while not self._stop.is_set():
            try:
                item = self._requests.get_nowait()
            except queue.Empty:
                return
            try:
                result = self._handle_request(item.request, now)
            except Exception as exc:
                item.future.set_result(CommandResult.rejected(f"internal error: {exc}"))
                raise  # _run() turns this into an INTERNAL_ERROR fault
            # Publish BEFORE answering, so whoever receives the result and
            # then reads `status` sees the effect of their own request
            # ("read-your-writes"), not a snapshot from before it.
            self._publish_status()
            item.future.set_result(result)
            log.debug("request %s -> %s", item.request, result)

    def _handle_request(self, request: Request | _EmergencyStop, now: float) -> CommandResult:
        # One case per request type. Anything the operator can ask for is
        # decided here and only here.
        match request:
            case _EmergencyStop(reason=reason):
                return self._handle_estop(reason)
            case StopRequest():
                return self._handle_stop()
            case ResetRequest():
                return self._handle_reset()
            case ShutdownRequest():
                self._shutdown_sequence()
                return CommandResult.accepted("shut down")
            case SetModeRequest(mode=mode):
                return self._handle_set_mode(mode, now)
            case SelectBehaviorRequest(name=name):
                return self._handle_select_behavior(name)
            case MoveRequest(angles=angles, speed_dps=speed):
                return self._manual_move(tuple(angles), speed, now, "move")
            case JogRequest():
                return self._handle_jog(request, now)
            case GotoPoseRequest(pose=pose, speed_dps=speed):
                if pose not in self._cfg.poses:
                    known = ", ".join(sorted(self._cfg.poses))
                    return CommandResult.rejected(f"unknown pose {pose!r}; known poses: {known}")
                return self._manual_move(self._cfg.poses[pose], speed, now, f"goto {pose}")
        return CommandResult.rejected(f"unsupported request {request!r}")

    def _handle_stop(self) -> CommandResult:
        # STOP is never rejected: stopping is never the wrong thing to do.
        was_autonomous = self._mode is ControlMode.AUTONOMOUS
        self._stop_behavior("operator stop")
        self._halt_motion()
        return CommandResult.accepted("stopped" + ("; mode is MANUAL" if was_autonomous else ""))

    def _handle_reset(self) -> CommandResult:
        state = self._fsm.state
        if state not in LATCHED_STATES:
            return CommandResult.rejected(f"nothing to reset (state is {state})")
        cleared = self._fault
        self._estop_flag.clear()
        self._fault = None
        self._fsm.transition(ArmState.INITIALIZING, "operator reset")
        what = f"fault cleared ({cleared.code})" if cleared else "e-stop released"
        return CommandResult.accepted(f"{what}; re-initializing and homing")

    def _handle_set_mode(self, mode: ControlMode, now: float) -> CommandResult:
        if mode is self._mode:
            return CommandResult.accepted(f"already {mode}")

        if mode is ControlMode.MANUAL:
            self._stop_behavior("operator switched to MANUAL")
            self._halt_motion()
            return CommandResult.accepted("MANUAL mode")

        # --- entering AUTONOMOUS: check every precondition first ---
        if self._fsm.state is not ArmState.READY:
            return CommandResult.rejected(
                f"can only enter AUTONOMOUS from READY (state is {self._fsm.state})"
            )
        name = self._selected_behavior
        if name is None:
            return CommandResult.rejected("no behavior selected; use 'behavior <name>'")
        try:
            behavior = create_behavior(name, self._cfg.autonomy.behaviors.get(name, {}))
        except BehaviorError as exc:
            return CommandResult.rejected(str(exc))
        if behavior.requires_vision and not self._vision_healthy(now):
            return CommandResult.rejected(f"'{name}' needs vision, which isn't available")
        ctx = self._make_context(now, 0.0)
        if ctx is None:
            return CommandResult.rejected("no telemetry yet")
        try:
            behavior.on_start(ctx)
        except Exception as exc:
            log.exception("behavior '%s' failed to start", name)
            return CommandResult.rejected(f"'{name}' failed to start: {exc}")

        self._behavior = behavior
        self._mode = ControlMode.AUTONOMOUS
        self._last_behavior_step = 0.0
        log.info("AUTONOMOUS mode: running behavior '%s'", name)
        return CommandResult.accepted(f"AUTONOMOUS mode, running '{name}'")

    def _handle_select_behavior(self, name: str) -> CommandResult:
        if self._mode is ControlMode.AUTONOMOUS:
            return CommandResult.rejected("switch to MANUAL before changing behavior")
        try:
            behavior_class(name)
        except BehaviorError as exc:
            return CommandResult.rejected(str(exc))
        self._selected_behavior = name
        return CommandResult.accepted(f"selected '{name}'; 'mode auto' to start it")

    def _manual_motion_refusal(self) -> CommandResult | None:
        """Why a manual move isn't allowed right now (None = it is allowed)."""
        if self._mode is ControlMode.AUTONOMOUS:
            return CommandResult.rejected("in AUTONOMOUS mode; use 'mode manual' or 'stop' first")
        if self._fsm.state not in MOTION_STATES:
            return CommandResult.rejected(f"cannot move while {self._fsm.state}")
        return None

    def _manual_move(
        self, target: tuple[float, ...], speed_dps: float | None, now: float, reason: str
    ) -> CommandResult:
        if (refusal := self._manual_motion_refusal()) is not None:
            return refusal
        try:
            plan = self._start_move(target, speed_dps, clamp=False, now=now, reason=reason)
        except MotionError as exc:
            return CommandResult.rejected(str(exc))
        except CommandRejected as exc:
            return CommandResult.rejected(str(exc))
        except LinkError as exc:
            self._enter_fault(FaultCode.COMM_TIMEOUT, f"MOVE not acknowledged: {exc}")
            return CommandResult.rejected(str(exc))
        return CommandResult.accepted(f"moving, {plan.duration_s:.1f} s")

    def _handle_jog(self, request: JogRequest, now: float) -> CommandResult:
        if (refusal := self._manual_motion_refusal()) is not None:
            return refusal
        try:
            index = self._cfg.joint_index(request.joint)
        except KeyError as exc:
            return CommandResult.rejected(str(exc.args[0]))
        # Jog relative to where the arm is heading if it's mid-move, so
        # quick repeated jogs add up the way you'd expect.
        telemetry = self._link.telemetry.get()
        if self._fsm.state is ArmState.MOVING and self._commanded_target is not None:
            base = list(self._commanded_target)
        elif telemetry is not None:
            base = list(telemetry.angles)
        else:
            return CommandResult.rejected("no telemetry yet")
        base[index] += request.delta_deg
        return self._manual_move(tuple(base), request.speed_dps, now, f"jog {request.joint}")

    # =====================================================================
    # Shutdown
    # =====================================================================

    def _shutdown_sequence(self) -> None:
        state = self._fsm.state
        log.info("shutdown requested in state %s", state)
        self._stop_behavior("shutdown")
        # Only park from a healthy, moving-capable state. Moving a faulted or
        # e-stopped arm on the way out would defeat the point of the latch.
        can_park = state in MOTION_STATES and not self._estop_flag.is_set()
        self._fsm.transition(ArmState.SHUTTING_DOWN, "operator quit")

        parked = False
        pose_name = self._cfg.shutdown.park_pose
        if can_park and pose_name is not None:
            parked = self._park(self._cfg.poses[pose_name])

        if parked and self._cfg.shutdown.detach_after_park:
            # Detached servos go limp. Only safe because we're resting in the
            # park pose.
            try:
                self._link.command(Command.DETACH)
                log.info("parked and detached servos")
            except LinkError as exc:
                log.warning("DETACH failed: %s", exc)
        elif self._link.connected:
            log.info(
                "servos left holding position; the Arduino watchdog will latch "
                "once heartbeats stop, which is expected"
            )
        self._stop.set()

    def _park(self, pose: tuple[float, ...]) -> bool:
        """Move to ``pose`` and wait. Returns True if it got there cleanly."""
        try:
            plan = self._start_move(
                pose, self._cfg.motion.homing_speed_dps,
                clamp=False, now=time.monotonic(), reason="park",
            )
        except (MotionError, LinkError) as exc:
            log.warning("could not park: %s", exc)
            return False
        log.info("parking (%.1f s)", plan.duration_s)
        deadline = time.monotonic() + min(
            plan.duration_s + self._cfg.safety.motion_timeout_margin_s,
            self._cfg.shutdown.park_timeout_s,
        )
        while time.monotonic() < deadline:
            # We're blocking the loop here, so keep feeding the watchdog
            # ourselves or the Arduino would fault halfway through parking.
            self._send_heartbeat(time.monotonic())
            if self._estop_flag.is_set():
                return False
            if not self._link.connected:
                log.warning("serial link lost while parking")
                return False
            telemetry = self._link.telemetry.get()
            halted = (FirmwareState.ESTOP, FirmwareState.FAULT)
            if telemetry is not None and telemetry.state in halted:
                return False
            if self._move_finished():
                self._clear_move()
                return True
            time.sleep(0.02)
        log.warning("park did not finish in time")
        return False

    # =====================================================================
    # Heartbeat and status
    # =====================================================================

    def _send_heartbeat(self, now: float) -> None:
        if now - self._last_heartbeat < self._cfg.safety.heartbeat_interval_s:
            return
        if self._fsm.state is ArmState.INITIALIZING or not self._link.connected:
            return
        self._last_heartbeat = now
        self._try_send(Command.PING)  # failures surface via the health checks

    def _publish_status(self) -> None:
        now = time.monotonic()
        telemetry = self._link.telemetry.get()
        vision = self._vision.results.get() if self._vision is not None else None
        self.status.set(
            SystemStatus(
                state=self._fsm.state,
                mode=self._mode,
                time_in_state_s=self._fsm.time_in_state(),
                fault=self._fault,
                link_connected=self._link.connected,
                firmware_version=self._firmware.firmware_version if self._firmware else None,
                telemetry=telemetry,
                telemetry_age_s=(now - telemetry.received_at) if telemetry else None,
                commanded_target=self._commanded_target,
                selected_behavior=self._selected_behavior,
                active_behavior=self._behavior.name if self._behavior else None,
                vision_available=self._vision is not None and self._vision.running,
                vision=vision,
                vision_age_s=(now - vision.timestamp) if vision else None,
                loop_overruns=self._timer.overruns,
            )
        )

    def _reject_queued_requests(self, reason: str) -> None:
        while True:
            try:
                item = self._requests.get_nowait()
            except queue.Empty:
                return
            if not item.future.done():
                item.future.set_result(CommandResult.rejected(reason))
