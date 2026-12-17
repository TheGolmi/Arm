"""Configure Python's ``logging`` for the whole application.

Two destinations with different jobs:

* **Log file** (``logs/arm.log``, DEBUG): the complete flight recorder.
  Every state transition, command, fault and warning goes here with a
  millisecond timestamp and the *thread name*. When something goes wrong,
  this is where you find out what happened in which order. Watch it live
  from a second SSH window with ``tail -f logs/arm.log``.
  It rotates at 5 MB so it can never fill the Pi's SD card.

* **Console** (WARNING and above): your interactive shell shares this
  terminal, so only messages that need your attention right now (faults,
  warnings) are printed there.

Every module gets its own logger with ``logging.getLogger(__name__)``.
Because the name is the module path (``robot_arm.core.supervisor``), each
line in the log shows exactly where it came from, and you can turn up
verbosity for one module without drowning in the others.
"""

from __future__ import annotations

import logging
import logging.handlers
import threading
from pathlib import Path

from robot_arm.config import LoggingConfig

FILE_FORMAT = "%(asctime)s.%(msecs)03d %(levelname)-7s [%(threadName)-10s] %(name)s: %(message)s"
CONSOLE_FORMAT = "\n[%(levelname)s] %(message)s"
DATE_FORMAT = "%H:%M:%S"


def setup_logging(cfg: LoggingConfig, console_level: str | None = None) -> Path:
    """Install the file and console handlers on the root logger.

    Args:
        cfg: the ``logging`` section of the config.
        console_level: optional override (e.g. from ``--log-level`` on the
            command line).

    Returns:
        Path of the log file, so the app can tell the user where it is.
    """
    log_dir = Path(cfg.directory)
    log_dir.mkdir(parents=True, exist_ok=True)
    log_file = log_dir / "arm.log"

    root = logging.getLogger()
    root.setLevel(logging.DEBUG)  # handlers do the filtering
    for handler in list(root.handlers):  # make setup idempotent (tests, re-runs)
        root.removeHandler(handler)

    file_handler = logging.handlers.RotatingFileHandler(
        log_file, maxBytes=5 * 1024 * 1024, backupCount=5, encoding="utf-8"
    )
    file_handler.setLevel(cfg.file_level.upper())
    file_handler.setFormatter(logging.Formatter(FILE_FORMAT, DATE_FORMAT))
    root.addHandler(file_handler)

    console_handler = logging.StreamHandler()  # stderr
    console_handler.setLevel((console_level or cfg.console_level).upper())
    console_handler.setFormatter(logging.Formatter(CONSOLE_FORMAT))
    root.addHandler(console_handler)

    # An exception that escapes a background thread normally just prints to
    # stderr and the thread silently dies. Route it into the log so it is
    # recorded with a timestamp next to everything else.
    def _log_thread_exception(args: threading.ExceptHookArgs) -> None:
        thread_name = args.thread.name if args.thread else "?"
        logging.getLogger("robot_arm.threads").critical(
            "Unhandled exception in thread %s",
            thread_name,
            exc_info=(args.exc_type, args.exc_value, args.exc_traceback),  # type: ignore[arg-type]
        )

    threading.excepthook = _log_thread_exception

    # pyserial and PIL can be chatty at DEBUG; keep our file readable.
    logging.getLogger("PIL").setLevel(logging.WARNING)
    logging.getLogger("picamera2").setLevel(logging.INFO)

    return log_file
