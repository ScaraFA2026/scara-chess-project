"""Interactive PC-as-Jetson test using the real game and pick/place FSMs.

The firmware must be built in arm-test mode with reviewed physical calibration.
One physical BUTTON1 request permits setup; no reference or readiness is faked.
The main thread alone owns Session I/O. The input thread only queues text and
sets a cancellation event, including while an operation is waiting for its ACK.
"""
from __future__ import annotations

from dataclasses import dataclass
import json
import math
from pathlib import Path
import queue
import secrets
import sys
import threading
import time

from .protocol import Command, GameAction, Opcode, Reply, pack_game_control, pack_move_labels
from .runner import Step
from .session import Session, SessionCancelled, SessionFailure

ARM_TEST_MODE = 1 << 7
ARM_TEST_REQUESTED = 1 << 8
PLAYING = 4
POLL_SECONDS = 0.1
HELP = ("Commands: status | move P0 P1 PZ Q0 Q1 QZ PICK_DEG PLACE_DEG [FROM TO] | "
        "xy J0_RAD J1_RAD | z ABS_MM | rotation DEG | stop | quit. "
        "move/pickplace targets are joint radians, absolute Z mm, then rotation degrees; "
        "optional square labels are a1..h8 or indexes 0..63, not a coordinate planner. "
        "After PLAYING, type the displayed ready code to enable command input; earlier pasted text is discarded. "
        "Ctrl+C, stop, quit, or input EOF requests STOP and exits; restart explicitly after a fault.")


@dataclass(frozen=True)
class Setup:
    reviewed: bool
    lease_ms: int
    operation_timeout_s: float
    clearance_z_mm: float

    def steps(self) -> tuple[Step, ...]:
        return (Step(Opcode.PREPARE_Z), Step(Opcode.PREPARE_ROTATION),
                Step(Opcode.REFERENCE, 0), Step(Opcode.REFERENCE, 1),
                Step(Opcode.ARM, self.lease_ms), Step(Opcode.HOME_Z),
                Step(Opcode.MOVE_Z, values=(self.clearance_z_mm,)),
                Step(Opcode.HOME_ROTATION),
                Step(Opcode.GAME_CONTROL, pack_game_control(GameAction.SELECT_DIFFICULTY, 1)),
                Step(Opcode.GAME_CONTROL, GameAction.CONFIRM),
                Step(Opcode.GAME_CONTROL, GameAction.START))

    def as_dict(self) -> dict:
        return {"reviewed": self.reviewed, "sent": False, "lease_ms": self.lease_ms,
                "operation_timeout_s": self.operation_timeout_s,
                "clearance_z_mm": self.clearance_z_mm,
                "precondition": "arm-test firmware with reviewed calibration and stationary joint/encoder feedback",
                "physical_start": "connect this tool, then press BUTTON1 (PB0)",
                "commands": [{"command": s.opcode.name, "arg": s.arg, "values": s.values} for s in self.steps()],
                "interactive_commands": HELP}


def setup_template() -> dict:
    return {"schema_version": 1, "reviewed": False, "lease_ms": 5000,
            "operation_timeout_s": 30, "clearance_z_mm": None}


def _number(value, name: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"{name} must be an explicit finite number")
    try:
        result = float(value)
    except OverflowError as exc:
        raise ValueError(f"{name} is too large") from exc
    if not math.isfinite(result):
        raise ValueError(f"{name} must be finite")
    return result


def validate_setup(data: dict) -> Setup:
    keys = {"schema_version", "reviewed", "lease_ms", "operation_timeout_s", "clearance_z_mm"}
    if not isinstance(data, dict) or set(data) != keys:
        raise ValueError("ARM-test setup must contain exactly the documented schema fields")
    if type(data["schema_version"]) is not int or data["schema_version"] != 1:
        raise ValueError("ARM-test schema_version must be 1")
    if type(data["reviewed"]) is not bool:
        raise ValueError("reviewed must be boolean")
    lease = data["lease_ms"]
    # This is a host service-cadence requirement, not a hardware motion limit.
    if type(lease) is not int or not 1000 <= lease <= 60000:
        raise ValueError("interactive lease_ms must be an integer in 1000..60000")
    timeout = _number(data["operation_timeout_s"], "operation_timeout_s")
    if not 0 < timeout <= 86400:
        raise ValueError("operation_timeout_s must be in (0,86400]")
    clearance = _number(data["clearance_z_mm"], "clearance_z_mm")
    setup = Setup(data["reviewed"], lease, timeout, clearance)
    for step in setup.steps():
        Command(step.opcode, 1, 2, step.arg, step.values, 1).encode()
    return setup


def load_setup(path: str | Path) -> Setup:
    return validate_setup(json.loads(Path(path).read_text(encoding="utf-8-sig")))


def _square(text: str) -> int:
    text = text.lower()
    if len(text) == 2 and "a" <= text[0] <= "h" and "1" <= text[1] <= "8":
        return (ord(text[1]) - ord("1")) * 8 + ord(text[0]) - ord("a")
    try:
        square = int(text, 10)
    except ValueError as exc:
        raise ValueError("square labels must be a1..h8 or an index 0..63") from exc
    if not 0 <= square <= 63:
        raise ValueError("square indexes must be in 0..63")
    return square


def parse_command(line: str, setup: Setup) -> tuple[Step, ...]:
    """Validate the whole command before emitting labels or any motion bytes."""
    words = line.split()
    if not words:
        return ()
    name, args = words[0].lower(), words[1:]
    if name == "status" and not args:
        return (Step(Opcode.APP_STATUS),)
    if name in ("move", "pickplace"):
        if len(args) not in (8, 10):
            raise ValueError("move requires eight targets and optionally source/destination square labels")
        values = tuple(float(value) for value in args[:8])
        if values[2] >= setup.clearance_z_mm or values[5] >= setup.clearance_z_mm:
            raise ValueError("pickup/placement Z must be below the reviewed clearance Z")
        steps = ((Step(Opcode.MOVE_LABELS, pack_move_labels(_square(args[8]), _square(args[9]))),)
                 if len(args) == 10 else ())
        steps += (Step(Opcode.PICK_PLACE_ORIENTED, values=values),)
    elif name in ("xy", "z", "rotation"):
        opcode, count = {"xy": (Opcode.MOVE_XY, 2), "z": (Opcode.MOVE_Z, 1),
                         "rotation": (Opcode.MOVE_ROTATION, 1)}[name]
        if len(args) != count:
            raise ValueError(f"{name} requires {count} explicit numeric target(s)")
        steps = (Step(opcode, values=tuple(float(value) for value in args)),)
    else:
        raise ValueError("unknown command or extra arguments; enter help for the command list")
    for step in steps:
        Command(step.opcode, 1, 2, step.arg, step.values, 1).encode()
    return steps


class ConsoleInput:
    def __init__(self, stream=None, *, nonce_factory=lambda: secrets.token_hex(3)):
        self.stream = sys.stdin if stream is None else stream
        self.lines = queue.Queue(maxsize=32)
        self.stopped = threading.Event()
        self._lock = threading.Lock()
        self._nonce_factory = nonce_factory
        self._ready_line = None
        self._active = False

    def start(self) -> None:
        threading.Thread(target=self._read, name="scara-console-input", daemon=True).start()

    def _read(self) -> None:
        try:
            while not self.stopped.is_set():
                line = self.stream.readline(4097)
                if not line or len(line) > 4096 or line.strip().lower() in ("stop", "quit"):
                    self.stopped.set()
                    return
                with self._lock:
                    if not self._active:
                        if self._ready_line is not None and line.strip() == self._ready_line:
                            self._active = True
                        continue
                    if line.strip():
                        try:
                            self.lines.put_nowait(line)
                        except queue.Full:
                            self.stopped.set()
                            return
        except (OSError, ValueError):
            self.stopped.set()

    def cancel_requested(self) -> bool:
        return self.stopped.is_set()

    def activate_after_playing(self) -> str:
        # The fresh code is displayed only after PLAYING. Neither OS-buffered
        # lines nor a partially typed line from setup can contain it in advance.
        with self._lock:
            self._active = False
            self._ready_line = "ready " + self._nonce_factory()
            while not self.lines.empty():
                self.lines.get_nowait()
            return (f"Type {self._ready_line} to enable command input. "
                    "This discards text pasted before setup finished.")

    def close(self) -> None:
        self.stopped.set()

    def next_line(self, timeout: float) -> str | None:
        try:
            return self.lines.get(timeout=timeout)
        except queue.Empty:
            return None


def _readiness(reply: Reply) -> tuple[int, int]:
    state, bits = reply.values[0], reply.values[2]
    if (state is None or bits is None or state != int(state) or bits != int(bits)
            or not 0 <= state <= 8 or not 0 <= bits <= 511):
        raise ValueError("firmware APP_STATUS has invalid state/readiness telemetry")
    return int(state), int(bits)


def _require_test_mode(reply: Reply, *, requested: bool = False) -> int:
    state, bits = _readiness(reply)
    if not bits & ARM_TEST_MODE:
        raise ValueError("flash the arm-test build; this console cannot start production or diagnostic firmware")
    if requested and not bits & ARM_TEST_REQUESTED:
        raise ValueError("physical ARM-test request was revoked; explicit restart and BUTTON1 are required")
    if state == 8:
        raise ValueError("game FSM is in FAULT; inspect and recover explicitly before restarting")
    return state


def run_console(setup: Setup, session: Session, *, session_number: int | None = None,
                inputs=None, emit=print, sleep=time.sleep) -> Reply:
    """Run until explicit STOP/EOF or failure. All exits attempt bounded STOP.

    Input reads early in discard mode. Only the fresh readiness code displayed
    after PLAYING enables commands; STOP/EOF remain active throughout setup.
    """
    if not isinstance(setup, Setup) or not setup.reviewed:
        raise ValueError("ARM-test execution requires validated setup with reviewed=true")
    inputs = ConsoleInput() if inputs is None else inputs
    previous_cancel = session.cancel_requested
    session.cancel_requested = inputs.cancel_requested
    try:
        inputs.start()
        session.open(session_number, timeout=setup.operation_timeout_s)
        emit("Connected. Press BUTTON1 (PB0) once to request setup, homing, and PLAYING. Ctrl+C stops.")
        while True:
            reply = session.status(application=True, timeout=min(1.0, setup.operation_timeout_s))
            state = _require_test_mode(reply)
            if state not in (0, 1, 2, 3):
                raise ValueError("ARM test must begin from setup; reset/recover explicitly before restarting")
            if _readiness(reply)[1] & ARM_TEST_REQUESTED:
                break
            sleep(POLL_SECONDS)
        for step in setup.steps():
            emit(f"Setup: {step.opcode.name}")
            session.command(step.opcode, arg=step.arg, values=step.values,
                            timeout=setup.operation_timeout_s)
        reply = session.status(application=True, timeout=min(1.0, setup.operation_timeout_s))
        if _require_test_mode(reply, requested=True) != PLAYING:
            raise ValueError("firmware did not reach PLAYING after setup")
        emit("PLAYING / ARM TEST. The PC maintains the ARM lease while you think.")
        emit(HELP)
        emit(inputs.activate_after_playing())
        while not inputs.cancel_requested():
            reply = session.status(application=True, timeout=min(1.0, setup.operation_timeout_s))
            if _require_test_mode(reply, requested=True) != PLAYING:
                raise ValueError("firmware left PLAYING; stopping rather than automatically resuming")
            line = inputs.next_line(POLL_SECONDS)
            if line is None or inputs.cancel_requested():
                continue
            if line.strip().lower() == "help":
                emit(HELP)
                continue
            if line.strip().lower() in ("stop", "quit"):
                break
            try:
                steps = parse_command(line, setup)
            except (ValueError, OverflowError) as exc:
                emit(f"Not sent: {exc}")
                continue
            for step in steps:
                result = session.command(step.opcode, arg=step.arg, values=step.values,
                                         timeout=setup.operation_timeout_s)
                emit(json.dumps(result.as_dict(), allow_nan=False))
        return session.stop()
    except SessionCancelled as exc:
        if exc.stop_confirmed:
            return exc.stop_reply
        raise
    except SessionFailure:
        # Session already made its bounded STOP attempt using this identity.
        raise
    except BaseException as exc:
        stop_reply = None
        try:
            stop_reply = session.stop()
        except (SessionFailure, KeyboardInterrupt):
            pass
        if isinstance(exc, KeyboardInterrupt):
            # The CLI reports this without making a duplicate STOP transaction.
            exc.stop_confirmed = stop_reply is not None
            raise
        if isinstance(exc, Exception):
            raise SessionFailure(str(exc), stop_reply=stop_reply) from exc
        raise
    finally:
        session.cancel_requested = previous_cancel
        if hasattr(inputs, "close"):
            inputs.close()
