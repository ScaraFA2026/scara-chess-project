"""Single-owner SC v2 sessions with bounded ARM renewal during operations.

Bus objects implement send(bytes) and receive(timeout_seconds), as SocketCan does.
Call open(), command(ARM, arg=lease_ms), then command(...) or status() while work
is authorized. These synchronous methods service the bus and renew an unexpired
lease with fresh command IDs; retries always reuse the identical encoded frame.
There is no background thread. Between calls no renewal occurs: callers must
service status() before the lease expires, or deliberately stop().

A failure invalidates the session, drops local authority, and makes one bounded
STOP transaction using the same boot/session identity. A STOP reply is confirmed
only by COMPLETE/OK. Reopening, fault recovery and arming are always explicit;
this module never retries an interrupted physical operation under a fresh ID.
"""
from __future__ import annotations

from dataclasses import dataclass
import math
import time
from typing import Callable

from .protocol import Command, GameAction, Opcode, Phase, READ_ONLY, Reply, Result, uint32
from .transport import UnknownOutcome


class SessionFailure(UnknownOutcome):
    """An operation failed; stop_confirmed describes only the subsequent STOP."""

    def __init__(self, message: str, *, reply: Reply | None = None,
                 stop_reply: Reply | None = None):
        super().__init__(message)
        self.reply = reply
        self.stop_reply = stop_reply
        self.stop_confirmed = (stop_reply is not None and stop_reply.phase == Phase.COMPLETE
                               and stop_reply.result == Result.OK)


class SessionCancelled(SessionFailure):
    """An explicit caller cancellation requested the bounded STOP path."""


@dataclass
class _Pending:
    command: Command
    payload: bytes
    first_sent: float | None = None
    next_send: float = 0.0


class _ExchangeFailure(Exception):
    def __init__(self, message: str, reply: Reply | None = None):
        super().__init__(message)
        self.reply = reply


class _ExchangeCancelled(_ExchangeFailure):
    pass


def _duration(value: float, name: str) -> float:
    try:
        valid = not isinstance(value, bool) and isinstance(value, (int, float)) and math.isfinite(value) and 0 < value <= 86400
    except OverflowError:
        valid = False
    if not valid:
        raise ValueError(f"{name} must be finite and in (0,86400] seconds")
    return float(value)


class Session:
    def __init__(self, bus, *, clock: Callable[[], float] = time.monotonic,
                 retry_interval: float = 0.2, stop_timeout: float = 3.0,
                 on_reply: Callable[[Reply], None] | None = None,
                 cancel_requested: Callable[[], bool] | None = None):
        self.bus = bus
        self.clock = clock
        self.retry_interval = _duration(retry_interval, "retry interval")
        self.stop_timeout = _duration(stop_timeout, "stop timeout")
        self.on_reply = on_reply
        self.cancel_requested = cancel_requested
        self.boot_token: int | None = None
        self.session = 0
        self.next_id = 1
        self.armed = False
        self.failed = True
        self.lease_ms = 0
        self.lease_deadline = 0.0
        self.renew_at = 0.0

    def _allocate(self, opcode: Opcode) -> int:
        maximum = 0xffffffff if opcode in (Opcode.STOP, Opcode.DISARM) else 0xfffffffe
        if self.next_id > maximum:
            raise _ExchangeFailure("command identities exhausted; explicit session reopening is required")
        identity = self.next_id
        self.next_id += 1
        return identity

    def _new_command(self, opcode: Opcode, arg: int = 0, values=()) -> Command:
        return Command(opcode, self.session, self._allocate(opcode), arg, tuple(values), self.boot_token or 0)

    def _authority(self, now: float) -> None:
        if self.armed and now >= self.lease_deadline:
            raise _ExchangeFailure("ARM lease expired locally; automatic rearming is prohibited")

    def _arm_confirmed(self, pending: _Pending, now: float) -> None:
        assert pending.first_sent is not None
        duration = pending.command.arg / 1000.0
        deadline = pending.first_sent + duration
        if now >= deadline:
            raise _ExchangeFailure("ARM confirmation arrived after the conservative host lease deadline")
        self.armed = True
        self.lease_ms = pending.command.arg
        self.lease_deadline = deadline
        self.renew_at = pending.first_sent + duration / 2

    def _exchange(self, command: Command, *, timeout: float, expected_boot: int | None,
                  renew: bool = True, enforce_lease: bool = True,
                  report: bool = True) -> Reply:
        timeout = _duration(timeout, "operation timeout")
        primary = _Pending(command, command.encode())
        renewal: _Pending | None = None
        terminal: Reply | None = None
        started = self.clock()
        deadline = started + timeout
        while True:
            now = self.clock()
            # Best-effort STOP uses report=False and must finish even while the
            # caller's cancellation flag remains set. Only this thread owns I/O.
            if report and self.cancel_requested is not None:
                try:
                    cancelled = self.cancel_requested()
                except Exception as exc:
                    raise _ExchangeFailure(f"cancellation polling failed: {exc}") from exc
                if cancelled:
                    raise _ExchangeCancelled("caller requested STOP")
            if now >= deadline:
                raise _ExchangeFailure(f"no terminal result before deadline for {command.opcode.name} ID {command.command_id}")
            if enforce_lease:
                self._authority(now)
            if renew and self.armed and renewal is None and terminal is None and now >= self.renew_at:
                arm = self._new_command(Opcode.ARM, self.lease_ms)
                renewal = _Pending(arm, arm.encode())
            for pending in (primary if terminal is None else None, renewal):
                if pending is None or now < pending.next_send:
                    continue
                if pending.first_sent is None:
                    pending.first_sent = now
                try:
                    self.bus.send(pending.payload)
                except OSError as exc:
                    raise _ExchangeFailure(f"transport send failed; outcome unknown: {exc}") from exc
                pending.next_send = now + self.retry_interval
                now = self.clock()
                if now >= deadline:
                    raise _ExchangeFailure("host deadline elapsed during send; outcome unknown")
                if enforce_lease:
                    self._authority(now)
            wake = [deadline]
            if report and self.cancel_requested is not None:
                wake.append(now + 0.05)
            if terminal is None:
                wake.append(primary.next_send)
            if renewal is not None:
                wake.append(renewal.next_send)
            elif renew and self.armed and terminal is None:
                wake.append(self.renew_at)
            if enforce_lease and self.armed:
                wake.append(self.lease_deadline)
            try:
                data = self.bus.receive(max(0.0, min(wake) - self.clock()))
            except OSError as exc:
                raise _ExchangeFailure(f"transport receive failed; outcome unknown: {exc}") from exc
            now = self.clock()
            if now >= deadline:
                raise _ExchangeFailure("host deadline elapsed awaiting a reply; outcome unknown")
            if enforce_lease:
                self._authority(now)
            if data is None:
                continue
            try:
                reply = Reply.decode(data)
            except ValueError:
                continue
            # Valid peer-wide identity evidence cannot be discarded merely
            # because it is not the operation currently being awaited. Otherwise
            # an observed reboot could be followed by a delayed old COMPLETE.
            if expected_boot is not None and reply.boot_token != expected_boot:
                raise _ExchangeFailure("MCU boot token changed; operation outcome unknown; explicit reopen required", reply)
            if (expected_boot is not None and self.session and command.opcode != Opcode.OPEN_SESSION
                    and reply.opcode in READ_ONLY and reply.session != self.session):
                raise _ExchangeFailure("firmware reports another session owner; explicit reopen required", reply)
            matched: _Pending | None = None
            for pending in (primary, renewal):
                if pending is not None and reply.opcode == pending.command.opcode and reply.command_id == pending.command.command_id:
                    matched = pending
                    break
            if matched is None:
                continue
            if reply.opcode not in READ_ONLY and reply.session != matched.command.session:
                continue
            if self.armed and not reply.flags & 1:
                raise _ExchangeFailure("firmware reports ARM authority lost; automatic rearming is prohibited", reply)
            if report and self.on_reply:
                try:
                    self.on_reply(reply)
                except Exception as exc:
                    raise _ExchangeFailure(f"reply reporting failed after send: {exc}", reply) from exc
            if reply.phase == Phase.ACCEPTED:
                continue
            if reply.phase != Phase.COMPLETE or reply.result != Result.OK:
                raise _ExchangeFailure(f"{reply.opcode.name} {reply.phase.name}: {reply.result.name}", reply)
            if matched.command.opcode == Opcode.ARM:
                if not reply.flags & 1:
                    raise _ExchangeFailure("ARM completed without reporting armed authority", reply)
                self._arm_confirmed(matched, now)
            if matched is renewal:
                renewal = None
            else:
                terminal = reply
            if terminal is not None and renewal is None:
                return terminal

    def _best_effort_stop(self) -> Reply | None:
        self.armed = False
        if not self.session or not self.boot_token or self.next_id > 0xffffffff:
            return None
        try:
            command = self._new_command(Opcode.STOP)
            return self._exchange(command, timeout=self.stop_timeout, expected_boot=self.boot_token,
                                  renew=False, enforce_lease=False, report=False)
        except (_ExchangeFailure, ValueError):
            return None

    def _failed(self, error: _ExchangeFailure) -> SessionFailure:
        self.failed = True
        stop_reply = self._best_effort_stop()
        failure = SessionCancelled if isinstance(error, _ExchangeCancelled) else SessionFailure
        return failure(str(error), reply=error.reply, stop_reply=stop_reply)

    def open(self, session_number: int | None = None, *, timeout: float = 5.0) -> Reply:
        """Observe boot/status and open a strictly newer idle, disarmed session.

        This does not recover faults or arm anything. A failed object can be
        explicitly reopened; it never silently adopts the boot seen in a fault.
        """
        timeout = _duration(timeout, "operation timeout")
        if self.armed:
            raise ValueError("stop the current authorized session before reopening")
        try:
            status = self._exchange(Command(Opcode.STATUS, 0, 0), timeout=timeout,
                                    expected_boot=None, renew=False, enforce_lease=False)
            if not status.boot_token or status.flags & 1 or status.active_id:
                raise _ExchangeFailure("opening requires a boot token and idle, disarmed firmware", status)
            number = status.session + 1 if session_number is None else uint32(session_number, "session")
            if not 1 <= number <= 0xffffffff or number <= status.session:
                raise ValueError("new session number must exceed the reported session without wrapping")
            self.boot_token = status.boot_token
            self.session = number
            self.next_id = 2
            command = Command(Opcode.OPEN_SESSION, number, 1, status.boot_token, boot_token=status.boot_token)
            reply = self._exchange(command, timeout=timeout, expected_boot=self.boot_token,
                                   renew=False, enforce_lease=False)
        except _ExchangeFailure as exc:
            raise self._failed(exc) from exc
        self.failed = False
        return reply

    def command(self, opcode: Opcode, *, arg: int = 0, values=(), timeout: float = 5.0) -> Reply:
        """Execute once under a fresh ID; renew ARM only while it is unexpired."""
        opcode = Opcode(opcode)
        timeout = _duration(timeout, "operation timeout")
        if opcode in READ_ONLY:
            if arg or values:
                raise ValueError("status queries have no payload")
            return self.status(application=opcode == Opcode.APP_STATUS, timeout=timeout)
        if opcode == Opcode.OPEN_SESSION:
            raise ValueError("use open() for the session handshake")
        if self.failed or not self.session or not self.boot_token:
            raise ValueError("session is not usable; explicitly open, recover if needed, and arm")
        # Validate before allocating an identity or transmitting any bytes.
        values = tuple(values)
        Command(opcode, self.session, 2, arg, values, self.boot_token).encode()
        try:
            self._authority(self.clock())
            command = self._new_command(opcode, arg, values)
            stopping = opcode in (Opcode.STOP, Opcode.DISARM) or (
                opcode == Opcode.GAME_CONTROL and (arg & 0xff) in (GameAction.PAUSE, GameAction.END, GameAction.RESET))
            if stopping:
                self.armed = False
            reply = self._exchange(command, timeout=timeout, expected_boot=self.boot_token,
                                   renew=not stopping and opcode != Opcode.ARM,
                                   enforce_lease=not stopping)
            if opcode in (Opcode.STOP, Opcode.DISARM):
                self.failed = True
            return reply
        except _ExchangeFailure as exc:
            raise self._failed(exc) from exc

    def status(self, *, application: bool = False, timeout: float = 5.0) -> Reply:
        """Poll without consuming an action ID; service renewal during this call."""
        try:
            return self._exchange(Command(Opcode.APP_STATUS if application else Opcode.STATUS, self.session, 0),
                                  timeout=timeout, expected_boot=self.boot_token)
        except _ExchangeFailure as exc:
            raise self._failed(exc) from exc

    def stop(self) -> Reply:
        """Explicit bounded STOP, also usable after a failed operation."""
        self.failed = True
        reply = self._best_effort_stop()
        if reply is None:
            raise SessionFailure("STOP was not confirmed; physical stop is unverified")
        return reply
