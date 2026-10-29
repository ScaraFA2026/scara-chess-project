"""Linux SocketCAN-FD transport; never configures the interface or bitrate."""
from __future__ import annotations

import math
import socket
import struct
import time
from typing import Callable

from .protocol import Command, Opcode, Phase, Reply, REQUEST_CAN_ID, REPLY_CAN_ID, READ_ONLY, uint32


class UnknownOutcome(TimeoutError):
    """No terminal reply: inspect status before deciding the next physical action."""


class SocketCan:
    def __init__(self, interface: str):
        if not hasattr(socket, "AF_CAN"):
            raise OSError("SocketCAN requires Linux; encode/IK work without CAN hardware")
        self.sock = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
        try:
            self.sock.setsockopt(socket.SOL_CAN_RAW, 5, 1)  # CAN_RAW_FD_FRAMES
            self.sock.setsockopt(socket.SOL_CAN_RAW, 1, struct.pack("=II", REPLY_CAN_ID, 0xc00007ff))
            self.sock.bind((interface,))
        except BaseException:
            self.sock.close()
            raise

    def close(self) -> None:
        self.sock.close()

    def send(self, payload: bytes) -> None:
        if len(payload) != 64:
            raise ValueError("CAN-FD command payload must be exactly 64 bytes")
        # struct canfd_frame: can_id, length, flags(BRS), reserved[2], data[64].
        frame = struct.pack("=IBB2x64s", REQUEST_CAN_ID, 64, 1, payload)
        # A congested/down bus must not block the host beyond its deadline.
        self.sock.setblocking(False)
        if self.sock.send(frame) != len(frame):
            raise OSError("incomplete CAN-FD send")

    def receive(self, timeout: float) -> bytes | None:
        self.sock.settimeout(max(timeout, 0.000001))
        try:
            frame = self.sock.recv(72)
        except socket.timeout:
            return None
        if len(frame) != 72:
            return None
        can_id, size, flags, payload = struct.unpack("=IBB2x64s", frame)
        if can_id != REPLY_CAN_ID or size != 64:
            return None
        return payload


def transact(transport, command: Command, *, boot_token: int | None,
             timeout: float = 5.0, retry_interval: float = 0.2,
             on_reply: Callable[[Reply], None] | None = None,
             clock: Callable[[], float] = time.monotonic) -> Reply:
    """Retry identical bytes until terminal response; never re-arm or change IDs."""
    if (not math.isfinite(timeout) or not math.isfinite(retry_interval) or
            not 0 < timeout <= 86400 or not 0 < retry_interval <= 86400):
        raise ValueError("timeout and retry interval must be finite and in (0,86400] seconds")
    if boot_token is not None:
        uint32(boot_token, "boot token")
    if command.opcode not in READ_ONLY and (not boot_token or boot_token != command.boot_token):
        raise ValueError("sending requires the command's current boot token observed in STATUS")
    payload = command.encode()
    started = clock()
    next_send = started
    while True:
        now = clock()
        if now - started >= timeout:
            raise UnknownOutcome(f"no terminal result for session {command.session}, ID {command.command_id}; outcome unknown")
        if now >= next_send:
            try:
                transport.send(payload)
            except OSError as exc:
                raise UnknownOutcome(f"CAN send failed; outcome unknown: {exc}") from exc
            next_send = now + retry_interval
        now = clock()
        if now - started >= timeout:
            raise UnknownOutcome("host deadline elapsed after send; physical outcome unknown")
        try:
            data = transport.receive(max(0.0, min(next_send - now, timeout - (now - started))))
        except OSError as exc:
            raise UnknownOutcome(f"CAN receive failed after send; outcome unknown: {exc}") from exc
        if clock() - started >= timeout:
            raise UnknownOutcome("host deadline elapsed while awaiting reply; physical outcome unknown")
        if data is None:
            continue
        try:
            reply = Reply.decode(data)
        except ValueError:
            continue
        if reply.opcode != command.opcode or reply.command_id != command.command_id:
            continue
        if command.opcode not in READ_ONLY and reply.session != command.session:
            continue
        if boot_token is not None and reply.boot_token != boot_token:
            raise UnknownOutcome("MCU boot token changed; previous physical outcome unknown; session must be reopened")
        if on_reply:
            try:
                on_reply(reply)
            except Exception as exc:
                raise UnknownOutcome(f"reply reporting failed after send; inspect the result before retrying: {exc}") from exc
        if reply.phase != Phase.ACCEPTED:
            return reply
