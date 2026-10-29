"""SC v2 wire format, shared with Core/Inc/host_protocol.h.

Every command is 64 bytes. Joint angles are output radians, Z is absolute mm;
rotation-axis commands use degrees. Replies retain six telemetry floats.
Retries must reuse identical bytes. A timeout is an unknown physical outcome.
"""
from __future__ import annotations

import math
import struct
import zlib
from dataclasses import dataclass
from enum import IntEnum

REQUEST_CAN_ID = 0x600
REPLY_CAN_ID = 0x601
FRAME_SIZE = 64
VERSION = 2


class Opcode(IntEnum):
    STATUS = 1
    OPEN_SESSION = 2
    ARM = 3
    DISARM = 4
    STOP = 5
    RECOVER = 6
    HOME_Z = 7
    REFERENCE = 8
    MOVE_JOINT = 9
    MOVE_Z = 10
    MOVE_XY = 11
    PICK_PLACE = 12
    MAGNET = 13
    DIAG_SELECT = 14
    DIAG_STAGE = 15
    PROBE = 16
    PREPARE_Z = 17
    PREPARE_ROTATION = 18
    HOME_ROTATION = 19
    MOVE_ROTATION = 20
    APP_STATUS = 21
    GAME_CONTROL = 22
    PICK_PLACE_ORIENTED = 23
    MOVE_LABELS = 24


class GameAction(IntEnum):
    SELECT_DIFFICULTY = 1
    CONFIRM = 2
    START = 3
    PAUSE = 4
    RESUME = 5
    END = 6
    RESET = 7
    RECOVER = 8


class Phase(IntEnum):
    ACCEPTED = 1
    COMPLETE = 2
    REJECTED = 3


class Result(IntEnum):
    OK = 0
    BUSY = 1
    INVALID = 2
    NOT_CONFIGURED = 3
    UNHOMED = 4
    COMM = 5
    STALE = 6
    DEVICE_FAULT = 7
    TIMEOUT = 8
    UNSUPPORTED = 9
    CANCELLED = 10


FORMATS = {
    Opcode.STATUS: "", Opcode.OPEN_SESSION: "I", Opcode.ARM: "I",
    Opcode.DISARM: "", Opcode.STOP: "", Opcode.RECOVER: "",
    Opcode.HOME_Z: "", Opcode.REFERENCE: "I", Opcode.MOVE_JOINT: "If",
    Opcode.MOVE_Z: "f", Opcode.MOVE_XY: "ff", Opcode.PICK_PLACE: "ffffff",
    Opcode.MAGNET: "I", Opcode.DIAG_SELECT: "I", Opcode.DIAG_STAGE: "I",
    Opcode.PROBE: "", Opcode.PREPARE_Z: "",
    Opcode.PREPARE_ROTATION: "", Opcode.HOME_ROTATION: "", Opcode.MOVE_ROTATION: "f",
    Opcode.APP_STATUS: "", Opcode.GAME_CONTROL: "I",
    Opcode.PICK_PLACE_ORIENTED: "ffffffff", Opcode.MOVE_LABELS: "I",
}

READ_ONLY = (Opcode.STATUS, Opcode.APP_STATUS)


def uint32(value: int, name: str) -> int:
    if isinstance(value, bool) or not isinstance(value, int) or not 0 <= value <= 0xffffffff:
        raise ValueError(f"{name} must be an unsigned 32-bit integer")
    return value


def pack_game_control(action: GameAction | int, argument: int = 0) -> int:
    uint32(action, "game action")
    action = GameAction(action)
    uint32(argument, "game argument")
    if action == GameAction.SELECT_DIFFICULTY:
        if not 1 <= argument <= 3:
            raise ValueError("difficulty must be 1..3")
    elif argument:
        raise ValueError("this game action has no argument")
    return int(action) | (argument << 8)


def pack_move_labels(source: int, destination: int) -> int:
    uint32(source, "source square")
    uint32(destination, "destination square")
    if source > 63 or destination > 63:
        raise ValueError("square indexes must be 0..63")
    return source | (destination << 6)


@dataclass(frozen=True)
class Command:
    opcode: Opcode
    session: int
    command_id: int
    arg: int = 0
    values: tuple[float, ...] = ()
    boot_token: int = 0

    def encode(self) -> bytes:
        op = Opcode(self.opcode)
        uint32(self.session, "session")
        uint32(self.command_id, "command ID")
        uint32(self.boot_token, "boot token")
        if (op in READ_ONLY) != (self.command_id == 0):
            raise ValueError("STATUS/APP_STATUS require ID 0; other commands require a nonzero ID")
        if self.command_id == 0xffffffff and op not in (Opcode.STOP, Opcode.DISARM):
            raise ValueError("ID 0xffffffff is reserved for a final STOP/DISARM; then open a new session")
        if op not in READ_ONLY and not self.session:
            raise ValueError("a nonzero session is required")
        if (op in READ_ONLY) != (self.boot_token == 0):
            raise ValueError("STATUS/APP_STATUS require boot token 0; every action requires the current nonzero boot token")
        fmt = FORMATS[op]
        expected = fmt.count("f")
        try:
            finite = all(not isinstance(v, bool) and isinstance(v, (int, float)) and math.isfinite(v) for v in self.values)
        except OverflowError:
            finite = False
        if len(self.values) != expected or not finite:
            raise ValueError(f"{op.name} requires {expected} finite values")
        fields: list[float | int] = list(self.values)
        if fmt.startswith("I"):
            uint32(self.arg, "argument")
            fields.insert(0, self.arg)
        elif self.arg:
            raise ValueError("this command has no integer argument")
        if op == Opcode.ARM and not 1 <= self.arg <= 60000:
            raise ValueError("ARM lease must be 1..60000 ms")
        if op in (Opcode.REFERENCE, Opcode.MOVE_JOINT, Opcode.MAGNET) and self.arg > 1:
            raise ValueError("axis or magnet state must be 0 or 1")
        if op == Opcode.DIAG_STAGE and self.arg > 3:
            raise ValueError("diagnostic stage must be 0..3")
        if op == Opcode.GAME_CONTROL:
            if self.arg > 0xffff:
                raise ValueError("game control reserved bits must be zero")
            pack_game_control(self.arg & 0xff, (self.arg >> 8) & 0xff)
        if op == Opcode.MOVE_LABELS and self.arg > 0xfff:
            raise ValueError("move label reserved bits must be zero")
        if op == Opcode.OPEN_SESSION and (self.command_id != 1 or self.arg != self.boot_token):
            raise ValueError("OPEN_SESSION requires ID 1 and argument equal to the current boot token")
        try:
            payload = struct.pack("<" + fmt, *fields)
        except (OverflowError, struct.error) as exc:
            raise ValueError("command value cannot be encoded") from exc
        result = bytearray(64)
        struct.pack_into("<2sBBIIB3x", result, 0, b"SC", VERSION, op, self.session, self.command_id, len(payload))
        result[16:16 + len(payload)] = payload
        struct.pack_into("<I", result, 52, self.boot_token)
        struct.pack_into("<I", result, 56, zlib.crc32(result[:56]))
        return bytes(result)


@dataclass(frozen=True)
class Reply:
    opcode: Opcode
    session: int
    command_id: int
    phase: Phase
    result: Result
    flags: int
    boot_token: int
    active_id: int
    detail: int
    values: tuple[float | None, ...]

    @classmethod
    def decode(cls, data: bytes) -> "Reply":
        if len(data) != FRAME_SIZE:
            raise ValueError("reply must contain exactly 64 data bytes")
        magic, version, op, session, cmd_id, size = struct.unpack_from("<2sBBIIB", data)
        if magic != b"SC" or version != VERSION or not op & 0x80 or size != 40:
            raise ValueError("invalid reply header")
        if any(data[13:16]) or any(data[60:64]):
            raise ValueError("reserved reply bytes must be zero")
        if struct.unpack_from("<I", data, 56)[0] != zlib.crc32(data[:56]):
            raise ValueError("reply CRC mismatch")
        phase, result, flags, boot, active, detail = struct.unpack_from("<BBHIII", data, 16)
        phase, result = Phase(phase), Result(result)
        if ((phase == Phase.ACCEPTED and (result != Result.OK or not cmd_id or active != cmd_id or not boot or not session)) or
                (phase == Phase.REJECTED and result == Result.OK) or
                (phase == Phase.COMPLETE and result == Result.BUSY) or
                ((op & 0x7f) in READ_ONLY and phase == Phase.ACCEPTED)):
            raise ValueError("inconsistent reply phase/result/identity")
        values = struct.unpack_from("<6f", data, 32)
        if any(math.isinf(v) for v in values):
            raise ValueError("infinite telemetry is invalid")
        return cls(Opcode(op & 0x7f), session, cmd_id, phase, result,
                   flags, boot, active, detail, tuple(None if math.isnan(v) else v for v in values))

    def as_dict(self) -> dict:
        return {"command": self.opcode.name, "session": self.session,
                "id": self.command_id, "phase": self.phase.name, "result": self.result.name,
                "flags": self.flags, "boot_token": self.boot_token,
                "active_id": self.active_id, "detail": self.detail, "values": self.values}
