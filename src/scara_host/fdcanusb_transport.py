"""mjbots fdcanusb/mjcanfd-usb-1x CDC transport, including macOS.

This port belongs to the USB-CAN-FD adapter, not the STM32 UART. The documented
ASCII adapter protocol carries the unchanged 64-byte SC frames on CAN. Adapter
OK means queued for transmission; Session still requires the MCU's own reply.
Configuration is read only. An administratively inactive adapter may be enabled
once; a hardware bus-off fault is never recovered automatically.
"""
from __future__ import annotations

from collections import deque
import math
import re
import time

from .protocol import FRAME_SIZE, REQUEST_CAN_ID, REPLY_CAN_ID

COMMAND_TIMEOUT = 0.2
MAX_LINE = 512
MAX_REPLIES = 32
STATUS_FIELDS = {"lec", "dlec", "err", "warn", "busoff", "pexc", "tdc"}
CONFIG_FIELDS = {"clk", "np", "nsjw", "nts1", "nts2", "dp", "dsjw", "dts1", "dts2"}


def _fields(line: str, expected: set[str]) -> dict[str, int]:
    result = {}
    for token in line.split():
        match = re.fullmatch(r"([a-z0-9]+)=([0-9]+)", token)
        if match is None or match[1] in result:
            raise OSError("unsupported fdcanusb status/configuration response")
        result[match[1]] = int(match[2])
    if set(result) != expected:
        raise OSError("incomplete or unsupported fdcanusb status/configuration response")
    return result


def parse_received(line: str) -> bytes | None:
    """Only a standard, FD+BRS, nonremote 0x601 frame can reach Session."""
    parts = line.split()
    if len(parts) < 4 or parts[0] != "rcv" or not re.fullmatch(r"[0-9a-fA-F]{1,8}", parts[1]):
        return None
    if int(parts[1], 16) != REPLY_CAN_ID or not re.fullmatch(r"[0-9a-fA-F]{128}", parts[2]):
        return None
    flags = []
    for part in parts[3:]:
        if re.fullmatch(r"[eEbBfFrR]+", part):
            flags.extend(part)
        elif re.fullmatch(r"(?:x(?:-1|[0-9a-fA-F]+)|t[0-9]+|f[0-9]+)", part):
            pass  # Current xHEX/x-1 and documented timestamp/filter metadata.
        else:
            return None
    if len(flags) != 4 or set(flags) != {"e", "B", "F", "r"}:
        return None
    return bytes.fromhex(parts[2])


class FdcanusbTransport:
    def __init__(self, port: str, *, serial_factory=None, clock=time.monotonic):
        if not isinstance(port, str) or not port.strip():
            raise ValueError("--fdcanusb requires the actual mjbots adapter port")
        if serial_factory is None:
            try:
                import serial
            except ImportError as exc:
                raise ValueError("fdcanusb execution requires pyserial: python3 -m pip install pyserial") from exc
            serial_factory = serial.Serial
        self.clock = clock
        self._line = bytearray()
        self._discard = False
        self._frames = deque()
        # mjbots CDC ignores baudrate; this matches its own Python transport.
        self._port = serial_factory(port=port, baudrate=921600, bytesize=8,
                                    parity="N", stopbits=1, timeout=0,
                                    write_timeout=0.1, xonxoff=False,
                                    rtscts=False, dsrdtr=False)
        try:
            for key, expected in (("can.bitrate", 1_000_000), ("can.fd_bitrate", 5_000_000),
                                  ("can.fdcan_frame", 1), ("can.bitrate_switch", 1),
                                  ("can.loopback", 0), ("can.restricted_mode", 0), ("can.bus_monitor", 0)):
                value = self._exchange(f"conf get {key}", kind="value")
                if value != str(expected):
                    raise OSError(f"fdcanusb {key} must be {expected}; configuration was not changed")
            if not self._status():
                self._exchange("can on", kind="ack")
                if not self._status():
                    raise OSError("fdcanusb remained inactive after can on")
            config = _fields(self._exchange("can config", kind="config"), CONFIG_FIELDS)
            if (any(value <= 0 for value in config.values())
                    or config["clk"] != 1_000_000 * config["np"] * (1 + config["nts1"] + config["nts2"])
                    or config["clk"] != 5_000_000 * config["dp"] * (1 + config["dts1"] + config["dts2"])):
                raise OSError("fdcanusb effective timing is not 1 Mbps / 5 Mbps; inspect overrides; configuration was not changed")
            # Prior-owner traffic observed while inspecting the adapter must not
            # masquerade as a new session handshake response.
            self._frames.clear()
        except BaseException:
            self._port.close()
            raise

    def _read_line(self, deadline: float) -> str | None:
        while self.clock() < deadline:
            self._port.timeout = max(0.0, deadline - self.clock())
            data = self._port.read(1)
            if not data:
                return None
            byte = data[0]
            if byte in (10, 13):
                if self._discard:
                    self._line.clear()
                    self._discard = False
                    continue
                if not self._line:
                    continue
                raw = bytes(self._line)
                self._line.clear()
                try:
                    return raw.decode("ascii")
                except UnicodeDecodeError:
                    continue
            if not self._discard:
                if len(self._line) == MAX_LINE:
                    self._line.clear()
                    self._discard = True
                else:
                    self._line.append(byte)
        return None

    def _queue_frame(self, line: str) -> None:
        payload = parse_received(line)
        if payload is not None:
            if len(self._frames) >= MAX_REPLIES:
                raise OSError("fdcanusb reply queue overflow; outcome unknown")
            self._frames.append(payload)

    def _exchange(self, command: str, *, kind: str) -> str:
        deadline = self.clock() + COMMAND_TIMEOUT
        encoded = (command + "\n").encode("ascii")
        if self._port.write(encoded) != len(encoded):
            raise OSError("fdcanusb write was incomplete; outcome unknown")
        while self.clock() < deadline:
            line = self._read_line(deadline)
            if line is None or self.clock() >= deadline:
                break
            if line.startswith("rcv "):
                self._queue_frame(line)
                continue
            if line.startswith("ERR"):
                if kind == "status" and line in ("ERR not in BusOn", "ERR not in BusOn state"):
                    return "mode:BUSOFF"
                raise OSError(f"fdcanusb rejected command: {line}")
            if kind == "status" and line.startswith("lec="):
                _fields(line, STATUS_FIELDS)
                return line  # Current firmware does not append OK.
            if kind == "config" and line.startswith("clk="):
                _fields(line, CONFIG_FIELDS)
                return line  # Current firmware does not append OK.
            if line == "OK":
                if kind == "ack":
                    return "OK"
                raise OSError("unsupported/stale fdcanusb OK during a read-only query; verify adapter firmware")
            if kind == "value" and re.fullmatch(r"[0-9]+", line):
                # Verified pinned mjlib emits scalar+CRLF, with no trailing OK.
                # A later unexpected OK fails the next read-only query before
                # any host command is transmitted. Final can config is a
                # response barrier after all scalar/mode checks.
                return line
            else:
                raise OSError(f"unsupported fdcanusb response; verify adapter firmware: {line[:80]}")
        raise OSError("fdcanusb command acknowledgement timed out; outcome unknown; inspect connection and adapter filters")

    def _status(self) -> bool:
        line = self._exchange("can status", kind="status")
        if line == "mode:BUSOFF":
            return False
        status = _fields(line, STATUS_FIELDS)
        if status["busoff"] or status["err"] or status["pexc"]:
            raise OSError("fdcanusb reports a CAN fault; inspect the bus; automatic recovery is prohibited")
        return True

    def send(self, payload: bytes) -> None:
        if len(payload) != FRAME_SIZE:
            raise ValueError("fdcanusb CAN payload must contain exactly 64 bytes")
        # Contiguous flags work with the actual firmware parser: standard ID,
        # bitrate switching required, FD required, remote frame disabled.
        self._exchange(f"can std {REQUEST_CAN_ID:x} {payload.hex()} BFr", kind="ack")

    def receive(self, timeout: float) -> bytes | None:
        if not isinstance(timeout, (int, float)) or isinstance(timeout, bool) or not math.isfinite(timeout) or timeout < 0:
            raise ValueError("fdcanusb receive timeout must be finite and nonnegative")
        if self._frames:
            return self._frames.popleft()
        deadline = self.clock() + timeout
        while self.clock() < deadline:
            line = self._read_line(deadline)
            if line is None or self.clock() >= deadline:
                return None
            if line.startswith("ERR"):
                raise OSError(f"fdcanusb transport error: {line}")
            if line.startswith("rcv "):
                payload = parse_received(line)
                if payload is not None:
                    return payload
            # A stale adapter OK is never an MCU operation result.
        return None

    def close(self) -> None:
        self._port.close()  # Do not can off or alter shared-bus configuration.
