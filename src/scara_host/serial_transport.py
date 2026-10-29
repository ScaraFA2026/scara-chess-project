"""Optional ST-LINK VCP transport: COBS(SC v2 frame) followed by zero.

The wire payload and CRC are identical to CAN-FD. Importing this module never
imports pyserial or opens a device; only constructing SerialTransport does so.
"""
from __future__ import annotations

from collections import deque
import math
import time

from .protocol import FRAME_SIZE


def encode_frame(payload: bytes) -> bytes:
    if len(payload) != FRAME_SIZE:
        raise ValueError("serial payload must contain exactly 64 bytes")
    output = bytearray([0])
    code_index, code = 0, 1
    for byte in payload:
        if byte == 0:
            output[code_index] = code
            code_index = len(output)
            output.append(0)
            code = 1
        else:
            output.append(byte)
            code += 1
    output[code_index] = code
    output.append(0)
    return bytes(output)


def decode_frame(encoded: bytes) -> bytes:
    """Decode one frame without its delimiter; malformed/oversize data rejects."""
    if not encoded or len(encoded) > FRAME_SIZE + 1 or 0 in encoded:
        raise ValueError("invalid serial frame length or embedded delimiter")
    output = bytearray()
    offset = 0
    while offset < len(encoded):
        code = encoded[offset]
        end = offset + code
        if end > len(encoded):
            raise ValueError("truncated COBS block")
        output.extend(encoded[offset + 1:end])
        offset = end
        if code != 255 and offset < len(encoded):
            output.append(0)
    if len(output) != FRAME_SIZE:
        raise ValueError("decoded serial payload must contain exactly 64 bytes")
    return bytes(output)


class SerialTransport:
    def __init__(self, port: str, *, serial_factory=None, clock=time.monotonic):
        if not isinstance(port, str) or not port.strip():
            raise ValueError("a serial port such as COM5 is required")
        if serial_factory is None:
            try:
                import serial
            except ImportError as exc:
                raise ValueError("serial execution requires pyserial: python -m pip install pyserial") from exc
            serial_factory = serial.Serial
        self.clock = clock
        self._encoded = bytearray()
        self._discard = False
        self._frames = deque()
        self._port = serial_factory(port=port, baudrate=115200, bytesize=8,
                                    parity="N", stopbits=1, timeout=0,
                                    write_timeout=0.1, xonxoff=False,
                                    rtscts=False, dsrdtr=False)
        try:
            # Receiver errors discard through a delimiter. This carries no HP
            # command and cannot establish authority or execute motion.
            if self._port.write(b"\0") != 1:
                raise OSError("serial synchronization delimiter write was incomplete")
        except BaseException:
            self._port.close()
            raise

    def send(self, payload: bytes) -> None:
        framed = encode_frame(payload)
        if self._port.write(framed) != len(framed):
            raise OSError("serial frame write was incomplete; outcome unknown")

    def _feed(self, data: bytes) -> None:
        for byte in data:
            if byte == 0:
                if self._encoded and not self._discard:
                    try:
                        self._frames.append(decode_frame(bytes(self._encoded)))
                    except ValueError:
                        pass
                self._encoded.clear()
                self._discard = False
            elif not self._discard:
                if len(self._encoded) == FRAME_SIZE + 1:
                    self._encoded.clear()
                    self._discard = True
                else:
                    self._encoded.append(byte)

    def receive(self, timeout: float) -> bytes | None:
        if not isinstance(timeout, (int, float)) or isinstance(timeout, bool) or not math.isfinite(timeout) or timeout < 0:
            raise ValueError("serial receive timeout must be finite and nonnegative")
        if self._frames:
            return self._frames.popleft()
        deadline = self.clock() + timeout
        while True:
            self._port.timeout = max(0, deadline - self.clock())
            # Bounded reads keep memory bounded even under malformed input.
            data = self._port.read(FRAME_SIZE + 2)
            self._feed(data)
            if self._frames:
                return self._frames.popleft()
            if not data or self.clock() >= deadline:
                return None

    def close(self) -> None:
        self._port.close()
