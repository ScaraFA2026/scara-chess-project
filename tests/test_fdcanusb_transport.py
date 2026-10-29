"""mjbots CDC transport tests; every serial port and CAN peer is synthetic."""
import contextlib
import io
import json
import math
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
from scara_host.fdcanusb_transport import FdcanusbTransport, MAX_LINE, MAX_REPLIES, parse_received
from scara_host.protocol import Command, Opcode, Result
from scara_host.session import Session, SessionFailure
from scara_host.__main__ import main
from host_session_test import FakeBus
from host_arm_test_test import synthetic_setup


def rcv(payload=bytes(64), *, identity="601", flags="e B F r x-1"):
    return f"rcv {identity} {payload.hex()} {flags}\r\n".encode("ascii")


class Cdc:
    def __init__(self, *, peer=None):
        self.peer = peer
        self._now = 0.0
        self.timeout = 0
        self.buffer = bytearray()
        self.writes = []
        self.closed = False
        self.values = {"can.bitrate": "1000000", "can.fd_bitrate": "5000000",
                       "can.fdcan_frame": "1", "can.bitrate_switch": "1", "can.loopback": "0",
                       "can.restricted_mode": "0", "can.bus_monitor": "0"}
        self.active = True
        self.hardware_busoff = False
        self.legacy = False
        self.legacy_values = False
        # Synthetic timings only; these are not a proposed adapter configuration.
        self.config = "clk=80000000 np=1 nsjw=1 nts1=52 nts2=27 dp=1 dsjw=1 dts1=9 dts2=6\r\n"
        self.send_lines = b"OK\r\n"
        self.short_write = False
        self.on_read = None
        self.send_error = False

    @property
    def now(self):
        return self.peer.now if self.peer is not None else self._now

    @now.setter
    def now(self, value):
        if self.peer is not None:
            self.peer.now = value
        else:
            self._now = value

    def write(self, data):
        self.writes.append(data)
        if self.short_write:
            return len(data) - 1
        command = data.decode("ascii").strip()
        if command.startswith("conf get "):
            key = command.removeprefix("conf get ")
            value = self.values.get(key)
            ending = "\r\nOK\r\n" if self.legacy_values else "\r\n"
            self.buffer.extend((value + ending).encode() if value is not None else b"ERR unknown setting\r\n")
        elif command == "can status":
            if self.legacy:
                self.buffer.extend(b"mode:BUSON\r\nOK\r\n" if self.active else b"mode:BUSOFF\r\nOK\r\n")
            elif not self.active:
                self.buffer.extend(b"ERR not in BusOn\r\n")
            else:
                self.buffer.extend(f"lec=0 dlec=0 err=0 warn=0 busoff={int(self.hardware_busoff)} pexc=0 tdc=0\r\n".encode())
        elif command == "can config":
            self.buffer.extend(self.config.encode())
        elif command == "can on":
            self.active = True
            self.buffer.extend(b"OK\r\n")
        elif command.startswith("can std "):
            if self.send_error:
                raise OSError("synthetic USB disconnection")
            if self.peer is not None:
                self.peer.send(bytes.fromhex(command.split()[3]))
            self.buffer.extend(self.send_lines)
        else:
            raise AssertionError(f"unexpected adapter mutation: {command}")
        return len(data)

    def read(self, count):
        if self.on_read:
            self.on_read(self)
        if not self.buffer and self.peer is not None:
            frame = self.peer.receive(self.timeout)
            if frame is not None:
                self.buffer.extend(rcv(frame))
        if self.buffer:
            data = bytes(self.buffer[:count])
            del self.buffer[:count]
            return data
        if self.peer is None:
            self.now += self.timeout
        return b""

    def close(self):
        self.closed = True


def transport(port=None):
    port = Cdc() if port is None else port
    return port, FdcanusbTransport("/dev/cu.SYNTHETIC", serial_factory=lambda **_: port, clock=lambda: port.now)


class FdcanusbTests(unittest.TestCase):
    def test_current_status_and_effective_timing_are_checked_without_config_changes(self):
        port, bus = transport()
        expected = [f"conf get {key}\n".encode() for key in port.values] + [b"can status\n", b"can config\n"]
        self.assertEqual(port.writes, expected)
        self.assertFalse(any(line.startswith(b"can std") for line in port.writes))
        bus.close()
        self.assertTrue(port.closed)
        self.assertNotIn(b"can off\n", port.writes)

    def test_scalar_only_current_and_unsupported_legacy_ack_cannot_ack_later_can_send(self):
        port, bus = transport()
        self.assertAlmostEqual(port.now, 0)
        port.send_lines = b""  # No adapter ACK for the actual CAN send.
        with self.assertRaisesRegex(OSError, "acknowledgement timed out"):
            bus.send(bytes(64))
        port = Cdc()
        port.legacy_values = True
        with self.assertRaisesRegex(OSError, "unsupported/stale fdcanusb OK"):
            transport(port)
        self.assertTrue(port.closed)
        self.assertFalse(any(line.startswith(b"can std") for line in port.writes))

    def test_administratively_inactive_adapter_enabled_once_but_busoff_fault_rejected(self):
        port = Cdc()
        port.active = False
        _, bus = transport(port)
        self.assertEqual(port.writes.count(b"can on\n"), 1)
        self.assertEqual(port.writes.count(b"can status\n"), 2)
        bus.close()
        port = Cdc()
        port.hardware_busoff = True
        with self.assertRaisesRegex(OSError, "CAN fault"):
            transport(port)
        self.assertTrue(port.closed)
        self.assertNotIn(b"can on\n", port.writes)
        port = Cdc()
        port.legacy = True
        with self.assertRaisesRegex(OSError, "unsupported fdcanusb response"):
            transport(port)
        self.assertTrue(port.closed)
        self.assertNotIn(b"can on\n", port.writes)

    def test_desired_or_effective_rate_mismatch_and_bad_controller_modes_reject_before_can_send(self):
        cases = [("can.bitrate", "500000"), ("can.fd_bitrate", "2000000"),
                 ("can.fdcan_frame", "0"), ("can.bitrate_switch", "0"),
                 ("can.loopback", "1"), ("can.restricted_mode", "1"), ("can.bus_monitor", "1")]
        for key, value in cases:
            port = Cdc()
            port.values[key] = value
            with self.subTest(key=key), self.assertRaises(OSError):
                transport(port)
            self.assertTrue(port.closed)
            self.assertFalse(any(line.startswith(b"can std") for line in port.writes))
        for config in ("clk=80000000 np=2 nsjw=1 nts1=52 nts2=27 dp=1 dsjw=1 dts1=9 dts2=6\r\n",
                       "ERR unknown subcommand\r\n", "clk=0 np=1\r\n"):
            port = Cdc()
            port.config = config
            with self.subTest(config=config), self.assertRaises(OSError):
                transport(port)
            self.assertTrue(port.closed)

    def test_send_uses_exact_standard_fd_brs_data_and_adapter_ack_is_not_peer_reply(self):
        port, bus = transport()
        payload = Command(Opcode.STATUS, 0, 0).encode()
        bus.send(payload)
        self.assertEqual(port.writes[-1], b"can std 600 " + payload.hex().encode() + b" BFr\n")
        self.assertIsNone(bus.receive(.05))
        with self.assertRaises(ValueError):
            bus.send(bytes(63))

    def test_reply_before_adapter_ack_is_queued_and_motor_traffic_is_ignored(self):
        port, bus = transport()
        payload = bytes(range(64))
        port.send_lines = rcv(bytes(16), identity="8001", flags="E B F r x-1") + rcv(payload) + b"OK\r\n"
        bus.send(bytes(64))
        self.assertEqual(bus.receive(.05), payload)
        self.assertIsNone(bus.receive(.05))

    def test_receive_rejects_wrong_id_type_length_fd_brs_remote_or_ambiguous_flags(self):
        for identity, flags, size in (("600", "e B F r", 64), ("601", "E B F r", 64),
                                      ("601", "e b F r", 64), ("601", "e B f r", 64),
                                      ("601", "e B F R", 64), ("601", "e B F", 64),
                                      ("601", "e B F r E", 64), ("601", "e B F r", 63)):
            with self.subTest(identity=identity, flags=flags, size=size):
                self.assertIsNone(parse_received(rcv(bytes(size), identity=identity, flags=flags).decode().strip()))
        for flags in ("e B F r x-1", "eBFr x00", "e B F r t1234 f2"):
            self.assertEqual(parse_received(rcv(flags=flags).decode().strip()), bytes(64))
        self.assertIsNone(parse_received("rcv 601 " + "x" * 128 + " e B F r"))

    def test_fragmented_lines_timeout_then_resume_and_oversize_resynchronizes(self):
        port, bus = transport()
        payload = bytes(range(64))
        line = rcv(payload)
        port.buffer.extend(line[:60])
        self.assertIsNone(bus.receive(.1))
        port.buffer.extend(line[60:])
        self.assertEqual(bus.receive(.1), payload)
        port.buffer.extend(b"z" * (MAX_LINE + 100) + b"\n" + b"\xff\xfe\n" + rcv(payload))
        self.assertEqual(bus.receive(.1), payload)
        self.assertLessEqual(len(bus._line), MAX_LINE)

    def test_interleaved_reply_queue_is_bounded(self):
        port, bus = transport()
        port.send_lines = rcv() * (MAX_REPLIES + 1) + b"OK\r\n"
        with self.assertRaisesRegex(OSError, "queue overflow"):
            bus.send(bytes(64))
        self.assertEqual(len(bus._frames), MAX_REPLIES)

    def test_err_partial_write_and_late_ack_raise_unknown_outcome(self):
        port, bus = transport()
        port.send_lines = b"ERR not in BusOn state\r\n"
        with self.assertRaisesRegex(OSError, "rejected command"):
            bus.send(bytes(64))
        port.short_write = True
        with self.assertRaisesRegex(OSError, "incomplete"):
            bus.send(bytes(64))
        port, bus = transport()
        port.send_lines = b""
        before = port.now
        with self.assertRaisesRegex(OSError, "acknowledgement timed out"):
            bus.send(bytes(64))
        self.assertAlmostEqual(port.now - before, .2)
        port.buffer.extend(b"OK\r\n")
        self.assertIsNone(bus.receive(.05))
        port.buffer.extend(b"ERR USB fault\r\n")
        with self.assertRaises(OSError):
            bus.receive(.05)

    def test_real_session_requires_peer_terminal_and_can_stop_after_adapter_error(self):
        peer = FakeBus()
        port, bus = transport(Cdc(peer=peer))
        session = Session(bus, clock=lambda: peer.now, retry_interval=.1, stop_timeout=.3)
        session.open()
        session.command(Opcode.ARM, arg=1000)
        reply = session.command(Opcode.MOVE_Z, values=(10,), timeout=1)
        self.assertEqual(reply.result, Result.OK)
        self.assertEqual(peer.motion_starts, 1)
        port.send_lines = b"ERR synthetic rejected frame\r\n"
        with self.assertRaises(SessionFailure) as caught:
            session.command(Opcode.MOVE_Z, values=(11,), timeout=1)
        self.assertFalse(caught.exception.stop_confirmed)
        self.assertTrue(session.failed)
        self.assertTrue(any(line.startswith(b"can std") and bytes.fromhex(line.decode().split()[3])[3] == Opcode.STOP for line in port.writes))

    def test_late_adapter_ok_cannot_confirm_stop_without_firmware_reply(self):
        peer = FakeBus()
        port, bus = transport(Cdc(peer=peer))
        session = Session(bus, clock=lambda: peer.now, retry_interval=.1, stop_timeout=.3)
        session.open()
        session.command(Opcode.ARM, arg=1000)
        # ACK may be delayed/stale; MCU replies are dropped, including STOP.
        peer.drop = lambda command, phase, attempt: True
        port.send_lines = b""
        write = port.write

        def delayed_ok_on_stop(data):
            if data.startswith(b"can std") and bytes.fromhex(data.decode().split()[3])[3] == Opcode.STOP:
                # The old move's late OK precedes the current STOP adapter OK.
                port.send_lines = b"OK\r\nOK\r\n"
            return write(data)
        port.write = delayed_ok_on_stop
        with self.assertRaises(SessionFailure) as caught:
            session.command(Opcode.MOVE_Z, values=(10,), timeout=1)
        self.assertFalse(caught.exception.stop_confirmed)
        self.assertEqual(peer.stop_starts, 1)
        self.assertTrue(session.failed)

    def test_optional_dependency_and_constructor_failure_cleanup(self):
        with patch.dict(sys.modules, {"serial": None}), self.assertRaisesRegex(ValueError, "pip install pyserial"):
            FdcanusbTransport("/dev/cu.fake")
        port = Cdc()
        port.short_write = True
        with self.assertRaises(OSError):
            transport(port)
        self.assertTrue(port.closed)
        for timeout in (-1, math.inf, math.nan, True):
            _, bus = transport()
            with self.assertRaises(ValueError):
                bus.receive(timeout)

    def test_cli_fdcanusb_is_explicit_lazy_and_closed(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "setup.json"
            path.write_text(json.dumps(synthetic_setup()), encoding="utf-8")
            with patch("scara_host.__main__.FdcanusbTransport", side_effect=AssertionError("adapter opened")), \
                    contextlib.redirect_stdout(io.StringIO()):
                self.assertEqual(main(["arm-test", str(path), "--fdcanusb", "/dev/cu.fake"]), 0)
            bus = Mock()
            reply = Mock()
            reply.as_dict.return_value = {"command": "STOP"}
            with patch("scara_host.__main__.FdcanusbTransport", return_value=bus) as factory, \
                    patch("scara_host.__main__.run_console", return_value=reply), \
                    contextlib.redirect_stdout(io.StringIO()):
                self.assertEqual(main(["arm-test", str(path), "--execute", "--fdcanusb", "/dev/cu.fake"]), 0)
            factory.assert_called_once_with("/dev/cu.fake")
            bus.close.assert_called_once()


if __name__ == "__main__":
    unittest.main()
