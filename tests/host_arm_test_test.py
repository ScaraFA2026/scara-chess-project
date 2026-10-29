"""PC ARM-test console/serial tests. All buses and serial ports are synthetic."""
import contextlib
import io
import json
import math
from pathlib import Path
import random
import queue
import struct
import sys
import tempfile
import unittest
from unittest.mock import Mock, patch
import zlib

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
from scara_host.arm_test import (ARM_TEST_MODE, ARM_TEST_REQUESTED, ConsoleInput,
                                 parse_command, run_console, setup_template, validate_setup)
from scara_host.__main__ import main
from scara_host.protocol import Command, GameAction, Opcode, Phase, Result
from scara_host.serial_transport import SerialTransport, decode_frame, encode_frame
from scara_host.session import Session, SessionCancelled, SessionFailure
from host_session_test import FakeBus, armed_session


def synthetic_setup():
    # Synthetic coordinates prove host behavior; they are not robot calibration.
    return {"schema_version": 1, "reviewed": True, "lease_ms": 1000,
            "operation_timeout_s": 5, "clearance_z_mm": 50}


class ArmBus(FakeBus):
    def __init__(self):
        super().__init__()
        self.mode = True
        self.request_at = 0.2
        self.request_revoked = False
        self.state = 1

    def send(self, payload):
        op = Opcode(payload[3])
        arg = struct.unpack_from("<I", payload, 16)[0]
        if op == Opcode.GAME_CONTROL and arg == GameAction.START:
            self.state = 4
        elif op in (Opcode.STOP, Opcode.DISARM):
            self.request_revoked = True
            self.state = 6
        super().send(payload)

    def frame(self, command, phase=Phase.COMPLETE, result=Result.OK):
        frame = bytearray(super().frame(command, phase, result))
        if command.opcode == Opcode.APP_STATUS:
            requested = self.session and self.now >= self.request_at and not self.request_revoked
            bits = (ARM_TEST_MODE if self.mode else 0) | (ARM_TEST_REQUESTED if requested else 0)
            struct.pack_into("<6f", frame, 32, self.state, 1, bits, math.nan, math.nan, math.nan)
            struct.pack_into("<I", frame, 56, zlib.crc32(frame[:56]))
        return bytes(frame)


class Inputs:
    def __init__(self, bus, *, lines=(), stop_after=2.5):
        self.bus = bus
        self.lines = list(lines)
        self.stop_after = stop_after
        self.started = False
        self.started_at = None
        self.activation_state = None

    def start(self):
        self.started = True

    def activate_after_playing(self):
        self.started_at = self.bus.now
        self.activation_state = self.bus.state
        return "Synthetic input enabled after PLAYING"

    def cancel_requested(self):
        return self.started_at is not None and self.bus.now >= self.started_at + self.stop_after

    def next_line(self, timeout):
        self.bus.receive(timeout)
        return self.lines.pop(0) if self.lines else None


class FakeSerial:
    def __init__(self, chunks=()):
        self.chunks = list(chunks)
        self.now = 0
        self.timeout = 0
        self.writes = []
        self.closed = False
        self.short = False

    def write(self, payload):
        self.writes.append(payload)
        return len(payload) - int(self.short)

    def read(self, count):
        if self.chunks:
            data = self.chunks.pop(0)
            if len(data) > count:
                self.chunks.insert(0, data[count:])
            return data[:count]
        self.now += self.timeout
        return b""

    def close(self):
        self.closed = True


class SerialTests(unittest.TestCase):
    def test_cobs_roundtrip_all_zero_all_nonzero_and_every_byte_value(self):
        rng = random.Random(823)
        samples = [bytes(64), bytes([255]) * 64, bytes(range(64)),
                   bytes(range(192, 256))] + [bytes(rng.randrange(256) for _ in range(64)) for _ in range(512)]
        for payload in samples:
            encoded = encode_frame(payload)
            self.assertEqual(len(encoded), 66)
            self.assertEqual(encoded[-1], 0)
            self.assertNotIn(0, encoded[:-1])
            self.assertEqual(decode_frame(encoded[:-1]), payload)

    def test_malformed_and_incomplete_cobs_are_rejected(self):
        for bad in (b"", b"\0", bytes([65]), b"\x01" * 66, b"\x01" * 64,
                    b"\x41" + bytes([2]) * 63):
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                decode_frame(bad)
        for count in (0, 63, 65):
            with self.assertRaises(ValueError):
                encode_frame(bytes(count))

    def test_serial_options_sync_and_split_frames_preserve_exact_payload(self):
        payload = Command(Opcode.STATUS, 0, 0).encode()
        wire = encode_frame(payload)
        port = FakeSerial([wire[:7], wire[7:53], wire[53:]])
        factory = Mock(return_value=port)
        bus = SerialTransport("COMsynthetic", serial_factory=factory, clock=lambda: port.now)
        self.assertEqual(factory.call_args.kwargs["baudrate"], 115200)
        self.assertEqual(factory.call_args.kwargs["bytesize"], 8)
        self.assertEqual(factory.call_args.kwargs["write_timeout"], 0.1)
        self.assertEqual(port.writes, [b"\0"])
        self.assertEqual(bus.receive(.2), payload)
        bus.send(payload)
        self.assertEqual(port.writes[-1], wire)
        bus.close()
        self.assertTrue(port.closed)

    def test_oversize_noise_discards_to_delimiter_then_receives_valid_frame(self):
        payload = bytes(range(64))
        port = FakeSerial([bytes([3]) * 400 + b"\0\x08\x01\0" + encode_frame(payload)])
        bus = SerialTransport("fake", serial_factory=lambda **_: port, clock=lambda: port.now)
        self.assertEqual(bus.receive(.2), payload)
        self.assertLessEqual(len(bus._encoded), 65)
        self.assertIsNone(bus.receive(.2))
        self.assertAlmostEqual(port.now, .2)

    def test_partial_frame_survives_timeout_and_short_write_is_unknown(self):
        payload = bytes(range(64))
        port = FakeSerial([encode_frame(payload)[:20]])
        bus = SerialTransport("fake", serial_factory=lambda **_: port, clock=lambda: port.now)
        self.assertIsNone(bus.receive(.1))
        port.chunks.append(encode_frame(payload)[20:])
        self.assertEqual(bus.receive(.1), payload)
        port.short = True
        with self.assertRaises(OSError):
            bus.send(payload)
        for timeout in (-1, math.inf, math.nan, True):
            with self.assertRaises(ValueError):
                bus.receive(timeout)

    def test_missing_pyserial_is_lazy_and_sync_failure_closes_port(self):
        with patch.dict(sys.modules, {"serial": None}):
            self.assertEqual(len(encode_frame(bytes(64))), 66)
            with self.assertRaisesRegex(ValueError, "pip install pyserial"):
                SerialTransport("fake")
        port = FakeSerial()
        port.short = True
        with self.assertRaises(OSError):
            SerialTransport("fake", serial_factory=lambda **_: port)
        self.assertTrue(port.closed)


class SetupAndCommandTests(unittest.TestCase):
    def test_setup_rejects_unset_or_unsafe_or_unknown_fields(self):
        with self.assertRaises(ValueError):
            validate_setup(setup_template())
        for key, value in (("schema_version", True), ("reviewed", "yes"), ("lease_ms", 999),
                           ("lease_ms", True), ("operation_timeout_s", math.nan),
                           ("operation_timeout_s", 0), ("clearance_z_mm", None),
                           ("clearance_z_mm", 1e100), ("geometry_guess", 1)):
            data = synthetic_setup()
            data[key] = value
            with self.subTest(key=key, value=value), self.assertRaises(ValueError):
                validate_setup(data)
        data = synthetic_setup()
        data["reviewed"] = False
        session = Mock()
        with self.assertRaises(ValueError):
            run_console(validate_setup(data), session)
        session.open.assert_not_called()

    def test_target_parser_units_and_square_metadata(self):
        setup = validate_setup(synthetic_setup())
        steps = parse_command("move .1 .2 10 .3 .4 12 90 -90 e2 e4", setup)
        self.assertEqual(steps[0].opcode, Opcode.MOVE_LABELS)
        self.assertEqual(steps[0].arg, 12 | (28 << 6))
        self.assertEqual(steps[1].opcode, Opcode.PICK_PLACE_ORIENTED)
        self.assertEqual(steps[1].values, (.1, .2, 10, .3, .4, 12, 90, -90))
        self.assertEqual(parse_command("rotation -30", setup)[0].values, (-30,))
        self.assertEqual(parse_command("xy .1 -.2", setup)[0].values, (.1, -.2))

    def test_entire_command_validates_before_any_labels_or_motion(self):
        setup = validate_setup(synthetic_setup())
        for line in ("move 0 0 1 0 0 1 0", "move 0 0 50 0 0 1 0 0", "move nan 0 1 0 0 1 0 0 a1 b1",
                     "move 0 0 1 0 0 1 inf 0", "move 0 0 1 0 0 1 0 0 a9 b1", "z 1e100",
                     "status extra", "recover", "arm", "__import__('os').system('anything')"):
            with self.subTest(line=line), self.assertRaises(ValueError):
                parse_command(line, setup)

    def test_console_input_stop_eof_and_overflow_preempt_queued_motion(self):
        for text in ("z 5\nstop\n", "z 5\nquit\n", "z 5\n", "x" * 5000):
            inputs = ConsoleInput(io.StringIO(text))
            inputs._read()
            self.assertTrue(inputs.cancel_requested())
        inputs = ConsoleInput(io.StringIO("ready test\n" + "z 1\n" * 40), nonce_factory=lambda: "test")
        inputs.activate_after_playing()
        inputs._read()
        self.assertTrue(inputs.cancel_requested())
        self.assertLessEqual(inputs.lines.qsize(), 32)

    def test_input_discards_preplaying_and_buffered_lines_until_fresh_ready_code(self):
        class Stream:
            def __init__(self):
                self.lines = queue.Queue()
                self.read = queue.Queue()

            def readline(self, limit):
                self.read.put(True)
                return self.lines.get(timeout=2)
        stream = Stream()
        inputs = ConsoleInput(stream, nonce_factory=lambda: "fresh9")
        inputs.start()
        stream.read.get(timeout=2)
        stream.lines.put("z 10\n")
        stream.read.get(timeout=2)  # Proves the early line was consumed.
        self.assertTrue(inputs.lines.empty())
        notice = inputs.activate_after_playing()
        self.assertIn("ready fresh9", notice)
        # Even a line whose read began before activation cannot move the arm.
        for text in ("move 0 0 1 0 0 1 0 0\n", "ready old\n", "z 20\n"):
            stream.lines.put(text)
            stream.read.get(timeout=2)
            self.assertTrue(inputs.lines.empty())
        stream.lines.put("ready fresh9\n")
        stream.read.get(timeout=2)
        self.assertTrue(inputs.lines.empty())
        stream.lines.put("z 30\n")
        stream.read.get(timeout=2)
        self.assertEqual(inputs.next_line(.1), "z 30\n")
        stream.lines.put("stop\n")
        self.assertTrue(inputs.stopped.wait(2))


class ConsoleTests(unittest.TestCase):
    def run_fake(self, bus=None, inputs=None, **kwargs):
        bus = ArmBus() if bus is None else bus
        inputs = Inputs(bus) if inputs is None else inputs
        session = Session(bus, clock=lambda: bus.now, retry_interval=.1, stop_timeout=.3)
        reply = run_console(validate_setup(synthetic_setup()), session, inputs=inputs,
                            emit=lambda _: None, sleep=lambda seconds: bus.receive(seconds), **kwargs)
        return bus, inputs, session, reply

    def test_button_precedes_setup_real_homing_precedes_playing_and_idle_renews(self):
        bus, inputs, session, reply = self.run_fake()
        self.assertTrue(inputs.started)
        self.assertEqual(inputs.activation_state, 4)
        setup_frames = [(at, frame) for at, frame in bus.sent if frame[3] not in (Opcode.STATUS, Opcode.APP_STATUS, Opcode.OPEN_SESSION, Opcode.ARM, Opcode.STOP)]
        self.assertTrue(all(at >= bus.request_at for at, _ in setup_frames))
        unique_frames = list(dict.fromkeys(frame for _, frame in setup_frames))
        self.assertEqual([frame[3] for frame in unique_frames],
                         [Opcode.PREPARE_Z, Opcode.PREPARE_ROTATION, Opcode.REFERENCE, Opcode.REFERENCE,
                          Opcode.HOME_Z, Opcode.MOVE_Z, Opcode.HOME_ROTATION,
                          Opcode.GAME_CONTROL, Opcode.GAME_CONTROL, Opcode.GAME_CONTROL])
        self.assertGreaterEqual(bus.arm_starts, 5)
        self.assertEqual(bus.motion_starts, 3)
        self.assertEqual(reply.opcode, Opcode.STOP)
        self.assertFalse(session.armed)
        self.assertIsNone(session.cancel_requested)

    def test_status_uses_opened_session_to_refresh_button_window(self):
        bus, session = armed_session()
        discovery = bus.sent[0][1]
        self.assertEqual(struct.unpack_from("<I", discovery, 4)[0], 0)
        for application in (False, True):
            session.status(application=application)
            frame = bus.sent[-1][1]
            self.assertEqual(struct.unpack_from("<I", frame, 4)[0], session.session)
            self.assertEqual(struct.unpack_from("<I", frame, 8)[0], 0)
            self.assertEqual(struct.unpack_from("<I", frame, 52)[0], 0)

    def test_non_test_firmware_and_fault_never_start_motion_or_enable_input(self):
        for mode, state in ((False, 1), (True, 8), (True, 4)):
            bus = ArmBus()
            bus.mode, bus.state = mode, state
            inputs = Inputs(bus)
            with self.subTest(mode=mode, state=state), self.assertRaises(SessionFailure) as caught:
                self.run_fake(bus, inputs)
            self.assertTrue(caught.exception.stop_confirmed)
            self.assertTrue(inputs.started)
            self.assertIsNone(inputs.activation_state)
            self.assertEqual(bus.arm_starts, 0)
            self.assertEqual(bus.motion_starts, 0)

    def test_move_and_invalid_lines_do_not_bypass_validation(self):
        bus = ArmBus()
        inputs = Inputs(bus, lines=("move nan 0 1 0 0 1 0 0 a1 b2", "recover",
                                    "move .1 .2 10 .3 .4 12 0 0 a1 b2", "status"))
        self.run_fake(bus, inputs)
        self.assertEqual(bus.motion_starts, 4)
        labels = [frame for _, frame in bus.sent if frame[3] == Opcode.MOVE_LABELS]
        self.assertEqual(len(labels), 1)
        self.assertFalse(any(frame[3] == Opcode.RECOVER for _, frame in bus.sent))

    def test_typed_stop_during_pending_motion_uses_single_owner_bounded_stop(self):
        bus = ArmBus()
        inputs = Inputs(bus, lines=("move .1 .2 10 .3 .4 12 0 0",), stop_after=.15)
        _, _, session, reply = self.run_fake(bus, inputs)
        self.assertEqual(bus.motion_starts, 4)
        self.assertEqual(bus.stop_starts, 1)
        self.assertIsNone(bus.active)
        self.assertEqual(reply.opcode, Opcode.STOP)
        self.assertTrue(session.failed)
        self.assertLessEqual(bus.now - inputs.started_at, .21)

    def test_physical_fault_stops_and_never_auto_rearms(self):
        bus = ArmBus()
        original_send = bus.send

        def fault_move(payload):
            if payload[3] == Opcode.PICK_PLACE_ORIENTED:
                bus.motion_result = Result.DEVICE_FAULT
            original_send(payload)
        bus.send = fault_move
        inputs = Inputs(bus, lines=("move 0 0 1 0 0 1 0 0", "z 4"))
        with self.assertRaises(SessionFailure) as caught:
            self.run_fake(bus, inputs)
        self.assertTrue(caught.exception.stop_confirmed)
        self.assertEqual(bus.motion_starts, 4)
        self.assertEqual(bus.stop_starts, 1)
        self.assertFalse(bus.armed)

    def test_cancellation_hook_never_cancels_its_own_stop_transaction(self):
        bus, session = armed_session()
        session.cancel_requested = lambda: bus.now >= .15
        with self.assertRaises(SessionCancelled) as caught:
            session.command(Opcode.MOVE_Z, values=(20,), timeout=2)
        self.assertTrue(caught.exception.stop_confirmed)
        self.assertEqual(bus.stop_starts, 1)
        self.assertLessEqual(bus.now, .2)

    def test_ctrl_c_stops_before_propagating_and_does_not_enable_input(self):
        bus = ArmBus()
        inputs = Inputs(bus)
        receive = bus.receive
        interrupted = False

        def interrupt_once(timeout):
            nonlocal interrupted
            if bus.active and not interrupted:
                interrupted = True
                raise KeyboardInterrupt()
            return receive(timeout)
        bus.receive = interrupt_once
        with self.assertRaises(KeyboardInterrupt) as caught:
            self.run_fake(bus, inputs)
        self.assertTrue(caught.exception.stop_confirmed)
        self.assertIsNone(inputs.activation_state)
        self.assertEqual(bus.stop_starts, 1)

    def test_revoked_physical_request_fails_without_recovery(self):
        bus = ArmBus()
        inputs = Inputs(bus)
        bus.schedule(1, lambda: setattr(bus, "request_revoked", True))
        with self.assertRaises(SessionFailure) as caught:
            self.run_fake(bus, inputs)
        self.assertTrue(caught.exception.stop_confirmed)
        self.assertEqual(bus.motion_starts, 3)
        self.assertEqual(bus.stop_starts, 1)


class CliTests(unittest.TestCase):
    def test_template_dry_run_and_unreviewed_execution_do_not_open_transports(self):
        with tempfile.TemporaryDirectory() as directory, \
                patch("scara_host.__main__.SerialTransport", side_effect=AssertionError("serial opened")), \
                patch("scara_host.__main__.SocketCan", side_effect=AssertionError("CAN opened")):
            path = Path(directory) / "setup.json"
            data = synthetic_setup()
            path.write_text(json.dumps(data), encoding="utf-8")
            output = io.StringIO()
            with contextlib.redirect_stdout(output):
                self.assertEqual(main(["arm-test", str(path)]), 0)
            self.assertFalse(json.loads(output.getvalue())["sent"])
            output = io.StringIO()
            with contextlib.redirect_stdout(output):
                self.assertEqual(main(["arm-test", "--template"]), 0)
            self.assertIsNone(json.loads(output.getvalue())["clearance_z_mm"])
            data["reviewed"] = False
            path.write_text(json.dumps(data), encoding="utf-8")
            with contextlib.redirect_stderr(io.StringIO()):
                self.assertEqual(main(["arm-test", str(path), "--execute", "--serial", "COMfake"]), 2)

    def test_cli_closes_serial_after_interrupt_without_duplicate_stop(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "setup.json"
            path.write_text(json.dumps(synthetic_setup()), encoding="utf-8")
            bus = Mock()
            error = KeyboardInterrupt()
            error.stop_confirmed = True
            output = io.StringIO()
            with patch("scara_host.__main__.SerialTransport", return_value=bus), \
                    patch("scara_host.__main__.run_console", side_effect=error), \
                    contextlib.redirect_stderr(output):
                self.assertEqual(main(["arm-test", str(path), "--execute", "--serial", "COMfake"]), 130)
            self.assertTrue(json.loads(output.getvalue())["stop_confirmed"])
            bus.close.assert_called_once()
            bus.send.assert_not_called()


if __name__ == "__main__":
    unittest.main()
