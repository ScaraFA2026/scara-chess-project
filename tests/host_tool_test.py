import contextlib
import io
import json
import math
import os
from pathlib import Path
import struct
import sys
import tempfile
import unittest
from unittest.mock import patch, Mock
import zlib

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
from scara_host.protocol import Command, Opcode, Phase, Reply, Result
from scara_host.transport import transact, UnknownOutcome, SocketCan
from scara_host.kinematics import load_geometry, solve
from scara_host.__main__ import main


def reply_bytes(command, phase=Phase.COMPLETE, result=Result.OK, boot=99, session=None):
    frame = bytearray(64)
    struct.pack_into("<2sBBIIB3x", frame, 0, b"SC", 2, command.opcode | 0x80,
                     command.session if session is None else session, command.command_id, 40)
    struct.pack_into("<BBHIII6f", frame, 16, phase, result, 0, boot,
                     command.command_id if phase == Phase.ACCEPTED else 0, 0, *([math.nan] * 6))
    struct.pack_into("<I", frame, 56, zlib.crc32(frame[:56]))
    return bytes(frame)


class FakeTransport:
    def __init__(self, replies=()):
        self.replies = list(replies)
        self.sent = []
        self.now = 0.0

    def send(self, frame):
        self.sent.append(frame)

    def receive(self, timeout):
        self.now += min(timeout, 0.1)
        return self.replies.pop(0) if self.replies else None


class ProtocolTests(unittest.TestCase):
    def test_status_golden_vector(self):
        frame = Command(Opcode.STATUS, 0, 0).encode()
        self.assertEqual(frame.hex(), "53430201000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000009599910900000000")

    def test_joint_wire_units_and_offset(self):
        frame = Command(Opcode.MOVE_JOINT, 123, 2, 1, (0.25,), boot_token=99).encode()
        self.assertEqual(struct.unpack_from("<II", frame, 4), (123, 2))
        self.assertEqual(frame[12], 8)
        self.assertEqual(struct.unpack_from("<If", frame, 16), (1, 0.25))
        self.assertEqual(struct.unpack_from("<I", frame, 52)[0], 99)
        self.assertEqual(frame.hex(), "534302097b0000000200000008000000010000000000803e0000000000000000000000000000000000000000000000000000000063000000771da13600000000")

    def test_boot_identity_is_required_and_checked_before_send(self):
        for token in (0, True, -1, 2**32):
            with self.assertRaises(ValueError):
                Command(Opcode.STOP, 1, 2, boot_token=token).encode()
        with self.assertRaises(ValueError):
            Command(Opcode.STATUS, 0, 0, boot_token=99).encode()
        for token in (None, True, 100):
            transport = FakeTransport()
            with self.assertRaises(ValueError):
                transact(transport, Command(Opcode.STOP, 1, 2, boot_token=99), boot_token=token)
            self.assertEqual(transport.sent, [])

    def test_last_id_is_reserved_for_stop_or_disarm(self):
        for op in (Opcode.ARM, Opcode.MOVE_Z, Opcode.RECOVER):
            with self.assertRaises(ValueError): Command(op, 1, 0xffffffff, boot_token=99).encode()
        for op in (Opcode.STOP, Opcode.DISARM):
            frame = Command(op, 1, 0xffffffff, boot_token=99).encode()
            self.assertEqual(struct.unpack_from("<I", frame, 8)[0], 0xffffffff)

    def test_prepare_z_is_an_explicit_empty_payload_command(self):
        frame = Command(Opcode.PREPARE_Z, 12, 4, boot_token=99).encode()
        self.assertEqual(frame[3], 17)
        self.assertEqual(frame[12], 0)

    def test_reject_nonfinite_overflow_and_wrong_fields(self):
        for value in (math.nan, math.inf, -math.inf, 1e100, 10**1000, True, "1"):
            with self.assertRaises(ValueError):
                Command(Opcode.MOVE_Z, 1, 2, values=(value,), boot_token=99).encode()
        invalid = [Command(Opcode.STATUS, 0, 1), Command(Opcode.ARM, 1, 2, 0, boot_token=99),
                   Command(Opcode.ARM, 1, 2, 60001, boot_token=99), Command(Opcode.REFERENCE, 1, 2, 2, boot_token=99),
                   Command(Opcode.MOVE_XY, 1, 2, values=(1,), boot_token=99), Command(Opcode.MOVE_Z, 0, 2, values=(1,), boot_token=99),
                   Command(Opcode.STOP, 1, -1, boot_token=99), Command(Opcode.STOP, 1, 2**32, boot_token=99),
                   Command(Opcode.STOP, 1, 2, 8, boot_token=99), Command(Opcode.DIAG_STAGE, 1, 2, 4, boot_token=99),
                   Command(Opcode.OPEN_SESSION, 1, 2, 99, boot_token=99), Command(Opcode.OPEN_SESSION, 1, 1, 0, boot_token=99)]
        for command in invalid:
            with self.subTest(command=command), self.assertRaises(ValueError):
                command.encode()

    def test_unknown_telemetry_is_null(self):
        response = Reply.decode(reply_bytes(Command(Opcode.STATUS, 0, 0)))
        self.assertEqual(response.values, (None,) * 6)
        json.dumps(response.as_dict(), allow_nan=False)

    def test_malformed_reply(self):
        valid = reply_bytes(Command(Opcode.STATUS, 0, 0))
        for length in range(64):
            with self.assertRaises(ValueError): Reply.decode(valid[:length])
        for index in (0, 2, 3, 12, 13, 16, 32, 56, 60):
            damaged = bytearray(valid); damaged[index] ^= 1
            with self.assertRaises(ValueError): Reply.decode(damaged)

    def test_inconsistent_reply_cannot_claim_success(self):
        command = Command(Opcode.STOP, 1, 2, boot_token=99)
        for phase, result in ((Phase.REJECTED, Result.OK), (Phase.COMPLETE, Result.BUSY),
                              (Phase.ACCEPTED, Result.TIMEOUT)):
            with self.assertRaises(ValueError): Reply.decode(reply_bytes(command, phase, result))
        valid = bytearray(reply_bytes(command, Phase.ACCEPTED))
        for offset, value in ((2, 1), (20, 0), (24, 3)):
            invalid = bytearray(valid);invalid[offset] = value
            struct.pack_into("<I", invalid, 56, zlib.crc32(invalid[:56]))
            with self.assertRaises(ValueError): Reply.decode(invalid)

    def test_socketcan_wire_layout_and_rejects_wrong_frames(self):
        transport = SocketCan.__new__(SocketCan)
        transport.sock = Mock()
        transport.sock.send.return_value = 72
        command = Command(Opcode.STOP, 1, 2, boot_token=99).encode()
        transport.send(command)
        transport.sock.setblocking.assert_called_with(False)
        self.assertEqual(transport.sock.send.call_args.args[0], struct.pack("=IBB2x64s", 0x600, 64, 1, command))
        for size in (0, 63, 65):
            with self.assertRaises(ValueError): transport.send(bytes(size))
        payload = reply_bytes(Command(Opcode.STATUS, 0, 0))
        for can_id, size in ((0x600, 64), (0x601 | 0x80000000, 64), (0x601 | 0x40000000, 64), (0x601, 8)):
            transport.sock.recv.return_value = struct.pack("=IBB2x64s", can_id, size, 1, payload)
            self.assertIsNone(transport.receive(0.2))
        transport.sock.recv.return_value = bytes(16)
        self.assertIsNone(transport.receive(0.2))
        transport.sock.recv.return_value = struct.pack("=IBB2x64s", 0x601, 64, 1, payload)
        self.assertEqual(transport.receive(0.2), payload)

    def test_acceptance_is_not_completion_and_retries_are_identical(self):
        command = Command(Opcode.MOVE_Z, 10, 3, values=(20,), boot_token=99)
        transport = FakeTransport([reply_bytes(command, Phase.ACCEPTED), None, None,
                                   reply_bytes(command, Phase.COMPLETE)])
        phases = []
        reply = transact(transport, command, boot_token=99, clock=lambda: transport.now,
                         on_reply=lambda r: phases.append(r.phase))
        self.assertEqual(phases, [Phase.ACCEPTED, Phase.COMPLETE])
        self.assertEqual(reply.result, Result.OK)
        self.assertGreaterEqual(len(transport.sent), 2)
        self.assertEqual(set(transport.sent), {command.encode()})

    def test_unknown_outcome_timeout_never_changes_id(self):
        command = Command(Opcode.MAGNET, 10, 4, 1, boot_token=99)
        transport = FakeTransport()
        with self.assertRaises(UnknownOutcome):
            transact(transport, command, boot_token=99, timeout=0.7, clock=lambda: transport.now)
        self.assertEqual(set(transport.sent), {command.encode()})

    def test_reset_aborts_without_new_session_or_rearm(self):
        command = Command(Opcode.MOVE_Z, 10, 4, values=(20,), boot_token=99)
        transport = FakeTransport([reply_bytes(command, boot=100)])
        with self.assertRaises(UnknownOutcome):
            transact(transport, command, boot_token=99, clock=lambda: transport.now)
        self.assertEqual(len(transport.sent), 1)

    def test_unrelated_response_ignored_fault_is_terminal(self):
        command = Command(Opcode.MOVE_Z, 10, 4, values=(20,), boot_token=99)
        other = Command(Opcode.MOVE_Z, 10, 3, values=(20,), boot_token=99)
        transport = FakeTransport([reply_bytes(other), reply_bytes(command, result=Result.STALE)])
        reply = transact(transport, command, boot_token=99, clock=lambda: transport.now)
        self.assertEqual(reply.result, Result.STALE)

    def test_missing_boot_token_blocks_send(self):
        transport = FakeTransport()
        with self.assertRaises(ValueError):
            transact(transport, Command(Opcode.STOP, 1, 2, boot_token=99), boot_token=None)
        self.assertEqual(transport.sent, [])

    def test_bus_io_failure_reports_unknown_outcome(self):
        command = Command(Opcode.MOVE_Z, 10, 4, values=(20,), boot_token=99)
        transport = FakeTransport()
        with patch.object(transport, "receive", side_effect=OSError("bus went away")):
            with self.assertRaises(UnknownOutcome):
                transact(transport, command, boot_token=99, clock=lambda: transport.now)
        self.assertEqual(transport.sent, [command.encode()])
        transport = FakeTransport()
        with patch.object(transport, "send", side_effect=BlockingIOError("queue full")):
            with self.assertRaises(UnknownOutcome):
                transact(transport, command, boot_token=99, clock=lambda: transport.now)

    def test_invalid_host_deadline_never_sends(self):
        for timeout in (math.nan, math.inf, -1, 0, 1e100):
            transport = FakeTransport()
            with self.assertRaises(ValueError):
                transact(transport, Command(Opcode.STATUS, 0, 0), boot_token=None, timeout=timeout)
            self.assertEqual(transport.sent, [])

    def test_late_reply_and_reporting_error_are_unknown_after_send(self):
        command = Command(Opcode.STOP, 1, 2, boot_token=99)
        transport = FakeTransport([reply_bytes(command)])
        def late_reply(timeout):
            transport.now += 2
            return reply_bytes(command)
        with patch.object(transport, "receive", side_effect=late_reply), self.assertRaises(UnknownOutcome):
            transact(transport, command, boot_token=99, timeout=1, clock=lambda: transport.now)
        self.assertEqual(len(transport.sent), 1)
        transport = FakeTransport([reply_bytes(command)])
        def broken_output(reply):
            raise BrokenPipeError("output closed")
        with self.assertRaises(UnknownOutcome):
            transact(transport, command, boot_token=99, on_reply=broken_output, clock=lambda: transport.now)
        self.assertEqual(len(transport.sent), 1)

    def test_encode_cli_does_not_open_can(self):
        with patch("scara_host.__main__.SocketCan", side_effect=AssertionError("CAN opened")):
            stream = io.StringIO()
            with contextlib.redirect_stdout(stream):
                self.assertEqual(main(["encode", "move-xy", "--session", "10", "--id", "5",
                                       "--values", "0.2", "0.4", "--boot-token", "99"]), 0)
            self.assertFalse(json.loads(stream.getvalue())["sent"])


class GeometryTests(unittest.TestCase):
    def test_oversized_configuration_number_is_locally_rejected(self):
        with tempfile.TemporaryDirectory() as folder:
            path=Path(folder)/"huge.json"
            path.write_text(json.dumps({"schema_version":1,"frame_name":"test","link0_mm":10**1000}), encoding="utf-8")
            with self.assertRaises(ValueError): load_geometry(path)

    def test_solver_output_requires_a_joint_result_object(self):
        from scara_host.kinematics import GEOMETRY_FIELDS
        geometry={name:1.0 for name in GEOMETRY_FIELDS}
        for response in ("[]", "null", '{}', '{"joint0_rad":false,"joint1_rad":1}'):
            result=Mock(returncode=0,stdout=response)
            with patch("scara_host.kinematics.subprocess.run", return_value=result), self.assertRaises(ValueError):
                solve("unused",geometry,1,1,"positive")

    def test_template_is_deliberately_not_usable(self):
        with self.assertRaises(ValueError):
            load_geometry(Path(__file__).resolve().parents[1] / "src/scara_host/geometry.unset.json")

    @unittest.skipUnless(os.environ.get("SCARA_IK_EXE"), "set SCARA_IK_EXE to compiled native solver")
    def test_python_cpp_pipeline_and_frame(self):
        # Synthetic fixture only: physical geometry remains unset.
        config = {"schema_version": 1, "frame_name": "synthetic",
                  "link0_mm": 200, "link1_mm": 150, "tool_x_mm": 0, "tool_y_mm": 0,
                  "frame_x_mm": 10, "frame_y_mm": 20, "frame_yaw_rad": math.pi/2,
                  "joint0_min_rad": -math.pi, "joint0_max_rad": math.pi,
                  "joint1_min_rad": -math.pi, "joint1_max_rad": math.pi,
                  "min_singularity_sine": 0.001}
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "synthetic.json"
            path.write_text(json.dumps(config), encoding="utf-8")
            geometry = load_geometry(path)
            q = solve(os.environ["SCARA_IK_EXE"], geometry, 130, -190, "positive")
            self.assertAlmostEqual(q[0], 0)
            self.assertAlmostEqual(q[1], math.pi/2)
            stream = io.StringIO()
            with contextlib.redirect_stdout(stream), patch("scara_host.__main__.SocketCan",
                                                           side_effect=AssertionError("CAN opened")):
                self.assertEqual(main(["ik-move", "--config", str(path), "--solver", os.environ["SCARA_IK_EXE"],
                                       "--elbow", "positive", "--xy-mm", "130", "-190", "--session", "10", "--id", "2", "--boot-token", "99"]), 0)
            frame = bytes.fromhex(json.loads(stream.getvalue())["hex"])
            self.assertEqual(frame[3], Opcode.MOVE_XY)
            self.assertAlmostEqual(struct.unpack_from("<2f", frame, 16)[1], math.pi/2, places=6)
            with self.assertRaises(ValueError):
                solve(os.environ["SCARA_IK_EXE"], geometry, 10000, 0, "positive")


if __name__ == "__main__":
    unittest.main()
