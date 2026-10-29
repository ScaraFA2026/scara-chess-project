"""Deterministic protocol peer; no SocketCAN or physical hardware is opened."""
import contextlib
import heapq
import io
import json
import math
from pathlib import Path
import struct
import sys
import tempfile
import unittest
from unittest.mock import Mock, patch
import zlib

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
from scara_host.protocol import Command, GameAction, Opcode, Phase, Result
from scara_host.session import Session, SessionFailure
from scara_host.runner import execute_recipe, template, validate_recipe
from scara_host.__main__ import main


class FakeBus:
    def __init__(self):
        self.now = 0.0
        self.boot = 99
        self.session = 0
        self.armed = False
        self.diagnostic = False
        self.lease_deadline = 0.0
        self.active = None
        self.cache = {}
        self.events = []
        self.serial = 0
        self.sent = []
        self.attempts = {}
        self.motion_starts = 0
        self.arm_starts = 0
        self.stop_starts = 0
        self.motion_duration = 0.2
        self.motion_result = Result.OK
        self.reject_renewal = None
        self.drop = lambda command, phase, attempt: False
        self.delay = lambda command, phase: 0.0

    def schedule(self, when, callback):
        self.serial += 1
        heapq.heappush(self.events, (when, self.serial, callback))

    def frame(self, command, phase=Phase.COMPLETE, result=Result.OK):
        frame = bytearray(64)
        session = self.session if command.opcode in (Opcode.STATUS, Opcode.APP_STATUS) else command.session
        active = self.active.command_id if self.active else 0
        if phase == Phase.ACCEPTED:
            active = command.command_id
        struct.pack_into("<2sBBIIB3x", frame, 0, b"SC", 2, int(command.opcode) | 0x80,
                         session, command.command_id, 40)
        struct.pack_into("<BBHIII6f", frame, 16, phase, result, int(self.armed) | (2 if self.diagnostic else 0), self.boot,
                         active, 0, *([math.nan] * 6))
        struct.pack_into("<I", frame, 56, zlib.crc32(frame[:56]))
        return bytes(frame)

    def emit(self, command, phase=Phase.COMPLETE, result=Result.OK, *, remember=True):
        response = self.frame(command, phase, result)
        key = (command.session, command.command_id)
        if remember:
            self.cache[key] = response
        self._emit_bytes(command, phase, response)

    def _emit_bytes(self, command, phase, response):
        attempt = self.attempts.get((command.opcode, command.command_id), 0)
        if not self.drop(command, phase, attempt):
            self.schedule(self.now + self.delay(command, phase), lambda: response)

    def finish(self, command, result=Result.OK):
        if self.active != command:
            return
        self.active = None
        self.emit(command, result=result)

    def reboot(self):
        self.boot += 1
        self.session = 0
        self.armed = False
        self.active = None
        self.cache.clear()

    def send(self, payload):
        self.sent.append((self.now, payload))
        op = Opcode(payload[3])
        session, identity = struct.unpack_from("<II", payload, 4)
        token = struct.unpack_from("<I", payload, 52)[0]
        arg = struct.unpack_from("<I", payload, 16)[0]
        command = Command(op, session, identity, arg=arg, boot_token=token)
        key = (op, identity)
        self.attempts[key] = self.attempts.get(key, 0) + 1
        if op in (Opcode.STATUS, Opcode.APP_STATUS):
            self.emit(command, remember=False)
            return
        if token != self.boot:
            self.emit(command, Phase.REJECTED, Result.NOT_CONFIGURED, remember=False)
            return
        cached = self.cache.get((session, identity))
        if cached is not None:
            self._emit_bytes(command, Phase(cached[16]), cached)
            return
        if op == Opcode.OPEN_SESSION:
            if self.armed or self.active or session <= self.session:
                self.emit(command, Phase.REJECTED, Result.BUSY)
                return
            self.session = session
            self.cache.clear()
        elif session != self.session:
            self.emit(command, Phase.REJECTED, Result.INVALID, remember=False)
            return
        if op == Opcode.ARM:
            if self.arm_starts and self.reject_renewal is not None:
                self.emit(command, Phase.REJECTED, self.reject_renewal)
                return
            self.arm_starts += 1
            self.armed = True
            self.lease_deadline = self.now + arg / 1000
            deadline = self.lease_deadline

            def expire():
                if self.armed and self.lease_deadline == deadline:
                    self.armed = False
                    if self.active:
                        self.finish(self.active, Result.TIMEOUT)
            self.schedule(deadline, expire)
        elif op in (Opcode.STOP, Opcode.DISARM) or (op == Opcode.GAME_CONTROL and arg in (4, 6, 7)):
            self.stop_starts += 1
            self.armed = False
            if self.active:
                self.finish(self.active, Result.CANCELLED)
        elif op in (Opcode.MOVE_Z, Opcode.HOME_Z, Opcode.HOME_ROTATION, Opcode.PICK_PLACE_ORIENTED):
            if not self.armed:
                self.emit(command, Phase.REJECTED, Result.UNHOMED)
                return
            if self.active:
                self.emit(command, Phase.REJECTED, Result.BUSY)
                return
            self.active = command
            self.motion_starts += 1
            self.emit(command, Phase.ACCEPTED)
            self.schedule(self.now + self.motion_duration, lambda: self.finish(command, self.motion_result))
            return
        self.emit(command)

    def receive(self, timeout):
        deadline = self.now + timeout
        while self.events and self.events[0][0] <= deadline:
            when, _, callback = heapq.heappop(self.events)
            self.now = when
            result = callback()
            if isinstance(result, bytes):
                return result
        self.now = deadline
        return None


def armed_session(bus=None, **options):
    bus = FakeBus() if bus is None else bus
    session = Session(bus, clock=lambda: bus.now, retry_interval=0.1, stop_timeout=0.3, **options)
    session.open()
    session.command(Opcode.ARM, arg=1000)
    return bus, session


class SessionTests(unittest.TestCase):
    def assert_identical_retries(self, bus):
        by_identity = {}
        for _, frame in bus.sent:
            if frame[3] in (Opcode.STATUS, Opcode.APP_STATUS):
                continue
            identity = struct.unpack_from("<II", frame, 4)
            by_identity.setdefault(identity, set()).add(frame)
        self.assertTrue(all(len(frames) == 1 for frames in by_identity.values()))

    def test_long_motion_renews_with_fresh_ids_and_identical_lost_reply_retries(self):
        bus, session = armed_session()
        bus.motion_duration = 2.4
        bus.drop = lambda c, phase, attempt: (c.opcode == Opcode.ARM and c.command_id > 2 and attempt == 1)
        reply = session.command(Opcode.PICK_PLACE_ORIENTED, values=(0,) * 8, timeout=4)
        self.assertEqual(reply.result, Result.OK)
        self.assertEqual(bus.motion_starts, 1)
        self.assertGreaterEqual(bus.arm_starts, 4)
        arms = [(t, struct.unpack_from("<I", f, 8)[0]) for t, f in bus.sent if f[3] == Opcode.ARM]
        unique = list(dict.fromkeys(identity for _, identity in arms))
        self.assertEqual(unique, sorted(unique))
        self.assertGreater(len(arms), len(unique))
        self.assert_identical_retries(bus)
        self.assertTrue(session.armed)

    def test_reordered_completion_waits_for_renewal_and_uses_send_time_deadline(self):
        bus, session = armed_session()
        bus.motion_duration = 0.6
        bus.delay = lambda c, phase: 0.25 if c.opcode == Opcode.ARM else (0.8 if phase == Phase.ACCEPTED else 0)
        reply = session.command(Opcode.MOVE_Z, values=(20,), timeout=2)
        self.assertEqual(reply.phase, Phase.COMPLETE)
        self.assertAlmostEqual(bus.now, 0.75)
        self.assertAlmostEqual(session.lease_deadline, 1.5)  # First ARM send was 0.5, not ACK time.
        self.assertEqual(bus.motion_starts, 1)
        self.assert_identical_retries(bus)

    def test_application_status_can_service_due_renewal_without_consuming_status_identity(self):
        bus, session = armed_session()
        bus.now = 0.5
        reply = session.status(application=True)
        self.assertEqual(reply.opcode, Opcode.APP_STATUS)
        self.assertEqual(reply.command_id, 0)
        self.assertEqual(bus.arm_starts, 2)
        self.assertTrue(session.armed)

    def test_local_expiry_sends_stop_without_renewing_or_starting_a_move(self):
        bus, session = armed_session()
        bus.now = 1.01
        with self.assertRaises(SessionFailure) as caught:
            session.command(Opcode.MOVE_Z, values=(20,))
        self.assertTrue(caught.exception.stop_confirmed)
        self.assertEqual(bus.arm_starts, 1)
        self.assertEqual(bus.motion_starts, 0)
        self.assertTrue(session.failed)
        with self.assertRaises(ValueError): session.command(Opcode.ARM, arg=1000)

    def test_reboot_never_adopts_new_boot_or_automatically_rearms(self):
        bus, session = armed_session()
        bus.motion_duration = 2
        bus.schedule(0.3, bus.reboot)
        with self.assertRaises(SessionFailure) as caught:
            session.command(Opcode.MOVE_Z, values=(20,), timeout=3)
        self.assertFalse(caught.exception.stop_confirmed)
        self.assertEqual(session.boot_token, 99)
        self.assertEqual(bus.arm_starts, 1)
        self.assertFalse(session.armed)
        session.open()  # Only this explicit call adopts the observed new boot.
        self.assertEqual(session.boot_token, 100)
        self.assertFalse(session.armed)
        self.assertEqual(bus.arm_starts, 1)

    def test_unsolicited_reboot_status_invalidates_before_delayed_old_completion(self):
        bus, session = armed_session()
        bus.motion_duration = 0.03
        bus.delay = lambda c, p: 0.05 if c.opcode == Opcode.MOVE_Z and p == Phase.COMPLETE else 0

        def reboot_notice():
            bus.reboot()
            return bus.frame(Command(Opcode.STATUS, 0, 0))
        bus.schedule(0.05, reboot_notice)
        with self.assertRaises(SessionFailure) as caught:
            session.command(Opcode.MOVE_Z, values=(20,), timeout=1)
        self.assertEqual(caught.exception.reply.opcode, Opcode.STATUS)
        self.assertEqual(caught.exception.reply.boot_token, 100)
        self.assertEqual(session.boot_token, 99)
        self.assertFalse(session.armed)
        self.assertTrue(session.failed)
        self.assertFalse(caught.exception.stop_confirmed)
        self.assertEqual(bus.arm_starts, 1)

    def test_read_only_current_owner_change_revokes_authority_without_stopping_new_owner(self):
        for application in (False, True):
            with self.subTest(application=application):
                bus, session = armed_session()
                bus.session = 2
                with self.assertRaises(SessionFailure) as caught:
                    session.status(application=application)
                self.assertEqual(session.session, 1)
                self.assertFalse(session.armed)
                self.assertTrue(session.failed)
                self.assertFalse(caught.exception.stop_confirmed)
                self.assertEqual(bus.session, 2)
                self.assertTrue(bus.armed)
                self.assertEqual(bus.stop_starts, 0)
                self.assertEqual(bus.arm_starts, 1)
                stop_frames = [f for _, f in bus.sent if f[3] == Opcode.STOP]
                self.assertEqual(len(stop_frames), 1)
                self.assertEqual(struct.unpack_from("<I", stop_frames[0], 4)[0], 1)
    def test_missed_renewal_ack_does_not_extend_host_authority(self):
        bus, session = armed_session()
        bus.motion_duration = 3
        bus.drop = lambda c, phase, attempt: c.opcode == Opcode.ARM
        with self.assertRaises(SessionFailure) as caught:
            session.command(Opcode.MOVE_Z, values=(20,), timeout=4)
        self.assertTrue(caught.exception.stop_confirmed)
        self.assertLessEqual(bus.now, 1.3)
        self.assertEqual(bus.arm_starts, 2)  # All renewal retries reused one identity.
        self.assert_identical_retries(bus)

    def test_rejected_renewal_and_observed_authority_loss_require_explicit_reopen(self):
        bus, session = armed_session()
        bus.motion_duration = 3
        bus.reject_renewal = Result.STALE
        with self.assertRaises(SessionFailure) as caught:
            session.command(Opcode.MOVE_Z, values=(20,), timeout=4)
        self.assertEqual(caught.exception.reply.result, Result.STALE)
        self.assertTrue(caught.exception.stop_confirmed)
        self.assertEqual(bus.arm_starts, 1)
        bus, session = armed_session()
        bus.armed = False  # Local pause or a hardware fault revoked MCU authority.
        with self.assertRaises(SessionFailure) as caught:
            session.status(application=True)
        self.assertTrue(caught.exception.stop_confirmed)
        self.assertFalse(session.armed)
        self.assertEqual(bus.arm_starts, 1)
        with self.assertRaises(ValueError): session.command(Opcode.ARM, arg=1000)

    def test_timeout_stop_without_terminal_ack_is_unconfirmed(self):
        bus, session = armed_session()
        bus.motion_duration = 3
        bus.drop = lambda c, phase, attempt: c.opcode == Opcode.STOP
        with self.assertRaises(SessionFailure) as caught:
            session.command(Opcode.MOVE_Z, values=(20,), timeout=0.25)
        self.assertFalse(caught.exception.stop_confirmed)
        self.assertEqual(bus.stop_starts, 1)
        self.assertFalse(session.armed)
        self.assert_identical_retries(bus)

    def test_fault_and_external_pause_are_terminal_without_replaying_motion(self):
        for result in (Result.STALE, Result.CANCELLED):
            with self.subTest(result=result):
                bus, session = armed_session()
                bus.motion_result = result
                with self.assertRaises(SessionFailure) as caught:
                    session.command(Opcode.MOVE_Z, values=(20,), timeout=2)
                self.assertEqual(caught.exception.reply.result, result)
                self.assertTrue(caught.exception.stop_confirmed)
                self.assertEqual(bus.motion_starts, 1)
                self.assertEqual(bus.arm_starts, 1)
                with self.assertRaises(ValueError): session.command(Opcode.MOVE_Z, values=(20,))

    def test_explicit_pause_revokes_local_authority_and_never_resumes(self):
        bus, session = armed_session()
        session.command(Opcode.GAME_CONTROL, arg=GameAction.PAUSE)
        self.assertFalse(session.armed)
        bus.now = 2
        session.status(application=True)
        self.assertEqual(bus.arm_starts, 1)
        self.assertEqual(bus.stop_starts, 1)

    def test_unrelated_malformed_and_reordered_replies_do_not_complete_an_action(self):
        bus, session = armed_session()
        unrelated = Command(Opcode.MOVE_Z, 1, 900, boot_token=99)
        bus.schedule(0.01, lambda: b"bad")
        bus.schedule(0.02, lambda: bus.frame(unrelated))
        reply = session.command(Opcode.MOVE_Z, values=(20,), timeout=2)
        self.assertEqual(reply.command_id, 3)
        self.assertAlmostEqual(bus.now, 0.2)
        self.assertEqual(bus.motion_starts, 1)

    def test_id_exhaustion_preserves_final_stop_and_validation_sends_nothing(self):
        bus, session = armed_session()
        count = len(bus.sent)
        for values in ((math.nan,), (1e100,), ()):
            with self.assertRaises(ValueError): session.command(Opcode.MOVE_Z, values=values)
        self.assertEqual(len(bus.sent), count)
        session.next_id = 0xffffffff
        with self.assertRaises(SessionFailure) as caught:
            session.command(Opcode.MOVE_Z, values=(20,))
        self.assertTrue(caught.exception.stop_confirmed)
        self.assertEqual(struct.unpack_from("<I", bus.sent[-1][1], 8)[0], 0xffffffff)
        self.assertEqual(bus.sent[-1][1][3], Opcode.STOP)

    def test_no_other_session_is_stopped_when_open_observes_busy_firmware(self):
        bus = FakeBus()
        bus.armed = True
        session = Session(bus, clock=lambda: bus.now)
        with self.assertRaises(SessionFailure) as caught:
            session.open()
        self.assertFalse(caught.exception.stop_confirmed)
        self.assertEqual([f[3] for _, f in bus.sent], [Opcode.STATUS])


def synthetic_recipe():
    # Synthetic test coordinates only; they are not a hardware configuration.
    return {"schema_version": 1, "reviewed": True, "lease_ms": 1000,
            "operation_timeout_s": 3, "clearance_z_mm": 50, "difficulty": 2,
            "moves": [{"source_square": 1, "destination_square": 63,
                       "targets": [0.1, 0.2, 10, 0.3, 0.4, 12, 90, -90]}]}


class RecipeTests(unittest.TestCase):
    def test_cli_interrupt_attempts_bounded_stop_before_closing_transport(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "recipe.json"
            path.write_text(json.dumps(synthetic_recipe()), encoding="utf-8")
            for stop_ack in (True, False):
                with self.subTest(stop_ack=stop_ack):
                    bus = FakeBus()
                    bus.close = Mock()
                    if not stop_ack:
                        bus.drop = lambda c, phase, attempt: c.opcode == Opcode.STOP
                    receive = bus.receive
                    interrupted = False

                    def interrupt_once(timeout):
                        nonlocal interrupted
                        if bus.active and not interrupted:
                            interrupted = True
                            raise KeyboardInterrupt()
                        return receive(timeout)
                    bus.receive = interrupt_once
                    output, errors = io.StringIO(), io.StringIO()
                    with patch("scara_host.__main__.SocketCan", return_value=bus), \
                         patch("scara_host.__main__.Session", side_effect=lambda b, **kw: Session(b, clock=lambda: bus.now, **kw)), \
                         contextlib.redirect_stdout(output), contextlib.redirect_stderr(errors):
                        self.assertEqual(main(["recipe", str(path), "--execute", "--interface", "synthetic"]), 130)
                    self.assertTrue(interrupted)
                    self.assertEqual(bus.motion_starts, 1)
                    self.assertEqual(bus.stop_starts, 1)
                    self.assertEqual(json.loads(errors.getvalue())["stop_confirmed"], stop_ack)
                    bus.close.assert_called_once()

    def test_diagnostic_selection_is_explicit_and_precedes_driver_preparation(self):
        data = synthetic_recipe();data["diagnostic_mask"] = 0x0c09e3
        recipe = validate_recipe(data)
        self.assertEqual(recipe.steps[0].opcode, Opcode.DIAG_SELECT)
        self.assertEqual(recipe.steps[1].opcode, Opcode.DIAG_STAGE)
        self.assertEqual(recipe.steps[1].arg, 3)
        self.assertEqual(recipe.steps[2].opcode, Opcode.PREPARE_Z)
        bus = FakeBus();bus.diagnostic = True
        replies = execute_recipe(recipe, Session(bus, clock=lambda: bus.now))
        self.assertEqual(replies[-1].opcode, Opcode.STOP)
        for diagnostic, mask in ((True, None), (False, 0x0c09e3)):
            bus = FakeBus();bus.diagnostic = diagnostic
            data = synthetic_recipe();data["diagnostic_mask"] = mask
            with self.assertRaises(ValueError):
                execute_recipe(validate_recipe(data), Session(bus, clock=lambda: bus.now))
            self.assertEqual([f[3] for _, f in bus.sent], [Opcode.STATUS, Opcode.OPEN_SESSION])
        for mask in (0, True, 0x200000 | 0x0c09e3):
            data = synthetic_recipe();data["diagnostic_mask"] = mask
            with self.assertRaises(ValueError): validate_recipe(data)

    def test_explicit_clearance_precedes_rotation_home_and_game_moves(self):
        recipe = validate_recipe(synthetic_recipe())
        ops = [step.opcode for step in recipe.steps]
        self.assertLess(ops.index(Opcode.HOME_Z), ops.index(Opcode.MOVE_Z))
        self.assertLess(ops.index(Opcode.MOVE_Z), ops.index(Opcode.HOME_ROTATION))
        self.assertLess(ops.index(Opcode.HOME_ROTATION), ops.index(Opcode.PICK_PLACE_ORIENTED))
        bus = FakeBus()
        session = Session(bus, clock=lambda: bus.now, retry_interval=0.1)
        replies = execute_recipe(recipe, session)
        self.assertEqual(replies[-1].opcode, Opcode.STOP)
        self.assertEqual(replies[-1].result, Result.OK)
        self.assertFalse(session.armed)
        oriented = next(frame for _, frame in bus.sent if frame[3] == Opcode.PICK_PLACE_ORIENTED)
        actual = struct.unpack_from("<8f", oriented, 16)
        for got, expected in zip(actual, synthetic_recipe()["moves"][0]["targets"]):
            self.assertAlmostEqual(got, expected, places=6)

    def test_unset_template_and_unsafe_or_unknown_fields_reject_before_io(self):
        with self.assertRaises(ValueError): validate_recipe(template())
        for field, value in (("extra", 1), ("clearance_z_mm", None), ("lease_ms", True),
                             ("reviewed", "yes"), ("difficulty", 4), ("operation_timeout_s", math.nan)):
            data = synthetic_recipe();data[field] = value
            with self.subTest(field=field), self.assertRaises(ValueError): validate_recipe(data)
        for targets in ([0] * 7, [0, 0, 50, 0, 0, 1, 0, 0], [0, 0, 1, 0, 0, 1, math.nan, 0],
                        [0, 0, 1, 0, 0, 1, 1e100, 0]):
            data = synthetic_recipe();data["moves"][0]["targets"] = targets
            with self.assertRaises(ValueError): validate_recipe(data)
        data = synthetic_recipe();data["moves"] *= 257
        with self.assertRaises(ValueError): validate_recipe(data)
        data = synthetic_recipe();data["reviewed"] = False
        session = Mock()
        with self.assertRaises(ValueError): execute_recipe(validate_recipe(data), session)
        session.open.assert_not_called()

    def test_cli_defaults_to_dry_run_and_requires_explicit_review_and_execute(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "recipe.json"
            data = synthetic_recipe()
            path.write_text(json.dumps(data), encoding="utf-8")
            with patch("scara_host.__main__.SocketCan", side_effect=AssertionError("CAN opened")):
                output = io.StringIO()
                with contextlib.redirect_stdout(output):
                    self.assertEqual(main(["recipe", str(path)]), 0)
                self.assertFalse(json.loads(output.getvalue())["sent"])
                output = io.StringIO()
                with contextlib.redirect_stdout(output):
                    self.assertEqual(main(["recipe", "--template"]), 0)
                self.assertIsNone(json.loads(output.getvalue())["clearance_z_mm"])
                data["reviewed"] = False
                path.write_text(json.dumps(data), encoding="utf-8")
                with contextlib.redirect_stderr(io.StringIO()):
                    self.assertEqual(main(["recipe", str(path), "--execute", "--interface", "can0"]), 2)


if __name__ == "__main__":
    unittest.main()
