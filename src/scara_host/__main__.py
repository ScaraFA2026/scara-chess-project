"""Offline validation is the default. Sending requires send, --send, or --execute."""
from __future__ import annotations

import argparse
import json
import sys
import subprocess

from .kinematics import load_geometry, solve
from .protocol import Command, GameAction, Opcode, Reply, Result, REQUEST_CAN_ID, pack_game_control, pack_move_labels
from .transport import SocketCan, UnknownOutcome, transact
from .runner import execute_recipe, load_recipe, template
from .session import Session, SessionFailure
from .serial_transport import SerialTransport
from .fdcanusb_transport import FdcanusbTransport
from .arm_test import load_setup, run_console, setup_template


def integer(text: str) -> int:
    return int(text, 0)


def identity(parser) -> None:
    parser.add_argument("--session", type=integer, default=0, help="increasing session per boot; nonzero for actions")
    parser.add_argument("--id", type=integer, default=0, help="0 for STATUS/APP_STATUS; 1 for OPEN; increasing IDs for actions")
    parser.add_argument("--boot-token", type=integer, default=0, help="current MCU boot token, required to encode or send every action")


def sending(parser) -> None:
    parser.add_argument("--interface", help="existing Linux SocketCAN-FD interface; no configuration is changed")
    parser.add_argument("--timeout", type=float, default=5.0, help="terminal-reply deadline in seconds")
    parser.add_argument("--retry-interval", type=float, default=0.2)


def parser() -> argparse.ArgumentParser:
    root = argparse.ArgumentParser(description=__doc__)
    sub = root.add_subparsers(dest="mode", required=True)
    names = [op.name.lower().replace("_", "-") for op in Opcode]
    for mode in ("encode", "send"):
        p = sub.add_parser(mode)
        p.add_argument("command", choices=names)
        identity(p)
        p.add_argument("--arg", type=integer, default=0, help="lease ms, axis, boot token, mask, stage, magnet or packed game/labels argument")
        p.add_argument("--values", type=float, nargs="*", default=[],
                       help="joint radians, absolute Z mm; rotation degrees; oriented pick/place uses old six targets then two degrees")
        p.add_argument("--game-action", choices=[a.name.lower().replace("_", "-") for a in GameAction],
                       help="GAME_CONTROL action, packed automatically; only pause may interrupt active motion")
        p.add_argument("--game-argument", type=integer, default=0, help="difficulty 1..3 for select-difficulty; otherwise zero")
        p.add_argument("--source-square", type=integer, help="MOVE_LABELS source index 0..63 (display metadata only)")
        p.add_argument("--destination-square", type=integer, help="MOVE_LABELS destination index 0..63 (display metadata only)")
        if mode == "send": sending(p)
    for mode in ("ik", "ik-move", "ik-pick-place"):
        p = sub.add_parser(mode)
        p.add_argument("--config", required=True)
        p.add_argument("--solver", required=True, help="path to compiled scara_ik executable")
        p.add_argument("--elbow", choices=("positive", "negative"), required=True)
        if mode == "ik-pick-place":
            p.add_argument("--from-xy-mm", nargs=2, type=float, required=True)
            p.add_argument("--to-xy-mm", nargs=2, type=float, required=True)
            p.add_argument("--pick-z-mm", type=float, required=True)
            p.add_argument("--place-z-mm", type=float, required=True)
        else:
            p.add_argument("--xy-mm", nargs=2, type=float, required=True)
        if mode != "ik":
            identity(p); sending(p)
            p.add_argument("--send", action="store_true", help="explicitly send the prepared command")
    p = sub.add_parser("decode-reply")
    p.add_argument("hex")
    p = sub.add_parser("recipe", help="validate explicit-target JSON by default; --execute is required for CAN")
    p.add_argument("path", nargs="?")
    p.add_argument("--template", action="store_true", help="print an intentionally unset JSON template")
    p.add_argument("--execute", action="store_true", help="execute a reviewed recipe on the named CAN interface")
    p.add_argument("--interface", help="existing Linux SocketCAN-FD interface")
    p.add_argument("--session", type=integer, default=None, help="new session number; default is observed session + 1")
    p = sub.add_parser("arm-test", help="interactive PC-as-Jetson mode; requires physical BUTTON1 after connection",
                       description="Connect, press BUTTON1, and wait for real homing/PLAYING. Then type the displayed "
                                   "ready code to enable commands; text pasted before setup finished is discarded. "
                                   "Ctrl+C, stop, quit, or EOF requests STOP throughout setup and play.")
    p.add_argument("path", nargs="?", help="reviewed setup JSON containing explicit absolute clearance Z")
    p.add_argument("--template", action="store_true", help="print an intentionally unset setup template")
    p.add_argument("--execute", action="store_true", help="open the transport, wait for BUTTON1, then set up the real FSM")
    connection = p.add_mutually_exclusive_group()
    connection.add_argument("--serial", help="ST-LINK VCP port, e.g. COM5; 115200 8N1; optional pyserial required")
    connection.add_argument("--fdcanusb", help="actual mjbots USB-CAN-FD CDC port (e.g. macOS /dev/cu...); optional pyserial required")
    connection.add_argument("--interface", help="existing Linux SocketCAN-FD interface")
    p.add_argument("--session", type=integer, default=None, help="new session number; default is observed session + 1")
    return root


def main(argv=None) -> int:
    args = parser().parse_args(argv)
    try:
        if args.mode == "decode-reply":
            print(json.dumps(Reply.decode(bytes.fromhex(args.hex)).as_dict(), allow_nan=False))
            return 0
        if args.mode == "arm-test":
            if args.template:
                if args.path or args.execute or args.serial or args.interface or args.fdcanusb:
                    raise ValueError("--template cannot be combined with execution or connection options")
                print(json.dumps(setup_template(), indent=2, allow_nan=False))
                return 0
            if not args.path:
                raise ValueError("arm-test requires a setup JSON path or --template")
            setup = load_setup(args.path)
            if not args.execute:
                print(json.dumps(setup.as_dict(), allow_nan=False))
                return 0
            if not setup.reviewed or not (args.serial or args.interface or args.fdcanusb):
                raise ValueError("ARM-test execution requires reviewed=true and --fdcanusb, --interface, or --serial")
            if args.fdcanusb:
                transport = FdcanusbTransport(args.fdcanusb)
            else:
                transport = SerialTransport(args.serial) if args.serial else SocketCan(args.interface)
            try:
                session = Session(transport)
                try:
                    reply = run_console(setup, session, session_number=args.session,
                                        emit=lambda text: print(text, flush=True))
                except KeyboardInterrupt as exc:
                    print(json.dumps({"error": "interrupted", "stop_confirmed": getattr(exc, "stop_confirmed", False)}),
                          file=sys.stderr)
                    return 130
                print(json.dumps({"arm_test_stopped": True, "stop_confirmed": True,
                                  "stop_reply": reply.as_dict()}, allow_nan=False))
                return 0
            finally:
                transport.close()
        if args.mode == "recipe":
            if args.template:
                if args.path or args.execute:
                    raise ValueError("--template cannot be combined with a path or --execute")
                print(json.dumps(template(), indent=2, allow_nan=False))
                return 0
            if not args.path:
                raise ValueError("recipe requires a JSON path or --template")
            recipe = load_recipe(args.path)
            if not args.execute:
                print(json.dumps(recipe.as_dict(), allow_nan=False))
                return 0
            if not recipe.reviewed or not args.interface:
                raise ValueError("recipe execution requires reviewed=true and --interface")
            transport = SocketCan(args.interface)
            try:
                session = Session(transport, on_reply=lambda r: print(json.dumps(r.as_dict(), allow_nan=False), flush=True))
                try:
                    replies = execute_recipe(recipe, session, session_number=args.session)
                except KeyboardInterrupt:
                    stop_reply = None
                    try:
                        stop_reply = session.stop()
                    except (SessionFailure, KeyboardInterrupt):
                        pass
                    print(json.dumps({"error": "interrupted", "stop_confirmed": stop_reply is not None,
                                      "stop_reply": stop_reply.as_dict() if stop_reply else None}), file=sys.stderr)
                    return 130
                print(json.dumps({"recipe_complete": True, "stop_confirmed": True,
                                  "stop_reply": replies[-1].as_dict()}, allow_nan=False))
            finally:
                transport.close()
            return 0
        if args.mode in ("encode", "send"):
            op = Opcode[args.command.upper().replace("-", "_")]
            argument = args.arg
            if args.game_action is not None or args.game_argument:
                if op != Opcode.GAME_CONTROL or args.game_action is None or args.arg:
                    raise ValueError("--game-action/--game-argument require game-control and cannot be combined with --arg")
                argument = pack_game_control(GameAction[args.game_action.upper().replace("-", "_")], args.game_argument)
            if args.source_square is not None or args.destination_square is not None:
                if op != Opcode.MOVE_LABELS or args.source_square is None or args.destination_square is None or args.arg:
                    raise ValueError("both square options require move-labels and cannot be combined with --arg")
                argument = pack_move_labels(args.source_square, args.destination_square)
            command = Command(op, args.session, args.id, argument, tuple(args.values), args.boot_token)
        else:
            geometry = load_geometry(args.config)
            if args.mode in ("ik", "ik-move"):
                angles = solve(args.solver, geometry, *args.xy_mm, args.elbow)
                if args.mode == "ik":
                    print(json.dumps({"frame": geometry["frame_name"], "joint0_rad": angles[0],
                                      "joint1_rad": angles[1], "endpoint_check_only": True}, allow_nan=False))
                    return 0
                command = Command(Opcode.MOVE_XY, args.session, args.id, values=angles, boot_token=args.boot_token)
            else:
                pick = solve(args.solver, geometry, *args.from_xy_mm, args.elbow)
                place = solve(args.solver, geometry, *args.to_xy_mm, args.elbow)
                command = Command(Opcode.PICK_PLACE, args.session, args.id,
                                  values=(*pick, args.pick_z_mm, *place, args.place_z_mm), boot_token=args.boot_token)
        encoded = command.encode()
        if args.mode != "send" and not getattr(args, "send", False):
            print(json.dumps({"can_id": REQUEST_CAN_ID, "format": "standard CAN-FD BRS",
                              "command": command.opcode.name, "session": command.session,
                              "id": command.command_id, "boot_token": command.boot_token,
                              "hex": encoded.hex(), "sent": False}))
            return 0
        if not args.interface:
            raise ValueError("--interface is required for sending")
        transport = SocketCan(args.interface)
        try:
            reply = transact(transport, command, boot_token=args.boot_token or None,
                             timeout=args.timeout, retry_interval=args.retry_interval,
                             on_reply=lambda r: print(json.dumps(r.as_dict(), allow_nan=False), flush=True))
        finally:
            transport.close()
        return 0 if reply.result == Result.OK else 2
    except SessionFailure as exc:
        print(json.dumps({"error": "session_failed", "message": str(exc),
                          "stop_confirmed": exc.stop_confirmed,
                          "operation_reply": exc.reply.as_dict() if exc.reply else None}), file=sys.stderr)
        return 3
    except UnknownOutcome as exc:
        print(json.dumps({"error": "outcome_unknown", "message": str(exc)}), file=sys.stderr)
        return 3
    except (ValueError, OSError, KeyError, subprocess.TimeoutExpired) as exc:
        print(json.dumps({"error": "rejected_locally", "message": str(exc)}), file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
