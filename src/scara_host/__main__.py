"""Offline encoding is the default. Only send or --send opens SocketCAN."""
from __future__ import annotations

import argparse
import json
import sys
import subprocess

from .kinematics import load_geometry, solve
from .protocol import Command, Opcode, Reply, Result, REQUEST_CAN_ID
from .transport import SocketCan, UnknownOutcome, transact


def integer(text: str) -> int:
    return int(text, 0)


def identity(parser) -> None:
    parser.add_argument("--session", type=integer, default=0, help="increasing session per boot; nonzero for actions")
    parser.add_argument("--id", type=integer, default=0, help="0 for STATUS; 1 for OPEN; increasing IDs for actions")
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
        p.add_argument("--arg", type=integer, default=0, help="lease ms, axis, boot token, mask, stage or magnet 0/1")
        p.add_argument("--values", type=float, nargs="*", default=[], help="output radians and absolute Z mm")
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
    return root


def main(argv=None) -> int:
    args = parser().parse_args(argv)
    try:
        if args.mode == "decode-reply":
            print(json.dumps(Reply.decode(bytes.fromhex(args.hex)).as_dict(), allow_nan=False))
            return 0
        if args.mode in ("encode", "send"):
            op = Opcode[args.command.upper().replace("-", "_")]
            command = Command(op, args.session, args.id, args.arg, tuple(args.values), args.boot_token)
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
    except UnknownOutcome as exc:
        print(json.dumps({"error": "outcome_unknown", "message": str(exc)}), file=sys.stderr)
        return 3
    except (ValueError, OSError, KeyError, subprocess.TimeoutExpired) as exc:
        print(json.dumps({"error": "rejected_locally", "message": str(exc)}), file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
