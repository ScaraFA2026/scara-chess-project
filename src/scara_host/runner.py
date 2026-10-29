"""Reviewed, explicit-target application recipes; validation never opens CAN.

Use `python -m scara_host recipe --template` for an intentionally unset example.
Fill clearance and every eight-value target from reviewed measurements/planning;
the runner supplies no geometry, orientation, reference offsets, or travel bounds.
`recipe FILE` validates and prints a dry run. Only `--execute --interface can0`
opens SocketCAN. Recipe targets remain subject to the firmware's configuration,
reference, clearance, and motion checks. No fault is recovered automatically.

Before execution, establish passive stationary moteus/encoder feedback for both
joints using the reviewed component selection and inspect STATUS/PROBE. This
recipe does not invent a delay or a feedback timeout that could certify readiness;
REFERENCE failures terminate the session and are never automatically retried as
new operations. Diagnostic firmware requires an explicit diagnostic_mask; the
runner selects that mask and stage 3 before either driver is prepared. Production
firmware rejects a diagnostic_mask so a recipe cannot silently change selection.
"""
from __future__ import annotations

from dataclasses import dataclass
import json
import math
from pathlib import Path

from .protocol import Command, GameAction, Opcode, Reply, pack_game_control, pack_move_labels
from .session import Session


@dataclass(frozen=True)
class Step:
    opcode: Opcode
    arg: int = 0
    values: tuple[float, ...] = ()


@dataclass(frozen=True)
class Recipe:
    reviewed: bool
    lease_ms: int
    operation_timeout_s: float
    diagnostic_mask: int | None
    steps: tuple[Step, ...]

    def as_dict(self) -> dict:
        return {"reviewed": self.reviewed, "sent": False,
                "operation_timeout_s": self.operation_timeout_s,
                "diagnostic_mask": self.diagnostic_mask,
                "precondition": "passive stationary joint/encoder feedback established; inspect STATUS/PROBE",
                "commands": [{"command": step.opcode.name, "arg": step.arg,
                              "values": step.values} for step in self.steps],
                "final_stop": "explicit STOP requires COMPLETE/OK confirmation"}


def template() -> dict:
    return {"schema_version": 1, "reviewed": False, "lease_ms": 5000,
            "operation_timeout_s": 30, "diagnostic_mask": None,
            "clearance_z_mm": None, "difficulty": 1,
            "moves": [{"source_square": None, "destination_square": None,
                       "targets": [None] * 8}]}


def _number(value, name: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"{name} must be an explicit finite number")
    try:
        result = float(value)
    except OverflowError as exc:
        raise ValueError(f"{name} is too large") from exc
    if not math.isfinite(result):
        raise ValueError(f"{name} must be finite")
    return result


def validate_recipe(data: dict) -> Recipe:
    keys = {"schema_version", "reviewed", "lease_ms", "operation_timeout_s",
            "clearance_z_mm", "difficulty", "moves"}
    if not isinstance(data, dict) or set(data) - {"diagnostic_mask"} != keys:
        raise ValueError("recipe must contain exactly the documented schema fields")
    if type(data["schema_version"]) is not int or data["schema_version"] != 1:
        raise ValueError("recipe schema_version must be 1")
    if type(data["reviewed"]) is not bool:
        raise ValueError("recipe reviewed must be boolean")
    diagnostic_mask = data.get("diagnostic_mask")
    # Core/Inc/board_config.h: all 21 defined component bits; the full game needs
    # QDD0/1, Z, magnet, encoder0/1, Z Hall, rotation, and rotation Hall selected.
    required = 0x0c09e3
    if diagnostic_mask is not None and (type(diagnostic_mask) is not int or
            not 0 <= diagnostic_mask <= 0x1fffff or diagnostic_mask & required != required):
        raise ValueError("diagnostic_mask must include the game's required components (0x0c09e3) and no undefined bits")
    lease = data["lease_ms"]
    if type(lease) is not int or not 1 <= lease <= 60000:
        raise ValueError("recipe lease_ms must be an integer in 1..60000")
    timeout = _number(data["operation_timeout_s"], "operation_timeout_s")
    if not 0 < timeout <= 86400:
        raise ValueError("operation_timeout_s must be in (0,86400]")
    clearance = _number(data["clearance_z_mm"], "clearance_z_mm")
    difficulty = pack_game_control(GameAction.SELECT_DIFFICULTY, data["difficulty"])
    moves = data["moves"]
    if not isinstance(moves, list) or not 1 <= len(moves) <= 256:
        raise ValueError("recipe requires 1..256 explicit moves")
    steps = ([Step(Opcode.DIAG_SELECT, diagnostic_mask), Step(Opcode.DIAG_STAGE, 3)]
             if diagnostic_mask is not None else [])
    steps.extend([Step(Opcode.PREPARE_Z), Step(Opcode.PREPARE_ROTATION),
             Step(Opcode.REFERENCE, 0), Step(Opcode.REFERENCE, 1), Step(Opcode.ARM, lease),
             Step(Opcode.HOME_Z), Step(Opcode.MOVE_Z, values=(clearance,)), Step(Opcode.HOME_ROTATION),
             Step(Opcode.GAME_CONTROL, difficulty), Step(Opcode.GAME_CONTROL, GameAction.CONFIRM),
             Step(Opcode.GAME_CONTROL, GameAction.START)])
    for index, move in enumerate(moves):
        if not isinstance(move, dict) or set(move) != {"source_square", "destination_square", "targets"}:
            raise ValueError(f"move {index} must contain source_square, destination_square and targets")
        labels = pack_move_labels(move["source_square"], move["destination_square"])
        values = move["targets"]
        if not isinstance(values, list) or len(values) != 8:
            raise ValueError(f"move {index} requires eight explicit targets")
        targets = tuple(_number(value, f"move {index} target {axis}") for axis, value in enumerate(values))
        if targets[2] >= clearance or targets[5] >= clearance:
            raise ValueError(f"move {index} pickup/placement Z must be below supplied absolute clearance Z")
        steps.extend((Step(Opcode.MOVE_LABELS, labels), Step(Opcode.PICK_PLACE_ORIENTED, values=targets)))
    steps.append(Step(Opcode.GAME_CONTROL, GameAction.END))
    # Reuse the wire validator to reject float32 overflow before any hardware I/O.
    for index, step in enumerate(steps, 2):
        Command(step.opcode, 1, index, step.arg, step.values, 1).encode()
    return Recipe(data["reviewed"], lease, timeout, diagnostic_mask, tuple(steps))


def load_recipe(path: str | Path) -> Recipe:
    return validate_recipe(json.loads(Path(path).read_text(encoding="utf-8")))


def execute_recipe(recipe: Recipe, session: Session, *, session_number: int | None = None) -> list[Reply]:
    """Explicit execution entrypoint; validates review before opening a session."""
    if not isinstance(recipe, Recipe) or not recipe.reviewed:
        raise ValueError("execution requires a validated recipe with reviewed=true")
    replies = [session.open(session_number, timeout=recipe.operation_timeout_s)]
    diagnostic = bool(replies[0].flags & 2)
    if diagnostic and recipe.diagnostic_mask is None:
        raise ValueError("diagnostic firmware requires an explicit reviewed diagnostic_mask before driver preparation")
    if not diagnostic and recipe.diagnostic_mask is not None:
        raise ValueError("production firmware rejects diagnostic_mask; use its reviewed production configuration")
    for step in recipe.steps:
        replies.append(session.command(step.opcode, arg=step.arg, values=step.values,
                                       timeout=recipe.operation_timeout_s))
    replies.append(session.stop())
    return replies
