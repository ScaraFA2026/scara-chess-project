"""Configuration and subprocess adapter for the shared C++ kinematics engine."""
from __future__ import annotations

import json
import math
from pathlib import Path
import subprocess

GEOMETRY_FIELDS = (
    "link0_mm", "link1_mm", "tool_x_mm", "tool_y_mm", "frame_x_mm",
    "frame_y_mm", "frame_yaw_rad", "joint0_min_rad", "joint0_max_rad",
    "joint1_min_rad", "joint1_max_rad", "min_singularity_sine",
)


def load_geometry(path: str | Path) -> dict:
    with open(path, encoding="utf-8") as source:
        config = json.load(source)
    if not isinstance(config, dict) or type(config.get("schema_version")) is not int or config["schema_version"] != 1:
        raise ValueError("geometry schema_version must be 1")
    if not isinstance(config.get("frame_name"), str) or not config["frame_name"].strip():
        raise ValueError("frame_name is unset")
    for name in GEOMETRY_FIELDS:
        value = config.get(name)
        try:
            finite = not isinstance(value, bool) and isinstance(value, (float, int)) and math.isfinite(value)
        except OverflowError:
            finite = False
        if not finite:
            raise ValueError(f"{name} is unset or invalid; supply measured geometry/limits and explicit frame values")
    return config


def solve(solver: str | Path, geometry: dict, x_mm: float, y_mm: float, elbow: str) -> tuple[float, float]:
    if not math.isfinite(x_mm) or not math.isfinite(y_mm) or elbow not in ("positive", "negative"):
        raise ValueError("finite XY and an explicit elbow branch are required")
    args = [str(solver), "inverse", *(repr(geometry[name]) for name in GEOMETRY_FIELDS),
            repr(x_mm), repr(y_mm), "1" if elbow == "positive" else "-1"]
    completed = subprocess.run(args, capture_output=True, text=True, timeout=5, check=False)
    if completed.returncode:
        raise ValueError(f"IK rejected target: {completed.stderr.strip()}")
    result = json.loads(completed.stdout)
    if not isinstance(result, dict) or "joint0_rad" not in result or "joint1_rad" not in result:
        raise ValueError("IK solver returned an invalid result object")
    values = (result["joint0_rad"], result["joint1_rad"])
    if any(isinstance(v, bool) or not isinstance(v, (float, int)) or not math.isfinite(v) for v in values):
        raise ValueError("IK solver returned invalid joint angles")
    return values
