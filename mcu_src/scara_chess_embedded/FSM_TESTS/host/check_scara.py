#!/usr/bin/env python3
"""Exercise production actuator coordination with simulated module APIs."""
from pathlib import Path
import subprocess
import tempfile

root = Path(__file__).resolve().parents[2]
host = root / "FSM_TESTS/host"
with tempfile.TemporaryDirectory(prefix="scara-adapter-") as temp:
    for order in (0, 1, 2):
        exe = Path(temp) / ("scara_" + str(order))
        subprocess.run([
            "clang", "-std=c11", "-Wall", "-Wextra", "-Werror",
            "-fsanitize=address,undefined", "-fno-sanitize-recover=all",
            "-DQDD_J0_HOME_DIRECTION=1", "-DQDD_J1_HOME_DIRECTION=1",
            "-DQDD_HOME_ORDER=" + str(order),
            "-I" + str(host), "-I" + str(root / "Core/Inc"),
            str(host / "check_scara.c"), "-lm", "-o", str(exe),
        ], check=True)
        subprocess.run([str(exe)], check=True)
