#!/usr/bin/env python3
"""Exercise real demo button handling against simulated end-effector commands."""
from pathlib import Path
import subprocess
import tempfile

root = Path(__file__).resolve().parents[2]
host = root / "END_EFFECTOR_TESTS/host"
with tempfile.TemporaryDirectory(prefix="end-effector-demo-") as output:
    executable = Path(output) / "demo_check"
    subprocess.run([
        "clang", "-std=c11", "-Wall", "-Wextra", "-Werror",
        "-fsanitize=address,undefined", "-fno-sanitize-recover=all",
        "-DEND_EFFECTOR_TEST_MODE=1", "-DARM_TEST_MODE=0", "-DPCB_TEST_MODE=0",
        "-include", str(host / "demo_hal.h"),
        "-I" + str(root / "Core/Inc"),
        "-I" + str(root / "ARM_TESTS/include"),
        "-I" + str(root / "PCB_TESTS/include"),
        str(host / "demo_check.c"), str(root / "Core/Src/end_effector_demo.c"),
        "-o", str(executable),
    ], check=True)
    subprocess.run([str(executable)], check=True)
