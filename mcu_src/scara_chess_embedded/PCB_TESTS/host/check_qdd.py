#!/usr/bin/env python3
"""Run the QDD host regression without flashing hardware or changing build outputs."""
from pathlib import Path
import subprocess
import tempfile

root = Path(__file__).resolve().parents[2]
with tempfile.TemporaryDirectory(prefix="qdd-check-") as output:
    executable = Path(output) / "qdd_check"
    subprocess.run([
        "clang", "-std=c11", "-Wall", "-Wextra", "-Werror",
        "-fsanitize=address,undefined", "-DPCB_TEST_MODE=0", "-DARM_TEST_MODE=0",
        "-include", str(root / "PCB_TESTS/host/qdd_hal.h"),
        "-I" + str(root / "PCB_TESTS/include"),
        "-I" + str(root / "ARM_TESTS/include"),
        "-I" + str(root / "Core/Inc"),
        "-I" + str(root / "Drivers/moteus_stm32"),
        str(root / "PCB_TESTS/host/qdd_check.c"),
        str(root / "Drivers/moteus_stm32/moteus_protocol.c"),
        "-o", str(executable),
    ], check=True)
    subprocess.run([str(executable)], check=True)
