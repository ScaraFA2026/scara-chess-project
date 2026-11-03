#!/usr/bin/env python3
"""Check the real ARM pick/place sequence with simulated time and actuators."""
from pathlib import Path
import subprocess
import tempfile

root = Path(__file__).resolve().parents[2]
with tempfile.TemporaryDirectory(prefix="arm-sequence-check-") as output:
    executable = Path(output) / "sequence_check"
    subprocess.run([
        "clang", "-std=c11", "-Wall", "-Wextra", "-Werror",
        "-fsanitize=address,undefined", "-fno-sanitize-recover=all", "-DARM_TEST_MODE=1",
        "-DARM_PICK_PLACE_TEST=1", "-include",
        str(root / "ARM_TESTS/host/sequence_hal.h"),
        "-I" + str(root / "ARM_TESTS/include"),
        "-I" + str(root / "Core/Inc"),
        str(root / "ARM_TESTS/host/check_sequence.c"),
        "-o", str(executable),
    ], check=True)
    subprocess.run([str(executable)], check=True)
