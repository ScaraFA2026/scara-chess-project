#!/usr/bin/env python3
"""Exercise ARM QDD packets and the real RX handler with a simulated CAN peer."""
from pathlib import Path
import subprocess
import tempfile

root = Path(__file__).resolve().parents[2]
with tempfile.TemporaryDirectory(prefix="arm-qdd-check-") as output:
    executable = Path(output) / "check_qdd"
    subprocess.run([
        "clang", "-std=c11", "-Wall", "-Wextra", "-Werror",
        "-fsanitize=address,undefined", "-fno-sanitize-recover=all", "-DARM_TEST_MODE=1",
        "-include", str(root / "ARM_TESTS/host/qdd_hal.h"),
        "-I" + str(root / "ARM_TESTS/include"),
        "-I" + str(root / "Core/Inc"),
        "-I" + str(root / "Drivers/moteus_stm32"),
        str(root / "ARM_TESTS/host/check_qdd.c"),
        str(root / "Drivers/moteus_stm32/moteus_protocol.c"),
        "-o", str(executable),
    ], check=True)
    subprocess.run([str(executable)], check=True)
