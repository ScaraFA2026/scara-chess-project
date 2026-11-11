#!/usr/bin/env python3
from pathlib import Path
import subprocess
import tempfile
root = Path(__file__).resolve().parents[2]
with tempfile.TemporaryDirectory(prefix="qdd-homing-") as out:
    exe = Path(out) / "check"
    subprocess.run([
        "clang", "-std=c11", "-Wall", "-Wextra", "-Werror", "-fsanitize=address,undefined",
        "-fno-sanitize-recover=all", "-include", str(root / "QDD_TESTS/host/hal.h"),
        "-I" + str(root / "Core/Inc"), "-I" + str(root / "Drivers/moteus_stm32"),
        str(root / "QDD_TESTS/host/check.c"), str(root / "Drivers/moteus_stm32/moteus_protocol.c"),
        "-lm", "-o", str(exe)
    ], check=True)
    subprocess.run([str(exe)], check=True)
