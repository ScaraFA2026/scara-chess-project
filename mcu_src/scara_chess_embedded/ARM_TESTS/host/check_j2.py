#!/usr/bin/env python3
"""Check the real J2 adapter and TMC register code using simulated hardware."""
from pathlib import Path
import subprocess
import tempfile

root = Path(__file__).resolve().parents[2]
host = root / "ARM_TESTS/host"
with tempfile.TemporaryDirectory(prefix="arm-j2-check-") as output:
    output = Path(output)
    # Only the adapter's main.h dependency is replaced. The actual TMC library
    # and ARM configuration/header files participate in this regression.
    (output / "main.h").write_text('#include "j2_hal.h"\n')
    for down_high in (0, 1):
        executable = output / ("check_j2_" + str(down_high))
        subprocess.run([
            "clang", "-std=c11", "-Wall", "-Wextra", "-Werror",
            "-fsanitize=address,undefined", "-fno-sanitize-recover=all", "-DARM_TEST_MODE=1",
            "-DARM_J2_DOWN_DIR_HIGH=" + str(down_high),
            "-I" + str(output), "-I" + str(host),
            "-I" + str(root / "ARM_TESTS/include"),
            "-I" + str(root / "Core/Inc"),
            "-I" + str(root / "Drivers/tmc2240_stm32/Inc"),
            str(host / "check_j2.c"), str(root / "ARM_TESTS/src/arm_j2.c"),
            str(root / "Drivers/tmc2240_stm32/Src/TMC2240.c"),
            "-lm", "-o", str(executable),
        ], check=True)
        subprocess.run([str(executable)], check=True)
