#!/usr/bin/env python3
"""Exercise production end-effector/dual-TMC code with simulated peripherals."""
from pathlib import Path
import subprocess
import tempfile

root = Path(__file__).resolve().parents[2]
host = root / "END_EFFECTOR_TESTS/host"
with tempfile.TemporaryDirectory(prefix="end-effector-check-") as temp:
    output = Path(temp)
    # Some production transport headers include HAL directly. Every simulated
    # definition comes from the single forced include above the real main.h.
    (output / "stm32g4xx_hal_spi.h").write_text('#include "end_effector_hal.h"\n')
    variants = [("polarity_0", 0, []), ("polarity_1", 1, []),
                ("extreme_ratio", 1, ["-DEF_ROTATION_GEAR_RATIO=200000.0f"])]
    for name, polarity, extra_defines in variants:
        executable = output / ("check_end_effector_" + name)
        subprocess.run([
            "clang", "-std=c11", "-Wall", "-Wextra", "-Werror",
            "-fsanitize=address,undefined", "-fno-sanitize-recover=all",
            "-DARM_TEST_MODE=0", "-DPCB_TEST_MODE=0", "-DEND_EFFECTOR_TEST_MODE=1",
            "-DEF_LIFT_DOWN_DIR_HIGH=" + str(polarity),
            "-DEF_ROTATION_POSITIVE_DIR_HIGH=" + str(polarity),
            *extra_defines,
            "-include", str(host / "end_effector_hal.h"),
            "-I" + str(output), "-I" + str(host),
            "-I" + str(root / "Core/Inc"),
            "-I" + str(root / "ARM_TESTS/include"),
            "-I" + str(root / "PCB_TESTS/include"),
            "-I" + str(root / "Drivers/tmc2240_stm32/Inc"),
            str(host / "check_end_effector.c"),
            str(root / "Core/Src/end_effector.c"),
            str(root / "Core/Src/tmc2240_port.c"),
            str(root / "Drivers/tmc2240_stm32/Src/TMC2240.c"),
            "-lm", "-o", str(executable),
        ], check=True)
        subprocess.run([str(executable)], check=True)
