#!/usr/bin/env python3
"""Verify configurable mechanics agree with TMC microstep register and pulses."""
from pathlib import Path
import subprocess
import tempfile

root = Path(__file__).resolve().parents[2]
host = root / "END_EFFECTOR_TESTS/host"
with tempfile.TemporaryDirectory(prefix="ef-config-") as temp:
    output = Path(temp)
    (output / "stm32g4xx_hal_spi.h").write_text('#include "end_effector_hal.h"\n')
    for microsteps, mres, lift, rotation in ((8, 5, 200, 1600), (32, 3, 800, 6400)):
        exe = output / ("config_" + str(microsteps))
        subprocess.run([
            "clang", "-std=c11", "-Wall", "-Wextra", "-Werror",
            "-fsanitize=address,undefined", "-fno-sanitize-recover=all",
            "-DARM_TEST_MODE=0", "-DPCB_TEST_MODE=0", "-DEND_EFFECTOR_TEST_MODE=1",
            "-DEF_MICROSTEPS=" + str(microsteps), "-DEF_ROTATION_GEAR_RATIO=2.0f",
            "-DEXPECT_MRES=" + str(mres), "-DEXPECT_LIFT_PULSES=" + str(lift),
            "-DEXPECT_ROTATION_PULSES=" + str(rotation),
            "-include", str(host / "end_effector_hal.h"),
            "-I" + str(output), "-I" + str(host), "-I" + str(root / "Core/Inc"),
            "-I" + str(root / "ARM_TESTS/include"), "-I" + str(root / "PCB_TESTS/include"),
            "-I" + str(root / "Drivers/tmc2240_stm32/Inc"),
            str(host / "check_config.c"), str(root / "Core/Src/end_effector.c"),
            str(root / "Core/Src/tmc2240_port.c"),
            str(root / "Drivers/tmc2240_stm32/Src/TMC2240.c"), "-lm", "-o", str(exe),
        ], check=True)
        subprocess.run([str(exe)], check=True)
