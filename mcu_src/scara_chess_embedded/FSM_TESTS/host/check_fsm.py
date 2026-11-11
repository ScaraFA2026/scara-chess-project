#!/usr/bin/env python3
"""Exercise the real motion FSM with simulated CAN, buttons, time and actuators.

No physical hardware is accessed. The harness verifies dispatch ordering and
fault behavior; it does not establish loaded mechanics or pickup reliability.
"""
import argparse
from pathlib import Path
import subprocess
import tempfile

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("--define", action="append", default=[], metavar="NAME=VALUE")
args = parser.parse_args()
root = Path(__file__).resolve().parents[2]
with tempfile.TemporaryDirectory(prefix="motion-fsm-check-") as output:
    executable = Path(output) / "fsm_check"
    subprocess.run([
        "clang", "-std=c11", "-Wall", "-Wextra", "-Werror",
        "-fsanitize=address,undefined", "-fno-sanitize-recover=all",
        "-DFSM_ENABLE_OLED=0", "-DFSM_MODE=1",
        "-DARM_TEST_MODE=0", "-DPCB_TEST_MODE=0", "-DEND_EFFECTOR_TEST_MODE=0",
        *("-D" + value for value in args.define),
        "-include", str(root / "FSM_TESTS/host/fsm_hal.h"),
        "-I" + str(root / "FSM_TESTS/host"),
        "-I" + str(root / "Core/Inc"),
        "-I" + str(root / "ARM_TESTS/include"),
        "-I" + str(root / "PCB_TESTS/include"),
        str(root / "FSM_TESTS/host/check_fsm.c"),
        "-o", str(executable),
    ], check=True)
    subprocess.run([str(executable)], check=True)
