#!/usr/bin/env python3
"""Run the two host simulations or build their Linux-only SocketCAN integration fixture."""
import argparse
from pathlib import Path
import subprocess
import tempfile

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("--build-virtual-pcb", metavar="OUTPUT", type=Path,
                    help="Build a Linux native fixture for a private chess_vcan namespace.")
options = parser.parse_args()
root = Path(__file__).resolve().parents[1]
drivers = root.parent / "scara_chess_embedded/Drivers"
common = ["cc", "-std=gnu11", "-Wall", "-Wextra", "-Werror", "-IGame"]
model = ["-include", "host/motion_hal.h", "-ICore/Inc", "-I"+str(drivers/"moteus_stm32"),
         "-I"+str(drivers/"tmc2240_stm32/Inc"),
         str(drivers/"moteus_stm32/moteus.c"), str(drivers/"moteus_stm32/moteus_protocol.c")]

if options.build_virtual_pcb:
    binary = options.build_virtual_pcb.resolve()
    subprocess.run([*common, "-O2", *model, "-I.", "host/virtual_pcb.c", "Game/game.c", "-lm",
                    "-o", str(binary)], cwd=root, check=True)
else:
    with tempfile.TemporaryDirectory() as temp:
        for name, files in (
            ("game", ["host/check_game.c"]),
            ("motion-pcb", [*model, "-I.", "host/check_motion.c", "-lm"]),
            ("motion-nucleo", [*model, "-I../../dev_board_src", "-DTEST_NUCLEO_HARNESS",
                               "host/check_motion.c", "-lm"]),
        ):
            binary = str(Path(temp)/name)
            subprocess.run([*common, "-fsanitize=address,undefined", "-fno-sanitize-recover=all",
                            *files, "-o", binary], cwd=root, check=True)
            subprocess.run([binary], check=True)
