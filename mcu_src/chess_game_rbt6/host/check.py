#!/usr/bin/env python3
"""Run both firmware simulations on a host with a C11 compiler."""
from pathlib import Path
import subprocess
import tempfile

root = Path(__file__).resolve().parents[1]
drivers = root.parent / "scara_chess_embedded/Drivers"
common = ["cc", "-std=gnu11", "-Wall", "-Wextra", "-Werror",
          "-fsanitize=address,undefined", "-fno-sanitize-recover=all", "-IGame"]
motion = ["-include", "host/motion_hal.h", "-ICore/Inc", "-I"+str(drivers/"moteus_stm32"),
          "-I"+str(drivers/"tmc2240_stm32/Inc"), "host/check_motion.c",
          str(drivers/"moteus_stm32/moteus.c"), str(drivers/"moteus_stm32/moteus_protocol.c"), "-lm"]
with tempfile.TemporaryDirectory() as temp:
    for name, files in (("game", ["host/check_game.c"]), ("motion", motion)):
        binary = str(Path(temp)/name)
        subprocess.run([*common,*files,"-o",binary],cwd=root,check=True)
        subprocess.run([binary],check=True)
