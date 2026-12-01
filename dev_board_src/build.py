#!/usr/bin/env python3
"""Build the STM32G474RE game controller."""
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT.parent / "mcu_src"))
from build_game import build


if __name__ == "__main__":
    build(ROOT, startup="startup_stm32g474retx.s",
          linker="STM32G474RETX_FLASH.ld", image="chess_game_nucleo_g474re")
