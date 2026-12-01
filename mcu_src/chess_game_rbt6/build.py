#!/usr/bin/env python3
"""Build the STM32G474RB game controller."""
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT.parent))
from build_game import build


if __name__ == "__main__":
    build(ROOT, startup="startup_stm32g474rbtx.s",
          linker="STM32G474RBTX_FLASH.ld", image="chess_game")
