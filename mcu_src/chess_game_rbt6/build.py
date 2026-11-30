#!/usr/bin/env python3
"""Build the RBT6 chess-game image with Arm GNU. No programmer is needed."""
import argparse
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import shutil
import subprocess

ROOT = Path(__file__).resolve().parent
SHARED = ROOT.parent / "scara_chess_embedded"
DRIVERS = SHARED / "Drivers"
p = argparse.ArgumentParser(description=__doc__)
p.add_argument("--cc", default="arm-none-eabi-gcc")
p.add_argument("--output", type=Path, default=ROOT / "build")
args = p.parse_args()
compiler = shutil.which(args.cc)
if not compiler:
    p.error("Set --cc to the path to arm-none-eabi-gcc.")
out = args.output.resolve()
out.mkdir(parents=True, exist_ok=True)
cpu = ["-mcpu=cortex-m4", "-mthumb", "-mfpu=fpv4-sp-d16", "-mfloat-abi=hard"]
includes = [ROOT / "Core/Inc", ROOT / "Game", SHARED / "Core/Inc"] + [DRIVERS / s for s in (
    "CMSIS/Include", "CMSIS/Device/ST/STM32G4xx/Include", "STM32G4xx_HAL_Driver/Inc",
    "STM32G4xx_HAL_Driver/Inc/Legacy", "BSP/STM32G4xx_Nucleo", "moteus_stm32",
    "oled/include", "oled/u8g2", "tmc2240_stm32/Inc")]
flags = cpu + ["-std=gnu11", "-Os", "-g", "-Wall", "-Wextra", "-Wno-unused-parameter",
               "-ffunction-sections", "-fdata-sections", "--specs=nano.specs",
               "-DUSE_NUCLEO_64", "-DUSE_HAL_DRIVER", "-DSTM32G474xx", "-DTMC2240_IC_CACHE_COUNT=2"]
flags.extend("-I"+str(path) for path in includes)
sources = sorted((ROOT / "Core/Src").glob("*.c")) + sorted((ROOT / "Game").glob("*.c"))
sources.extend(SHARED / "Core/Src" / name for name in ("syscalls.c", "sysmem.c", "system_stm32g4xx.c"))
for directory in ("BSP", "STM32G4xx_HAL_Driver", "moteus_stm32", "oled", "tmc2240_stm32"):
    sources.extend(sorted((DRIVERS / directory).rglob("*.c")))
sources.append(ROOT / "Core/Startup/startup_stm32g474rbtx.s")

def compile_file(source):
    obj = out / ("_".join(source.relative_to(ROOT.parent).parts) + ".o")
    strict = ["-Werror"] if source.parent.name == "Game" else []
    subprocess.run([compiler,*flags,*strict,"-c",str(source),"-o",str(obj)], check=True)
    return str(obj)

with ThreadPoolExecutor(max_workers=4) as pool:
    objects = list(pool.map(compile_file,sources))
elf = out / "chess_game.elf"
subprocess.run([compiler,*cpu,"--specs=nano.specs","--specs=nosys.specs",
                "-T"+str(ROOT/"STM32G474RBTX_FLASH.ld"),"-Wl,--gc-sections,--print-memory-usage",
                *objects,"-Wl,--start-group","-lc","-lm","-Wl,--end-group","-o",str(elf)], check=True)
objcopy = Path(compiler).with_name("arm-none-eabi-objcopy")
for fmt,ext in (("ihex","hex"),("binary","bin")):
    subprocess.run([str(objcopy),"-O",fmt,str(elf),str(elf.with_suffix("."+ext))], check=True)
print(elf)
