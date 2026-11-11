#!/usr/bin/env python3
"""Build the normal motion FSM firmware with an installed Arm GNU toolchain."""
import argparse
from concurrent.futures import ThreadPoolExecutor
import json
from pathlib import Path
import shutil
import subprocess

ROOT = Path(__file__).resolve().parents[1]
parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("--cc", default="arm-none-eabi-gcc", help="Compiler name or full path")
parser.add_argument("--define", action="append", default=[], metavar="NAME=VALUE")
parser.add_argument("--output", type=Path, default=ROOT / "FSM_TESTS/build")
args = parser.parse_args()
compiler = shutil.which(args.cc)
if not compiler:
    parser.error("Arm GNU compiler not found; use --cc with its full path.")
for name, expected in [("FSM_MODE", "1"), ("ARM_TEST_MODE", "0"), ("PCB_TEST_MODE", "0"),
                       ("END_EFFECTOR_TEST_MODE", "0")]:
    if any(value.split("=", 1)[0] == name and value != name + "=" + expected
           for value in args.define):
        parser.error("This build requires FSM_MODE=1 and all test modes=0.")
output = args.output.resolve()
output.mkdir(parents=True, exist_ok=True)
tool_prefix = str(Path(compiler).with_name("arm-none-eabi-"))
cpu = ["-mcpu=cortex-m4", "-mthumb", "-mfpu=fpv4-sp-d16", "-mfloat-abi=hard"]
includes = [
    "Core/Inc", "PCB_TESTS/include", "ARM_TESTS/include", "Drivers/STM32G4xx_HAL_Driver/Inc",
    "Drivers/STM32G4xx_HAL_Driver/Inc/Legacy", "Drivers/BSP/STM32G4xx_Nucleo",
    "Drivers/CMSIS/Device/ST/STM32G4xx/Include", "Drivers/CMSIS/Include",
    "Drivers/oled/include", "Drivers/oled/u8g2", "Drivers/moteus_stm32",
    "Drivers/tmc2240_stm32/Inc", "Drivers/neopixel_stm32/Inc", "Drivers/as5048a_stm32/Inc",
]
defines = ["USE_NUCLEO_64", "USE_HAL_DRIVER", "STM32G474xx", "FSM_MODE=1", "ARM_TEST_MODE=0", "PCB_TEST_MODE=0",
           "END_EFFECTOR_TEST_MODE=0"] + args.define
flags = cpu + ["-std=gnu11", "-Og", "-g3", "-Wall", "-Wextra", "-Wno-unused-parameter",
               "-ffunction-sections", "-fdata-sections", "--specs=nano.specs"]
flags += ["-D" + value for value in defines]
flags += ["-I" + str(ROOT / folder) for folder in includes]
# Compile every application and test source. Numeric mode guards select the
# runtime; this also catches accidental dependencies on excluded test objects.
sources = sorted((ROOT / "Core/Src").glob("*.c"))
sources += sorted((ROOT / "PCB_TESTS/src").glob("*.c"))
sources += sorted((ROOT / "ARM_TESTS/src").glob("*.c"))
sources += sorted((ROOT / "Drivers").rglob("*.c"))
sources += [ROOT / "Core/Startup/startup_stm32g474retx.s"]

def compile_source(source):
    relative = source.relative_to(ROOT)
    obj = output / (str(relative).replace("/", "_").replace("\\", "_") + ".o")
    strict = ["-Werror"] if relative.parts[:2] == ("Core", "Src") else []
    command = [compiler, *flags, *strict, "-c", str(source), "-o", str(obj)]
    result = subprocess.run(command, text=True, capture_output=True)
    if result.stdout or result.stderr:
        print(result.stdout + result.stderr, end="", flush=True)
    if result.returncode:
        raise RuntimeError("Compilation failed: " + str(relative))
    print("Compiled " + str(relative), flush=True)
    return obj

with ThreadPoolExecutor(max_workers=4) as pool:
    objects = list(pool.map(compile_source, sources))
elf = output / "scara_fsm.elf"
subprocess.run([compiler, *cpu, "--specs=nano.specs", "--specs=nosys.specs",
                "-T" + str(ROOT / "STM32G474RETX_FLASH.ld"),
                "-Wl,--gc-sections", "-Wl,-Map=" + str(output / "scara_fsm.map"),
                *map(str, objects), "-Wl,--start-group", "-lc", "-lm", "-Wl,--end-group",
                "-o", str(elf)], check=True)
for extension, fmt in [("hex", "ihex"), ("bin", "binary")]:
    subprocess.run([tool_prefix + "objcopy", "-O", fmt, str(elf),
                    str(output / ("scara_fsm." + extension))], check=True)
subprocess.run([tool_prefix + "size", str(elf)], check=True)
(output / "build_config.json").write_text(json.dumps(
    {"compiler": compiler, "defines": defines, "sources": [str(p.relative_to(ROOT)) for p in sources]},
    indent=2) + "\n")
print("Built " + str(elf) + " (not flashed).")
