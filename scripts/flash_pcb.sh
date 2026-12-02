#!/usr/bin/env bash
# Build the RBT6 image on macOS and program the project's external PCB probe.
set -eo pipefail
cd "$(dirname "$0")/.."
plugins=/Applications/STM32CubeIDE.app/Contents/Eclipse/plugins
shopt -s nullglob
gcc=("$plugins"/com.st.stm32cube.ide.mcu.externaltools.gnu-tools-for-stm32.*/tools/bin/arm-none-eabi-gcc)
prog=("$plugins"/com.st.stm32cube.ide.mcu.externaltools.cubeprogrammer.*/tools/bin/STM32_Programmer_CLI)
cc=${ARM_CC:-${gcc[0]:-arm-none-eabi-gcc}}
cli=${STM32_PROGRAMMER:-${prog[0]:-STM32_Programmer_CLI}}
python3 mcu_src/chess_game_rbt6/build.py --cc "$cc"
if [[ "${1:-}" == --build-only ]]; then exit 0; fi
[[ $# == 0 ]] || { echo "Usage: $0 [--build-only]" >&2; exit 2; }
probe=${PCB_STLINK_SERIAL:-56FF6A066688555239581587}
target=(port=SWD "sn=$probe" freq=1000)
info=$("$cli" -c "${target[@]}" mode=HOTPLUG)
printf '%s\n' "$info"
plain_info=$(printf '%s' "$info" | sed -E $'s/\033\[[0-9;]*m//g')
if ! grep -Eiq '^[[:space:]]*(NVM|Flash)[[:space:]]+size[[:space:]]*:[[:space:]]*128[[:space:]]*K(B|Bytes)?[[:space:]]*$' <<< "$plain_info"; then
    echo "Expected the 128 KB PCB MCU. Verify the selected probe and PCB target." >&2
    exit 1
fi
"$cli" -c "${target[@]}" -d mcu_src/chess_game_rbt6/build/chess_game.hex -v -rst
