"""Portable clean STM32G474RE build. Requires the GNU Arm Embedded toolchain."""
import argparse
import concurrent.futures
import datetime
import hashlib
import json
import pathlib
import shutil
import subprocess
import sys


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source', type=pathlib.Path, default=pathlib.Path(__file__).resolve().parents[1])
    parser.add_argument('--out', type=pathlib.Path, required=True)
    parser.add_argument('--toolchain', type=pathlib.Path)
    parser.add_argument('--config', choices=['Debug', 'Release'], default='Debug')
    parser.add_argument('--mode', choices=['production', 'diagnostic'])
    parser.add_argument('--diagnostic-mask', type=lambda s: int(s, 0), default=0)
    parser.add_argument('--hardware-config', type=pathlib.Path)
    args = parser.parse_args()
    root = args.source.resolve()
    project = root / 'mcu_src/scara_chess_embedded'
    out = args.out.resolve()
    if out == root or root in out.parents:
        parser.error('Build output must be outside the checkout')
    if not 0 <= args.diagnostic_mask <= 0x3ffff:
        parser.error('Diagnostic mask must fit the supported component mask')
    out.mkdir(parents=True, exist_ok=True)
    for name in ['scara.elf', 'scara.hex', 'scara.map']:
        (out / name).unlink(missing_ok=True)
    def tool(name):
        result = str(args.toolchain / ('arm-none-eabi-' + name)) if args.toolchain else shutil.which('arm-none-eabi-' + name)
        if not result:
            parser.error('arm-none-eabi-gcc missing; use --toolchain path/to/bin')
        return result
    gcc = tool('gcc')
    cpu = ['-mcpu=cortex-m4', '-mthumb', '-mfpu=fpv4-sp-d16', '-mfloat-abi=hard']
    common = cpu + ['-std=gnu11', '-ffunction-sections', '-fdata-sections', '-fno-common',
                    '-Wall', '-Wextra', '-Werror=implicit-function-declaration', '--specs=nano.specs']
    common += ['-O0', '-g3', '-DDEBUG'] if args.config == 'Debug' else ['-Os', '-g']
    common += ['-DUSE_HAL_DRIVER', '-DUSE_NUCLEO_64', '-DSTM32G474xx']
    if args.mode:
        common += ['-DAPP_DIAGNOSTIC=' + str(int(args.mode == 'diagnostic'))]
    common += ['-DAPP_DIAGNOSTIC_MASK=' + str(args.diagnostic_mask)]
    if args.hardware_config:
        # Header defines board_config_override; kept outside repository for bench values.
        common += ['-DSCARA_HARDWARE_CONFIG_HEADER="' + args.hardware_config.resolve().as_posix() + '"']
    includes = ['Core/Inc', 'Drivers/moteus_stm32', 'Drivers/tmc2240_stm32/Inc',
                'Drivers/oled/include', 'Drivers/oled/u8g2', 'Drivers/STM32G4xx_HAL_Driver/Inc',
                'Drivers/STM32G4xx_HAL_Driver/Inc/Legacy', 'Drivers/BSP/STM32G4xx_Nucleo',
                'Drivers/CMSIS/Include', 'Drivers/CMSIS/Device/ST/STM32G4xx/Include']
    common += ['-I' + str(project / p) for p in includes]
    sources = sorted((project / 'Core/Src').glob('*.c'))
    for directory in ['Drivers/moteus_stm32', 'Drivers/tmc2240_stm32/Src', 'Drivers/oled/src',
                      'Drivers/oled/u8g2', 'Drivers/BSP/STM32G4xx_Nucleo']:
        sources += sorted((project / directory).glob('*.c'))
    # Only the HAL modules enabled by the existing board project.
    hal = ['cortex', 'dma', 'dma_ex', 'exti', 'fdcan', 'flash', 'flash_ex', 'flash_ramfunc',
           'gpio', 'pwr', 'pwr_ex', 'rcc', 'rcc_ex', 'spi', 'spi_ex', 'tim', 'tim_ex',
           'uart', 'uart_ex', 'usart', 'usart_ex']
    haldir = project / 'Drivers/STM32G4xx_HAL_Driver/Src'
    sources += [haldir / 'stm32g4xx_hal.c'] + [haldir / ('stm32g4xx_hal_' + x + '.c') for x in hal]
    sources += sorted((project / 'Core/Startup').glob('*.s'))
    objects = [out / (s.relative_to(project).as_posix().replace('/', '_') + '.o') for s in sources]
    commands = [[gcc] + common + ['-c', str(s), '-o', str(o)] for s, o in zip(sources, objects)]
    def run(cmd):
        r = subprocess.run(cmd, capture_output=True, text=True)
        return {'command': cmd, 'returncode': r.returncode, 'output': r.stdout + r.stderr}
    with concurrent.futures.ThreadPoolExecutor(max_workers=8) as pool:
        results = list(pool.map(run, commands))
    failed = [r for r in results if r['returncode']]
    for r in results:
        if r['output']:
            print(r['output'])
    elf = out / 'scara.elf'
    if not failed:
        # Response files handle Windows command length and spaces in checkout paths.
        rsp = out / 'objects.rsp'
        rsp.write_text('\n'.join('"' + p.as_posix() + '"' for p in objects))
        link = run([gcc] + cpu + ['@' + str(rsp), '-T' + str(project / 'STM32G474RETX_FLASH.ld'),
                    '--specs=nano.specs', '--specs=nosys.specs', '-Wl,--gc-sections',
                    '-Wl,-Map=' + str(out / 'scara.map'), '-o', str(elf), '-Wl,--start-group', '-lc', '-lm', '-Wl,--end-group'])
        results.append(link)
        print(link['output'])
        if link['returncode']:
            failed.append(link)
        else:
            for cmd in [[tool('size'), str(elf)], [tool('objcopy'), '-O', 'ihex', str(elf), str(out / 'scara.hex')]]:
                r = run(cmd)
                results.append(r)
                print(r['output'])
                if r['returncode']:
                    failed.append(r)
    manifest = {'config': args.config, 'mode': args.mode or 'branch default',
                'completed_utc': datetime.datetime.now(datetime.timezone.utc).isoformat(),
                'target': 'STM32G474RE', 'diagnostic_mask': args.diagnostic_mask,
                'compiler': subprocess.check_output([gcc, '--version'], text=True).splitlines()[0],
                'source': str(root), 'source_hashes': {str(s.relative_to(project)): hashlib.sha256(s.read_bytes()).hexdigest() for s in sources},
                'results': results, 'passed': not failed}
    manifest['header_hashes'] = {str(s.relative_to(project)): hashlib.sha256(s.read_bytes()).hexdigest()
                                 for s in sorted(project.rglob('*.h')) if 'Debug' not in s.parts}
    manifest['linker_sha256'] = hashlib.sha256((project/'STM32G474RETX_FLASH.ld').read_bytes()).hexdigest()
    manifest['build_script_sha256'] = hashlib.sha256(pathlib.Path(__file__).read_bytes()).hexdigest()
    manifest['git_head'] = subprocess.check_output(['git', '-C', str(root), 'rev-parse', 'HEAD'], text=True).strip()
    manifest['git_status'] = subprocess.check_output(['git', '-C', str(root), 'status', '--short'], text=True)
    if args.hardware_config:
        manifest['hardware_config_sha256'] = hashlib.sha256(args.hardware_config.read_bytes()).hexdigest()
    if elf.exists() and not failed:
        manifest['elf_sha256'] = hashlib.sha256(elf.read_bytes()).hexdigest()
    (out / 'build.json').write_text(json.dumps(manifest, indent=2))
    print(('PASS' if not failed else 'FAIL') + ': ' + str(out))
    return bool(failed)


if __name__ == '__main__':
    sys.exit(main())
