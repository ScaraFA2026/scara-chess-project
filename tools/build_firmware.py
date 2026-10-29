"""Clean Nucleo G474RE / SCARA PCB G474RB build with target flash enforcement."""
import argparse
import concurrent.futures
import datetime
import hashlib
import json
import os
import pathlib
import shutil
import subprocess
import sys


BOARD_PROFILES = {
    'nucleo-g474re': {'target': 'STM32G474RE', 'define': 'BOARD_PROFILE_NUCLEO_G474RE',
                       'flash_bytes': 512 * 1024, 'linker': 'STM32G474RETX_FLASH.ld',
                       'clock': 'HSI 16 MHz / 4 * 85 / 2 = 170 MHz', 'bsp': True},
    'pcb-g474rb': {'target': 'STM32G474RB', 'define': 'BOARD_PROFILE_PCB_G474RB',
                    'flash_bytes': 128 * 1024, 'linker': 'STM32G474RBTX_FLASH.ld',
                    'clock': 'HSE bypass 8 MHz / 2 * 85 / 2 = 170 MHz', 'bsp': False},
}


def check_flash_size(image_bytes, profile):
    if image_bytes <= 0 or image_bytes > profile['flash_bytes']:
        raise ValueError(f"Flash image is {image_bytes} bytes; {profile['target']} "
                         f"permits 1..{profile['flash_bytes']} bytes")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source', type=pathlib.Path, default=pathlib.Path(__file__).resolve().parents[1])
    parser.add_argument('--out', type=pathlib.Path, required=True)
    parser.add_argument('--toolchain', type=pathlib.Path)
    parser.add_argument('--config', choices=['Debug', 'Release'], default='Debug')
    parser.add_argument('--board', default='nucleo-g474re',
                        help='nucleo-g474re (default) or pcb-g474rb; selects clock, BSP and linker')
    parser.add_argument('--mode', choices=['production', 'diagnostic', 'arm-test'])
    parser.add_argument('--host-transport', choices=['can', 'uart'],
                        help='arm-test defaults to uart; other modes use CAN-FD')
    parser.add_argument('--diagnostic-mask', type=lambda s: int(s, 0), default=0)
    parser.add_argument('--hardware-config', type=pathlib.Path)
    args = parser.parse_args()
    root = args.source.resolve()
    project = root / 'mcu_src/scara_chess_embedded'
    out = args.out.resolve()
    if out == root or root in out.parents:
        parser.error('Build output must be outside the checkout')
    out.mkdir(parents=True, exist_ok=True)
    manifest_path = out / 'build.json'
    # A failed invocation must never leave the previous build's success marker.
    manifest_path.write_text(json.dumps({'passed': False, 'status': 'incomplete',
                                        'source': str(root)}, indent=2))
    for name in ['scara.elf', 'scara.hex', 'scara.bin', 'scara.map']:
        (out / name).unlink(missing_ok=True)
    def invalid(message):
        manifest_path.write_text(json.dumps({'passed': False, 'status': 'failed',
                                            'source': str(root), 'error': message}, indent=2))
        parser.error(message)
    if args.board not in BOARD_PROFILES:
        invalid('--board must be nucleo-g474re or pcb-g474rb')
    if args.host_transport == 'uart' and args.mode != 'arm-test':
        invalid('UART host transport requires --mode arm-test')
    transport = args.host_transport or ('uart' if args.mode == 'arm-test' else 'can')
    profile = BOARD_PROFILES[args.board]
    linker = project / profile['linker']
    if not 0 <= args.diagnostic_mask <= 0x1fffff:
        invalid('Diagnostic mask must fit the supported component mask')
    if not project.is_dir():
        invalid('STM32 project missing from --source')
    if args.hardware_config and not args.hardware_config.is_file():
        invalid('--hardware-config must name an existing header')
    def tool(name):
        executable = 'arm-none-eabi-' + name + ('.exe' if os.name == 'nt' else '')
        candidate = str(args.toolchain / executable) if args.toolchain else executable
        result = shutil.which(candidate)
        if not result:
            invalid(candidate + ' missing; use --toolchain path/to/bin')
        return result
    gcc, size, objcopy = tool('gcc'), tool('size'), tool('objcopy')
    cpu = ['-mcpu=cortex-m4', '-mthumb', '-mfpu=fpv4-sp-d16', '-mfloat-abi=hard']
    common = cpu + ['-std=gnu11', '-ffunction-sections', '-fdata-sections', '-fno-common',
                    '-Wall', '-Wextra', '-Werror=implicit-function-declaration', '--specs=nano.specs']
    common += ['-O0', '-g3', '-DDEBUG'] if args.config == 'Debug' else ['-Os', '-g']
    common += ['-DUSE_HAL_DRIVER', '-DSTM32G474xx', '-D' + profile['define'] + '=1']
    if profile['bsp']:
        common += ['-DUSE_NUCLEO_64']
    if args.mode:
        common += ['-DAPP_DIAGNOSTIC=' + str(int(args.mode == 'diagnostic'))]
    common += ['-DAPP_ARM_TEST=' + str(int(args.mode == 'arm-test')),
               '-DAPP_HOST_UART=' + str(int(transport == 'uart'))]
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
    driver_dirs = ['Drivers/moteus_stm32', 'Drivers/tmc2240_stm32/Src', 'Drivers/oled/src',
                   'Drivers/oled/u8g2']
    if profile['bsp']:
        driver_dirs.append('Drivers/BSP/STM32G4xx_Nucleo')
    for directory in driver_dirs:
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
        try:
            r = subprocess.run(cmd, capture_output=True, text=True)
            return {'command': cmd, 'returncode': r.returncode, 'output': r.stdout + r.stderr}
        except OSError as exc:
            return {'command': cmd, 'returncode': 127, 'output': str(exc)}
    version = run([gcc, '--version'])
    if version['returncode']:
        invalid(version['output'])
    with concurrent.futures.ThreadPoolExecutor(max_workers=8) as pool:
        results = list(pool.map(run, commands))
    failed = [r for r in results if r['returncode']]
    for r in results:
        if r['output']:
            print(r['output'])
    elf = out / 'scara.elf'
    flash_used = None
    ram_static = None
    if not failed:
        # Response files handle Windows command length and spaces in checkout paths.
        rsp = out / 'objects.rsp'
        rsp.write_text('\n'.join('"' + p.as_posix() + '"' for p in objects))
        link = run([gcc] + cpu + ['@' + str(rsp), '-T' + str(linker),
                    '--specs=nano.specs', '--specs=nosys.specs', '-Wl,--gc-sections',
                    '-Wl,-Map=' + str(out / 'scara.map'), '-o', str(elf), '-Wl,--start-group', '-lc', '-lm', '-Wl,--end-group'])
        results.append(link)
        print(link['output'])
        if link['returncode']:
            failed.append(link)
        else:
            for cmd in [[size, str(elf)], [objcopy, '-O', 'ihex', str(elf), str(out / 'scara.hex')],
                        [objcopy, '-O', 'binary', str(elf), str(out / 'scara.bin')]]:
                r = run(cmd)
                results.append(r)
                print(r['output'])
                if r['returncode']:
                    failed.append(r)
                elif cmd[0] == size:
                    # GNU size's text/data/bss row; binary extent below is the
                    # definitive flash load image including initialized RAM.
                    row = r['output'].splitlines()[-1].split()
                    ram_static = int(row[1]) + int(row[2])
            if not failed:
                flash_used = (out / 'scara.bin').stat().st_size
                try:
                    check_flash_size(flash_used, profile)
                except ValueError as exc:
                    result = {'command': ['validate-flash-image'],
                              'returncode': 1, 'output': str(exc)}
                    results.append(result)
                    failed.append(result)
                    print(str(exc))
    # A failed compile/link/validation must not leave a flashable partial result.
    if failed:
        for name in ('scara.elf', 'scara.hex', 'scara.bin'):
            (out / name).unlink(missing_ok=True)
    manifest = {'config': args.config, 'mode': args.mode or 'branch default',
                'host_transport': transport,
                'completed_utc': datetime.datetime.now(datetime.timezone.utc).isoformat(),
                'target': profile['target'], 'board': args.board, 'clock': profile['clock'],
                'flash_limit_bytes': profile['flash_bytes'], 'flash_used_bytes': flash_used,
                'ram_static_bytes': ram_static, 'diagnostic_mask': args.diagnostic_mask,
                'compiler': version['output'].splitlines()[0],
                'source': str(root), 'source_hashes': {str(s.relative_to(project)): hashlib.sha256(s.read_bytes()).hexdigest() for s in sources},
                'results': results, 'passed': not failed, 'status': 'failed' if failed else 'complete'}
    manifest['header_hashes'] = {str(s.relative_to(project)): hashlib.sha256(s.read_bytes()).hexdigest()
                                 for s in sorted(project.rglob('*.h')) if 'Debug' not in s.parts}
    manifest['linker_sha256'] = hashlib.sha256(linker.read_bytes()).hexdigest()
    manifest['linker'] = profile['linker']
    manifest['build_script_sha256'] = hashlib.sha256(pathlib.Path(__file__).read_bytes()).hexdigest()
    manifest['git_head'] = subprocess.check_output(['git', '-C', str(root), 'rev-parse', 'HEAD'], text=True).strip()
    manifest['git_status'] = subprocess.check_output(['git', '-C', str(root), 'status', '--short'], text=True)
    if args.hardware_config:
        manifest['hardware_config_sha256'] = hashlib.sha256(args.hardware_config.read_bytes()).hexdigest()
    if elf.exists() and not failed:
        manifest['elf_sha256'] = hashlib.sha256(elf.read_bytes()).hexdigest()
    manifest_path.write_text(json.dumps(manifest, indent=2))
    if flash_used is not None:
        print(f"Flash: {flash_used}/{profile['flash_bytes']} bytes ({args.board})")
    print(('PASS' if not failed else 'FAIL') + ': ' + str(out))
    return bool(failed)


if __name__ == '__main__':
    sys.exit(main())
