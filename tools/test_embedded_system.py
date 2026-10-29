"""Run real embedded application logic against a deterministic software plant.

Requires a native C11 compiler (cc, or --zig). Outputs must be outside the
checkout. No target device, serial port, CAN interface, or flash tool is used.
"""
import argparse
import hashlib
import json
import pathlib
import subprocess
import sys


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out', type=pathlib.Path, required=True)
    parser.add_argument('--zig', type=pathlib.Path)
    parser.add_argument('--quick', action='store_true', help='healthy path in production, diagnostic, ARM-test CAN and ARM-test UART modes')
    parser.add_argument('--keep-going', action='store_true', help='collect all scenario failures')
    parser.add_argument('--case', action='append', dest='cases', help='run only this scenario family (repeatable)')
    parser.add_argument('--verbose', action='store_true', help='print passing scenario names too')
    args = parser.parse_args()
    root = pathlib.Path(__file__).resolve().parents[1]
    out = args.out.resolve()
    if out == root or root in out.parents:
        parser.error('--out must be outside the checkout')
    out.mkdir(parents=True, exist_ok=True)
    core = 'mcu_src/scara_chess_embedded/Core'
    drivers = 'mcu_src/scara_chess_embedded/Drivers'
    compiler = [str(args.zig.resolve()), 'cc'] if args.zig else ['cc']
    common = compiler + ['-std=c11', '-Wall', '-Wextra', '-Werror',
                         '-fsanitize=undefined', '-fno-sanitize-recover=all',
                         '-include', 'tests/system_stubs/stm32g4xx_hal.h',
                         '-Itests/system_stubs', '-I' + core + '/Inc',
                         '-I' + drivers + '/moteus_stm32',
                         '-I' + drivers + '/tmc2240_stm32/Inc']
    modules = ['host_protocol', 'scara', 'scara_fsm', 'qdd_joint', 'end_effector',
               'z_motion_plan', 'as5048a', 'tmc2240_port', 'rotation_axis',
               'rotation_motion_plan', 'app_game', 'ui_inputs', 'led_strip']
    sources = ['tests/embedded_system_test.c'] + [core + '/Src/' + name + '.c' for name in modules]
    sources += [drivers + '/moteus_stm32/' + name + '.c'
                for name in ['moteus', 'moteus_protocol', 'moteus_can']]
    evidence = sources + [core + '/Src/app_runtime.c', 'tools/test_embedded_system.py']
    evidence += [str(p.relative_to(root)) for p in sorted((root / core / 'Inc').glob('*.h'))]
    evidence += [str(p.relative_to(root)) for p in sorted((root / 'tests/system_stubs').glob('*')) if p.is_file()]
    for directory in [drivers + '/moteus_stm32', drivers + '/tmc2240_stm32/Inc']:
        evidence += [str(p.relative_to(root)) for p in sorted((root / directory).glob('*.h'))]
    hashes = {name: hashlib.sha256((root / name).read_bytes()).hexdigest() for name in evidence}
    (out / 'source-sha256.json').write_text(json.dumps(hashes, indent=2))
    results = []

    def run(label, command):
        try:
            result = subprocess.run(command, cwd=root, capture_output=True, text=True, timeout=60)
            entry = dict(label=label, command=command, returncode=result.returncode,
                         output=result.stdout + result.stderr)
        except (OSError, subprocess.TimeoutExpired) as error:
            entry = dict(label=label, command=command, returncode=1, output=str(error))
        results.append(entry)
        (out / 'results.json').write_text(json.dumps(results, indent=2))
        if args.verbose or label.startswith('build-') or entry['returncode']:
            print(label + (': PASS' if entry['returncode'] == 0 else ': FAIL'), flush=True)
        if entry['returncode']:
            print(entry['output'], flush=True)
        return entry['returncode'] == 0

    cases = [['healthy']] if args.quick else [
        ['healthy'], ['wrap'], ['retry'], ['prepare-retry'], ['partial'], ['midstop'],
        ['lease'], ['stale'], ['pause'], ['button-pause'], ['pause-recovery'],
        *[['spi', str(job)] for job in range(4)],
        *[['passive-can-readiness', str(axis)] for axis in range(2)],
        *[['pause-identity', '0', str(policy)] for policy in [1, 2, 3]],
        *[['paused-driver-fault', str(injection), str(policy)]
          for injection in range(4) for policy in [1, 2, 3]],
        *[['ui-during-stop', str(opcode), str(policy)]
          for opcode in [4, 5, 22] for policy in [1, 2, 3]],
        *[[scenario, '5', str(policy)] for scenario in ['ui-stop-timeout', 'host-after-ui-stop']
          for policy in [1, 2, 3]],
        *[[op, str(stage), str(policy)] for op in ['stop', 'disarm']
          for stage in [*range(1, 10), 12, 13] for policy in [1, 2, 3]],
        *[['recovery', '0', str(policy)] for policy in [1, 2, 3]],
    ]
    arm_cases = [['healthy']] if args.quick else [
        ['healthy'], ['wrap'], ['retry'], ['arm-no-button'], ['arm-preconnect'],
        ['arm-stale-button'], ['arm-foreign-status'], ['arm-new-session'],
        ['arm-stop-priority'], ['arm-idle-stop'], ['arm-lease'],
    ]
    uart_cases = arm_cases if args.quick else arm_cases + [
        ['arm-can-isolation'], ['arm-serial-loss'], ['arm-spi-serial-loss'],
    ]
    if args.cases:
        unknown = set(args.cases) - {case[0] for case in cases + uart_cases}
        if unknown:
            parser.error('unknown scenarios: ' + ', '.join(sorted(unknown)))
    modes = [('diag0', 0, 0, 0, cases), ('diag1', 1, 0, 0, cases),
             ('arm-can', 0, 1, 0, arm_cases), ('arm-uart', 0, 1, 1, uart_cases)]
    failed = False
    for mode, diagnostic, arm_test, uart, mode_cases in modes:
        if args.cases:
            mode_cases = [case for case in mode_cases if case[0] in args.cases]
        if not mode_cases:
            continue
        for optimization in ['-O0', '-O2']:
            name = f'system-{mode}-{optimization[1:]}'
            binary = out / (name + ('.exe' if sys.platform == 'win32' else ''))
            command = common + [optimization, f'-DAPP_DIAGNOSTIC={diagnostic}',
                                f'-DAPP_ARM_TEST={arm_test}', f'-DAPP_HOST_UART={uart}'] + sources + ['-o', str(binary)]
            if sys.platform != 'win32':
                command.append('-lm')
            if not run('build-' + name, command):
                return 1
            for case in mode_cases:
                if not run(name + '-' + '-'.join(case), [str(binary)] + case):
                    failed = True
                    if not args.keep_going:
                        return 1
    changed = [name for name, value in hashes.items()
               if hashlib.sha256((root / name).read_bytes()).hexdigest() != value]
    if changed:
        (out / 'changed-during-run.json').write_text(json.dumps(changed, indent=2))
        print('Sources changed during the run; rerun before using the result as candidate evidence.')
        return 1
    print(f'{"FAIL" if failed else "PASS"}: {len(results)} builds/scenarios; source hashes recorded in {out}')
    return int(failed)


if __name__ == '__main__':
    sys.exit(main())
