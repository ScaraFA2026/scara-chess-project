"""Compile and run actual firmware logic with test-only hardware adapters."""
import argparse
import json
import pathlib
import subprocess
import sys


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--out', type=pathlib.Path, required=True)
    p.add_argument('--zig', type=pathlib.Path, help='zig executable; otherwise use cc on PATH')
    a = p.parse_args()
    root = pathlib.Path(__file__).resolve().parents[1]
    out = a.out.resolve()
    if out == root or root in out.parents:
        p.error('--out must be outside the checkout')
    out.mkdir(parents=True, exist_ok=True)
    compiler = [str(a.zig.resolve()), 'cc'] if a.zig else ['cc']
    core = 'mcu_src/scara_chess_embedded/Core'
    drivers = 'mcu_src/scara_chess_embedded/Drivers'
    suites = [
        ('qdd', ['-include', 'tests/moteus_test_hal.h', '-I'+core+'/Inc', '-I'+drivers+'/moteus_stm32'],
         ['tests/test_qdd.c', core+'/Src/qdd_joint.c', drivers+'/moteus_stm32/moteus.c', drivers+'/moteus_stm32/moteus_protocol.c']),
        ('z_sensors', ['-Itests/z_sensor_stubs', '-I'+core+'/Inc', '-I'+drivers+'/tmc2240_stm32/Inc'],
         ['tests/test_z_sensors.c', core+'/Src/end_effector.c', core+'/Src/z_motion_plan.c', core+'/Src/as5048a.c', core+'/Src/tmc2240_port.c']),
        ('sequence', ['-I'+core+'/Inc'], ['tests/test_sequence.c', core+'/Src/scara_fsm.c']),
        ('scara', ['-Itests/runtime_stubs', '-I'+core+'/Inc', '-I'+drivers+'/moteus_stm32', '-I'+drivers+'/tmc2240_stm32/Inc'], ['tests/test_scara.c', core+'/Src/scara_fsm.c', core+'/Src/z_motion_plan.c', core+'/Src/rotation_motion_plan.c']),
        ('rotation', ['-Itests/rotation_stubs', '-I'+core+'/Inc', '-I'+drivers+'/tmc2240_stm32/Inc'],
         ['tests/test_rotation.c', core+'/Src/rotation_axis.c', core+'/Src/rotation_motion_plan.c', core+'/Src/tmc2240_port.c']),
        ('application', ['-I'+core+'/Inc'], ['tests/test_app_game.c', core+'/Src/app_game.c']),
        ('inputs', ['-I'+core+'/Inc'], ['tests/test_ui_inputs.c', core+'/Src/ui_inputs.c']),
        ('led_strip', ['-Itests/led_stubs', '-I'+core+'/Inc'], ['tests/test_led_strip.c', core+'/Src/led_strip.c']),
        *[(name, ['-include', 'tests/runtime_stubs/stm32g4xx_hal.h',
                   '-Itests/board_config_stubs', '-Itests/runtime_stubs', '-I'+core+'/Inc',
                   '-I'+drivers+'/moteus_stm32'] + defines,
           ['tests/test_board_config.c', core+'/Src/board_config.c', core+'/Src/qdd_joint.c',
            core+'/Src/z_motion_plan.c', core+'/Src/rotation_motion_plan.c'])
          for name, defines in [('board_nucleo', []), ('board_pcb', ['-DBOARD_PROFILE_PCB_G474RB=1'])]],
        ('oled', ['-Itests/oled_stubs', '-I'+drivers+'/oled/include', '-I'+drivers+'/oled/u8g2',
                  '-DU8X8_WITH_USER_PTR=', '-DU8G2_16BIT='],
         ['tests/test_oled.c', 'tests/oled_stubs/unused_u8g2_helpers.c', drivers+'/oled/src/oled.c'] +
         [str(p.relative_to(root)) for p in sorted((root/drivers/'oled/u8g2').glob('*.c'))]),
    ]
    log = []
    for name, includes, sources in suites:
        binary = out / (name + ('.exe' if sys.platform == 'win32' else ''))
        cmd = compiler + ['-std=c11', '-Wall', '-Wextra', '-Werror'] + includes + sources + ['-o', str(binary)]
        if sys.platform != 'win32': cmd += ['-lm']
        for action in [cmd, [str(binary)]]:
            r = subprocess.run(action, cwd=root, capture_output=True, text=True)
            log.append({'suite': name, 'command': action, 'returncode': r.returncode, 'output': r.stdout+r.stderr})
            print(r.stdout+r.stderr, end='')
            if r.returncode:
                (out/'results.json').write_text(json.dumps(log, indent=2))
                return r.returncode
        print(name + ': PASS')
    (out/'results.json').write_text(json.dumps(log, indent=2))
    return 0


if __name__ == '__main__':
    sys.exit(main())
