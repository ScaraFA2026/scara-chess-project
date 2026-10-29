"""Failing build requests must not retain a stale success manifest or firmware."""
import json
import importlib.util
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
SCRIPT = ROOT / 'tools/build_firmware.py'
SPEC = importlib.util.spec_from_file_location('scara_build_firmware', SCRIPT)
BUILD = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(BUILD)


class BuildFailureTests(unittest.TestCase):
    def failed_attempt(self, extra):
        with tempfile.TemporaryDirectory(prefix='scara-build-test-') as folder:
            out = Path(folder)
            (out/'build.json').write_text('{"passed": true}')
            for name in ('scara.elf', 'scara.hex', 'scara.bin', 'scara.map'):
                (out/name).write_text('old build')
            done = subprocess.run([sys.executable, str(SCRIPT), '--out', str(out), *extra(out)],
                                  cwd=ROOT, capture_output=True, text=True)
            self.assertEqual(done.returncode, 2, done.stdout+done.stderr)
            manifest = json.loads((out/'build.json').read_text())
            self.assertFalse(manifest['passed'])
            self.assertEqual(manifest['status'], 'failed')
            self.assertTrue(manifest['error'])
            for name in ('scara.elf', 'scara.hex', 'scara.bin', 'scara.map'):
                self.assertFalse((out/name).exists())

    def test_missing_compiler_invalidates_previous_success(self):
        self.failed_attempt(lambda out: ['--toolchain', str(out/'missing-toolchain')])

    def test_missing_hardware_header_invalidates_previous_success(self):
        self.failed_attempt(lambda out: ['--hardware-config', str(out/'missing-header.h')])

    def test_missing_source_invalidates_previous_success(self):
        self.failed_attempt(lambda out: ['--source', str(out/'missing-checkout')])

    def test_unsupported_mask_invalidates_previous_success(self):
        self.failed_attempt(lambda out: ['--diagnostic-mask', '0x200000'])

    def test_unknown_board_invalidates_previous_success(self):
        self.failed_attempt(lambda out: ['--board', 'pcb-g474re'])

    def test_uart_requires_explicit_arm_test_mode(self):
        self.failed_attempt(lambda out: ['--mode', 'production', '--host-transport', 'uart'])

    def test_rb_flash_boundary_is_enforced(self):
        rb = BUILD.BOARD_PROFILES['pcb-g474rb']
        BUILD.check_flash_size(128 * 1024, rb)
        with self.assertRaisesRegex(ValueError, 'STM32G474RB'):
            BUILD.check_flash_size(128 * 1024 + 1, rb)
        with self.assertRaises(ValueError):
            BUILD.check_flash_size(0, rb)
        BUILD.check_flash_size(128 * 1024 + 1, BUILD.BOARD_PROFILES['nucleo-g474re'])

    def test_profile_linkers_declare_the_matching_flash_capacity(self):
        import re
        for profile in BUILD.BOARD_PROFILES.values():
            script = (ROOT/'mcu_src/scara_chess_embedded'/profile['linker']).read_text()
            capacity = re.search(r'FLASH\s+\(rx\).*LENGTH\s*=\s*(\d+)K', script)
            self.assertIsNotNone(capacity)
            self.assertEqual(int(capacity.group(1)) * 1024, profile['flash_bytes'])

    def test_output_inside_checkout_is_rejected_before_touching_files(self):
        done = subprocess.run([sys.executable, str(SCRIPT), '--out', str(ROOT)],
                              cwd=ROOT, capture_output=True, text=True)
        self.assertEqual(done.returncode, 2)
        self.assertIn('outside the checkout', done.stderr)


if __name__ == '__main__':
    unittest.main()
