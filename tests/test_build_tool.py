"""Failing build requests must not retain a stale success manifest or firmware."""
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
SCRIPT = ROOT / 'tools/build_firmware.py'


class BuildFailureTests(unittest.TestCase):
    def failed_attempt(self, extra):
        with tempfile.TemporaryDirectory(prefix='scara-build-test-') as folder:
            out = Path(folder)
            (out/'build.json').write_text('{"passed": true}')
            for name in ('scara.elf', 'scara.hex', 'scara.map'):
                (out/name).write_text('old build')
            done = subprocess.run([sys.executable, str(SCRIPT), '--out', str(out), *extra(out)],
                                  cwd=ROOT, capture_output=True, text=True)
            self.assertEqual(done.returncode, 2, done.stdout+done.stderr)
            manifest = json.loads((out/'build.json').read_text())
            self.assertFalse(manifest['passed'])
            self.assertEqual(manifest['status'], 'failed')
            self.assertTrue(manifest['error'])
            for name in ('scara.elf', 'scara.hex', 'scara.map'):
                self.assertFalse((out/name).exists())

    def test_missing_compiler_invalidates_previous_success(self):
        self.failed_attempt(lambda out: ['--toolchain', str(out/'missing-toolchain')])

    def test_missing_hardware_header_invalidates_previous_success(self):
        self.failed_attempt(lambda out: ['--hardware-config', str(out/'missing-header.h')])

    def test_missing_source_invalidates_previous_success(self):
        self.failed_attempt(lambda out: ['--source', str(out/'missing-checkout')])

    def test_unsupported_mask_invalidates_previous_success(self):
        self.failed_attempt(lambda out: ['--diagnostic-mask', '0x40000'])

    def test_output_inside_checkout_is_rejected_before_touching_files(self):
        done = subprocess.run([sys.executable, str(SCRIPT), '--out', str(ROOT)],
                              cwd=ROOT, capture_output=True, text=True)
        self.assertEqual(done.returncode, 2)
        self.assertIn('outside the checkout', done.stderr)


if __name__ == '__main__':
    unittest.main()
