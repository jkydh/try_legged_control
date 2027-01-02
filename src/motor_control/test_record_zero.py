#!/usr/bin/env python3
"""Exercise complete and failed reference captures without physical motors."""
import json
import os
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest


ROOT = Path(__file__).resolve().parent


class ReferenceCaptureTest(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)
        for name in ('record_zero.py', 'refresh_zero.py'):
            shutil.copy(ROOT / name, self.root / name)
        calibration = self.root / 'calibration'
        calibration.mkdir()
        self.active = calibration / 'zeros.json'
        self.original = (ROOT / 'calibration/zeros.json').read_bytes()
        self.active.write_bytes(self.original)
        self.probe = self.root / 'fake_probe.py'
        self.probe.write_text('''#!/usr/bin/env python3
import os, sys
if os.environ.get('CHECK_PORTS'):
    expected = {'2': '/dev/ttyUSB0', '5': '/dev/ttyUSB1', '8': '/dev/ttyUSB2', '11': '/dev/ttyUSB3'}
    if expected.get(sys.argv[3]) != sys.argv[2]:
        sys.exit(2)
if os.environ.get('FAIL_CHANNEL') and 'if02-port0' in sys.argv[2]:
    print('simulated bus failure', file=sys.stderr)
    sys.exit(1)
for _ in range(5):
    for motor_id in sys.argv[3:]:
        print('sample id={} rotor_q_rad=1.0'.format(motor_id))
''')
        self.probe.chmod(0o755)

    def capture(self, fail=False):
        env = os.environ.copy()
        if fail:
            env['FAIL_CHANNEL'] = '1'
        return subprocess.run(['python3', '-B', str(self.root / 'refresh_zero.py'),
                               '--confirm-all-at-zero', '--probe', str(self.probe)],
                              capture_output=True, text=True, env=env, timeout=15)

    def test_all_four_buses_are_recorded_together(self):
        result = self.capture()
        self.assertEqual(result.returncode, 0, result.stderr)
        record = json.loads(self.active.read_text())
        self.assertEqual(len(record['motors']), 12)
        self.assertTrue(all(m['rotor_samples_rad'] == [1.0] * 5 for m in record['motors']))
        old = json.loads(self.original)
        self.assertEqual([m['ccw_rotor_sign'] for m in record['motors']],
                         [m['ccw_rotor_sign'] for m in old['motors']])
        self.assertEqual(len(list((self.root / 'calibration').glob('zeros_previous_*.json'))), 1)

    def test_bus_failure_leaves_existing_reference_untouched(self):
        result = self.capture(fail=True)
        self.assertNotEqual(result.returncode, 0)
        self.assertIn('simulated bus failure', result.stderr)
        self.assertEqual(self.active.read_bytes(), self.original)
        self.assertFalse(list((self.root / 'calibration').glob('zeros_previous_*.json')))

    def test_explicit_ports_are_assigned_to_correct_legs(self):
        env = os.environ.copy()
        env['CHECK_PORTS'] = '1'
        result = subprocess.run(['python3', '-B', str(self.root / 'refresh_zero.py'),
                                 '--confirm-all-at-zero', '--probe', str(self.probe), '--ports',
                                 '/dev/ttyUSB0', '/dev/ttyUSB1', '/dev/ttyUSB2', '/dev/ttyUSB3'],
                                capture_output=True, text=True, env=env, timeout=15)
        self.assertEqual(result.returncode, 0, result.stderr)


if __name__ == '__main__':
    unittest.main()
