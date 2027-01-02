#!/usr/bin/env python3
"""Check preload authorization and configuration without accessing hardware."""
import contextlib
import importlib.util
import io
from pathlib import Path
import sys
import tempfile
import unittest
from unittest import mock

import yaml

ROOT = Path(__file__).resolve().parent
spec = importlib.util.spec_from_file_location('preload_kfe', ROOT / 'preload_kfe.py')
preload = importlib.util.module_from_spec(spec)
spec.loader.exec_module(preload)


class PreloadTest(unittest.TestCase):
    def test_requires_explicit_confirmation(self):
        with mock.patch.object(sys, 'argv', ['preload_kfe.py']), \
             mock.patch.object(preload.subprocess, 'call') as run, \
             contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
            preload.main()
        run.assert_not_called()

    def test_changed_direction_rejected_before_execution(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'reference.yaml'
            reference = yaml.safe_load(preload.REFERENCE.read_text())
            reference['joints']['LF_KFE']['rotor_to_urdf_sign'] = 1
            path.write_text(yaml.safe_dump(reference))
            with mock.patch.object(preload, 'REFERENCE', path), \
                 mock.patch.object(sys, 'argv', ['preload_kfe.py', '--confirm-preload']), \
                 mock.patch.object(preload.subprocess, 'call') as run, \
                 self.assertRaises(ValueError):
                preload.main()
            run.assert_not_called()

    def test_valid_mapping_passes_ports_to_program(self):
        ports = ['/dev/ttyUSB0', '/dev/ttyUSB1', '/dev/ttyUSB2', '/dev/ttyUSB3']
        with mock.patch.object(sys, 'argv', ['preload_kfe.py', '--confirm-preload', '--ports'] + ports), \
             mock.patch.object(preload.subprocess, 'call', return_value=0) as run:
            self.assertEqual(preload.main(), 0)
        self.assertEqual(run.call_args.args[0][1:], ports)


if __name__ == '__main__':
    unittest.main()
