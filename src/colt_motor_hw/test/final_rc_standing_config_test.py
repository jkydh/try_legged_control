#!/usr/bin/env python3
"""Offline consistency checks; these do not validate a physical robot."""
import json
import math
import re
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path

import yaml


ROOT = Path(__file__).resolve().parents[3]
CONFIG = ROOT / 'src/colt_motor_hw/config'
NAMES = [leg + '_' + joint for leg in ('LF', 'LH', 'RF', 'RH') for joint in ('HAA', 'HFE', 'KFE')]
IDS = [2, 0, 1, 5, 3, 4, 8, 6, 7, 11, 9, 10]


def section(text, name):
    match = re.search(r'^' + re.escape(name) + r'\s*\{([^}]*)\}', text, re.MULTILINE)
    if not match:
        raise ValueError('Missing section: ' + name)
    return match.group(1)


def vector(text):
    values = {}
    for i, value in re.findall(r'\((\d+),\s*0\)\s+([-+0-9.eE]+)', text):
        index = int(i)
        if index in values:
            raise ValueError('Duplicate vector index')
        values[index] = float(value)
    return values


class FinalRcStandingConfigTest(unittest.TestCase):
    def test_mpc_and_standup_gains_are_independent(self):
        task = (CONFIG / 'final_rc_sim_aligned_task.info').read_text()
        wbc = section(task, 'wbc')
        standup = section(task, 'standup')
        def value(block, key):
            return float(re.search(r'^\s*' + re.escape(key) + r'\s+(\S+)', block, re.MULTILINE).group(1))
        self.assertEqual(value(wbc, 'jointPositionGain'), 200.0)
        self.assertEqual(value(wbc, 'jointVelocityGain'), 9.0)
        self.assertEqual(value(wbc, 'trotJointPositionGain'), 200.0)
        self.assertEqual(value(wbc, 'trotJointVelocityGain'), 6.0)
        self.assertEqual(value(standup, 'kp'), 600.0)
        self.assertEqual(value(standup, 'kd'), 6.0)

    def test_reference_matches_initial_state_and_urdf_limits(self):
        task = (CONFIG / 'final_rc_sim_aligned_task.info').read_text()
        reference = (CONFIG / 'final_rc_sim_aligned_reference.info').read_text()
        target = vector(section(reference, 'defaultJointState'))
        initial = vector(section(task, 'initialState'))
        self.assertEqual(set(target), set(range(12)))
        urdf = ET.parse(ROOT / 'src/final_rc/urdf/final_rc.urdf').getroot()
        joints = {j.attrib['name']: j for j in urdf.findall('joint')}
        for index, name in enumerate(NAMES):
            self.assertAlmostEqual(target[index], initial[index + 12], places=12, msg=name)
            bounds = joints[name].find('limit').attrib
            self.assertLess(float(bounds['lower']), target[index], name)
            self.assertLess(target[index], float(bounds['upper']), name)
        height = float(re.search(r'^comHeight\s+(\S+)', reference, re.MULTILINE).group(1))
        self.assertAlmostEqual(height, initial[8], places=12)
        self.assertAlmostEqual(target[1], math.pi / 4, places=12)
        self.assertAlmostEqual(target[2], -math.pi / 2, places=12)

    def test_rotor_capture_matches_reference_and_transmission(self):
        capture = json.loads((ROOT / 'src/motor_control/calibration/zeros.json').read_text())
        calibration = yaml.safe_load((CONFIG / 'final_rc_reference.preview.yaml').read_text())
        self.assertEqual(calibration['rotor_capture_timestamp_utc'], capture['timestamp_utc'])
        self.assertEqual(calibration['status'], 'verified')
        motors = {m['joint']: m for m in capture['motors']}
        self.assertEqual(set(motors), set(NAMES))
        signs = [1, 1, -1, -1, 1, -1, 1, -1, 1, -1, -1, 1]
        for index, name in enumerate(NAMES):
            motor, joint = motors[name], calibration['joints'][name]
            self.assertEqual(motor['id'], IDS[index], name)
            self.assertEqual(motor['channel'], index // 3, name)
            self.assertEqual(joint['rotor_to_urdf_sign'], signs[index], name)
            self.assertEqual(joint['external_reduction'], 2.0 if index % 3 == 2 else 1.0, name)
            self.assertTrue(math.isfinite(motor['rotor_zero_rad']), name)
            self.assertTrue(math.isfinite(joint['joint_angle_at_capture_rad']), name)


if __name__ == '__main__':
    unittest.main()
