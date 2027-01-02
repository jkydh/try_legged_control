#!/usr/bin/env python3
"""Optionally preload final_rc knees before a separately confirmed zero capture."""
import argparse
import os
from pathlib import Path
import subprocess
import sys

import yaml

ROOT = Path(__file__).resolve().parent
REFERENCE = ROOT.parent / 'colt_motor_hw/config/final_rc_reference.preview.yaml'
BASE = '/dev/serial/by-id/usb-FTDI_USB__-__Serial_Converter_FTBNSBNW-if{:02d}-port0'


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--confirm-preload', action='store_true',
                        help='confirm supported robot, clear area and independent power cutoff')
    parser.add_argument('--ports', nargs=4, metavar=('LF', 'LH', 'RF', 'RH'),
                        default=[BASE.format(i) for i in range(4)])
    args = parser.parse_args()
    if not args.confirm_preload:
        parser.error('preload sends FOC torque; provide --confirm-preload after checking the robot')
    with REFERENCE.open() as source:
        joints = yaml.safe_load(source)['joints']
    for leg, sign in zip(('LF', 'LH', 'RF', 'RH'), (-1, -1, 1, 1)):
        joint = joints[leg + '_KFE']
        if joint['rotor_to_urdf_sign'] != sign or joint['external_reduction'] != 2.0:
            raise ValueError('KFE mapping changed; recheck preload direction and ratio')
    if len(set(os.path.realpath(port) for port in args.ports)) != 4:
        raise ValueError('four distinct serial devices are required')
    print('Preloading KFE toward increasing URDF angle: joint torque +1 N m, 0.3 s.', flush=True)
    return subprocess.call([str(ROOT / 'build/colt_kfe_preload')] + args.ports)


if __name__ == '__main__':
    try:
        sys.exit(main())
    except (OSError, ValueError, KeyError, yaml.YAMLError) as exc:
        print('Preload not completed: {}'.format(exc), file=sys.stderr)
        sys.exit(1)
