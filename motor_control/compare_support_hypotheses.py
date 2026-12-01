#!/usr/bin/env python3
"""Compare geometric ground assumptions using an offline pose; never contacts hardware."""
import argparse
import math
import xml.etree.ElementTree as ET

import numpy as np
import yaml
from analyze_standup_geometry import ROOT, LEGS, NAMES, forward_kinematics, lowest_collision


def quaternion_matrix(q):
    q = np.asarray(q, dtype=float)
    if not np.all(np.isfinite(q)) or not 0.9 <= np.linalg.norm(q) <= 1.1:
        raise ValueError('Quaternion must be finite and approximately unit length')
    x, y, z, w = q / np.linalg.norm(q)
    return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                     [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                     [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--quaternion', nargs=4, required=True, type=float, metavar=('X','Y','Z','W'),
                        help='Recorded IMU quaternion, base-to-world, x y z w')
    parser.add_argument('--positions', nargs=12, type=float, metavar='RAD',
                        help='12 joint angles LF,LH,RF,RH in HAA,HFE,KFE order; default is approximate candidate')
    args = parser.parse_args()
    with (ROOT/'src/colt_motor_hw/config/crouch_reference.candidate.yaml').open() as stream:
        candidate = yaml.safe_load(stream)
    positions = args.positions if args.positions is not None else [candidate['joints'][n]['joint_angle_at_capture_rad'] for n in NAMES]
    if not all(math.isfinite(v) for v in positions):
        raise ValueError('Joint positions must be finite')
    robot = ET.parse(ROOT/'src/colt/urdf/colt.urdf').getroot()
    links = {link.get('name'): link for link in robot.findall('link')}
    base = np.eye(4)
    base[:3,:3] = quaternion_matrix(args.quaternion)
    transforms = forward_kinematics(robot.findall('joint'), dict(zip(NAMES, positions)), base)
    selected = ['base'] + ['C_'+leg+'_KFE' for leg in LEGS] + [leg+'_FOOT' for leg in LEGS]
    lows = {name: lowest_collision(links[name], transforms[name]) for name in selected}
    print('OFFLINE GEOMETRIC HYPOTHESES ONLY: no load, support or physical contact detected.')
    print('Joint angles: ' + ('approximate candidate, unverified' if args.positions is None else 'supplied offline sample; calibration still requires verification'))
    print('Assumes IMU orientation matches robot base, level flat ground and URDF collision primitives.')
    print('Candidate base height = -lowest point under each individual ground-contact assumption:')
    for name in selected:
        print(f'  {name:12s} {-lows[name]: .5f} m')
    for label, height in [('base grounded', -lows['base']), ('lowest foot grounded', -min(lows[leg+'_FOOT'] for leg in LEGS))]:
        clearances = {name: height+z for name, z in lows.items()}
        print(f'{label}: min foot clearance={min(clearances[leg+"_FOOT"] for leg in LEGS): .5f} m; '
              f'min shank clearance={min(clearances["C_"+leg+"_KFE"] for leg in LEGS): .5f} m; '
              f'base clearance={clearances["base"]: .5f} m')
    print('Negative clearance = model/assumption inconsistency or penetration, not a measured physical value.')
    print('One snapshot cannot establish load distribution, contact forces, slip, stability or actual base height.')


if __name__ == '__main__':
    main()
