#!/usr/bin/env python3
"""Print an LF_HAA step plan; does not open a port or command a motor."""
import argparse
import json
import math

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('--calibration', default='motor_control/calibration/zeros.json')
parser.add_argument('--start-ccw-deg', type=float, required=True,
                    help='starting angle in degrees relative to recorded zero')
args = parser.parse_args()
if not math.isfinite(args.start_ccw_deg):
    parser.error('start angle must be finite')
with open(args.calibration) as f:
    calibration = json.load(f)
entries = [m for m in calibration['motors'] if m['joint'] == 'LF_HAA' and m['id'] == 2]
if len(entries) != 1 or entries[0]['ccw_rotor_sign'] not in (-1, 1):
    parser.error('LF_HAA direction calibration missing or ambiguous')
zero = entries[0]['rotor_zero_rad']
ratio = 6.33
print('Preview only: no commands are sent. Kp=0.4 Kd=0.02 (SDK rotor-side values).')
for step in range(1, 11):
    angle = args.start_ccw_deg + step
    print('step={:2d} ccw_from_zero_deg={:8.3f} rotor_target_rad={:9.6f}'.format(
        step, angle, zero + entries[0]['ccw_rotor_sign'] * math.radians(angle) * ratio))
