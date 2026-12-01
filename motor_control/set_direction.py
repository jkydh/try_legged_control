#!/usr/bin/env python3
"""Set a manually verified CCW rotor sign for a joint; never moves motors."""
import argparse
import json
import os
import pathlib
import tempfile

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('joint', help='joint name, e.g. LF_HFE')
parser.add_argument('sign', type=int, choices=(-1, 1), help='rotor reading change for counterclockwise output motion')
parser.add_argument('--file', default=str(pathlib.Path(__file__).resolve().parent / 'calibration' / 'zeros.json'))
args = parser.parse_args()
path = pathlib.Path(args.file)
with path.open() as stream:
    calibration = json.load(stream)
matches = [motor for motor in calibration['motors'] if motor['joint'] == args.joint]
if len(matches) != 1:
    parser.error('joint missing or duplicated in calibration')
motor = matches[0]
motor['ccw_rotor_sign'] = args.sign
motor['direction_evidence'] = 'Operator manually verified CCW rotor sign.'
calibration['direction_signs_verified'] = all(m.get('ccw_rotor_sign') in (-1, 1) for m in calibration['motors'])
fd, temporary = tempfile.mkstemp(prefix='.direction-', suffix='.json', dir=str(path.parent))
try:
    with os.fdopen(fd, 'w') as stream:
        json.dump(calibration, stream, indent=2, allow_nan=False)
        stream.write('\n')
        stream.flush()
        os.fsync(stream.fileno())
    os.replace(temporary, path)
finally:
    if os.path.exists(temporary):
        os.unlink(temporary)
print('{} id={} ccw_rotor_sign={:+d}'.format(args.joint, motor['id'], args.sign))
print('Unverified:', ', '.join(m['joint'] for m in calibration['motors'] if m.get('ccw_rotor_sign') not in (-1, 1)) or 'none')
