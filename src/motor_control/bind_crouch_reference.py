#!/usr/bin/env python3
"""Bind the approximate URDF reference to a confirmed rotor capture; no motor I/O."""
import argparse
import json
import os
import pathlib
import re
import tempfile

root = pathlib.Path(__file__).resolve().parents[2]
parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('--confirm-same-reference-pose', action='store_true')
args = parser.parse_args()
if not args.confirm_same_reference_pose:
    parser.error('Confirm the latest rotor capture was taken at the reference pose')
with (root / 'src/motor_control/calibration/zeros.json').open() as f:
    capture = json.load(f)
stamp = capture['timestamp_utc']
if not isinstance(stamp, str) or not stamp or not re.fullmatch(r'[0-9T:+.\-]+', stamp):
    raise ValueError('invalid rotor capture timestamp')
target = root / 'src/colt_motor_hw/config/crouch_reference.candidate.yaml'
text = target.read_text()
text, count = re.subn(r'^rotor_capture_timestamp_utc:.*$',
                      'rotor_capture_timestamp_utc: "{}"  # operator confirmed same reference pose'.format(stamp),
                      text, flags=re.MULTILINE)
if count != 1:
    raise ValueError('candidate must contain exactly one rotor capture timestamp')
fd, temporary = tempfile.mkstemp(prefix='.crouch-reference-', dir=str(target.parent))
try:
    with os.fdopen(fd, 'w') as f:
        f.write(text)
        f.flush()
        os.fsync(f.fileno())
    os.chmod(temporary, target.stat().st_mode & 0o777)
    os.replace(temporary, target)
finally:
    if os.path.exists(temporary):
        os.unlink(temporary)
print('Bound approximate crouch reference to rotor capture:', stamp)
