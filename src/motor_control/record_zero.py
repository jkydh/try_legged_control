#!/usr/bin/env python3
"""Record stationary GO-M8010-6 rotor feedback as provisional zero offsets."""
import argparse
import datetime
import json
import math
import os
import pathlib
import re
import subprocess
import sys
import time

BASE = '/dev/serial/by-id/usb-FTDI_USB__-__Serial_Converter_FTBNSBNW-if{:02d}-port0'
MOTORS = [
    ('LF_HAA', 0, 2), ('LF_HFE', 0, 0), ('LF_KFE', 0, 1),
    ('LH_HAA', 1, 5), ('LH_HFE', 1, 3), ('LH_KFE', 1, 4),
    ('RF_HAA', 2, 8), ('RF_HFE', 2, 6), ('RF_KFE', 2, 7),
    ('RH_HAA', 3, 11), ('RH_HFE', 3, 9), ('RH_KFE', 3, 10),
]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', required=True, help='new JSON file; never overwrites')
    parser.add_argument('--probe', default=str(pathlib.Path(__file__).resolve().parent / 'build' / 'colt_motor_probe'))
    args = parser.parse_args()
    if os.path.exists(args.output):
        parser.error('output already exists')
    entries = []
    for name, channel, motor_id in MOTORS:
        samples = []
        for _ in range(5):
            result = subprocess.run([args.probe, '--send-brake', BASE.format(channel), str(motor_id)],
                                    stdout=subprocess.PIPE, stderr=subprocess.PIPE, universal_newlines=True, timeout=5)
            match = re.search(r'\brotor_q_rad=([-+0-9.eE]+)', result.stdout)
            if result.returncode or not match:
                raise RuntimeError('{}: invalid feedback: {} {}'.format(name, result.stdout.strip(), result.stderr.strip()))
            value = float(match.group(1))
            if not math.isfinite(value):
                raise RuntimeError('{}: nonfinite position'.format(name))
            samples.append(value)
            time.sleep(0.05)
        spread = max(samples) - min(samples)
        if spread > 0.03:
            raise RuntimeError('{}: rotor readings changed by {:.6f} rad; keep the mechanism still'.format(name, spread))
        entry = {'joint': name, 'channel': channel, 'id': motor_id,
                 'rotor_zero_rad': sum(samples) / len(samples), 'rotor_samples_rad': samples,
                 'rotor_spread_rad': spread, 'ccw_rotor_sign': None}
        entries.append(entry)
        print('{} id={} rotor_zero_rad={:.6f} spread={:.6f}'.format(name, motor_id, entry['rotor_zero_rad'], spread), flush=True)
    record = {'timestamp_utc': datetime.datetime.now(datetime.timezone.utc).isoformat(),
              'motor_type': 'GO-M8010-6', 'reference': 'user confirmed all joints at mechanical zero',
              'positive_direction': 'counterclockwise viewed facing the motor from the output shaft',
              'direction_signs_verified': False, 'motors': entries}
    with open(args.output, 'x') as output:
        json.dump(record, output, indent=2, allow_nan=False)
        output.write('\n')
    print('SAVED:', args.output)
    return 0


if __name__ == '__main__':
    try:
        sys.exit(main())
    except (OSError, RuntimeError, subprocess.TimeoutExpired) as exc:
        print('Zero recording failed; no record saved: {}'.format(exc), file=sys.stderr)
        sys.exit(1)
