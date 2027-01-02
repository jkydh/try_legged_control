#!/usr/bin/env python3
"""Record stationary GO-M8010-6 rotor feedback as provisional zero offsets."""
import argparse
import concurrent.futures
import datetime
import json
import math
import os
import pathlib
import re
import subprocess
import sys

BASE = '/dev/serial/by-id/usb-FTDI_USB__-__Serial_Converter_FTBNSBNW-if{:02d}-port0'
MOTORS = [
    ('LF_HAA', 0, 2), ('LF_HFE', 0, 0), ('LF_KFE', 0, 1),
    ('LH_HAA', 1, 5), ('LH_HFE', 1, 3), ('LH_KFE', 1, 4),
    ('RF_HAA', 2, 8), ('RF_HFE', 2, 6), ('RF_KFE', 2, 7),
    ('RH_HAA', 3, 11), ('RH_HFE', 3, 9), ('RH_KFE', 3, 10),
]


def capture_leg(probe, channel, motors, port):
    command = [probe, '--capture-brake', port] + [str(motor_id) for _, _, motor_id in motors]
    result = subprocess.run(command, stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                            universal_newlines=True, timeout=10)
    if result.returncode:
        raise RuntimeError('bus {} capture failed: {} {}'.format(channel, result.stdout.strip(), result.stderr.strip()))
    if result.stderr.strip():
        print('bus {} retry details: {}'.format(channel, result.stderr.strip()), file=sys.stderr, flush=True)
    samples = {motor_id: [] for _, _, motor_id in motors}
    for line in result.stdout.splitlines():
        match = re.fullmatch(r'sample id=(\d+) rotor_q_rad=([-+0-9.eE]+)', line.strip())
        if not match:
            continue
        motor_id = int(match.group(1))
        value = float(match.group(2))
        if motor_id not in samples or not math.isfinite(value):
            raise RuntimeError('bus {} returned invalid motor feedback'.format(channel))
        samples[motor_id].append(value)
    if any(len(values) != 5 for values in samples.values()):
        raise RuntimeError('bus {} did not return five valid samples for each motor'.format(channel))
    return samples


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', required=True, help='new JSON file; never overwrites')
    parser.add_argument('--probe', default=str(pathlib.Path(__file__).resolve().parent / 'build' / 'colt_motor_probe'))
    parser.add_argument('--ports', nargs=4, metavar=('LF', 'LH', 'RF', 'RH'),
                        default=[BASE.format(i) for i in range(4)], help='serial ports in LF LH RF RH order')
    args = parser.parse_args()
    if len(set(os.path.realpath(port) for port in args.ports)) != 4:
        parser.error('four distinct serial ports are required')
    if os.path.exists(args.output):
        parser.error('output already exists')
    leg_motors = [[motor for motor in MOTORS if motor[1] == channel] for channel in range(4)]
    with concurrent.futures.ThreadPoolExecutor(max_workers=4) as executor:
        futures = [executor.submit(capture_leg, args.probe, channel, motors, args.ports[channel])
                   for channel, motors in enumerate(leg_motors)]
        leg_samples = [future.result() for future in futures]
    entries = []
    for name, channel, motor_id in MOTORS:
        samples = leg_samples[channel][motor_id]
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
