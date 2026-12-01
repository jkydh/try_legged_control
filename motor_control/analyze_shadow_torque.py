#!/usr/bin/env python3
"""Offline saturation analysis for captured /colt/shadow_command YAML messages."""
import argparse
import math
from pathlib import Path
import yaml

ROOT = Path(__file__).resolve().parent.parent
NAMES = [leg+'_'+joint for leg in ('LF','LH','RF','RH') for joint in ('HAA','HFE','KFE')]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('recording', help='File created by rostopic echo /colt/shadow_command')
    parser.add_argument('--limits', default=str(ROOT/'src/colt_motor_hw/config/shadow_torque_limits.yaml'))
    args = parser.parse_args()
    with open(args.limits) as f:
        limits = yaml.safe_load(f)['output_torque_limit_nm']
    if set(limits) != set(NAMES) or any(not isinstance(limits[n], (int, float)) or isinstance(limits[n], bool) or
                                         not math.isfinite(limits[n]) or limits[n] <= 0 for n in NAMES):
        raise ValueError('Expected 12 finite positive output-side limits')
    maximum = {n: 0.0 for n in NAMES}
    clipped = {n: 0 for n in NAMES}
    count = 0
    with open(args.recording) as f:
        for msg in yaml.safe_load_all(f):
            if msg is None:
                continue
            if not isinstance(msg, dict):
                raise ValueError('Invalid recording message')
            names, efforts = msg.get('name', []), msg.get('effort', [])
            if len(names) != 12 or len(efforts) != 12 or len(set(names)) != 12 or set(names) != set(NAMES):
                raise ValueError('Invalid or incomplete shadow message')
            for n, value in zip(names, efforts):
                if not isinstance(value, (float, int)) or isinstance(value, bool) or not math.isfinite(value):
                    raise ValueError('Non-finite or invalid effort for '+n)
                maximum[n] = max(maximum[n], abs(value))
                clipped[n] += abs(value) > limits[n]
            count += 1
    if not count:
        raise ValueError('No complete shadow messages in recording')
    print(f'OFFLINE ONLY: {count} samples; clipping has not been applied to any controller or motor.')
    print('joint     limit_Nm  max_request_Nm  above_limit_samples  clipped_peak_Nm')
    for n in NAMES:
        print(f'{n:9s} {limits[n]:8.2f} {maximum[n]:15.2f} {clipped[n]:20d} {min(maximum[n], limits[n]):16.2f}')
    print('Effort is hypothetical PD + feedforward, not measured torque. A clipped replay cannot predict motion.')


if __name__ == '__main__':
    main()
