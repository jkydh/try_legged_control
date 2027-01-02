#!/usr/bin/env python3
"""Record a new zero after the operator places every joint at mechanical zero."""
import argparse
import datetime
import json
import os
import pathlib
import shutil
import subprocess
import sys
import tempfile

ROOT = pathlib.Path(__file__).resolve().parent
CALIBRATION = ROOT / 'calibration'
ACTIVE = CALIBRATION / 'zeros.json'


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--confirm-all-at-zero', action='store_true',
                        help='confirm all 12 joints are stationary at their mechanical zero')
    parser.add_argument('--probe', default=str(ROOT / 'build' / 'colt_motor_probe'))
    parser.add_argument('--ports', nargs=4, metavar=('LF', 'LH', 'RF', 'RH'),
                        help='serial ports in LF LH RF RH order')
    args = parser.parse_args()
    if not args.confirm_all_at_zero:
        parser.error('Place all joints at mechanical zero, then provide --confirm-all-at-zero')
    CALIBRATION.mkdir(parents=True, exist_ok=True)
    previous = None
    if ACTIVE.exists():
        with ACTIVE.open() as f:
            previous = json.load(f)
    fd, name = tempfile.mkstemp(prefix='.zero-capture-', suffix='.json', dir=str(CALIBRATION))
    os.close(fd)
    os.unlink(name)  # record_zero only creates a new file
    try:
        command = [sys.executable, '-B', str(ROOT / 'record_zero.py'),
                   '--output', name, '--probe', args.probe]
        if args.ports:
            command += ['--ports'] + args.ports
        result = subprocess.run(command)
        if result.returncode:
            print('Capture failed; active zero was not changed.', file=sys.stderr)
            return 1
        with open(name) as f:
            current = json.load(f)
        if previous:
            signs = {(m['joint'], m['id'], m['channel']): m for m in previous['motors']}
            for motor in current['motors']:
                old = signs.get((motor['joint'], motor['id'], motor['channel']))
                if old and old.get('ccw_rotor_sign') in (-1, 1):
                    motor['ccw_rotor_sign'] = old['ccw_rotor_sign']
                    motor['direction_evidence'] = old.get('direction_evidence', 'Previously recorded direction')
        current['reference'] = 'operator confirmed all 12 joints stationary at mechanical zero before capture'
        current['direction_signs_verified'] = all(m.get('ccw_rotor_sign') in (-1, 1) for m in current['motors'])
        with open(name, 'w') as f:
            json.dump(current, f, indent=2, allow_nan=False)
            f.write('\n')
            f.flush()
            os.fsync(f.fileno())
        if os.geteuid() == 0 and os.environ.get('SUDO_UID') and os.environ.get('SUDO_GID'):
            os.chown(name, int(os.environ['SUDO_UID']), int(os.environ['SUDO_GID']))
        if previous:
            stamp = datetime.datetime.now(datetime.timezone.utc).strftime('%Y%m%dT%H%M%S_%fZ')
            backup = CALIBRATION / ('zeros_previous_' + stamp + '.json')
            with open(ACTIVE, 'rb') as src, open(backup, 'xb') as dst:
                shutil.copyfileobj(src, dst)
            if os.geteuid() == 0 and os.environ.get('SUDO_UID') and os.environ.get('SUDO_GID'):
                os.chown(backup, int(os.environ['SUDO_UID']), int(os.environ['SUDO_GID']))
            print('Previous calibration saved:', backup)
        os.replace(name, ACTIVE)
        print('Active calibration updated:', ACTIVE)
        print('Direction signs carried forward by joint, ID and channel; verify again if wiring or installation changes.')
        print('If this capture was taken at the recorded crouch reference pose, bind it before ROS preview:')
        print('python3 -B src/motor_control/bind_crouch_reference.py --confirm-same-reference-pose')
        return 0
    finally:
        if os.path.exists(name):
            os.unlink(name)


if __name__ == '__main__':
    try:
        sys.exit(main())
    except (OSError, ValueError, KeyError) as exc:
        print('Zero update failed: {}'.format(exc), file=sys.stderr)
        sys.exit(1)
