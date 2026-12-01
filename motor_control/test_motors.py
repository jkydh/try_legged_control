#!/usr/bin/env python3
"""Four-bus GO-M8010-6 BRAKE-mode feedback checks, without ROS."""
import argparse
import pathlib
import subprocess
import sys
import threading

BASE = '/dev/serial/by-id/usb-FTDI_USB__-__Serial_Converter_FTBNSBNW-if{:02d}-port0'
MOTORS = [
    ('LF_HAA', 0, 2), ('LF_HFE', 0, 0), ('LF_KFE', 0, 1),
    ('LH_HAA', 1, 5), ('LH_HFE', 1, 3), ('LH_KFE', 1, 4),
    ('RF_HAA', 2, 8), ('RF_HFE', 2, 6), ('RF_KFE', 2, 7),
    ('RH_HAA', 3, 11), ('RH_HFE', 3, 9), ('RH_KFE', 3, 10),
]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--probe', default=str(pathlib.Path(__file__).resolve().parent / 'build' / 'colt_motor_probe'))
    parser.add_argument('--list', action='store_true', help='show mapping without opening ports')
    parser.add_argument('--send-brake', action='store_true', help='send one BRAKE command to each motor')
    args = parser.parse_args()
    if args.list:
        for name, channel, motor_id in MOTORS:
            print('{} id={} {}'.format(name, motor_id, BASE.format(channel)))
        return 0
    if not args.send_brake:
        parser.error('choose --list or --send-brake')
    if not pathlib.Path(args.probe).is_file():
        print('Probe executable missing: {}'.format(args.probe), file=sys.stderr)
        return 2
    stop = threading.Event()
    lock = threading.Lock()
    failures = []

    def leg_worker(channel):
        for name, motor_channel, motor_id in MOTORS:
            if motor_channel != channel:
                continue
            if stop.is_set():
                return
            port = BASE.format(channel)
            try:
                result = subprocess.run([args.probe, '--send-brake', port, str(motor_id)],
                                        timeout=5, stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                                        universal_newlines=True)
                detail = (result.stdout + result.stderr).strip()
                error = None if result.returncode == 0 else 'exit {}'.format(result.returncode)
            except (OSError, subprocess.TimeoutExpired) as exc:
                detail = ''
                error = str(exc)
            if error is not None:
                stop.set()
            with lock:
                print('{}: {}{}'.format(name, detail, ' FAILED: ' + error if error else ''), flush=True)
                if error:
                    failures.append(name)

    threads = [threading.Thread(target=leg_worker, args=(channel,)) for channel in range(4)]
    for thread in threads:
        thread.start()
    for thread in threads:
        thread.join()
    if failures:
        print('Failed: {}; stopped scheduling further tests.'.format(', '.join(failures)), file=sys.stderr)
        return 1
    print('All 12 motors returned valid, error-free feedback.')
    return 0


if __name__ == '__main__':
    sys.exit(main())
