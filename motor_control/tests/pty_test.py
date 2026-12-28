"""Real official SDK + motorctl against 4 independent pseudo-terminal buses."""
import math
import csv
import os
from pathlib import Path
import pty
import select
import signal
import struct
import subprocess
import sys
import tempfile
import termios
import threading
import time
import unittest

EXECUTABLE = str(Path(sys.argv.pop(1)).resolve())


def crc(data):
    value = 0
    for byte in data:
        value ^= byte
        for _ in range(8):
            value = (value >> 1) ^ (0x8408 if value & 1 else 0)
    return value


class Rig:
    def __init__(self, directory, fault=None):
        self.fault = fault
        self.done = threading.Event()
        self.masters, self.slaves, self.saved, self.frames = [], [], [], [[] for _ in range(4)]
        self.errors = []
        self.threads = []
        self.config = Path(directory) / 'motors.csv'
        rows = []
        for bus, leg in enumerate(('LF', 'LH', 'RF', 'RH')):
            master, slave = pty.openpty()
            self.masters.append(master)
            self.slaves.append(slave)
            self.saved.append(termios.tcgetattr(slave))
            for suffix, motor_id in zip(('HAA', 'HFE', 'KFE'), (bus*3+2, bus*3, bus*3+1)):
                rows.append(f'{leg}_{suffix},{os.ttyname(slave)},{motor_id},1')
            thread = threading.Thread(target=self.serve, args=(bus,), daemon=True)
            thread.start()
            self.threads.append(thread)
        self.config.write_text('\n'.join(rows) + '\n')

    def serve(self, bus):
        buffer = b''
        positions = {motor_id: 16384 for motor_id in range(bus*3, bus*3+3)}
        try:
            while not self.done.is_set():
                if not select.select([self.masters[bus]], [], [], 0.02)[0]:
                    continue
                buffer += os.read(self.masters[bus], 4096)
                while len(buffer) >= 17:
                    self.assert_wire(buffer[:17])
                    packet, buffer = buffer[:17], buffer[17:]
                    mode_id = packet[2]
                    motor_id, mode = mode_id & 15, (mode_id >> 4) & 7
                    tau, speed, position, kp, kd = struct.unpack_from('<hhiHH', packet, 3)
                    self.frames[bus].append((motor_id, mode, tau, speed, position, kp, kd))
                    if mode == 1 and kp:
                        positions[motor_id] = position
                    position = positions[motor_id]
                    # Match the SDK's encoder turn scaling, with nonzero initial angle.
                    reply_id = motor_id
                    error = 0
                    temp = 25
                    is_active = mode == 1
                    if is_active and self.fault == 'timeout':
                        continue
                    if is_active and self.fault == 'id':
                        reply_id = (motor_id + 1) % 15
                    if is_active and self.fault == 'error':
                        error = 2
                    if is_active and self.fault == 'temperature':
                        temp = 65
                    if is_active and self.fault == 'travel':
                        position += 100000
                    body = struct.pack('<2sBhhibH', b'\xfd\xee', reply_id | (mode << 4), tau, 0, position, temp, error)
                    checksum = crc(body) ^ int(is_active and self.fault == 'crc')
                    if is_active and self.fault == 'header':
                        body = b'\x00\x00' + body[2:]
                        checksum = crc(body)
                    reply = body + struct.pack('<H', checksum)
                    if self.fault == 'fragmented':
                        os.write(self.masters[bus], b'noise\xfd' + reply[:5])
                        time.sleep(0.001)
                        os.write(self.masters[bus], reply[5:])
                    elif is_active and self.fault == 'partial':
                        os.write(self.masters[bus], reply[:7])
                    else:
                        os.write(self.masters[bus], reply)
        except BaseException as error:
            self.errors.append(error)

    @staticmethod
    def assert_wire(packet):
        if packet[:2] != b'\xfe\xee' or crc(packet[:15]) != struct.unpack_from('<H', packet, 15)[0]:
            raise AssertionError('Bad SDK command header/CRC')

    def close(self):
        self.done.set()
        for thread in self.threads:
            thread.join(timeout=1)
        for master, slave in zip(self.masters, self.slaves):
            os.close(master)
            os.close(slave)


class MotorTest(unittest.TestCase):
    def run_rig(self, action, *args, fault=None, interrupt=False, missing_port=False):
        with tempfile.TemporaryDirectory() as directory:
            rig = Rig(directory, fault)
            try:
                if missing_port:
                    config = rig.config.read_text()
                    rig.config.write_text(config.replace(os.ttyname(rig.slaves[0]), '/dev/colt_nonexistent_motor_test'))
                proc = subprocess.Popen([EXECUTABLE, action, '--config', str(rig.config), '--execute', *args],
                                        stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
                try:
                    if interrupt:
                        deadline = time.monotonic() + 3
                        while not any(f[1] == 1 for bus in rig.frames for f in bus):
                            self.assertIsNone(proc.poll())
                            self.assertLess(time.monotonic(), deadline)
                            time.sleep(0.01)
                        proc.send_signal(signal.SIGINT)
                    out, err = proc.communicate(timeout=8)
                finally:
                    if proc.poll() is None:
                        proc.kill()
                        proc.communicate()
                self.assertFalse(rig.errors, repr(rig.errors))
                for slave, saved in zip(rig.slaves, rig.saved):
                    self.assertEqual(termios.tcgetattr(slave), saved, 'termios was not restored')
                return proc.returncode, out + err, [list(bus) for bus in rig.frames]
            finally:
                rig.close()

    def test_all_twelve_addresses_and_four_ports(self):
        code, log, buses = self.run_rig('status', '--all', '--duration', '0.1')
        self.assertEqual(code, 0, log)
        bindings = [line for line in log.splitlines() if line.startswith('CPU_BIND ')]
        self.assertEqual(len(bindings), 4, log)
        cpus = [int(line.rsplit('cpu=', 1)[1]) for line in bindings]
        self.assertEqual(len(set(cpus)), 4, log)
        self.assertTrue(set(cpus).issubset(os.sched_getaffinity(0)))
        for index, frames in enumerate(buses):
            self.assertEqual({f[0] for f in frames}, set(range(index*3, index*3+3)))
            self.assertTrue(all(f[1] == 0 and not any(f[2:]) for f in frames))

    def test_explicit_cpu_and_invalid_cpu(self):
        cpu = min(os.sched_getaffinity(0))
        code, log, buses = self.run_rig('status', '--leg', 'RF', '--cpus', str(cpu), '--duration', '0.1')
        self.assertEqual(code, 0, log)
        self.assertIn('cpu=' + str(cpu), log)
        self.assertTrue(buses[2])
        code, log, buses = self.run_rig('status', '--all', '--cpus', str(cpu), '--duration', '0.1')
        self.assertEqual(code, 1, log)
        self.assertTrue(all(not bus for bus in buses), log)

    def test_unpinned_zero_torque_benchmark(self):
        code, log, buses = self.run_rig('bench', '--leg', 'RF', '--no-affinity', '--hz', '100', '--duration', '0.15')
        self.assertEqual(code, 0, log)
        self.assertNotIn('CPU_BIND ', log)
        self.assertTrue(any(frame[1] == 1 for frame in buses[2]))
        self.assertTrue(all(not any(frame[2:]) for frame in buses[2]))
        self.assertTrue(all(not buses[i] for i in (0, 1, 3)))

    def test_relative_move_and_final_stop(self):
        code, log, buses = self.run_rig('move', '--joint', 'LF_HAA', '--delta', '0.1', '--duration', '0.4', '--hold', '0.1')
        self.assertEqual(code, 0, log)
        active = [f for f in buses[0] if f[1] == 1]
        self.assertGreater(len(active), 5)
        self.assertTrue(all(f[0] == 2 for f in buses[0]))
        self.assertAlmostEqual(active[-1][4], 16384 + 0.1*6.33*32768/(2*math.pi), delta=3)
        self.assertEqual(buses[0][-1][1], 0)
        self.assertTrue(all(not bus for bus in buses[1:]))

    def test_fragmented_feedback_and_noise(self):
        code, log, buses = self.run_rig('status', '--all', '--duration', '0.1', fault='fragmented')
        self.assertEqual(code, 0, log)
        self.assertTrue(all(bus for bus in buses))

    def test_zero_torque_benchmark_fields_rates_and_selection(self):
        for rate in ('100', '0'):
            with self.subTest(rate=rate):
                code, log, buses = self.run_rig('bench', '--leg', 'RF', '--hz', rate, '--duration', '0.15')
                self.assertEqual(code, 0, log)
                self.assertFalse(buses[0] or buses[1] or buses[3])
                self.assertEqual({f[0] for f in buses[2]}, {8, 6, 7})
                self.assertTrue(all(not any(f[2:]) for f in buses[2]), 'benchmark sent nonzero command/gains')
                self.assertTrue(any(f[1] == 1 for f in buses[2]))
                self.assertEqual(buses[2][-1][1], 0)
                text = log.split('BENCHMARK RESULTS (FOC, q=dq=tau=kp=kd=0):\n')[1]
                rows = list(csv.DictReader(text.splitlines()))
                self.assertEqual(len(rows), 3)
                for row in rows:
                    self.assertEqual(row['errors'], '0')
                    self.assertEqual(row['complete'], '1')
                    self.assertEqual(row['stop_acknowledged'], '1')
                    self.assertGreater(float(row['actual_hz']), 0)
                    self.assertGreater(float(row['rtt_mean_ms']), 0)
                    self.assertEqual(row['attempted'], row['success'])

    def test_velocity_and_torque_output_units(self):
        for action, option, value in [('velocity', '--speed', '0.1'), ('torque', '--torque', '0.5')]:
            with self.subTest(action=action):
                code, log, buses = self.run_rig(action, '--joint', 'RH_KFE', option, value,
                                               '--duration', '0.3', '--ramp', '0.1')
                self.assertEqual(code, 0, log)
                active = [f for f in buses[3] if f[1] == 1]
                self.assertTrue(all(f[0] == 10 for f in active))
                if action == 'velocity':
                    self.assertAlmostEqual(max(f[3] for f in active), 0.1*6.33*256/(2*math.pi), delta=1)
                else:
                    self.assertAlmostEqual(max(f[2] for f in active), 0.5/6.33*256, delta=1)
                    self.assertTrue(all(f[5] == 0 and f[6] == 0 for f in active))
                self.assertEqual(buses[3][-1][1], 0)

    def test_faults_send_stop_and_fail(self):
        for fault in ('timeout', 'partial', 'crc', 'header', 'id', 'error', 'temperature', 'travel'):
            with self.subTest(fault=fault):
                code, log, buses = self.run_rig('damping', '--all', '--duration', '0.2', fault=fault)
                self.assertEqual(code, 1, log)
                for bus in buses:
                    self.assertTrue(bus)
                    self.assertEqual(bus[-1][1], 0, (fault, bus))
                    self.assertEqual({f[0] for f in bus if f[1] == 0}, {f[0] for f in bus})

    def test_sigint_stops(self):
        code, log, buses = self.run_rig('damping', '--all', '--duration', '5', interrupt=True)
        self.assertEqual(code, 130, log)
        for bus in buses:
            self.assertEqual(bus[-1][1], 0)

    def test_unavailable_port_prevents_motion_but_not_other_stop_attempts(self):
        code, log, buses = self.run_rig('damping', '--all', '--duration', '0.2', missing_port=True)
        self.assertEqual(code, 1, log)
        self.assertTrue(all(not bus for bus in buses))
        code, log, buses = self.run_rig('stop', '--all', missing_port=True)
        self.assertEqual(code, 1, log)
        self.assertFalse(buses[0])
        for bus in buses[1:]:
            self.assertEqual(len(bus), 3)
            self.assertTrue(all(f[1] == 0 for f in bus))

    def test_offline_and_invalid_arguments_do_not_open_devices(self):
        result = subprocess.run([EXECUTABLE, 'move', '--joint', 'LF_HAA', '--delta', '0.1'], capture_output=True, text=True)
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn('OFFLINE PREVIEW', result.stdout)
        for args in (['move', '--joint', 'LF_HAA', '--delta', 'nan'], ['move', '--all', '--delta', '0.1'],
                     ['torque', '--joint', 'LF_HAA', '--torque', '21'], ['status', '--joint', 'missing']):
            result = subprocess.run([EXECUTABLE, *args], capture_output=True, text=True)
            self.assertEqual(result.returncode, 1, result.stdout + result.stderr)


if __name__ == '__main__':
    unittest.main()
