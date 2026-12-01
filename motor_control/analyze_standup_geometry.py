#!/usr/bin/env python3
"""Offline URDF geometry along the simulated stand-up path; never opens hardware."""
import math
import re
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
LEGS = ('LF', 'LH', 'RF', 'RH')
NAMES = [leg + '_' + joint for leg in LEGS for joint in ('HAA', 'HFE', 'KFE')]


def vector(s, default):
    return np.array([float(v) for v in (s or default).split()])


def rpy_matrix(rpy):
    roll, pitch, yaw = rpy
    cr, sr, cp, sp, cy, sy = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch), math.cos(yaw), math.sin(yaw)
    return np.array([[cy*cp, cy*sp*sr-sy*cr, cy*sp*cr+sy*sr],
                     [sy*cp, sy*sp*sr+cy*cr, sy*sp*cr-cy*sr], [-sp, cp*sr, cp*cr]])


def origin(node):
    t = np.eye(4)
    if node is not None:
        t[:3, :3] = rpy_matrix(vector(node.get('rpy'), '0 0 0'))
        t[:3, 3] = vector(node.get('xyz'), '0 0 0')
    return t


def rotation(axis, angle):
    axis = axis / np.linalg.norm(axis)
    x, y, z = axis
    k = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    t = np.eye(4)
    t[:3, :3] = np.eye(3) + math.sin(angle)*k + (1-math.cos(angle))*(k @ k)
    return t


def lowest_collision(link, transform):
    values = []
    for collision in link.findall('collision'):
        t = transform @ origin(collision.find('origin'))
        geom = collision.find('geometry')
        if geom is None:
            continue
        sphere, box, cylinder = geom.find('sphere'), geom.find('box'), geom.find('cylinder')
        if sphere is not None:
            extent = float(sphere.get('radius'))
        elif box is not None:
            extent = np.abs(t[2, :3]) @ (vector(box.get('size'), '') / 2)
        elif cylinder is not None:
            z_axis = t[2, 2]
            extent = abs(z_axis)*float(cylinder.get('length'))/2 + float(cylinder.get('radius'))*math.sqrt(max(0., 1-z_axis*z_axis))
        else:
            raise ValueError('Unsupported collision geometry in ' + link.get('name'))
        values.append(t[2, 3] - extent)
    return min(values) if values else float('inf')


def forward_kinematics(joints, q, base_transform=None):
    transforms = {'base': np.eye(4) if base_transform is None else base_transform}
    pending = list(joints)
    while pending:
        remaining = []
        for j in pending:
            parent, child = j.find('parent').get('link'), j.find('child').get('link')
            if parent not in transforms:
                remaining.append(j)
                continue
            t = transforms[parent] @ origin(j.find('origin'))
            if j.get('type') in ('revolute', 'continuous'):
                if j.get('name') not in q:
                    raise ValueError('No angle for ' + j.get('name'))
                t = t @ rotation(vector(j.find('axis').get('xyz'), '1 0 0'), q[j.get('name')])
            elif j.get('type') != 'fixed':
                raise ValueError('Unsupported joint ' + j.get('name'))
            transforms[child] = t
        if len(remaining) == len(pending):
            raise ValueError('Disconnected URDF joint graph')
        pending = remaining
    return transforms


def main():
    robot = ET.parse(ROOT / 'src/colt/urdf/colt.urdf').getroot()
    links = {link.get('name'): link for link in robot.findall('link')}
    joints = robot.findall('joint')
    with (ROOT / 'src/colt_motor_hw/config/crouch_reference.candidate.yaml').open() as f:
        candidate = yaml.safe_load(f)
    start = np.array([candidate['joints'][name]['joint_angle_at_capture_rad'] for name in NAMES])
    ref = (ROOT / 'src/legged_control/legged_controllers/config/colt/reference.info').read_text()
    block = ref.split('defaultJointState', 1)[1].split('}', 1)[0]
    entries = {int(i): float(value) for i, value in re.findall(r'\((\d+),0\)\s+([-+\d.eE]+)', block)}
    if set(entries) != set(range(12)):
        raise ValueError('Expected 12 explicit stand-up target joint values')
    target = np.array([entries[i] for i in range(12)])
    task = (ROOT / 'src/legged_control/legged_controllers/config/colt/task.info').read_text()
    standup = task.split('standup', 1)[1].split('}', 1)[0]
    def setting(name):
        match = re.search(r'\b' + name + r'\s+([-+\d.eE]+)', standup)
        if not match:
            raise ValueError('Missing standup setting: ' + name)
        return float(match.group(1))
    duration, kp, kd = setting('duration'), setting('kp'), setting('kd')
    if duration <= 0 or kp < 0 or kd < 0:
        raise ValueError('Invalid stand-up duration or gains')
    by_joint = {j.get('name'): j for j in joints}
    print(f'Simulation stand-up: duration={duration:g} s, Kp={kp:g}, Kd={kd:g}.')
    print('Joint         start_rad  target_rad  delta_deg  peak_ref_rad_s  lower_margin_rad  stalled_P_at_end_Nm')
    for i, name in enumerate(NAMES):
        limit = by_joint[name].find('limit')
        low, high = float(limit.get('lower')), float(limit.get('upper'))
        delta = target[i] - start[i]
        if not low <= start[i] <= high or not low <= target[i] <= high:
            raise ValueError(name + ' start or target outside URDF limits')
        print(f'{name:12s} {start[i]:9.4f} {target[i]:11.4f} {math.degrees(delta):10.2f}'
              f' {1.5*abs(delta)/duration:15.4f} {min(start[i], target[i])-low:17.4f} {kp*delta:20.2f}')
    print('Peak reference speed is for the smooth interpolation; it is not measured speed.')
    print('Stalled P is a hypothetical unsaturated joint-side proportional request at the final target,')
    print('assuming no movement and zero speed; it is not measured torque or a hardware limit.')
    print('URDF joint limits and gains are simulation parameters and are not verified real motor limits.')
    print()
    print('Offline URDF geometry only: level base, approximate candidate pose, ideal primitives, flat ground.')
    print('No contact force, friction, slip, body dynamics, collision sweep, or physical calibration is checked.')
    print('fraction  body_low_z  shank_min_z  foot_min_z  foot_max_z  implied_base_height')
    for s in (0., .25, .5, .75, 1.):
        blend = s*s*(3-2*s)
        q = dict(zip(NAMES, start + blend*(target-start)))
        transforms = forward_kinematics(joints, q)
        body = lowest_collision(links['base'], transforms['base'])
        shanks = [lowest_collision(links['C_'+leg+'_KFE'], transforms['C_'+leg+'_KFE']) for leg in LEGS]
        feet = [lowest_collision(links[leg+'_FOOT'], transforms[leg+'_FOOT']) for leg in LEGS]
        all_lows = [lowest_collision(link, transforms[name]) for name, link in links.items() if name in transforms]
        print(f'{s:8.2f}  {body:10.4f}  {min(shanks):11.4f}  {min(feet):10.4f}  {max(feet):10.4f}  {-min(all_lows):19.4f}')
    print('All lengths in metres; low_z is relative to base origin, not a measured ground height.')
    print('implied_base_height places the lowest modeled collision point on z=0; it is not an estimate of real base height.')


if __name__ == '__main__':
    main()
