#!/usr/bin/env python3
"""Run with a sourced workspace; uses synthetic feedback and no serial devices."""
import json
import os
import subprocess
import time
import yaml

os.environ['ROS_MASTER_URI'] = 'http://127.0.0.1:11329'
os.environ['ROS_HOSTNAME'] = '127.0.0.1'
os.environ['ROS_HOME'] = '/tmp/colt_joint_preview_smoke_ros'
import rosgraph
import rospy
from sensor_msgs.msg import JointState

root = os.path.abspath(os.path.join(os.path.dirname(__file__), '../../..'))
processes = []
try:
    processes.append(subprocess.Popen(['roscore', '-p', '11329'], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL))
    master = rosgraph.Master('/colt_preview_smoke')
    for _ in range(100):
        try:
            master.getPid()
            break
        except Exception:
            time.sleep(0.1)
    else:
        raise RuntimeError('ROS master did not start')
    processes.append(subprocess.Popen(['roslaunch', 'colt_motor_hw', 'joint_preview.launch',
                                       'confirm_reference_pair:=true'], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL))
    rospy.init_node('colt_preview_smoke', anonymous=True, disable_signals=True)
    received = []
    subscriber = rospy.Subscriber('/colt/joint_states_preview', JointState, lambda message: received.append(message), queue_size=2)
    publisher = rospy.Publisher('/colt/motor_rotor_states', JointState, queue_size=1)
    with open(os.path.join(root, 'src/motor_control/calibration/zeros.json')) as f:
        motors = json.load(f)['motors']
    with open(os.path.join(root, 'src/colt_motor_hw/config/crouch_reference.candidate.yaml')) as f:
        reference = yaml.safe_load(f)['joints']
    message = JointState()
    message.name = [m['joint'] for m in motors]
    message.position = [m['rotor_zero_rad'] for m in motors]
    message.velocity = [0.0] * 12
    message.effort = [0.0] * 12
    deadline = time.monotonic() + 10
    while not received and time.monotonic() < deadline:
        message.header.stamp = rospy.Time.now()
        publisher.publish(message)
        time.sleep(0.1)
    if not received:
        raise RuntimeError('no preview received')
    result = received[-1]
    for name, angle in zip(result.name, result.position):
        if abs(angle - reference[name]['joint_angle_at_capture_rad']) > 1e-9:
            raise RuntimeError('incorrect zero mapping for ' + name)
    print('PASS: 12 synthetic rotor zero values map to the candidate reference pose')
finally:
    for process in reversed(processes):
        process.terminate()
    for process in reversed(processes):
        try:
            process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait()
