#!/usr/bin/env python3
"""Synthetic ROS test; starts its own master and never opens motor ports."""
import os
import signal
import subprocess
import threading
import time

os.environ['ROS_MASTER_URI'] = 'http://127.0.0.1:11331'
os.environ['ROS_HOSTNAME'] = '127.0.0.1'
os.environ['ROS_HOME'] = '/tmp/colt_shadow_smoke_ros'
import rosgraph
import rospy
from controller_manager_msgs.srv import ListControllers
from sensor_msgs.msg import Imu, JointState

master = rosgraph.Master('/colt_shadow_smoke')
try:
    master.getPid()
except Exception:
    pass
else:
    raise RuntimeError('test master port 11331 already in use')
processes = []
publishing = threading.Event()
publishing.set()
try:
    processes.append(subprocess.Popen(['roscore', '-p', '11331'], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL))
    for _ in range(100):
        try:
            master.getPid()
            break
        except Exception:
            time.sleep(0.1)
    else:
        raise RuntimeError('test master did not start')
    rospy.init_node('colt_shadow_smoke', anonymous=True, disable_signals=True)
    state_pub = rospy.Publisher('/colt/joint_states_preview', JointState, queue_size=1)
    imu_pub = rospy.Publisher('/h30/imu', Imu, queue_size=1)
    names = [leg + '_' + joint for leg in ('LF','LH','RF','RH') for joint in ('HAA','HFE','KFE')]
    def publish():
        while publishing.is_set():
            stamp = rospy.Time.now()
            state = JointState(); state.header.stamp = stamp; state.name = names
            state.position = [0.0]*12; state.velocity = [0.0]*12; state.effort = [0.0]*12
            imu = Imu(); imu.header.stamp = stamp; imu.header.frame_id = 'base_imu'; imu.orientation.w = 1.0
            state_pub.publish(state); imu_pub.publish(imu)
            time.sleep(0.01)
    thread = threading.Thread(target=publish, daemon=True); thread.start()
    process = subprocess.Popen(['rosrun','colt_motor_hw','colt_shadow_hw'],stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL)
    processes.append(process)
    rospy.wait_for_service('/controller_manager/list_controllers',timeout=8)
    if rospy.ServiceProxy('/controller_manager/list_controllers',ListControllers)().controller:
        raise RuntimeError('unexpected controller loaded')
    message = rospy.wait_for_message('/colt/shadow_command',JointState,timeout=8)
    if len(message.effort)!=12 or any(abs(v)>1e-12 for v in message.effort):
        raise RuntimeError('nonzero or missing shadow output')
    publishing.clear(); thread.join(timeout=2)
    code = process.wait(timeout=4)
    if code != 1:
        raise RuntimeError('stale input did not fail closed: exit {}'.format(code))
    print('PASS: synthetic inputs produce zero shadow output; stale inputs stop the node.')
finally:
    publishing.clear()
    for process in reversed(processes):
        if process.poll() is None:
            process.send_signal(signal.SIGINT)
    for process in reversed(processes):
        try: process.wait(timeout=5)
        except subprocess.TimeoutExpired: process.kill(); process.wait()
