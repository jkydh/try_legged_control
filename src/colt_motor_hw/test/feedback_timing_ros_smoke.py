#!/usr/bin/env python3
"""Synthetic timing publisher and recorder test; no motor ports opened."""
import os
import signal
import subprocess
import tempfile
import threading
import time

os.environ['ROS_MASTER_URI']='http://127.0.0.1:11335'
os.environ['ROS_HOSTNAME']='127.0.0.1'
os.environ['ROS_HOME']='/tmp/colt_feedback_timing_smoke_ros'
import rosgraph
import rospy
from diagnostic_msgs.msg import DiagnosticArray,DiagnosticStatus,KeyValue
from sensor_msgs.msg import JointState

names=[leg+'_'+joint for leg in ('LF','LH','RF','RH') for joint in ('HAA','HFE','KFE')]
master=rosgraph.Master('/colt_feedback_timing_smoke')
try: master.getPid()
except Exception: pass
else: raise RuntimeError('test master port already in use')
processes=[]; running=threading.Event(); running.set()
try:
    processes.append(subprocess.Popen(['roscore','-p','11335'],stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL))
    for _ in range(100):
        try: master.getPid(); break
        except Exception: time.sleep(.1)
    else: raise RuntimeError('test ROS master did not start')
    rospy.init_node('colt_feedback_timing_smoke',anonymous=True,disable_signals=True)
    timing=rospy.Publisher('/colt/motor_feedback_timing',DiagnosticArray,queue_size=2)
    preview=rospy.Publisher('/colt/joint_states_preview',JointState,queue_size=2)
    def send_preview():
        while running.is_set():
            msg=JointState(); msg.header.stamp=rospy.Time.now(); msg.name=names
            msg.position=[0.]*12; msg.velocity=[0.]*12; msg.effort=[0.]*12
            preview.publish(msg); time.sleep(.005)
    thread=threading.Thread(target=send_preview,daemon=True); thread.start()
    with tempfile.TemporaryDirectory(prefix='colt_feedback_smoke_') as directory:
        path=os.path.join(directory,'timing.csv')
        process=subprocess.Popen(['python3','-B','src/motor_control/record_feedback_timing.py',
                                  '--csv',path,'--windows','2','--timeout','12'],stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True)
        processes.append(process)
        deadline=time.monotonic()+6
        while timing.get_num_connections()==0 and time.monotonic()<deadline: time.sleep(.02)
        if timing.get_num_connections()==0: raise RuntimeError('recorder did not subscribe')
        time.sleep(.2)
        for _ in range(2):
            msg=DiagnosticArray(); msg.header.stamp=rospy.Time.now()
            top=DiagnosticStatus(); top.name='colt/motor_feedback_timing'
            top.values=[KeyValue(key=k,value=v) for k,v in [('window_s','5'),('publish_hz','550'),('all_12_fresh_publish_hz','490'),('max_receive_skew_ms','2')]]
            msg.status.append(top)
            for name in names:
                s=DiagnosticStatus(); s.name=top.name+'/'+name
                s.values=[KeyValue(key=k,value=v) for k,v in [('received_hz','526'),('fresh_publish_hz','510'),('duplicate_publications','20'),('skipped_received_samples','3'),('max_receive_age_ms','3')]]
                msg.status.append(s)
            timing.publish(msg); time.sleep(.4)
        out,_=process.communicate(timeout=8)
        if process.returncode or 'windows=2 requested=2' not in out or 'preview_received_hz=' not in out:
            raise RuntimeError('recorder failed: '+out)
        print('PASS: synthetic ROS timing reports and joint previews recorded without motor ports.')
finally:
    running.clear()
    for process in reversed(processes):
        if process.poll() is None: process.send_signal(signal.SIGINT)
    for process in reversed(processes):
        try: process.wait(timeout=5)
        except subprocess.TimeoutExpired: process.kill(); process.wait()
