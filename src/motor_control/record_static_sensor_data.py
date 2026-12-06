#!/usr/bin/env python3
"""Record IMU and joint preview while stationary; never sends motor commands."""
import argparse
import csv
import math
import sys
import threading
import time

import numpy as np
import rospy
from sensor_msgs.msg import Imu, JointState

NAMES=[leg+'_'+joint for leg in ('LF','LH','RF','RH') for joint in ('HAA','HFE','KFE')]


def joint_values(msg):
    if msg.header.stamp.is_zero() or len(msg.name)!=12 or len(msg.position)!=12 or len(msg.velocity)!=12:
        return None
    index={name:i for i,name in enumerate(msg.name)}
    if len(index)!=12 or set(index)!=set(NAMES): return None
    q=[msg.position[index[name]] for name in NAMES]; dq=[msg.velocity[index[name]] for name in NAMES]
    return (q,dq) if all(math.isfinite(v) for v in q+dq) else None


def imu_values(msg):
    if msg.header.stamp.is_zero() or msg.header.frame_id!='base_imu' or msg.orientation_covariance[0]<0: return None
    q=[msg.orientation.x,msg.orientation.y,msg.orientation.z,msg.orientation.w]
    gyro=[msg.angular_velocity.x,msg.angular_velocity.y,msg.angular_velocity.z]
    acc=[msg.linear_acceleration.x,msg.linear_acceleration.y,msg.linear_acceleration.z]
    if not all(math.isfinite(v) for v in q+gyro+acc) or not 0.9<=np.linalg.norm(q)<=1.1: return None
    return q,gyro,acc


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--duration',type=float,default=10.)
    parser.add_argument('--csv',required=True,help='New CSV path; never overwrites a file')
    args=parser.parse_args(rospy.myargv()[1:])
    if not math.isfinite(args.duration) or not 0<args.duration<=120: parser.error('duration must be in (0,120]')
    rospy.init_node('colt_record_static_sensors',anonymous=True)
    lock=threading.Lock(); latest={'joint':None,'imu':None}
    def on_joint(msg):
        values=joint_values(msg)
        if values is not None:
            with lock: latest['joint']=(values,msg.header.stamp,time.monotonic())
    def on_imu(msg):
        values=imu_values(msg)
        if values is not None:
            with lock: latest['imu']=(values,msg.header.stamp,time.monotonic())
    joint_sub=rospy.Subscriber('/colt/joint_states_preview',JointState,on_joint,queue_size=1,tcp_nodelay=True)
    imu_sub=rospy.Subscriber('/h30/imu',Imu,on_imu,queue_size=1,tcp_nodelay=True)
    start=time.monotonic(); end=start+args.duration; rows=[]; rejected=0; last_stamp=None
    while not rospy.is_shutdown() and time.monotonic()<end:
        now=time.monotonic(); now_ros=rospy.Time.now()
        with lock: joint,imu=latest['joint'],latest['imu']
        if joint is not None and imu is not None and now-joint[2]<=.1 and now-imu[2]<=.1 and \
           abs((now_ros-joint[1]).to_sec())<=.1 and abs((now_ros-imu[1]).to_sec())<=.1 and \
           abs((joint[1]-imu[1]).to_sec())<=.04 and joint[1]!=last_stamp:
            q,dq=joint[0]; quat,gyro,acc=imu[0]
            rows.append([now-start,joint[1].to_sec(),imu[1].to_sec()]+q+dq+quat+gyro+acc)
            last_stamp=joint[1]
        else: rejected+=1
        time.sleep(.02)
    joint_sub.unregister(); imu_sub.unregister()
    if len(rows)<2:
        print('ERROR: fewer than two fresh synchronized samples; no CSV created',file=sys.stderr); return 1
    columns=(['elapsed_s','joint_stamp_s','imu_stamp_s']+['q_'+n for n in NAMES]+['dq_'+n for n in NAMES]+
             ['quat_x','quat_y','quat_z','quat_w']+['gyro_'+a for a in 'xyz']+['acc_'+a for a in 'xyz'])
    data=np.array(rows,dtype=float)
    times=data[:,1]-data[0,1]; centered=times-np.mean(times); denominator=float(centered@centered)
    if denominator<=0: raise ValueError('joint timestamps did not advance')
    with open(args.csv,'x',newline='') as stream:
        writer=csv.writer(stream); writer.writerow(columns); writer.writerows(rows)
    print('SAVED: {} samples={} rejected_cycles={}'.format(args.csv,len(rows),rejected))
    print('STATIONARY DATA ONLY: values are diagnostics, no bias correction is applied.')
    print('joint      dq_mean_rad_s  dq_std_rad_s  position_slope_rad_s  position_range_rad')
    for i,name in enumerate(NAMES):
        q=data[:,3+i]; dq=data[:,15+i]; slope=float(centered@(q-np.mean(q))/denominator)
        print('{:10s} {:13.6f} {:13.6f} {:21.6f} {:19.6f}'.format(name,np.mean(dq),np.std(dq),slope,np.ptp(q)))
    gyro=data[:,31:34]; acc=data[:,34:37]
    print('imu_gyro_mean_rad_s=({}) gyro_std_rad_s=({})'.format(
        ','.join('{:.6f}'.format(v) for v in np.mean(gyro,axis=0)),','.join('{:.6f}'.format(v) for v in np.std(gyro,axis=0))))
    print('imu_acc_mean_m_s2=({}) acc_std_m_s2=({})'.format(
        ','.join('{:.6f}'.format(v) for v in np.mean(acc,axis=0)),','.join('{:.6f}'.format(v) for v in np.std(acc,axis=0))))
    return 0


if __name__=='__main__':
    try: sys.exit(main())
    except (OSError,ValueError,rospy.ROSException) as exc:
        print('ERROR: {}'.format(exc),file=sys.stderr); sys.exit(1)
