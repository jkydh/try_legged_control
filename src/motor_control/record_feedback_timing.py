#!/usr/bin/env python3
"""Summarize BRAKE-only feedback timing diagnostics; never commands motors."""
import argparse
import csv
import math
import sys
import threading
import time

import rospy
from diagnostic_msgs.msg import DiagnosticArray
from sensor_msgs.msg import JointState

NAMES=[leg+'_'+joint for leg in ('LF','LH','RF','RH') for joint in ('HAA','HFE','KFE')]
PREFIX='colt/motor_feedback_timing'
MOTOR_FIELDS=('received_hz','fresh_publish_hz','duplicate_publications','skipped_received_samples','max_receive_age_ms')
GLOBAL_FIELDS=('window_s','publish_hz','all_12_fresh_publish_hz','max_receive_skew_ms')


class PreviewRate:
    def __init__(self):
        self.count=0; self.first=None; self.last=None; self.last_stamp=None
        self.max_gap=0.; self.rejected=0

    def add(self,msg,now,now_ros):
        if (msg.header.stamp.is_zero() or abs((now_ros-msg.header.stamp).to_sec())>.1 or
                len(msg.name)!=12 or set(msg.name)!=set(NAMES) or len(msg.position)!=12 or
                len(msg.velocity)!=12 or len(msg.effort)!=12 or
                not all(math.isfinite(x) for x in list(msg.position)+list(msg.velocity)+list(msg.effort)) or
                (self.last_stamp is not None and msg.header.stamp<=self.last_stamp)):
            self.rejected+=1; return
        if self.first is None: self.first=now
        if self.last is not None: self.max_gap=max(self.max_gap,now-self.last)
        self.last=now; self.last_stamp=msg.header.stamp; self.count+=1


def decode(msg):
    if msg.header.stamp.is_zero(): return None
    entries={s.name:s for s in msg.status}
    if len(entries)!=13 or set(entries)!={PREFIX}|{PREFIX+'/'+n for n in NAMES}: return None
    def fields(entry,required):
        values={v.key:v.value for v in entry.values}
        if len(values)!=len(entry.values) or not set(required).issubset(values): raise ValueError('missing timing field')
        result=[float(values[k]) for k in required]
        if not all(math.isfinite(v) and v>=0 for v in result): raise ValueError('invalid timing field')
        return result
    try:
        common=fields(entries[PREFIX],GLOBAL_FIELDS)
        if common[0]<=0: return None
        motors=[fields(entries[PREFIX+'/'+name],MOTOR_FIELDS) for name in NAMES]
        return common,motors
    except (ValueError,OverflowError): return None


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--csv',required=True,help='new output path; no overwrite')
    parser.add_argument('--windows',type=int,default=4,help='number of approximately 5-second reports')
    parser.add_argument('--timeout',type=float,default=40.)
    args=parser.parse_args(rospy.myargv()[1:])
    if not 1<=args.windows<=30 or not math.isfinite(args.timeout) or not 0<args.timeout<=300:
        parser.error('windows must be 1..30 and timeout must be in (0,300]')
    with open(args.csv,'x',newline='') as stream:
        writer=csv.writer(stream)
        writer.writerow(['stamp_s','joint']+list(GLOBAL_FIELDS)+list(MOTOR_FIELDS))
        rospy.init_node('record_motor_feedback_timing',anonymous=True)
        lock=threading.Lock(); records=[]; rejected=[0]; preview=PreviewRate()
        def receive(msg):
            result=decode(msg)
            with lock:
                if result is None or abs((rospy.Time.now()-msg.header.stamp).to_sec())>.5 or (
                    records and msg.header.stamp<=records[-1][0]):
                    rejected[0]+=1; return
                if len(records)<args.windows: records.append((msg.header.stamp,result))
        sub=rospy.Subscriber('/colt/motor_feedback_timing',DiagnosticArray,receive,queue_size=10,tcp_nodelay=True)
        def receive_preview(msg):
            with lock: preview.add(msg,time.monotonic(),rospy.Time.now())
        preview_sub=rospy.Subscriber('/colt/joint_states_preview',JointState,receive_preview,queue_size=100,tcp_nodelay=True)
        print('Waiting for {} BRAKE timing reports (~5 s each).'.format(args.windows),flush=True)
        deadline=time.monotonic()+args.timeout
        while not rospy.is_shutdown() and time.monotonic()<deadline:
            with lock: count=len(records)
            if count>=args.windows: break
            time.sleep(.05)
        sub.unregister(); preview_sub.unregister()
        with lock:
            data=list(records); bad=rejected[0]
            preview_count,preview_rejected=preview.count,preview.rejected
            preview_elapsed=0. if preview.first is None or preview.last is None else preview.last-preview.first
            preview_gap=preview.max_gap
        for stamp,(common,motors) in data:
            for name,values in zip(NAMES,motors): writer.writerow([stamp.to_sec(),name]+common+values)
    if not data:
        print('ERROR: no valid reports; no usable measurements captured.',file=sys.stderr); return 1
    duration=sum(item[1][0][0] for item in data)
    print('SAVED: {} windows={} requested={} rejected={} duration_s={:.2f}'.format(args.csv,len(data),args.windows,bad,duration))
    print('source_publish_hz={:.2f} all_12_new_hz={:.2f} max_receive_skew_ms={:.3f}'.format(
        sum(common[0]*common[1] for _,(common,_) in data)/duration,
        sum(common[0]*common[2] for _,(common,_) in data)/duration,
        max(common[3] for _,(common,_) in data)))
    if preview_count>=2 and preview_elapsed>0:
        print('preview_received_hz={:.2f} samples={} max_receive_gap_ms={:.3f} rejected={}'.format(
            (preview_count-1)/preview_elapsed,preview_count,1000*preview_gap,preview_rejected))
    else:
        print('preview_received_hz=unavailable samples={} rejected={}'.format(preview_count,preview_rejected))
    print('joint     received_hz  new_at_publish_hz  duplicate_publishes  skipped_samples  max_age_ms')
    for i,name in enumerate(NAMES):
        samples=[(common[0],motors[i]) for _,(common,motors) in data]
        print('{:9s} {:11.2f} {:18.2f} {:20d} {:16d} {:11.3f}'.format(
            name,sum(t*v[0] for t,v in samples)/duration,sum(t*v[1] for t,v in samples)/duration,
            int(sum(v[2] for _,v in samples)),int(sum(v[3] for _,v in samples)),max(v[4] for _,v in samples)))
    print('BRAKE ONLY: host receive times; repeated publications are not new samples; skipped samples are received but not published.')
    print('Preview rate is measured at this subscriber; it does not guarantee controller delivery or realtime behavior.')
    if len(data)<args.windows:
        print('ERROR: fewer timing reports than requested.',file=sys.stderr); return 1
    return 0


if __name__=='__main__':
    try: sys.exit(main())
    except (OSError,ValueError,rospy.ROSException) as exc:
        print('ERROR: {}'.format(exc),file=sys.stderr); sys.exit(1)
