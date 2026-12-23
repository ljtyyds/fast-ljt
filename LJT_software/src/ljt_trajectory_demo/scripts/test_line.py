#!/usr/bin/env python3
"""Exercise the real line program against isolated vendor posctrl and a mock vehicle."""
import csv
import json
import math
import os
import socket
import subprocess
import sys
import time
from pathlib import Path

import rospy
from mavros_msgs.msg import PositionTarget, State
from nav_msgs.msg import Odometry
from std_msgs.msg import Int32

MAP = ['/mavros/state:=/ljt_sim/state','/Odometry_imu:=/ljt_sim/odom',
       '/ctrl_state:=/ljt_sim/ctrl','/mavros/setpoint_raw/local:=/ljt_sim/target',
       '/ljt_line/reference:=/ljt_sim/reference','/ljt_line/heartbeat:=/ljt_sim/heartbeat']


def test(out, fault):
    if (os.getenv('ROS_MASTER_URI')!='http://127.0.0.1:21457' or socket.if_nameindex()!=[(1,'lo')]
            or os.readlink('/proc/self/ns/net')==os.environ.get('PARENT_NET',os.readlink('/proc/self/ns/net'))):
        raise RuntimeError('Use run_sim.sh')
    rospy.init_node('ljt_mock_vehicle',disable_rosout=True)
    state = rospy.Publisher('/ljt_sim/state',State,queue_size=1)
    odom = rospy.Publisher('/ljt_sim/odom',Odometry,queue_size=1)
    values, transitions = {}, []
    def store(m,key):
        values[key]=m
        if key=='ctrl' and (not transitions or transitions[-1]!=m.data):
            transitions.append(m.data)
    subs=[rospy.Subscriber('/ljt_sim/'+k,typ,store,k,queue_size=1)
          for k,typ in [('ctrl',Int32),('target',PositionTarget)]]
    msg=Odometry()
    msg.header.frame_id='world'
    msg.pose.pose.orientation.w=1.
    p=msg.pose.pose.position
    p.x,p.y,p.z=1.2,-.5,1.35
    speed=0.
    start=prev=time.monotonic()
    proc=None
    with (out/'client.log').open('w') as log:
        try:
            while True:
                now=time.monotonic()
                dt,prev=min(.04,now-prev),now
                if now-start>30:
                    raise RuntimeError('Test timeout')
                if now-start>1.5 and proc is None:
                    proc=subprocess.Popen(['rosrun','ljt_trajectory_demo','line.py','--ground-z','0.35',
                                           '--execute',*MAP],stdout=log,stderr=subprocess.STDOUT,
                                          env=dict(os.environ,LJT_TEST_OUTPUT=str(out)))
                if proc is not None and proc.poll() is not None:
                    break
                state.publish(State(connected=True,armed=True,mode='GUIDED' if now-start>.8 else 'MANUAL'))
                target=values.get('target')
                if target and target.type_mask==0:
                    speed+=(12*(target.position.x-p.x)+5*(target.velocity.x-speed))*dt
                    p.x+=speed*dt
                if not (fault and p.x>1.35):
                    msg.header.stamp=rospy.Time.now()
                    odom.publish(msg)
                time.sleep(.01)
        finally:
            if proc is not None and proc.poll() is None:
                proc.terminate()
                proc.wait(timeout=3)
    report=(out/'client.log').read_text()
    print(report)
    if fault:
        if not proc.returncode or 'Missing/stale /Odometry_imu' not in report:
            raise RuntimeError('Odometry dropout check failed')
        until=time.monotonic()+2
        while time.monotonic()<until and transitions[-1]!=1:
            time.sleep(.02)
    elif proc.returncode:
        raise RuntimeError('Client failed')
    if transitions != [0,1,2,1]:
        raise RuntimeError('Unexpected controller transitions '+str(transitions))
    path=Path(report.split('RESULT_DIR=')[1].splitlines()[0])
    with (path/'tracking.csv').open() as f:
        rows=list(csv.DictReader(f))
    peak=max(float(r['ref_x']) for r in rows)
    errors=[float(r['error_m']) for r in rows]
    if not fault and (abs(peak-1.7)>.001 or abs(p.x-1.2)>.03 or any(abs(float(r['ref_z'])-1.35)>1e-6 for r in rows)):
        raise RuntimeError('Invalid trajectory')
    summary=dict(source='isolated_line_integration',dropout=fault,states=transitions,peak_x=peak,
                 final_x=p.x,rmse_m=math.sqrt(sum(e*e for e in errors)/len(errors)),max_m=max(errors),
                 samples=len(rows),ground_z=.35,height_m=1.)
    (out/'summary.json').write_text(json.dumps(summary,indent=2))
    print(json.dumps(summary))


if __name__=='__main__':
    test(Path(sys.argv[1]),sys.argv[2]=='dropout')
