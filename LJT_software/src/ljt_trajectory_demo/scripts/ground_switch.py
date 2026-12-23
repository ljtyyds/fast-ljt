#!/usr/bin/env python3
"""Explicit on-ground controller selection. No arming, mode or motion commands."""
import argparse
import fcntl
import json
import math
import os
import statistics
import subprocess
import sys
import tempfile
import time
import xmlrpc.client
from pathlib import Path

import rosgraph
import rospy
from std_msgs.msg import Int32
from mavros_msgs.msg import State
from nav_msgs.msg import Odometry
import line

STOCK='/posctrl_node'
DEMO='/ljt_line_posctrl'
BINARY=Path('/home/fast/Rofly_Software2/devel/lib/posctrl/posctrl_node')
HERE=Path(__file__).resolve().parent
ROOT=HERE.parents[2]/'results'
if os.environ.get('ROS_MASTER_URI')=='http://127.0.0.1:21459':
    ROOT=Path(os.environ['ROS_HOME'])/'checks'
FILE=ROOT/'ground_session.json'
require=line.require


def graph():
    p,s,_=rosgraph.Master(rospy.get_name()).getSystemState()
    p,s=dict(p),dict(s)
    for topic in (line.STATE,line.ODOM):
        require(len(p.get(topic,[]))==1,'Missing/duplicate '+topic)
    for topic in (line.CMD,line.HEART):
        require(not p.get(topic), 'Demo command already active')
    out=p.get(line.OUTPUT,[])
    require(out==p.get(line.CTRL,[]) and len(out)<=1,'Controller output conflict')
    if not out:
        return None
    name=out[0]
    require(name in (STOCK,DEMO),'Unexpected controller '+name)
    inputs=(line.CMD,line.HEART) if name==DEMO else ('/setpoints_cmd','/planner_state')
    require(all(name in s.get(t,[]) for t in inputs),'Wrong controller inputs')
    return name


def disarmed():
    m=rospy.wait_for_message(line.STATE,State,timeout=3)
    require(m.connected and not m.armed and m.mode=='ACRO','Require connected, disarmed ACRO')
    require(abs((rospy.Time.now()-m.header.stamp).to_sec())<2,'Stale flight state')


def ground():
    disarmed()
    samples=[]
    sub=rospy.Subscriber(line.ODOM,Odometry,samples.append,queue_size=20)
    try:
        time.sleep(1.6)
    finally:
        sub.unregister()
    require(len(samples)>50,'Too few odometry samples')
    last=None
    coords=[]
    for m in samples:
        p=line.xyz(m.pose.pose.position)
        q=m.pose.pose.orientation
        require(m.header.frame_id=='world' and all(math.isfinite(v) and abs(v)<1e4 for v in p)
                and abs(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w-1)<.02,'Invalid pose')
        stamp=m.header.stamp.to_sec()
        require(last is None or 0<stamp-last<.2,'Odometry discontinuity')
        coords.append(p)
        last=stamp
    require(abs(rospy.Time.now().to_sec()-last)<.2,'Stale odometry')
    require(max(math.dist(coords[0],p) for p in coords)<.06,'Not stationary')
    return statistics.median(p[2] for p in coords)


def uri(name):
    return rosgraph.Master(rospy.get_name()).lookupNode(name)


def change(old,new):
    require(BINARY.is_file() and os.access(BINARY,os.X_OK),'Missing posctrl binary')
    if old:
        node=xmlrpc.client.ServerProxy(uri(old))
        code,_,pid=node.getPid(rospy.get_name())
        require(code==1 and Path('/proc/%d/exe'%pid).resolve()==BINARY.resolve(),'Unexpected posctrl process')
        require(rospy.wait_for_message(line.CTRL,Int32,timeout=2).data==0,'Not manual')
        disarmed()
        require(graph()==old,'Graph changed')
        print('Stopping only '+old,flush=True)
        node.shutdown(rospy.get_name(),'Operator ground selection')
        for _ in range(60):
            time.sleep(.1)
            if not Path('/proc/%d'%pid).exists() and graph() is None:
                break
        else:
            raise RuntimeError('Original controller not fully stopped')
    disarmed()
    require(graph() is None,'Controller reappeared')
    cmd=([sys.executable,str(HERE/'dedicated_controller.py'),'--start-disarmed']
         if new==DEMO else ['roslaunch','posctrl','posctrl.launch'])
    with tempfile.NamedTemporaryFile(dir=str(ROOT),prefix='controller_',suffix='.log',delete=False) as log:
        print('Log:',log.name,flush=True)
        proc=subprocess.Popen(cmd,stdin=subprocess.DEVNULL,stdout=log,stderr=subprocess.STDOUT,
                              start_new_session=True)
    for _ in range(100):
        require(proc.poll() is None,'Controller exited. Check log.')
        time.sleep(.1)
        try:
            if graph()==new:
                return
        except RuntimeError as e:
            # roslaunch registers publications and subscriptions in separate RPC calls.
            if not str(e).startswith(('Wrong controller inputs','Controller output conflict')):
                raise
    raise RuntimeError('Controller registrations incomplete. Check status.')


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('action',choices=['demo','restore','status','run'])
    action=parser.parse_args().action
    require(rosgraph.is_master_online(),'No ROS master')
    rospy.init_node('ljt_selector',anonymous=True,disable_rosout=True)
    require(not rospy.get_param('/use_sim_time',False),'Unexpected ROS time source')
    ROOT.mkdir(parents=True,exist_ok=True)
    lock=(ROOT/'switch.lock').open('a')
    fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
    old=graph()
    print('Active:',old,flush=True)
    if action=='status':
        return
    if action=='run':
        require(old==DEMO and FILE.exists(),'Run terminal A on the ground first')
        info=json.loads(FILE.read_text())
        require(info['uri']==uri(DEMO) and info['master']==rospy.get_param('/run_id')
                and 0<=time.monotonic()-info['start']<600,'Stale session. Repeat A on ground')
        cmd=[sys.executable,str(HERE/'line.py'),'--ground-z',str(info['z'])]
        subprocess.run(cmd,check=True)
        require(input('Type RUN for a real 0.50 m world +X round trip: ').strip()=='RUN','Cancelled')
        require(graph()==DEMO and uri(DEMO)==info['uri'] and time.monotonic()-info['start']<600,
                'Session changed or expired')
        FILE.unlink()
        subprocess.run(cmd+['--execute'],check=True)
        return
    new=DEMO if action=='demo' else STOCK
    token='GROUND' if new==DEMO else 'RESTORE'
    require(input('Landed on ground, disarmed, ACRO. Type '+token+' to select '+new+': ').strip()==token,'Cancelled')
    disarmed()
    if new==DEMO:
        ground()
    if FILE.exists():
        FILE.unlink()
    if old!=new:
        change(old,new)
    require(graph()==new,'Unexpected graph')
    require(rospy.wait_for_message(line.CTRL,Int32,timeout=3).data==0,'Not manual')
    if new==STOCK:
        print('STOCK RESTORED')
        return
    z=ground()
    disarmed()
    line.check_graph()
    require(graph()==DEMO,'Controller changed')
    FILE.write_text(json.dumps(dict(uri=uri(DEMO),master=rospy.get_param('/run_id'),
                                    start=time.monotonic(),z=z)))
    print('DEMO READY | ground Z = %.4f m | session 10 min | one run'%z)


if __name__=='__main__':
    try:
        main()
    except Exception as e:
        sys.exit('STOP: '+str(e)+' | No launch clearance. Check status before proceeding.')
