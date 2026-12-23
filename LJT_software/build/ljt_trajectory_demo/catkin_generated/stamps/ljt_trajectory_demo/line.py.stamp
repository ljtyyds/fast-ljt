#!/usr/bin/env python3
"""ROFLY short line from a confirmed hover. Never arms, takes off or changes mode."""
import argparse
import csv
import math
import sys
import os
import tempfile
import time
from pathlib import Path

import rosgraph
import rospy
from mavros_msgs.msg import State, PositionTarget
from nav_msgs.msg import Odometry
from quadrotor_msgs.msg import PositionCommand
from std_msgs.msg import Int32

ODOM, STATE, CTRL = '/Odometry_imu', '/mavros/state', '/ctrl_state'
OUTPUT = '/mavros/setpoint_raw/local'
CMD, HEART = '/ljt_line/reference', '/ljt_line/heartbeat'
TYPES = {ODOM: Odometry, STATE: State, CTRL: Int32, OUTPUT: PositionTarget}
DURATION = 10.
DISTANCE = .50


def require(ok, message):
    if not ok:
        raise RuntimeError(message)


def xyz(p):
    return (p.x, p.y, p.z)


def target(origin, yaw, elapsed):
    u = max(0., min(1., elapsed/DURATION))
    a = 2*math.pi*(10*u**3 - 15*u**4 + 6*u**5)
    da = 2*math.pi*30*u**2*(1-u)**2/DURATION
    dda = 2*math.pi*60*u*(1-u)*(1-2*u)/DURATION**2
    msg = PositionCommand()
    msg.header.frame_id = 'world'
    msg.header.stamp = rospy.Time.now()
    msg.trajectory_id = 1
    msg.trajectory_flag = PositionCommand.TRAJECTORY_STATUS_READY
    msg.position.x = origin[0]+DISTANCE/2*(1-math.cos(a))
    msg.position.y, msg.position.z = origin[1:]
    msg.velocity.x = DISTANCE/2*math.sin(a)*da
    msg.acceleration.x = DISTANCE/2*(math.cos(a)*da**2+math.sin(a)*dda)
    msg.yaw = yaw
    return msg


def check_graph():
    master = rosgraph.Master(rospy.get_name())
    pubs, subs, _ = master.getSystemState()
    publishers, subscribers = dict(pubs), dict(subs)
    name = rospy.resolve_name
    controllers = publishers.get(name(CTRL), [])
    require(len(controllers)==1 and controllers==publishers.get(name(OUTPUT)),
            'Expected one and the same posctrl publisher for status and MAVROS output')
    for key in [ODOM, STATE]:
        require(len(publishers.get(name(key), []))==1, 'Expected a single source: '+key)
    for key in [CMD, HEART]:
        require(controllers[0] in subscribers.get(name(key), []), 'Missing dedicated posctrl input: '+key)
        require(not set(publishers.get(name(key), []))-{rospy.get_name()}, 'Competing publisher: '+key)


class Feedback:
    def __init__(self):
        self.latest = {}
        self.fault = None
        self.last_stamp = None
        self.subs = [rospy.Subscriber(t,typ,self.receive,t,queue_size=1,tcp_nodelay=True)
                     for t,typ in TYPES.items()]

    def receive(self, msg, key):
        if key == ODOM:
            stamp = msg.header.stamp.to_sec()
            if self.last_stamp is not None and not 0 < stamp-self.last_stamp < .2:
                self.fault = 'Odometry time discontinuity'
            self.last_stamp = stamp
        self.latest[key] = (time.monotonic(),msg)

    def read(self, ground):
        require(not self.fault, self.fault)
        now = time.monotonic()
        snap = self.latest.copy()
        for key in TYPES:
            require(key in snap and now-snap[key][0] < (2.5 if key==STATE else .20), 'Missing/stale '+key)
        state = snap[STATE][1]
        require(state.connected and state.armed and state.mode=='GUIDED', 'Requires existing armed GUIDED hover')
        odom = snap[ODOM][1]
        require(odom.header.frame_id=='world' and -.05 < (rospy.Time.now()-odom.header.stamp).to_sec() < .2,
                'Check odometry frame and timestamp')
        p, q = xyz(odom.pose.pose.position), odom.pose.pose.orientation
        require(all(math.isfinite(v) and abs(v)<1e4 for v in p), 'Invalid position')
        require(abs(p[2]-ground-1.) <= .15, 'Expected height 1.00 +/- 0.15 m above supplied datum')
        require(abs(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w-1)<.02, 'Invalid quaternion')
        yaw = math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
        return p, yaw, snap[CTRL][1].data, snap[OUTPUT][1]


def run():
    parser = argparse.ArgumentParser()
    parser.add_argument('--ground-z', required=True, type=float, help='Measured local ground datum in world (m)')
    parser.add_argument('--execute', action='store_true', help='Publish a single out-and-back from existing hover')
    args = parser.parse_args(rospy.myargv()[1:])
    require(math.isfinite(args.ground_z), 'Need a finite ground datum')
    require(rosgraph.is_master_online(), 'ROS master unavailable')
    rospy.init_node('ljt_line', anonymous=True, disable_rosout=True)
    require(not rospy.get_param('/use_sim_time',False),'Wall time required')
    feedback = Feedback()
    check_graph()
    time.sleep(2.5)
    p0, _, _, _ = feedback.read(args.ground_z)
    start = time.monotonic()
    while time.monotonic()-start < 1.5:
        p, yaw, ctrl, output = feedback.read(args.ground_z)
        require(ctrl==1 and math.dist(p,p0)<.06 and math.dist(xyz(output.position),p)<.10,
                'Stable AUTO_HOVER and matching hold target required')
        time.sleep(.02)
    origin = p
    print('Start xyz:',origin,'yaw:',yaw,'height:',p[2]-args.ground_z,'direction: world +X', flush=True)
    if not args.execute:
        print('CHECK ONLY. No commands published.')
        return
    folder = Path(os.environ.get('LJT_TEST_OUTPUT',Path.home()/'LJT_software'/'results'))
    folder.mkdir(exist_ok=True)
    out = Path(tempfile.mkdtemp(prefix='line_log_',dir=str(folder)))
    print('RESULT_DIR='+str(out), flush=True)
    ref = rospy.Publisher(CMD, PositionCommand, queue_size=1)
    beat = rospy.Publisher(HEART, Int32, queue_size=1)
    try:
        deadline = time.monotonic()+2
        while not(ref.get_num_connections() and beat.get_num_connections()):
            require(time.monotonic()<deadline,'Missing controller connection')
            time.sleep(.02)
        check_graph()
        start = last = graph_time = time.monotonic()
        track = None
        with (out/'tracking.csv').open('w',newline='',buffering=1) as f:
            w=csv.writer(f)
            w.writerow('t_s stamp ref_x ref_y ref_z x y z error_m ctrl_state'.split())
            while True:
                if time.monotonic()-graph_time>.4:
                    check_graph()
                    graph_time=time.monotonic()
                now=time.monotonic()
                require(not rospy.is_shutdown() and now-last<.15,'Interrupted or delayed control loop')
                last=now
                p, _, ctrl, output = feedback.read(args.ground_z)
                if track is None:
                    require(ctrl in (1,2) and now-start<1., 'Controller did not enter tracking')
                    if ctrl==2 and output.type_mask==0:
                        track=now
                else:
                    require(ctrl==2 and output.type_mask==0,'Controller left tracking')
                elapsed = 0. if track is None else now-track
                cmd=target(origin,yaw,elapsed)
                err=math.dist(xyz(cmd.position),p)
                require(err<.20 and math.dist(xyz(output.position),p)<.25, 'Position error exceeded limit')
                require(ref.get_num_connections() and beat.get_num_connections(), 'Disconnected')
                if elapsed>=DURATION+2:
                    require(math.dist(p,origin)<.10, 'Return error exceeded limit')
                    break
                ref.publish(cmd)
                beat.publish(Int32(data=1))
                w.writerow([elapsed,cmd.header.stamp.to_sec(),*xyz(cmd.position),*p,err,ctrl])
                time.sleep(.02)
    finally:
        beat.unregister()
        ref.unregister()
    end = time.monotonic()+2
    while time.monotonic()<end:
        p, _, ctrl, output = feedback.read(args.ground_z)
        if ctrl==1 and output.type_mask!=0 and math.dist(p,origin)<.10:
            print('Returned to start. AUTO_HOVER observed.')
            return
        time.sleep(.02)
    raise RuntimeError('No confirmed return to AUTO_HOVER')


if __name__=='__main__':
    try:
        run()
    except (RuntimeError, KeyboardInterrupt) as exc:
        sys.exit('Stopped: '+str(exc))
