#!/usr/bin/env python3
"""Start ONE dedicated ROFLY posctrl only on explicit operator request while disarmed."""
import argparse
import os
import sys
import math
import rosgraph
import rospy
from mavros_msgs.msg import State
from nav_msgs.msg import Odometry


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--start-disarmed',action='store_true',required=True)
    parser.parse_args()
    if not rosgraph.is_master_online():
        sys.exit('No running ROS master')
    rospy.init_node('ljt_controller_check',anonymous=True,disable_rosout=True)
    if rospy.get_param('/use_sim_time',False):
        sys.exit('Expected live ROS time')
    def available():
        pubs=dict(rosgraph.Master(rospy.get_name()).getSystemState()[0])
        for name in ['/ctrl_state','/mavros/setpoint_raw/local','/ljt_line/reference','/ljt_line/heartbeat']:
            if pubs.get(name):
                sys.exit('Already in use: '+name+' '+str(pubs[name]))
        for name in ['/mavros/state','/Odometry_imu']:
            if len(pubs.get(name,[]))!=1:
                sys.exit('Expected one publisher: '+name)
    available()
    odom=rospy.wait_for_message('/Odometry_imu',Odometry,timeout=3)
    if odom.header.frame_id!='world' or abs((rospy.Time.now()-odom.header.stamp).to_sec())>.2:
        sys.exit('Invalid odometry frame or timestamp')
    p=odom.pose.pose.position
    q=odom.pose.pose.orientation
    if not all(math.isfinite(v) and abs(v)<1e4 for v in (p.x,p.y,p.z)) or not abs(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w-1)<.02:
        sys.exit('Invalid pose')
    state=rospy.wait_for_message('/mavros/state',State,timeout=4)
    if not state.connected or state.armed or state.mode=='GUIDED':
        sys.exit('Expected connected, disarmed and outside GUIDED')
    available()
    rospy.signal_shutdown('Controller precheck complete')
    binary='/home/fast/Rofly_Software2/devel/lib/posctrl/posctrl_node'
    os.execv(binary,[binary,'__name:=ljt_line_posctrl','/setpoints_cmd:=/ljt_line/reference',
                     '/planner_state:=/ljt_line/heartbeat'])


if __name__=='__main__':
    main()
