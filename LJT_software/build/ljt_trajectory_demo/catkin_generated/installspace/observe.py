#!/usr/bin/env python3
"""Passive only. Inspect live or bagged ROFLY odometry and controller status."""
import argparse
import json
import math
import statistics
import time
from collections import Counter
from pathlib import Path

import rospy
from mavros_msgs.msg import State, PositionTarget
from geometry_msgs.msg import PoseStamped
from mapmsgs.msg import mapodom
from gcopter.msg import traj
from nav_msgs.msg import Odometry
from quadrotor_msgs.msg import PositionCommand
from std_msgs.msg import Int32

TYPES = {'/Odometry_imu': Odometry, '/ctrl_state': Int32, '/mavros/state': State,
         '/setpoints_cmd': PositionCommand, '/planner_state': Int32,
         '/move_base_simple/goal': PoseStamped, '/planning/traj': traj,
         '/tobe_grid/grid_map/mapodom': mapodom, '/error_occurred': Int32,
         '/mavros/setpoint_raw/local': PositionTarget}


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--bag')
    parser.add_argument('--seconds', type=int, default=10, choices=range(1,121), metavar='1..120')
    parser.add_argument('--ground-z', type=float, help='Verified ground datum in odometry frame, m')
    a = parser.parse_args()
    if a.ground_z is not None and not math.isfinite(a.ground_z):
        parser.error('Ground datum must be finite')
    rows, ctrls, modes, counts = [], Counter(), Counter(), Counter()

    plans, errors = Counter(), Counter()
    def record(m, topic):
        if topic == '/planner_state':
            plans[m.data] += 1
        if topic == '/error_occurred':
            errors[m.data] += 1
        counts[topic] += 1
        if topic == '/Odometry_imu':
            p = m.pose.pose.position
            rows.append((m.header.stamp.to_sec(),p.x,p.y,p.z,m.header.frame_id))
        if topic == '/ctrl_state':
            ctrls[m.data] += 1
        if topic == '/mavros/state':
            modes[(m.mode, m.connected, m.armed)] += 1

    if a.bag:
        import rosbag
        with rosbag.Bag(a.bag) as bag:
            for topic, msg, _ in bag.read_messages(topics=list(TYPES)):
                record(msg, topic)
    else:
        import rosgraph
        if not rosgraph.is_master_online():
            raise SystemExit('ROS master unavailable. No nodes started.')
        rospy.init_node('ljt_passive_observer', anonymous=True, disable_rosout=True)
        subs = [rospy.Subscriber(t, ty, record, t, queue_size=100) for t,ty in TYPES.items()]
        end = time.monotonic()+a.seconds
        while not rospy.is_shutdown() and time.monotonic()<end:
            time.sleep(.05)
        for s in subs:
            s.unregister()
    summary = dict(source=a.bag or 'live_passive', counts={t:counts[t] for t in TYPES},
                   planner_states=dict(plans), errors=dict(errors), ctrl_states=dict(ctrls), fcu=[dict(mode=m,connected=c,armed=b,count=n)
                   for (m,c,b),n in modes.items()])
    if len(rows) < 2 or not all(math.isfinite(v) for row in rows for v in row[:4]):
        print(json.dumps(summary))
        raise SystemExit('Missing or invalid odometry')
    gaps = [b[0]-a0[0] for a0,b in zip(rows,rows[1:])]
    cuts = [0]+[i+1 for i,x in enumerate(gaps) if x<=0 or x>.2]+[len(rows)]
    z = [r[3] for r in rows]
    summary.update(frames=dict(Counter(r[4] for r in rows)), max_gap_s=max(gaps),
                   non_increasing=sum(d<=0 for d in gaps), segments=len(cuts)-1,
                   median_interval_s=statistics.median(gaps), last_z_world_m=z[-1],
                   z_range_m=[min(z),max(z)],ground_datum_m=a.ground_z,
                   last_height_above_datum_m=None if a.ground_z is None else z[-1]-a.ground_z)
    import tempfile
    root = Path.home()/'LJT_software'/'results'
    root.mkdir(exist_ok=True)
    out = Path(tempfile.mkdtemp(prefix='observe_',dir=str(root)))
    import csv
    with (out/'odom.csv').open('w',newline='') as f:
        w=csv.writer(f)
        w.writerow(['stamp_s','x_m','y_m','z_m','frame','segment'])
        for seg,(i,j) in enumerate(zip(cuts,cuts[1:])):
            w.writerows((*r,seg) for r in rows[i:j])
    print('RESULT_DIR='+str(out))
    report=json.dumps(summary,indent=2,allow_nan=False)
    print(report)
    (out/'summary.json').write_text(report)
    if len(cuts)>2 or set(summary['frames'])!={'world'}:
        print('WARNING: discontinuity or unexpected frame. Review individual segments.')


if __name__=='__main__':
    main()
