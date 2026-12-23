#!/usr/bin/env python3
"""Loopback-only test of the installed ROFLY posctrl binary. No vehicle interface."""
import csv
import json
import math
import os
import statistics
import socket
import sys
import time
from pathlib import Path

import rospy
from mavros_msgs.msg import PositionTarget, State
from nav_msgs.msg import Odometry
from quadrotor_msgs.msg import PositionCommand
from std_msgs.msg import Int32

DURATION = 10.0
HEIGHT_M = 1.0


def curve(shape, t):
    u = min(1., max(0., t / DURATION))
    a = 2 * math.pi * (10*u**3 - 15*u**4 + 6*u**5)
    x = 0.25 * (1 - math.cos(a))
    if shape == 'line':
        return x, 0., HEIGHT_M
    if shape == 'circle':
        return x, 0.25 * math.sin(a), HEIGHT_M
    if shape == 'eight':
        return 0.32 * math.sin(a), 0.16 * math.sin(2*a), HEIGHT_M
    raise ValueError(shape)


def command(shape, t):
    h = .002
    cmd = PositionCommand()
    cmd.header.stamp = rospy.Time.now()
    cmd.header.frame_id = 'world'
    cmd.trajectory_flag = PositionCommand.TRAJECTORY_STATUS_READY
    cmd.trajectory_id = 1
    for key, b, p, f in zip('xyz', curve(shape, t-h), curve(shape, t), curve(shape, t+h)):
        setattr(cmd.position, key, p)
        setattr(cmd.velocity, key, (f-b)/(2*h))
        setattr(cmd.acceleration, key, (f-2*p+b)/h**2)
    return cmd


def simulate(shape, out):
    if (os.environ.get('ROS_MASTER_URI') != 'http://127.0.0.1:21457'
            or list(socket.if_nameindex()) != [(1, 'lo')]
            or os.readlink('/proc/self/ns/net') == os.environ.get('PARENT_NET', os.readlink('/proc/self/ns/net'))):
        raise RuntimeError('Requires run_sim.sh and an isolated network namespace')
    rospy.init_node('ljt_simulator', disable_rosout=True)
    last = {}
    def accept(msg, name):
        last[name] = (time.monotonic(), msg)
    subscribers = [rospy.Subscriber('/ljt_sim/'+key, typ, accept, key, queue_size=1)
                   for key, typ in [('ctrl', Int32), ('target', PositionTarget)]]
    state, odom, ref, hb = [rospy.Publisher('/ljt_sim/'+key, typ, queue_size=1)
                            for key, typ in [('state', State), ('odom', Odometry),
                                             ('reference', PositionCommand), ('heartbeat', Int32)]]
    limit = time.monotonic() + 6
    while not all(x.get_num_connections() for x in subscribers+[state, odom, ref, hb]):
        if time.monotonic() > limit:
            raise RuntimeError('posctrl connections missing')
        time.sleep(.03)
    topics = dict(rospy.get_published_topics())
    if any(k != '/rosout' and k != '/rosout_agg' and not k.startswith('/ljt_sim/') for k in topics):
        raise RuntimeError('Unexpected topic in isolated graph')
    (out/'topics.json').write_text(json.dumps(topics, indent=2))
    pose = Odometry()
    pose.header.frame_id = 'world'
    pose.pose.pose.orientation.w = 1.
    p = pose.pose.pose.position
    p.z = HEIGHT_M
    v = pose.twist.twist.linear
    rows, transitions = [], []
    phase = 'manual'
    begin = prev = phase_start = time.monotonic()
    while not rospy.is_shutdown():
        now = time.monotonic()
        dt, prev = min(.04, now-prev), now
        age = now-phase_start
        if now-begin > 22 or (phase != 'track' and age > 3):
            raise RuntimeError('Timed out during '+phase)
        if 'ctrl' not in last or 'target' not in last:
            time.sleep(.01)
            continue
        tc, ctrl = last['ctrl']
        tt, target = last['target']
        mode = ctrl.data
        if now-min(tc, tt) > .3:
            raise RuntimeError('Stale controller output')
        if not transitions or mode != transitions[-1]:
            transitions.append(mode)
        state.publish(State(connected=True, armed=False, mode='MANUAL' if phase=='manual' else 'GUIDED'))
        pose.header.stamp = rospy.Time.now()
        odom.publish(pose)
        if phase in ('acquire', 'track'):
            ref.publish(command(shape, age if phase=='track' else 0.))
            hb.publish(Int32(data=1))
        if phase == 'manual' and mode == 0 and age > .35:
            phase, phase_start = 'hover', now
        elif phase == 'hover' and mode == 1 and age > .35:
            phase, phase_start = 'acquire', now
        elif phase == 'acquire' and mode == 2 and target.type_mask == 0:
            phase, phase_start = 'track', now
        elif phase == 'track':
            if mode != 2 or target.type_mask != 0:
                raise RuntimeError('Unexpected loss of simulated tracking')
            # Illustrative second-order point mass. No estimator or autopilot model.
            for key in 'xyz':
                q, speed = getattr(p, key), getattr(v, key)
                acc = 12*(getattr(target.position, key)-q) + 5*(getattr(target.velocity, key)-speed)
                speed += max(-1., min(1., acc))*dt
                setattr(v, key, speed)
                setattr(p, key, q + speed*dt)
            xyz = curve(shape, age)
            rows.append((age, *xyz, p.x, p.y, p.z, math.dist(xyz, (p.x,p.y,p.z)), mode))
            if age >= DURATION + 1.:
                phase, phase_start = 'drop_heartbeat', now
        elif phase == 'drop_heartbeat':
            # Keep sending the final reference to isolate the heartbeat timeout.
            ref.publish(command(shape, DURATION))
            if mode == 1:
                break
        time.sleep(.01)
    if transitions != [0,1,2,1] or len(rows) < 200:
        raise RuntimeError('Incomplete run: '+str(transitions))
    with (out/'trajectory.csv').open('w', newline='') as f:
        w = csv.writer(f)
        w.writerow('t_s ref_x ref_y ref_z sim_x sim_y sim_z error_m ctrl_state'.split())
        w.writerows(rows)
    errors = [r[7] for r in rows]
    report = dict(source='isolated_simulation', shape=shape, height_m=HEIGHT_M, states=transitions, samples=len(rows),
                  rmse_m=math.sqrt(statistics.mean(e*e for e in errors)), max_m=max(errors),
                  final_m=errors[-1], heartbeat_drop_to_hover_s=age)
    (out/'summary.json').write_text(json.dumps(report, indent=2))
    print(json.dumps(report), flush=True)
    if report['max_m'] >= .2 or report['final_m'] >= .03:
        raise RuntimeError('Model regression limit exceeded')
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    t, x, y, _, sx, sy, _, e, _ = zip(*rows)
    fig, axes = plt.subplots(1, 2, figsize=(10, 3.8), constrained_layout=True)
    fig.suptitle('ROFLY   /   '+shape+'   /   Isolated simulation', weight='bold')
    ax, err = axes
    if shape == 'line':
        ax.plot(t, x, '--', color='#183855', label='Reference')
        ax.plot(t, sx, color='#009585', label='Point mass')
        ax.set(xlabel='Time (s)', ylabel='X (m)')
    else:
        ax.plot(x, y, '--', color='#183855', label='Reference')
        ax.plot(sx, sy, color='#009585', label='Point mass')
        ax.set(xlabel='X (m)', ylabel='Y (m)')
        ax.set_aspect('equal', 'datalim')
    ax.legend(frameon=False)
    err.plot(t, [100*z for z in e], color='#b95a32')
    err.set(xlabel='Time (s)', ylabel='Position error (cm)', ylim=(0,None))
    for panel in axes:
        panel.grid(alpha=.2)
    fig.savefig(str(out/'trajectory.png'), dpi=140)
    plt.close(fig)


if __name__ == '__main__':
    simulate(sys.argv[1], Path(sys.argv[2]))
