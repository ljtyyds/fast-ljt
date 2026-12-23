#!/usr/bin/env python3
"""Optional utility to inspect status, stop /goal_rc_node, or restore stock RC goal pointing."""
import argparse
import subprocess
import sys
import tempfile
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from goal_shuttle import (GOAL, MAVROS, RC, ROOT, Feed, check, check_chain, check_graph,
                          exclusive, graph, rc_online, rosgraph, rospy, stop_goal_rc_if_running)


def launch_rc():
    with tempfile.NamedTemporaryFile(dir=str(ROOT), prefix='restore_rc_', suffix='.log', delete=False) as log:
        proc = subprocess.Popen(['roslaunch', 'goal_rc', 'goal_rc.launch'], stdout=log, stderr=subprocess.STDOUT,
                                stdin=subprocess.DEVNULL, start_new_session=True)
    for _ in range(80):
        check(proc.poll() is None, '恢复失败，请检查 ' + log.name)
        time.sleep(.1)
        try:
            check_graph(RC)
            return
        except RuntimeError:
            continue
    raise RuntimeError('未确认遥控设点恢复，请检查 ' + log.name)


def select(action):
    check(rosgraph.is_master_online(), 'ROS Master 离线')
    rospy.init_node('ljt_source_check', anonymous=True, disable_rosout=True)
    feed = Feed()
    feed.wait_ready(timeout=3.0)
    pubs, _ = graph()
    sources = pubs.get(GOAL, [])
    print('目标发布者:', sources, '|', feed.status(), flush=True)
    if action == 'status':
        try:
            check_chain()
            non_mavros = [n for n in sources if n != MAVROS]
            if non_mavros not in ([], [RC]):
                print('未就绪：当前目标源被其他节点占用:', non_mavros, flush=True)
            else:
                feed.snapshot(flight=None)
                print('就绪：原厂 9 模块与定位/建图正常；无需关停原厂栈，手飞切 GUIDED 后直接执行 shuttle.sh go 即可。', flush=True)
        except Exception as exc:
            extra = f'（最近告警: {feed.last_warn}）' if feed.last_warn else ''
            print('未就绪（请先确认定位/建图正常，若 FAST-LIO 发散请重启原厂程序）:', exc, extra, flush=True)
        return
    lock = exclusive()
    check(not rospy.get_param('/use_sim_time', False), '不支持仿真时钟')
    if action == 'demo':
        stop_goal_rc_if_running(feed)
        check_graph(None)
        print('GOAL SOURCE READY | 已停用 /goal_rc_node，原厂其余全部模块保持在线。')
        return
    if rc_online():
        print('原厂遥控设点 /goal_rc_node 已在线，无需恢复。')
        return
    feed.snapshot(flight=False)
    check_graph(None)
    launch_rc()
    print('RC RESTORED | 已恢复原厂遥控设点 /goal_rc_node。')


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('action', choices=['status', 'demo', 'restore'])
    try:
        select(parser.parse_args().action)
    except (Exception, KeyboardInterrupt) as exc:
        sys.exit('STOP: ' + str(exc))
