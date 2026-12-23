#!/usr/bin/env python3
"""Only change the ROS goal source while disarmed. Keep vendor flight stack intact."""
import argparse
import json
import math
import subprocess
import sys
import tempfile
import time
import xmlrpc.client
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parent))
from goal_shuttle import (CHAIN, CTRL, GOAL, MAP, ODOM, PLAN, RC, ROOT, SESSION, STATE,
                          Feed, State, check, check_graph, exclusive, graph, now, rosgraph, rospy)

BINARY=Path('/home/fast/Rofly_Software2/devel/lib/goal_rc/goal_rc_node')


def ground(feed):
    start=now()
    ref=None
    while now()-start<1.2:
        data=feed.snapshot(flight=False)
        check(data[PLAN]==1 and data[CTRL]==0,'地面需 IDLE、手动控制')
        p=data[ODOM][0]
        ref=ref or p
        check(math.dist(ref,p)<.08,'机体未静止')
        time.sleep(.04)
    m=rospy.wait_for_message(STATE,State,timeout=3)
    check(m.connected and not m.armed and m.mode=='ACRO' and
          abs((rospy.Time.now()-m.header.stamp).to_sec())<2.,'需已连接、未解锁、ACRO')
    feed.snapshot(flight=False)


def launch_rc():
    with tempfile.NamedTemporaryFile(dir=str(ROOT),prefix='restore_rc_',suffix='.log',delete=False) as log:
        proc=subprocess.Popen(['roslaunch','goal_rc','goal_rc.launch'],stdout=log,stderr=subprocess.STDOUT,
                              stdin=subprocess.DEVNULL,start_new_session=True)
    for _ in range(80):
        check(proc.poll() is None,'恢复失败，请检查 '+log.name)
        time.sleep(.1)
        try:
            check_graph(RC)
            return
        except RuntimeError:
            continue
    raise RuntimeError('未确认遥控设点恢复，请检查 '+log.name)


def select(action):
    check(rosgraph.is_master_online(),'ROS Master 离线')
    rospy.init_node('ljt_source_check',anonymous=True,disable_rosout=True)
    master=rosgraph.Master(rospy.get_name())
    feed=Feed()
    time.sleep(2.3)
    pubs,_=graph()
    sources=pubs.get(GOAL,[])
    print('目标发布者',sources,'|',feed.status(),flush=True)
    if action=='status':
        if '/mavros' in sources:
            print('冲突：需使用冷启动入口隔离 MAVROS 目标话题。')
        return
    lock=exclusive()
    check(not rospy.get_param('/use_sim_time',False),'不支持仿真时钟')
    check('/mavros' not in sources,'MAVROS 同时发布目标。禁止热切换，请使用冷启动入口 boot。')
    check(sources in ([],[RC]),'存在其他目标源，请先 quit 退出交互终端')
    old=RC if sources else None
    check_graph(old)
    if action=='restore' and old:
        if SESSION.exists():
            SESSION.unlink()
        print('原厂遥控设点已在线')
        return
    ground(feed)
    token='GROUND' if action=='demo' else 'RESTORE'
    check(input('确认已落地、静止、上锁、ACRO，输入 '+token+' 确认切换设点源：').strip()==token,'取消')
    ground(feed)
    check_graph(old)
    if action=='restore':
        launch_rc()
        if SESSION.exists():
            SESSION.unlink()
        print('RC RESTORED')
        return
    if old:
        service=xmlrpc.client.ServerProxy(master.lookupNode(RC))
        code,_,pid=service.getPid(rospy.get_name())
        proc=Path('/proc')/str(pid)
        check(code==1 and (proc/'exe').resolve()==BINARY.resolve(),'原厂 goal_rc 进程路径不匹配')
        feed.snapshot(flight=False)
        service.shutdown(rospy.get_name(),'Ground operator selected terminal goal source')
        for _ in range(60):
            time.sleep(.1)
            if not proc.exists() and not graph()[0].get(GOAL):
                break
        else:
            raise RuntimeError('设点源未完全退出，保持上锁')
    check_graph(None)
    feed.snapshot(flight=False)
    info={'run':rospy.get_param('/run_id'),
          'nodes':{n:master.lookupNode(n) for n in sorted({v[0] for v in CHAIN.values()})}}
    tmp=SESSION.with_suffix('.tmp')
    tmp.write_text(json.dumps(info))
    tmp.replace(SESSION)
    print('GOAL SOURCE READY | 已停用遥控设点，未发送目标。')


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('action',choices=['status','demo','restore'])
    try:
        select(parser.parse_args().action)
    except (Exception,KeyboardInterrupt) as exc:
        sys.exit('STOP '+str(exc)+'。未确认切换成功，请保持上锁并检查 status。')
