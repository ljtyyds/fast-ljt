#!/usr/bin/env python3
"""Terminal goals for the stock ROFLY planner. Never publishes control or FCU commands."""
import argparse
import csv
import fcntl
import json
import math
import os
import shlex
import sys
import tempfile
import threading
import time
from collections import deque
from pathlib import Path

import rosgraph
import rospy
from geometry_msgs.msg import Point, PoseStamped
from mapmsgs.msg import mapodom
from mavros_msgs.msg import State
from nav_msgs.msg import Odometry
from std_msgs.msg import Int32
from visualization_msgs.msg import Marker

now = time.monotonic
GOAL = '/move_base_simple/goal'
ALT = '/move_base_simple/from_odom_goal'
POINT, MARKER = '/cur_tar_pt', '/preview_goal_marker'
ODOM, STATE = '/Odometry_imu', '/mavros/state'
MAP, CTRL = '/tobe_grid/grid_map/mapodom', '/ctrl_state'
PLAN, ERR, TRAJ = '/planner_state', '/error_occurred', '/planning/traj'
CMD, OUT = '/setpoints_cmd', '/mavros/setpoint_raw/local'
PLANNER, POS, RC = '/global_planning_node', '/posctrl_node', '/goal_rc_node'
TRAJS, GRID, PRED = '/traj_server_node', '/tobe_grid', '/odom_frequency_conversion'
MODES = ('INIT','IDLE','PLANNING','ODOMPLANNING','CHANGING_GOAL','REPLAN','ERROR_REPLAN','EMERGENCY_STOP')
ERRORS = {1:'机体位于膨胀障碍内', 2:'目标点位于障碍内'}
TYPES = {ODOM:Odometry, STATE:State, CTRL:Int32, PLAN:Int32, ERR:Int32, MAP:mapodom}
CHAIN = {
    '/Odometry':('/laserMapping', PRED),
    '/cloud_registered':('/laserMapping', GRID),
    ODOM:(PRED, PLANNER, TRAJS, POS, GRID),
    MAP:(GRID, PLANNER), TRAJ:(PLANNER, TRAJS), CMD:(TRAJS, POS),
    PLAN:(PLANNER, POS), ERR:(PLANNER,), CTRL:(POS,), OUT:(POS,'/mavros'),
    STATE:('/mavros', POS)}
ROOT = Path(os.environ.get('LJT_SHUTTLE_RESULTS',Path.home()/'LJT_software'/'results'))
SESSION = ROOT/'goal_source.json'


def check(ok, text):
    if not ok:
        raise RuntimeError(text)


def exclusive():
    ROOT.mkdir(parents=True, exist_ok=True)
    fd=(ROOT/'switch.lock').open('a')
    try:
        fcntl.flock(fd,fcntl.LOCK_EX|fcntl.LOCK_NB)
    except BlockingIOError:
        raise RuntimeError('另一终端已占用会话，请先退出原终端')
    return fd


def graph():
    pubs, subs, _=rosgraph.Master(rospy.get_name()).getSystemState()
    return dict(pubs),dict(subs)


def check_graph(owner):
    pubs,subs=graph()
    for topic,(source,*receivers) in CHAIN.items():
        check(pubs.get(topic,[])==[source],f'{topic} 应仅由 {source} 发布，实测 {pubs.get(topic,[])}')
        missing=set(receivers)-set(subs.get(topic,[]))
        check(not missing,f'{topic} 缺少订阅 {missing}')
    check(PLANNER in subs.get(GOAL,[]),'规划器未订阅目标点')
    check(not pubs.get(ALT),f'另一规划入口已有发布者 {pubs.get(ALT,[])}')
    expected=[owner] if owner else []
    for t in (GOAL,POINT,MARKER):
        check(pubs.get(t,[])==expected,f'{t} 发布者冲突或缺失 {pubs.get(t,[])}，期望 {expected}')
    if owner!=RC:
        check(not any(RC in names for names in [*pubs.values(),*subs.values()]),'原厂设点节点仍在线')


def coords(p):
    return (p.x,p.y,p.z)


def pose(msg):
    q=msg.pose.pose.orientation
    p=coords(msg.pose.pose.position)
    v=coords(msg.twist.twist.linear)
    check(msg.header.frame_id=='world','里程计坐标系不是 world')
    check(all(math.isfinite(x) and abs(x)<1e4 for x in p+v),'位置或速度异常')
    check(abs(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w-1)<.02,'四元数异常')
    return p, math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z)), math.hypot(*v)


class Feed:
    def __init__(self):
        self.data={}
        self.maps=deque(maxlen=21)
        self.mutex=threading.RLock()
        self.armed_check=False
        self.fault=None
        self.last_warn=None
        self.ack=0
        self.tracking=0
        self.subs=[rospy.Subscriber(k,typ,self.receive,k,queue_size=20 if k in (PLAN,CTRL,ERR) else 3,
                                    buff_size=4194304,tcp_nodelay=True) for k,typ in TYPES.items()]

    def receive(self,m,k):
        with self.mutex:
            t=now()
            previous=self.data.get(k)
            try:
                if previous and self.armed_check and k in (PLAN,CTRL,STATE,MAP):
                    check(t-previous[0] < {PLAN:.5,CTRL:.2,STATE:2.5,MAP:1.}[k],
                          '话题超时 '+k)
                if k==ODOM:
                    value=pose(m)
                    stamp=m.header.stamp.to_sec()
                    if self.armed_check:
                        check(abs(value[0][2]-self.start_z)<=.40,'高度偏离起点超过 0.40 m')
                    if previous:
                        check(0<stamp-previous[2]<.2,'里程计时间不连续')
                    check(-.05<rospy.Time.now().to_sec()-stamp<.2,'里程计时间戳过期')
                elif k==MAP:
                    cloud=m.pointcloud
                    value=cloud.width*cloud.height
                    check(value>0 and cloud.point_step>=12 and len(cloud.data)>=value*cloud.point_step,
                          '地图点云为空或不完整')
                    self.maps.append(t)
                elif k==STATE:
                    value=(m.connected,m.armed,m.mode)
                else:
                    value=m.data
                self.data[k]=(t,value,stamp if k==ODOM else None)
                if k==PLAN and value in (2,5):
                    self.ack+=1
                if k==CTRL and value==2:
                    self.tracking+=1
                if self.armed_check:
                    if k==ERR and value:
                        raise RuntimeError(ERRORS.get(value,'规划错误 '+str(value)))
                    if k==PLAN:
                        check(value in (1,2,4,5),'规划器异常 '+str(value))
                    if k==STATE:
                        check(value==(True,True,'GUIDED'),'退出 GUIDED 或失去飞控连接')
                    if k==CTRL:
                        check(value in (1,2),'退出自动控制')
            except (RuntimeError,ValueError) as exc:
                self.data.pop(k,None)
                if self.armed_check:
                    self.fault=self.fault or str(exc)
                else:
                    self.last_warn=str(exc)

    def clear_fault(self):
        with self.mutex:
            self.fault=None
            self.last_warn=None
            self.data.pop(ERR,None)

    def snapshot(self,flight=True):
        with self.mutex:
            check(not self.fault,self.fault)
            for k,limit in [(ODOM,.2),(CTRL,.2),(PLAN,.5),(STATE,2.5),(MAP,1.)]:
                check(k in self.data and now()-self.data[k][0]<limit,'话题过期或缺失 '+k)
            check(len(self.maps)>=2 and self.maps[-1]-self.maps[-2]<1,'等待连续有效地图')
            d={k:v[1] for k,v in self.data.items()}
            check(d[STATE]==(True,flight,'GUIDED' if flight else 'ACRO'),
                  '需已解锁 GUIDED 悬停' if flight else '需已落地、上锁、ACRO')
            check(not d.get(ERR),ERRORS.get(d.get(ERR),'规划器报告异常'))
            check(d[PLAN] in (1,2,4,5),'规划器状态异常 '+str(d[PLAN]))
            check(d[CTRL] in ((1,2) if flight else (0,)),'控制状态不符 '+str(d[CTRL]))
            return d

    def status(self):
        with self.mutex:
            d={k:v[1] for k,v in self.data.items()}
            hz=(len(self.maps)-1)/max(.001,self.maps[-1]-self.maps[0]) if len(self.maps)>1 else 0
            if not self.maps or now()-self.maps[-1]>=1:
                hz=0
            state=d.get(STATE,('?', '?','?'))
            planner=d.get(PLAN,-1)
            p,yaw,v=d.get(ODOM,((math.nan,)*3,math.nan,math.nan))
            stale=[k for k,ttl in [(ODOM,.2),(CTRL,.2),(PLAN,.5),(MAP,1),(STATE,2.5)]
                   if k not in self.data or now()-self.data[k][0]>=ttl]
            return (f'{state[2]} connected={state[0]} armed={state[1]} ctrl={d.get(CTRL)} '
                    f'planner={MODES[planner] if 0<=planner<len(MODES) else planner} '
                    f'error={d.get(ERR,"暂无事件")} map={hz:.1f}Hz points={d.get(MAP,0)} '
                    f'XYZ={tuple(round(x,3) for x in p)} yaw={math.degrees(yaw):.1f}° v={v:.3f}m/s '
                    f'过期={stale} fault={self.fault} warn={self.last_warn}')


def options(distance,cycles,frame,pause,heading,yaw_mode):
    check(.5<=distance<=3 and 1<=cycles<=10 and .5<=pause<=5,'距离 0.5~3 m，周期 1~10，停顿 0.5~5 s')
    check(frame in ('body','world') and yaw_mode in ('hold','toward_goal') and math.isfinite(heading),
          '请检查方向、偏角或偏航模式')
    return argparse.Namespace(distance=distance,cycles=cycles,frame=frame,pause=pause,
                              heading=heading,yaw_mode=yaw_mode)


def endpoints(p,yaw,opt):
    theta=(yaw if opt.frame=='body' else 0.)+math.radians(opt.heading)
    b=(p[0]+opt.distance*math.cos(theta),p[1]+opt.distance*math.sin(theta),p[2])
    return (b,yaw if opt.yaw_mode=='hold' else theta),(p,yaw if opt.yaw_mode=='hold' else theta+math.pi)


def goal_message(point,yaw):
    m=PoseStamped()
    m.header.frame_id='world'
    m.header.stamp=rospy.Time.now()
    m.pose.position=Point(*point)
    m.pose.orientation.z=math.sin(yaw/2)
    m.pose.orientation.w=math.cos(yaw/2)
    return m

class Shuttle:
    def __init__(self,feed):
        self.feed=feed
        self.cancel=threading.Event()
        self.send_lock=threading.RLock()
        check_graph(None)
        self.dest=rospy.Publisher(GOAL,PoseStamped,queue_size=1,latch=False)
        self.point=rospy.Publisher(POINT,Point,queue_size=1)
        self.marker=rospy.Publisher(MARKER,Marker,queue_size=1)
        self.owner=rospy.get_name()
        self.last_graph=0.
        time.sleep(.5)
        self.audit()

    def audit(self):
        check_graph(self.owner)
        validate_session()
        check(self.dest.get_num_connections()>0,'规划目标无接收者')
        self.last_graph=now()

    def show(self,p,yaw):
        self.point.publish(Point(*p))
        m=Marker()
        m.header.frame_id='camera_init'
        m.header.stamp=rospy.Time.now()
        m.type,m.action=Marker.SPHERE,Marker.ADD
        m.pose=goal_message(p,yaw).pose
        m.scale.x=m.scale.y=m.scale.z=.5
        m.color.g=m.color.a=1.
        self.marker.publish(m)

    def stop(self):
        with self.send_lock:
            self.cancel.set()
        print('已取消后续目标。已发目标仍可能继续执行。',flush=True)

    def sample(self,z=None):
        check(not rospy.is_shutdown(),'ROS 已退出')
        if now()-self.last_graph>=.25:
            self.audit()
        d=self.feed.snapshot()
        p,yaw,speed=d[ODOM]
        if z is not None:
            check(abs(p[2]-z)<=.40,f'高度偏差 {p[2]-z:+.3f} m 超过 0.40 m')
        return d,p,yaw,speed

    def hover(self):
        self.audit()
        _,p0,_,_=self.sample()
        start=now()
        while True:
            check(not self.cancel.is_set(),'已取消')
            d,p,yaw,v=self.sample()
            drift=math.dist(p,p0)
            check(d[CTRL]==1 and d[PLAN]==1 and drift<.08,
                  f'起点未稳定 ctrl={d[CTRL]} planner={d[PLAN]} drift={drift:.3f} m')
            if now()-start>=1.2:
                return p,yaw
            time.sleep(.05)

    def send(self,target,yaw,counts):
        self.audit()
        with self.send_lock, self.feed.mutex:
            if self.cancel.is_set():
                return False
            d,p,_,_=self.sample(target[2])
            check(d[PLAN]==1 and d[CTRL]==1,'发送前控制器或规划器已离开空闲状态')
            check(counts==(self.feed.ack,self.feed.tracking),'规划器状态已变化，不重复设点')
            check(self.dest.get_num_connections()>0,'目标连接已中断')
            self.dest.publish(goal_message(target,yaw))
            self.show(target,yaw)
            print('已发目标',target,flush=True)
        return True

    def leg(self,cycle,side,target,yaw,pause,w):
        counts=(self.feed.ack,self.feed.tracking)
        start=now()
        if not self.send(target,yaw,counts):
            return False
        retries=0
        stable=anchor=None
        ack=False
        last=None
        while True:
            d,p,_,v=self.sample(target[2])
            t=now()
            dist=math.dist(p[:2],target[:2])
            dz=p[2]-target[2]
            pair=(d[PLAN],d[CTRL])
            if pair!=last:
                print(f'{cycle}/{side} planner={pair[0]} ctrl={pair[1]} xy={dist:.3f} dz={dz:+.3f}',flush=True)
                last=pair
            w.writerow([rospy.Time.now().to_sec(),t-start,cycle,side,*target,*p,dist,dz,v,*pair,d.get(ERR,''),retries])
            check(t-start<20.,'单程超过 20 s，停止后续目标')
            ack=ack or counts!=(self.feed.ack,self.feed.tracking)
            if not ack and t-start>=1.5*(retries+1):
                if self.cancel.is_set():
                    return False
                check(retries==0 and pair==(1,1) and d.get(ERR,0)==0,'未收到规划响应')
                if not self.send(target,yaw,counts):
                    return False
                retries+=1
            if ack and self.feed.tracking!=counts[1] and pair==(1,1) and dist<=.35 and v<.25:
                if stable is None:
                    stable,anchor=t,p
                elif math.dist(p,anchor)>=.08:
                    stable,anchor=t,p
                elif t-stable>=pause:
                    return True
            else:
                stable=anchor=None
            time.sleep(max(.001,.05-(now()-t)))

    def execute(self,opt):
        f=self.feed
        with f.mutex:
            f.clear_fault()
            f.start_z=f.snapshot()[ODOM][0][2]
            f.armed_check=True
        try:
            p,yaw=self.hover()
            f.start_z=p[2]
            goals=endpoints(p,yaw,opt)
            out=Path(tempfile.mkdtemp(dir=str(ROOT),prefix='shuttle_'))
            print('日志',out/'log.csv','A',p,'B',goals[0][0],flush=True)
            with (out/'log.csv').open('w',newline='',buffering=1) as stream:
                w=csv.writer(stream)
                w.writerow('stamp elapsed cycle leg tx ty tz x y z xy_error dz speed planner ctrl error retries'.split())
                for cycle in range(1,opt.cycles+1):
                    for side,(target,angle) in zip(('B','A'),goals):
                        if self.cancel.is_set() or not self.leg(cycle,side,target,angle,opt.pause,w):
                            return False
            print('往复完成，已观察到端点停稳。',flush=True)
            return True
        finally:
            with f.mutex:
                f.armed_check=False


def validate_session():
    check(SESSION.is_file(),'缺少地面切换记录。请在地面使用启动脚本。')
    info=json.loads(SESSION.read_text())
    check(info['run']==rospy.get_param('/run_id'),'ROS 已重启，请在地面重新确认')
    master=rosgraph.Master(rospy.get_name())
    check(all(master.lookupNode(k)==v for k,v in info['nodes'].items()),'核心节点已重启，请落地复查')


def cli():
    parser=argparse.ArgumentParser()
    parser.add_argument('--distance',type=float,default=2.)
    parser.add_argument('--cycles',type=int,default=1)
    parser.add_argument('--pause',type=float,default=1.5)
    parser.add_argument('--heading-deg',type=float,default=0.)
    parser.add_argument('--frame',choices=['body','world'],default='body')
    parser.add_argument('--yaw-mode',choices=['hold','toward_goal'],default='hold')
    parser.add_argument('--watch',action='store_true')
    a=parser.parse_args(rospy.myargv()[1:])
    check(rosgraph.is_master_online(),'ROS Master 未运行')
    rospy.init_node('ljt_goal_shuttle',anonymous=True,disable_signals=True,disable_rosout=True)
    feed=Feed()
    if a.watch:
        while not rospy.is_shutdown():
            print(feed.status(),flush=True)
            time.sleep(.25)
        return
    check(not rospy.get_param('/use_sim_time',False),'实机入口不接受仿真时钟')
    lock=exclusive()
    validate_session()
    app=Shuttle(feed)
    worker=None
    def busy():
        return worker is not None and worker.is_alive()
    def work(opt):
        try:
            app.execute(opt)
        except Exception as exc:
            print('任务终止，停止后续设点，已发目标仍可能执行。',exc,flush=True)
    print('status | preview [米] [body|world] | go [米] [次数] [body|world] | stop | quit')
    print('go 将发送真实目标。stop 只取消后续目标。',flush=True)
    while not rospy.is_shutdown():
        try:
            words=shlex.split(input('shuttle> '))
            if not words:
                continue
            cmd,*args=words
            if cmd=='status':
                print(feed.status())
                app.audit()
                continue
            if cmd in ('stop','quit'):
                if busy():
                    app.stop()
                if cmd=='quit':
                    break
                continue
            check(not busy(),'已有任务，请勿重复提交')
            check(cmd in ('preview','go'),'未知命令')
            frame=args.pop() if args and args[-1] in ('world','body') else a.frame
            check(len(args)<=(2 if cmd=='go' else 1),'参数过多')
            opt=options(float(args[0]) if args else a.distance,int(args[1]) if len(args)>1 else a.cycles,
                        frame,a.pause,a.heading_deg,a.yaw_mode)
            validate_session()
            app.audit()
            if cmd=='preview':
                check(ODOM in feed.data and now()-feed.data[ODOM][0]<.2,
                      '无有效定位')
                p,yaw,_=feed.data[ODOM][1]
                b,angle=endpoints(p,yaw,opt)[0]
                print('仅预览 A',p,'B',b)
                app.show(b,angle)
            else:
                app.cancel.clear()
                worker=threading.Thread(target=work,args=(opt,))
                worker.start()
        except KeyboardInterrupt:
            if busy():
                app.stop()
            else:
                break
        except EOFError:
            app.stop()
            break
        except Exception as exc:
            print('未执行',exc,flush=True)
    if busy():
        worker.join()


if __name__=='__main__':
    try:
        cli()
    except KeyboardInterrupt:
        pass
    except Exception as exc:
        sys.exit('STOP '+str(exc))

