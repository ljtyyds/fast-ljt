#!/usr/bin/env python3
"""Terminal goals for the stock ROFLY 9-module planner stack.
Never modifies vendor files, never restarts MAVROS/planner/posctrl,
and never arms, takes off, lands or changes FCU mode.
"""
import argparse
import csv
import fcntl
import math
import os
import shlex
import sys
import tempfile
import threading
import time
import xmlrpc.client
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
MAVROS = '/mavros'
RC_BINARY = Path('/home/fast/Rofly_Software2/devel/lib/goal_rc/goal_rc_node')
MODES = ('INIT', 'IDLE', 'PLANNING', 'ODOMPLANNING', 'CHANGING_GOAL', 'REPLAN', 'ERROR_REPLAN', 'EMERGENCY_STOP')
ERRORS = {1: '机体位于膨胀障碍内', 2: '目标点位于障碍内'}
TYPES = {ODOM: Odometry, STATE: State, CTRL: Int32, PLAN: Int32, ERR: Int32, MAP: mapodom}
CHAIN = {
    '/Odometry': ('/laserMapping', PRED),
    '/cloud_registered': ('/laserMapping', GRID),
    ODOM: (PRED, PLANNER, TRAJS, POS, GRID),
    MAP: (GRID, PLANNER),
    TRAJ: (PLANNER, TRAJS),
    CMD: (TRAJS, POS),
    PLAN: (PLANNER, POS),
    ERR: (PLANNER,),
    CTRL: (POS,),
    OUT: (POS, MAVROS),
    STATE: (MAVROS, POS),
}
CORE_NODES = sorted({v[0] for v in CHAIN.values()})
ROOT = Path(os.environ.get('LJT_SHUTTLE_RESULTS', Path.home() / 'LJT_software' / 'results'))
SESSION = ROOT / 'goal_source.json'


def check(ok, text):
    if not ok:
        raise RuntimeError(text)


def exclusive():
    ROOT.mkdir(parents=True, exist_ok=True)
    fd = (ROOT / 'switch.lock').open('a')
    try:
        fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        raise RuntimeError('另一终端已占用会话，请先退出原终端')
    return fd


def graph():
    pubs, subs, _ = rosgraph.Master(rospy.get_name()).getSystemState()
    return dict(pubs), dict(subs)


def check_chain(pubs=None, subs=None):
    if pubs is None or subs is None:
        pubs, subs = graph()
    for topic, (source, *receivers) in CHAIN.items():
        check(pubs.get(topic, []) == [source], f'{topic} 应仅由 {source} 发布，实测 {pubs.get(topic, [])}')
        missing = set(receivers) - set(subs.get(topic, []))
        check(not missing, f'{topic} 缺少订阅 {missing}')
    check(PLANNER in subs.get(GOAL, []), '规划器未订阅目标点')
    check(not pubs.get(ALT), f'另一规划入口已有发布者 {pubs.get(ALT, [])}')
    return pubs, subs


def check_graph(owner):
    pubs, subs = check_chain()
    expected = [owner] if owner else []
    # Allow silent stock /mavros (guided_target plugin) to coexist on /move_base_simple/goal.
    # Runtime rogue-goal subscription in Shuttle guards against any unexpected message.
    goal_pubs = [n for n in pubs.get(GOAL, []) if n != MAVROS]
    check(goal_pubs == expected, f'{GOAL} 存在冲突发布者 {pubs.get(GOAL, [])}，期望 {expected}（允许静默 /mavros）')
    for t in (POINT, MARKER):
        check(pubs.get(t, []) == expected, f'{t} 发布者冲突或缺失 {pubs.get(t, [])}，期望 {expected}')
    if owner != RC:
        check(not any(RC in names for names in [*pubs.values(), *subs.values()]), '原厂设点节点 /goal_rc_node 仍在线')


def snapshot_core_uris():
    master = rosgraph.Master(rospy.get_name())
    return {n: master.lookupNode(n) for n in CORE_NODES}


def verify_core_uris(uris):
    master = rosgraph.Master(rospy.get_name())
    check(all(master.lookupNode(k) == v for k, v in uris.items()), '原厂核心节点发生重启或掉线，已停止后续目标')


def rc_online(pubs=None, subs=None):
    if pubs is None or subs is None:
        pubs, subs = graph()
    return any(RC in names for names in [*pubs.values(), *subs.values()])


def stop_goal_rc_if_running(feed=None):
    """Gracefully stop ONLY /goal_rc_node while leaving all other vendor nodes intact."""
    pubs, subs = check_chain()
    if not rc_online(pubs, subs):
        return False
    if feed is not None:
        d = feed.snapshot(flight=None)
        check(d[PLAN] == 1 and d[CTRL] in (0, 1),
              f'规划器/控制器正忙 (planner={d[PLAN]}, ctrl={d[CTRL]})，请在悬停或地面空闲时再停用遥控设点')
    master = rosgraph.Master(rospy.get_name())
    service = xmlrpc.client.ServerProxy(master.lookupNode(RC))
    code, _, pid = service.getPid(rospy.get_name())
    proc = Path('/proc') / str(pid)
    check(code == 1 and (proc / 'exe').resolve() == RC_BINARY.resolve(), '原厂 /goal_rc_node 进程路径不匹配')
    service.shutdown(rospy.get_name(), 'Terminal shuttle took over goal publishing')
    for _ in range(60):
        time.sleep(.08)
        if not proc.exists() and not rc_online():
            print('[已自动停用 /goal_rc_node，原厂其余全部节点保持原样运行]', flush=True)
            return True
    raise RuntimeError('/goal_rc_node 未完全退出，已取消执行')


def coords(p):
    return (p.x, p.y, p.z)


def pose(msg):
    q = msg.pose.pose.orientation
    p = coords(msg.pose.pose.position)
    v = coords(msg.twist.twist.linear)
    check(msg.header.frame_id == 'world', '里程计坐标系不是 world')
    check(all(math.isfinite(x) and abs(x) < 1e4 for x in p + v), '位置或速度异常')
    check(abs(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w - 1) < .02, '四元数异常')
    return p, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)), math.hypot(*v)


class Feed:
    def __init__(self):
        self.data = {}
        self.maps = deque(maxlen=21)
        self.mutex = threading.RLock()
        self.armed_check = False
        self.fault = None
        self.last_warn = None
        self.ack = 0
        self.tracking = 0
        self.subs = [rospy.Subscriber(k, typ, self.receive, k, queue_size=20 if k in (PLAN, CTRL, ERR) else 3,
                                      buff_size=4194304, tcp_nodelay=True) for k, typ in TYPES.items()]

    def receive(self, m, k):
        with self.mutex:
            t = now()
            previous = self.data.get(k)
            try:
                if previous and self.armed_check and k in (PLAN, CTRL, STATE, MAP):
                    check(t - previous[0] < {PLAN: .5, CTRL: .2, STATE: 2.5, MAP: 1.}[k], '话题超时 ' + k)
                if k == ODOM:
                    value = pose(m)
                    stamp = m.header.stamp.to_sec()
                    if self.armed_check:
                        check(abs(value[0][2] - self.start_z) <= .40, '高度偏离起点超过 0.40 m')
                    if previous:
                        check(0 < stamp - previous[2] < .2, '里程计时间不连续')
                    check(-.05 < rospy.Time.now().to_sec() - stamp < .2, '里程计时间戳过期')
                elif k == MAP:
                    cloud = m.pointcloud
                    value = cloud.width * cloud.height
                    check(value > 0 and cloud.point_step >= 12 and len(cloud.data) >= value * cloud.point_step,
                          '地图点云为空或不完整')
                    self.maps.append(t)
                elif k == STATE:
                    value = (m.connected, m.armed, m.mode)
                else:
                    value = m.data
                self.data[k] = (t, value, stamp if k == ODOM else None)
                if k == PLAN and value in (2, 5):
                    self.ack += 1
                if k == CTRL and value == 2:
                    self.tracking += 1
                if self.armed_check:
                    if k == ERR and value:
                        raise RuntimeError(ERRORS.get(value, '规划错误 ' + str(value)))
                    if k == PLAN:
                        check(value in (1, 2, 4, 5), '规划器异常 ' + str(value))
                    if k == STATE:
                        check(value == (True, True, 'GUIDED'), '退出 GUIDED 或失去飞控连接')
                    if k == CTRL:
                        check(value in (1, 2), '退出自动控制')
            except (RuntimeError, ValueError) as exc:
                self.data.pop(k, None)
                if self.armed_check:
                    self.fault = self.fault or str(exc)
                else:
                    self.last_warn = str(exc)

    def clear_fault(self):
        with self.mutex:
            self.fault = None
            self.last_warn = None
            self.data.pop(ERR, None)

    def wait_ready(self, timeout=3.0):
        deadline = now() + timeout
        while now() < deadline and not rospy.is_shutdown():
            with self.mutex:
                t = now()
                ok = all(k in self.data and t - self.data[k][0] < lim
                         for k, lim in [(ODOM, .2), (CTRL, .2), (PLAN, .5), (STATE, 2.5), (MAP, 1.)])
                if ok and len(self.maps) >= 2 and self.maps[-1] - self.maps[-2] < 1.:
                    return True
            time.sleep(.05)
        return False

    def snapshot(self, flight=True):
        """flight=True: require armed GUIDED; flight=False: require disarmed ACRO; flight=None: either."""
        with self.mutex:
            check(not self.fault, self.fault)
            for k, limit in [(ODOM, .2), (CTRL, .2), (PLAN, .5), (STATE, 2.5), (MAP, 1.)]:
                check(k in self.data and now() - self.data[k][0] < limit, '话题过期或缺失 ' + k)
            check(len(self.maps) >= 2 and self.maps[-1] - self.maps[-2] < 1, '等待连续有效地图')
            d = {k: v[1] for k, v in self.data.items()}
            if flight is True:
                check(d[STATE] == (True, True, 'GUIDED'), '需已解锁并处于 GUIDED 自动模式')
                check(d[CTRL] in (1, 2), '控制状态不符 ' + str(d[CTRL]))
            elif flight is False:
                check(d[STATE] == (True, False, 'ACRO'), '需已落地、上锁、ACRO')
                check(d[CTRL] == 0, '控制状态不符 ' + str(d[CTRL]))
            else:
                check(d[STATE][0], '飞控未连接')
            check(not d.get(ERR), ERRORS.get(d.get(ERR), '规划器报告异常'))
            check(d[PLAN] in (1, 2, 4, 5), '规划器状态异常 ' + str(d[PLAN]))
            return d

    def status(self):
        with self.mutex:
            d = {k: v[1] for k, v in self.data.items()}
            hz = (len(self.maps) - 1) / max(.001, self.maps[-1] - self.maps[0]) if len(self.maps) > 1 else 0
            if not self.maps or now() - self.maps[-1] >= 1:
                hz = 0
            state = d.get(STATE, ('?', '?', '?'))
            planner = d.get(PLAN, -1)
            p, yaw, v = d.get(ODOM, ((math.nan,) * 3, math.nan, math.nan))
            stale = [k for k, ttl in [(ODOM, .2), (CTRL, .2), (PLAN, .5), (MAP, 1), (STATE, 2.5)]
                     if k not in self.data or now() - self.data[k][0] >= ttl]
            return (f'{state[2]} connected={state[0]} armed={state[1]} ctrl={d.get(CTRL)} '
                    f'planner={MODES[planner] if 0 <= planner < len(MODES) else planner} '
                    f'error={d.get(ERR, "暂无事件")} map={hz:.1f}Hz points={d.get(MAP, 0)} '
                    f'XYZ={tuple(round(x, 3) for x in p)} yaw={math.degrees(yaw):.1f}° v={v:.3f}m/s '
                    f'过期={stale} fault={self.fault} warn={self.last_warn}')


def options(distance, cycles, frame, pause, heading, yaw_mode):
    check(.5 <= distance <= 3 and 1 <= cycles <= 10 and .5 <= pause <= 5, '距离 0.5~3 m，周期 1~10，停顿 0.5~5 s')
    check(frame in ('body', 'world') and yaw_mode in ('hold', 'toward_goal') and math.isfinite(heading),
          '请检查方向、偏角或偏航模式')
    return argparse.Namespace(distance=distance, cycles=cycles, frame=frame, pause=pause,
                              heading=heading, yaw_mode=yaw_mode)


def endpoints(p, yaw, opt):
    theta = (yaw if opt.frame == 'body' else 0.) + math.radians(opt.heading)
    b = (p[0] + opt.distance * math.cos(theta), p[1] + opt.distance * math.sin(theta), p[2])
    return (b, yaw if opt.yaw_mode == 'hold' else theta), (p, yaw if opt.yaw_mode == 'hold' else theta + math.pi)


def goal_message(point, yaw):
    m = PoseStamped()
    m.header.frame_id = 'world'
    m.header.stamp = rospy.Time.now()
    m.pose.position = Point(*point)
    m.pose.orientation.z = math.sin(yaw / 2)
    m.pose.orientation.w = math.cos(yaw / 2)
    return m


def _goal_sig(msg):
    p = msg.pose.position
    return (round(msg.header.stamp.to_sec(), 4), round(p.x, 3), round(p.y, 3), round(p.z, 3))


class Shuttle:
    def __init__(self, feed):
        self.feed = feed
        self.cancel = threading.Event()
        self.send_lock = threading.RLock()
        self._own_goals = deque(maxlen=32)
        self._core_uris = snapshot_core_uris()
        check_graph(None)
        self.dest = rospy.Publisher(GOAL, PoseStamped, queue_size=1, latch=False)
        self.point = rospy.Publisher(POINT, Point, queue_size=1)
        self.marker = rospy.Publisher(MARKER, Marker, queue_size=1)
        self._goal_watch = rospy.Subscriber(GOAL, PoseStamped, self._on_goal_seen, queue_size=10, tcp_nodelay=True)
        self.owner = rospy.get_name()
        self.last_graph = 0.
        deadline = now() + 3.0
        while now() < deadline and not self.planner_connected():
            time.sleep(.05)
        self.audit()

    def planner_connected(self):
        conns = getattr(getattr(self.dest, 'impl', None), 'connections', None)
        if conns is not None:
            return any(getattr(c, 'endpoint_id', None) == PLANNER for c in conns)
        return self.dest.get_num_connections() >= 2

    def close(self):
        for obj in (self._goal_watch, self.dest, self.point, self.marker):
            try:
                obj.unregister()
            except Exception:
                pass

    def _on_goal_seen(self, msg):
        sig = _goal_sig(msg)
        with self.send_lock:
            if sig in self._own_goals:
                return
        # Unexpected external goal published on /move_base_simple/goal (e.g., from MAVROS/GCS).
        with self.feed.mutex:
            reason = f'检测到外部注入目标点 ({sig[1]:.2f},{sig[2]:.2f},{sig[3]:.2f})，已中止后续任务'
            if self.feed.armed_check:
                self.feed.fault = self.feed.fault or reason
            else:
                self.feed.last_warn = reason

    def audit(self):
        check_graph(self.owner)
        verify_core_uris(self._core_uris)
        check(self.planner_connected(), '规划器 /global_planning_node 尚未建立目标点连接')
        self.last_graph = now()

    def show(self, p, yaw):
        self.point.publish(Point(*p))
        m = Marker()
        m.header.frame_id = 'camera_init'
        m.header.stamp = rospy.Time.now()
        m.type, m.action = Marker.SPHERE, Marker.ADD
        m.pose = goal_message(p, yaw).pose
        m.scale.x = m.scale.y = m.scale.z = .5
        m.color.g = m.color.a = 1.
        self.marker.publish(m)

    def stop(self):
        with self.send_lock:
            self.cancel.set()
        print('已取消后续目标。已发目标仍可能继续执行（如需立即接管请拨回 ACRO）。', flush=True)

    def sample(self, z=None):
        check(not rospy.is_shutdown(), 'ROS 已退出')
        if now() - self.last_graph >= .25:
            self.audit()
        d = self.feed.snapshot(flight=True)
        p, yaw, speed = d[ODOM]
        if z is not None:
            check(abs(p[2] - z) <= .40, f'高度偏差 {p[2] - z:+.3f} m 超过 0.40 m')
        return d, p, yaw, speed

    def hover(self, dwell=0.8):
        self.audit()
        _, p0, _, _ = self.sample()
        start = now()
        while True:
            check(not self.cancel.is_set(), '已取消')
            d, p, yaw, v = self.sample()
            drift = math.dist(p, p0)
            check(d[CTRL] == 1 and d[PLAN] == 1 and drift < .08,
                  f'起点未稳定 ctrl={d[CTRL]} planner={d[PLAN]} drift={drift:.3f} m')
            if now() - start >= dwell:
                return p, yaw
            time.sleep(.05)

    def send(self, target, yaw, counts):
        self.audit()
        with self.send_lock, self.feed.mutex:
            if self.cancel.is_set():
                return False
            d, p, _, _ = self.sample(target[2])
            check(d[PLAN] == 1 and d[CTRL] == 1, '发送前控制器或规划器已离开空闲状态')
            check(counts == (self.feed.ack, self.feed.tracking), '规划器状态已变化，不重复设点')
            check(self.planner_connected(), '目标连接已中断')
            msg = goal_message(target, yaw)
            self._own_goals.append(_goal_sig(msg))
            self.dest.publish(msg)
            self.show(target, yaw)
            print(f'已发目标 ({target[0]:.3f}, {target[1]:.3f}, {target[2]:.3f})', flush=True)
        return True

    def leg(self, cycle, side, target, yaw, pause, w):
        counts = (self.feed.ack, self.feed.tracking)
        start = now()
        if not self.send(target, yaw, counts):
            return False
        retries = 0
        stable = anchor = None
        ack = False
        last = None
        while True:
            d, p, _, v = self.sample(target[2])
            t = now()
            dist = math.dist(p[:2], target[:2])
            dz = p[2] - target[2]
            pair = (d[PLAN], d[CTRL])
            if pair != last:
                print(f'第{cycle}圈/{side} planner={MODES[pair[0]] if 0<=pair[0]<len(MODES) else pair[0]} '
                      f'ctrl={pair[1]} xy={dist:.3f}m dz={dz:+.3f}m', flush=True)
                last = pair
            w.writerow([rospy.Time.now().to_sec(), t - start, cycle, side, *target, *p, dist, dz, v, *pair, d.get(ERR, ''), retries])
            check(t - start < 20., '单程超过 20 s，停止后续目标')
            ack = ack or counts != (self.feed.ack, self.feed.tracking)
            if not ack and t - start >= 1.5 * (retries + 1):
                if self.cancel.is_set():
                    return False
                check(retries == 0 and pair == (1, 1) and d.get(ERR, 0) == 0, '未收到规划响应')
                if not self.send(target, yaw, counts):
                    return False
                retries += 1
            if ack and self.feed.tracking != counts[1] and pair == (1, 1) and dist <= .35 and v < .25:
                if stable is None:
                    stable, anchor = t, p
                elif math.dist(p, anchor) >= .08:
                    stable, anchor = t, p
                elif t - stable >= pause:
                    return True
            else:
                stable = anchor = None
            time.sleep(max(.001, .05 - (now() - t)))

    def execute(self, opt, dwell=0.8):
        f = self.feed
        with f.mutex:
            f.clear_fault()
            f.start_z = f.snapshot(flight=True)[ODOM][0][2]
            f.armed_check = True
        try:
            p, yaw = self.hover(dwell=dwell)
            f.start_z = p[2]
            goals = endpoints(p, yaw, opt)
            out = Path(tempfile.mkdtemp(dir=str(ROOT), prefix='shuttle_'))
            print(f'日志: {out / "log.csv"}', flush=True)
            with (out / 'log.csv').open('w', newline='', buffering=1) as stream:
                w = csv.writer(stream)
                w.writerow('stamp elapsed cycle leg tx ty tz x y z xy_error dz speed planner ctrl error retries'.split())
                for cycle in range(1, opt.cycles + 1):
                    for side, (target, angle) in zip(('B', 'A'), goals):
                        if self.cancel.is_set() or not self.leg(cycle, side, target, angle, opt.pause, w):
                            return False
            print('往复完成，无人机已在原点悬停。请飞手拨回 ACRO 手动降落。', flush=True)
            return True
        finally:
            with f.mutex:
                f.armed_check = False


def print_preview_box(feed, p, yaw, opt, b):
    print('=' * 56)
    print(f'状态: {feed.status()}')
    print(f'参数: 距离={opt.distance:.2f} m | 往复={opt.cycles} 次 | 方向={opt.frame}({opt.heading:+.1f}°) | '
          f'停顿={opt.pause:.1f} s | 偏航={opt.yaw_mode}')
    print(f'起点 A: ({p[0]:.3f}, {p[1]:.3f}, {p[2]:.3f})  [锁定当前高度 Z={p[2]:.3f} m]')
    print(f'终点 B: ({b[0]:.3f}, {b[1]:.3f}, {b[2]:.3f})  [已推送至 GUI 绿色球预览]')
    print('=' * 56, flush=True)


def parse_pos_args(pos_args, defaults, allow_cycles=True):
    args = list(pos_args)
    frame = args.pop() if args and args[-1] in ('world', 'body') else defaults.frame
    check(len(args) <= (2 if allow_cycles else 1), '位置参数过多，用法: [距离m] [往复次数] [body|world]')
    dist = float(args[0]) if args else defaults.distance
    cycles = int(args[1]) if (allow_cycles and len(args) > 1) else defaults.cycles
    return options(dist, cycles, frame, defaults.pause, defaults.heading_deg, defaults.yaw_mode)


def confirm_and_run(app, feed, opt):
    app.audit()
    d = feed.snapshot(flight=True)
    check(d[PLAN] == 1 and d[CTRL] == 1, f'请先确认 GUIDED 原地稳悬 (planner={d[PLAN]}, ctrl={d[CTRL]})')
    p, yaw, _ = d[ODOM]
    b, angle = endpoints(p, yaw, opt)[0]
    app.show(b, angle)
    print_preview_box(feed, p, yaw, opt, b)
    ans = input('核对起终点与净空无误后，按 Enter 直接开飞（输入其他字符或 Ctrl+C 取消）: ')
    if ans != '':
        print('已取消，未发送任何飞行目标。', flush=True)
        return False
    app.cancel.clear()
    err = []

    def work():
        try:
            app.execute(opt)
        except Exception as exc:
            err.append(exc)
            print('任务终止，已停止后续设点（已发目标仍可能继续执行，必要时请拨回 ACRO 接管）:', exc, flush=True)

    worker = threading.Thread(target=work)
    worker.start()
    try:
        while worker.is_alive():
            worker.join(.1)
    except KeyboardInterrupt:
        app.stop()
        worker.join()
    return not err


def cli():
    parser = argparse.ArgumentParser()
    parser.add_argument('mode', nargs='?', default='go', choices=['go', 'console', 'preview', 'watch', 'status'])
    parser.add_argument('extra', nargs='*')
    parser.add_argument('--distance', type=float, default=2.0)
    parser.add_argument('--cycles', type=int, default=1)
    parser.add_argument('--pause', type=float, default=1.5)
    parser.add_argument('--heading-deg', type=float, default=0.0)
    parser.add_argument('--frame', choices=['body', 'world'], default='body')
    parser.add_argument('--yaw-mode', choices=['hold', 'toward_goal'], default='hold')
    parser.add_argument('--watch', action='store_true')
    a = parser.parse_args(rospy.myargv()[1:])
    mode = 'watch' if a.watch else a.mode
    check(rosgraph.is_master_online(), 'ROS Master 未运行')
    rospy.init_node('ljt_goal_shuttle', anonymous=True, disable_signals=True, disable_rosout=True)
    feed = Feed()
    if mode == 'watch':
        while not rospy.is_shutdown():
            print(feed.status(), flush=True)
            time.sleep(.25)
        return
    feed.wait_ready(timeout=3.0)
    if mode == 'status':
        pubs, _ = graph()
        print('目标发布者:', pubs.get(GOAL, []), '|', feed.status(), flush=True)
        try:
            check_chain()
            feed.snapshot(flight=None)
            print('就绪：原厂 9 模块与定位/建图正常；无需关停原厂栈，手飞切 GUIDED 后直接执行 shuttle.sh go 即可。', flush=True)
        except Exception as exc:
            extra = f'（最近告警: {feed.last_warn}）' if feed.last_warn else ''
            print('未就绪（请先确认定位/建图正常，若 FAST-LIO 发散请重启原厂程序）:', exc, extra, flush=True)
        return
    if mode == 'preview':
        opt = parse_pos_args(a.extra, a, allow_cycles=False)
        check(ODOM in feed.data and now() - feed.data[ODOM][0] < .2, '无有效定位')
        p, yaw, _ = feed.data[ODOM][1]
        b, _ = endpoints(p, yaw, opt)[0]
        print(f'只读预览 | 方向={opt.frame}({opt.heading:+.1f}°) | 距离={opt.distance:.2f}m | '
              f'A=({p[0]:.3f},{p[1]:.3f},{p[2]:.3f}) -> B=({b[0]:.3f},{b[1]:.3f},{b[2]:.3f})', flush=True)
        return

    check(not rospy.get_param('/use_sim_time', False), '实机入口不接受仿真时钟')
    lock = exclusive()
    check_chain()

    if mode == 'go':
        opt = parse_pos_args(a.extra, a, allow_cycles=True)
        feed.snapshot(flight=True)
        stop_goal_rc_if_running(feed)
        app = Shuttle(feed)
        try:
            confirm_and_run(app, feed, opt)
        finally:
            app.close()
        return

    # Interactive console mode: auto-stops /goal_rc_node once, allows repeated Enter-confirmed `go`.
    stop_goal_rc_if_running(feed)
    app = Shuttle(feed)
    print('命令: status | preview [米] [body|world] | go [米] [次数] [body|world] | quit')
    print('提示: 输入 go 后会自动打印 A/B 起终点并预览绿球，按一下 Enter 即开始执行。', flush=True)
    try:
        while not rospy.is_shutdown():
            try:
                words = shlex.split(input('shuttle> '))
                if not words:
                    continue
                cmd, *args = words
                if cmd == 'status':
                    print(feed.status())
                    app.audit()
                    continue
                if cmd == 'quit':
                    break
                check(cmd in ('preview', 'go'), '未知命令')
                opt = parse_pos_args(args, a, allow_cycles=(cmd == 'go'))
                if cmd == 'preview':
                    check(ODOM in feed.data and now() - feed.data[ODOM][0] < .2, '无有效定位')
                    p, yaw, _ = feed.data[ODOM][1]
                    b, angle = endpoints(p, yaw, opt)[0]
                    app.show(b, angle)
                    print_preview_box(feed, p, yaw, opt, b)
                else:
                    confirm_and_run(app, feed, opt)
            except KeyboardInterrupt:
                break
            except EOFError:
                break
            except Exception as exc:
                print('未执行:', exc, flush=True)
    finally:
        app.close()


if __name__ == '__main__':
    try:
        cli()
    except KeyboardInterrupt:
        pass
    except Exception as exc:
        sys.exit('STOP: ' + str(exc))
