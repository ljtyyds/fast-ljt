#!/usr/bin/env python3
"""Operator-only alternative to a cold vendor boot. No hot restart."""
import importlib.util
from pathlib import Path
import os
import tempfile
import fcntl
import sys
import time
import psutil
import rosgraph

base=Path('/home/fast/Rofly_Software2/src')
launch=Path('/home/fast/LJT_software/src/ljt_trajectory_demo/launch/mavros_goal_isolated.launch')


def precheck():
    if rosgraph.is_master_online() or os.environ.get('ROS_MASTER_URI','').rstrip('/') not in (
            'http://localhost:11311','http://127.0.0.1:11311'):
        sys.exit('仅本地冷启动。已有 Master 或地址不匹配，未改动运行中的系统。')
    for proc in psutil.process_iter(['name','cmdline']):
        args=proc.info['cmdline'] or []
        if (proc.info['name'] in ('rosmaster','mavros_node','posctrl_node','goal_rc_node') or
                any(Path(x).name in ('rofly_start.py','rofly_start_parallel.py') for x in args)):
            sys.exit('检测到已有厂家服务，拒绝重复启动。')
    if not os.access('/dev/ttyACM0',os.R_OK|os.W_OK):
        sys.exit('MAVROS 串口未就绪或当前账户无访问权限')


def main():
    automatic=sys.argv[1:]==['--if-needed']
    if automatic and rosgraph.is_master_online():
        return
    precheck()
    results=Path.home()/'LJT_software/results'
    results.mkdir(exist_ok=True)
    lock=(results/'cold_boot.lock').open('a')
    fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
    spec=importlib.util.spec_from_file_location('vendor',base/'rofly_start_parallel.py')
    vendor=importlib.util.module_from_spec(spec)
    spec.loader.exec_module(vendor)
    if vendor.nodes.get('/mavros')!=('mavros','apm.launch','/opt/ros/noetic') or not launch.exists():
        sys.exit('厂商启动项不匹配，拒绝启动')
    if input('仅限原厂全栈尚未启动、已落地上锁。输入 BOOT 启动设备：').strip()!='BOOT':
        return
    precheck()
    # Use the vendor start functions and CPU bindings. No changes to vendor files.
    vendor.nodes['/mavros']=('ljt_trajectory_demo',launch.name,'/home/fast/LJT_software/devel')
    # Keep the hardware stack independent of the console and VS Code disconnects.
    work=Path(tempfile.mkdtemp(prefix='stock_stack_',dir=str(results)))
    print('启动日志',work/'boot.log',flush=True)
    child=os.fork()
    if child:
        for _ in range(180):
            pid,status=os.waitpid(child,os.WNOHANG)
            if pid:
                sys.exit('启动器已退出，请检查启动日志')
            if (work/'ready').is_file():
                print('原厂模块已启动，MAVROS 目标输出已隔离。')
                return
            time.sleep(.5)
        sys.exit('启动未在 90 秒内完成。保持上锁，检查启动日志。后台进程可能仍在启动。')
    os.setsid()
    os.chdir(work)
    with open(os.devnull,'r') as inp, (work/'boot.log').open('a') as stream:
        os.dup2(inp.fileno(),0)
        os.dup2(stream.fileno(),1)
        os.dup2(stream.fileno(),2)
    core=vendor.start_roscore()
    try:
        time.sleep(2)
        if core.poll() is not None:
            sys.exit('ROS Master 未启动')
        vendor.start_all_nodes_except_laser()
        vendor.start_node_with_source('/laserMapping',*vendor.laser_mapping_node['/laserMapping'])
        (work/'ready').touch()
        print('核心栈已启动。',flush=True)
        while core.poll() is None:
            time.sleep(1)
    except KeyboardInterrupt:
        pass
    finally:
        for proc in vendor.running_processes:
            if proc.poll() is None:
                proc.terminate()
        if core.poll() is None:
            core.terminate()


if __name__=='__main__':
    main()
