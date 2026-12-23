import subprocess
import time
import os
import psutil
import threading

# 所有需要启动的 ROS 节点（除/laserMapping）：
nodes = {
    "/mavros": ("mavros", "apm.launch", "/opt/ros/noetic"),
    "/livox_lidar_publisher2": ("livox_ros_driver2", "msg_MID360.launch", "/home/fast/livox_ws/devel"),
    "/odom_frequency_conversion": ("odom_frequency_conversion", "odom_frequency_conversion.launch", "/home/fast/Rofly_Software2/devel"),
    "/global_planning_node": ("gcopter", "global_planning.launch", "/home/fast/Rofly_Software2/devel"),
    "/traj_server_node": ("gcopter", "traj.launch", "/home/fast/Rofly_Software2/devel"),
    "/tobe_grid": ("raycast", "raycast.launch", "/home/fast/Rofly_Software2/devel"),
    "/goal_rc_node": ("goal_rc", "goal_rc.launch", "/home/fast/Rofly_Software2/devel"),
    "/posctrl_node": ("posctrl", "posctrl.launch", "/home/fast/Rofly_Software2/devel"),
    "/forward/usb_cam": ("usb_cam", "usb_cam_forward.launch", "/home/fast/Rofly_Software2/devel"),
    "/down/usb_cam": ("usb_cam", "usb_cam_down.launch", "/home/fast/Rofly_Software2/devel"),
    "/rviz_text_node": ("rviz_text", "rviz_text.launch", "/home/fast/Rofly_Software2/devel"),
    "/system_monitor_node": ("system_monitor", "system_monitor.launch", "/home/fast/Rofly_Software2/devel"),
    "/usb_handler": ("usb_handler", "usb_handler.launch", "/home/fast/Rofly_Software2/devel"),
    "/headless_vis_node": ("headless_vis", "headless_vis.launch", "/home/fast/Rofly_Software2/devel"),
    "/cpu_monitor": ("cpu_monitor", "cpu_monitor.launch", "/home/fast/Rofly_Software2/devel"),
    "/TargetPointZ": ("fast_lio", "targetPointZ.launch", "/home/fast/Rofly_Software2/devel"),
    "/bird_eye": ("fast_lio", "pc_clip.launch", "/home/fast/Rofly_Software2/devel"),
    "/emergency_response": ("fast_lio", "emer_test.launch", "/home/fast/Rofly_Software2/devel"),
    "/mode_trans_node": ("mode_trans", "mode_trans.launch", "/home/fast/Rofly_Software2/devel"),
    "/rofly_monitor_node": ("rofly_monitor", "rofly_monitor.launch", "/home/fast/Rofly_Software2/devel")
}

# 单独最后启动的节点：/laserMapping
laser_mapping_node = {
    "/laserMapping": ("fast_lio", "mapping_mid360.launch", "/home/fast/Rofly_Software2/devel")
}

# 每个节点对应的 CPU 核绑定
cpu_affinity_map = {
    "/mavros": [1,2,3,4,5,6,7],
    "/livox_lidar_publisher2": [1,2,3,4,5,6,7],
    "/odom_frequency_conversion": [1,2,3,4,5,6,7],
    "/global_planning_node": [1,2,3,4,5,6,7],
    "/tobe_grid": [1,2,3,4,5,6,7],
    "/traj_server_node": [1,2,3,4,5,6,7],
    "/goal_rc_node": [1,2,3,4,5,6,7],
    "/posctrl_node": [1,2,3,4,5,6,7],
    "/forward/usb_cam": [0],
    "/down/usb_cam": [0],
    "/rviz_text_node": [1,2,3,4,5,6,7],
    "/system_monitor_node": [1,2,3,4,5,6,7],
    "/usb_handler": [1,2,3,4,5,6,7],
    "/cpu_monitor": [1,2,3,4,5,6,7],
    "/TargetPointZ": [1,2,3,4,5,6,7],
    "/headless_vis_node": [1,2,3,4,5,6,7],
    "/bird_eye": [1,2,3,4,5,6,7],
    "/emergency_response": [1,2,3,4,5,6,7],
    "/mode_trans_node": [1,2,3,4,5,6,7],
    "/rofly_monitor_node": [1,2,3,4,5,6,7],
    "/laserMapping": [1,2,3,4,5,6,7]
}

# 所有已启动的子进程记录，方便退出时统一清理
running_processes = []

# 设置串口设备权限
def grant_permissions():
    subprocess.run("sudo chmod a+rw /dev/tty*", shell=True)

# 启动 roscore
def start_roscore():
    return subprocess.Popen(["roscore"])

# 启动某个 ROS 节点（含 source 操作），并附带失败重试机制
def start_node_with_source(node_name, pkg_name, launch_file, path, silent=True):
    while True:
        print(f"[启动中] {node_name}")
        command = f"source {path}/setup.bash && roslaunch {pkg_name} {launch_file}"
        if node_name == "/global_planning_node":
            command += " >> planner_record.txt"

        if silent:
            process = subprocess.Popen(["bash", "-c", command],
                                       stdout=subprocess.DEVNULL,
                                       stderr=subprocess.DEVNULL)
        else:
            process = subprocess.Popen(["bash", "-c", command])

        time.sleep(2)
        if process.poll() is None:
            try:
                if node_name in cpu_affinity_map:
                    set_node_cpu_affinity(node_name, cpu_affinity_map[node_name])
                print(f"[成功] {node_name} 已启动")
                running_processes.append(process)
                return process
            except Exception as e:
                print(f"[重启节点] {node_name} 绑定 CPU 连续失败：{e}")
                process.terminate()
                process.wait()
                time.sleep(1)
        else:
            print(f"[失败] {node_name} 启动失败，重试中...")
            process.terminate()
            time.sleep(1)


# 设置进程的 CPU 亲和性（绑定到指定核）
def set_node_cpu_affinity(node_name, cpu_ids, max_retries=10):
    for attempt in range(1, max_retries + 1):
        try:
            cmd = f"rosnode list | grep {node_name.split('/')[-1]}"
            rosnode_output = subprocess.run(["bash", "-c", cmd], stdout=subprocess.PIPE, text=True).stdout.strip()
            if not rosnode_output:
                raise RuntimeError("未找到 ROS 节点名")
            rosnode_name = rosnode_output.split('\n')[0]

            pid_cmd = f"rosnode info {rosnode_name} | grep 'Pid:' | awk '{{print $2}}'"
            pid_output = subprocess.run(["bash", "-c", pid_cmd], stdout=subprocess.PIPE, text=True).stdout.strip()
            if pid_output.isdigit():
                os.sched_setaffinity(int(pid_output), set(cpu_ids))
                print(f"[绑定成功] {node_name} → CPU {cpu_ids}")
                return  # 成功返回
            else:
                raise RuntimeError("未获取到 PID")

        except Exception as e:
            print(f"[CPU绑定失败] 第 {attempt}/{max_retries} 次尝试：{e}")
            time.sleep(1)

    # 若循环结束仍失败，抛出异常
    raise RuntimeError(f"[CPU绑定失败] {node_name} 连续失败 {max_retries} 次")



# 多线程方式并行启动节点（通过字典 result_dict 回传）
def start_node_thread(node_name, pkg_name, launch_file, path, result_dict):
    process = start_node_with_source(node_name, pkg_name, launch_file, path)
    result_dict[node_name] = process

# 并行启动除 laserMapping 外的所有节点
def start_all_nodes_except_laser():
    threads = []
    results = {}
    for node_name, (pkg, launch, path) in nodes.items():
        t = threading.Thread(target=start_node_thread, args=(node_name, pkg, launch, path, results))
        t.start()
        threads.append(t)
    for t in threads:
        t.join()  # 等待所有线程完成
    return results

# 启动 laserMapping 节点，随后启动 web_rviz 和 bag 录制
def start_laser_mapping_and_followups():
    node_name = "/laserMapping"
    pkg, launch, path = laser_mapping_node[node_name]
    start_node_with_source(node_name, pkg, launch, path)
    start_web_rviz()
    start_bag_record()

# 启动 bag.sh 脚本（录制数据）
def start_bag_record():
    print("[启动] bag.sh")
    subprocess.Popen(["bash", "/home/fast/Rofly_Software2/src/bag.sh"])

# 启动可视化脚本 web_rviz.sh
def start_web_rviz():
    print("[启动] web_rviz.sh")
    subprocess.run(["bash", "/home/fast/Rofly_Software2/src/web_rviz.sh"], check=True)

def is_process_running(name):
    """检测是否有进程包含给定名称"""
    for proc in psutil.process_iter(attrs=['name', 'cmdline']):
        try:
            if name in proc.info['name'] or any(name in arg for arg in proc.info['cmdline']):
                return True
        except (psutil.NoSuchProcess, psutil.AccessDenied):
            continue
    return False

def monitor_sunshine_process(script_path="/home/fast/Rofly_Software2/src/sunshine.sh"):
    def check_loop():
        while True:
            if not is_process_running("sunshine"):
                print("[监控] 未检测到 sunshine 进程，尝试启动...")
                # 使用 gnome-terminal 启动一个终端窗口，并运行脚本
                subprocess.Popen([
                    "gnome-terminal", "--",
                    "bash", "-c", f"bash {script_path}; exec bash"
                ])
            else:
                print("[监控] sunshine 正常运行中。")
            time.sleep(10)
    
    monitor_thread = threading.Thread(target=check_loop, daemon=True)
    monitor_thread.start()

# 主执行流程
if __name__ == "__main__":
    grant_permissions()           # 开放串口权限
    roscore = start_roscore()     # 启动 roscore
    time.sleep(2)                 # 等待 roscore 完全启动
    try:
        start_all_nodes_except_laser()     # 并行启动所有主要节点
        start_laser_mapping_and_followups()  # 等待完成后启动 /laserMapping，再启动后续脚本
        monitor_sunshine_process()  # 启动 sunshine 监控线程
        print("所有节点启动完成，按 Ctrl+C 退出。")
        while True:
            time.sleep(1)
    except KeyboardInterrupt:
        print("用户中断，终止所有节点...")
    finally:
        for proc in running_processes:
            if proc and proc.poll() is None:
                proc.terminate()
        if roscore:
            roscore.terminate()
