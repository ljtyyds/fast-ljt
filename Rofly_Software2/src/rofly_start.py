import subprocess
import time
import os
import psutil

# 定义节点名称和对应的launch文件和路径
nodes = {
    "/mavros": ("mavros", "apm.launch", "/opt/ros/noetic"),
    "/livox_lidar_publisher2": ("livox_ros_driver2", "msg_MID360.launch", "/home/fast/livox_ws/devel"),
    "/laserMapping": ("fast_lio", "mapping_mid360.launch", "/home/fast/Rofly_Software2/devel"),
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

cpu_affinity_map = {
    "/laserMapping": [1, 2, 3, 4, 5, 6, 7],
    "/mavros": [1, 2, 3, 4, 5, 6, 7],
    "/livox_lidar_publisher2": [1, 2, 3, 4, 5, 6, 7],
    "/odom_frequency_conversion": [1, 2, 3, 4, 5, 6, 7],
    "/global_planning_node": [1, 2, 3, 4, 5, 6, 7],
    "/tobe_grid": [1, 2, 3, 4, 5, 6, 7],
    "/traj_server_node": [1, 2, 3, 4, 5, 6, 7],
    "/goal_rc_node": [1, 2, 3, 4, 5, 6, 7],
    "/posctrl_node": [1, 2, 3, 4, 5, 6, 7],
    "/forward/usb_cam": [0],
    "/down/usb_cam": [0],
    "/rviz_text_node": [1, 2, 3, 4, 5, 6, 7],
    "/system_monitor_node": [1, 2, 3, 4, 5, 6, 7],
    "/usb_handler": [1, 2, 3, 4, 5, 6, 7],
    "/cpu_monitor": [1, 2, 3, 4, 5, 6, 7],
    "/TargetPointZ": [1, 2, 3, 4, 5, 6, 7],
    "/headless_vis_node": [1, 2, 3, 4, 5, 6, 7],
    "/bird_eye": [1, 2, 3, 4, 5, 6, 7],
    "/emergency_response": [1, 2, 3, 4, 5, 6, 7],
    "/mode_trans_node": [1, 2, 3, 4, 5, 6, 7],
    "/rofly_monitor_node": [1, 2, 3, 4, 5, 6, 7]
}

running_processes = []  # 存储所有运行的节点进程

def grant_permissions():
    """为 /dev/tty* 设备赋予可执行权限"""
    try:
        print("Granting execute permissions to /dev/tty*...")
        command = "sudo chmod a+rw /dev/tty*"
        subprocess.run(command, shell=True, check=True)
        print("Permissions granted successfully.")
    except subprocess.CalledProcessError as e:
        print(f"Failed to grant permissions: {e}")
        print("Please ensure your user has sudo privileges or configure NOPASSWD in /etc/sudoers.")
        exit(1)

def start_roscore():
    """启动roscore"""
    try:
        print("Starting roscore...")
        roscore = subprocess.Popen(["roscore"], stderr=subprocess.STDOUT)
        time.sleep(2)  # 等待roscore完全启动
        return roscore
    except Exception as e:
        print(f"Error starting roscore: {e}")
        return None

def start_node_with_source(node_name, pkg_name, launch_file, path):
    """通过source命令和roslaunch命令启动单个节点"""
    while True:
        print(f"Starting node {node_name} with {launch_file}...")
        if node_name == "/global_planning_node":
            command = f"source {path}/setup.bash && roslaunch {pkg_name} {launch_file} >> planner_record.txt"
        else:
            command = f"source {path}/setup.bash && roslaunch {pkg_name} {launch_file}"
        # print({command})
        process = subprocess.Popen(["bash", "-c", command], stderr=subprocess.STDOUT)
        time.sleep(2)  # 等待节点初始化

        if process.poll() is None:  # 进程还在运行，说明成功
            print(f"Node {node_name} started successfully.")
            running_processes.append(process)

            # 检查并设置 CPU 亲和性
            # time.sleep(1)
            if node_name in cpu_affinity_map:
                set_node_cpu_affinity(node_name, cpu_affinity_map[node_name])

            return process
        else:
            print(f"Node {node_name} failed to start. Retrying...")
            process.terminate()
            time.sleep(1)

def set_node_cpu_affinity(node_name, cpu_ids):
    """将特定ROS节点的进程绑定到特定CPU集合，失败时每秒重试"""
    while True:
        try:
            # 获取所有相关进程
            rosnode_list_cmd = f"rosnode list | grep {node_name.split('/')[-1]}"
            rosnode_output = subprocess.run(
                ["bash", "-c", rosnode_list_cmd],
                stdout=subprocess.PIPE,
                text=True
            ).stdout.strip()

            if not rosnode_output:
                print(f"Node {node_name} not found. Retrying in 1 second...")
                time.sleep(1)
                continue

            rosnode_name = rosnode_output.split('\n')[0]
            rosnode_info_cmd = f"rosnode info {rosnode_name} | grep 'Pid:' | awk '{{print $2}}'"
            pid_output = subprocess.run(
                ["bash", "-c", rosnode_info_cmd],
                stdout=subprocess.PIPE,
                text=True
            ).stdout.strip()

            if pid_output.isdigit():
                target_pid = int(pid_output)
                os.sched_setaffinity(target_pid, set(cpu_ids))
                print(f"Node {node_name} (PID: {target_pid}) successfully bound to CPUs {cpu_ids}.")
                break  # 成功设置后跳出循环
            else:
                print(f"Failed to retrieve PID for {node_name}. Retrying in 1 second...")
        except Exception as e:
            print(f"Error setting CPU affinity for {node_name}: {e}. Retrying in 1 second...")
        time.sleep(1)

def start_all_nodes():
    """启动所有节点"""
    results = {}
    for node_name, (pkg_name, launch_file, path) in nodes.items():
        process = start_node_with_source(node_name, pkg_name, launch_file, path)
        results[node_name] = process
    return results

def start_bag_record():
    """运行bag.sh脚本，并在后台执行"""
    try:
        print("Starting bag recording script in background...")
        subprocess.Popen(["bash", "/home/fast/Rofly_Software2/src/bag.sh"])
        print("Bag recording started in background.")
    except Exception as e:
        print(f"Error running bag.sh: {e}")

def start_web_rviz():
    """运行bag.sh脚本"""
    try:
        print("Starting web_rviz...")
        subprocess.run(["bash", "/home/fast/Rofly_Software2/src/web_rviz.sh"], check=True)
        print("web_rviz started.")
    except subprocess.CalledProcessError as e:
        print(f"Error running web_rviz.sh: {e}")

if __name__ == "__main__":
    # 为 /dev/tty* 设备赋予权限
    grant_permissions()

    # 启动roscore
    roscore = start_roscore()
    if not roscore:
        print("Failed to start roscore. Exiting.")
        exit(1)

    try:
        # 启动所有节点
        node_processes = start_all_nodes()

        # 运行web_rviz
        start_web_rviz()
        # 所有节点成功启动后，运行bag.sh
        start_bag_record()

        print("Press Ctrl+C to stop all processes.")
        while True:
            time.sleep(1)  # 保持主进程运行

    except KeyboardInterrupt:
        print("Shutting down...")
    finally:
        # 关闭所有节点
        for process in running_processes:
            if process and process.poll() is None:
                process.terminate()
        # 关闭roscore
        if roscore:
            roscore.terminate()
        print("All processes terminated.")
