# ROFLY 当前高度 2 m 水平往复

工程目录为 `/home/fast/LJT_software/src/ljt_trajectory_demo`，使用 ROS 1 Noetic。命令在已连接 Jetson 的 VS Code 终端中执行。入口只在输入 `go` 时下发飞行目标。飞手负责起降、模式切换、接管和现场判断。

## 一、入口与启动条件

只读检查可以直接复制下行。它不切换节点，不发目标。

```bash
bash /home/fast/LJT_software/src/ljt_trajectory_demo/shuttle.sh status
```

运行隔离测试用下行。使用独立 ROS Master 和只有回环接口的 Linux 网络命名空间，不连接真实飞控。请在地面空闲时测试。

```bash
bash /home/fast/LJT_software/src/ljt_trajectory_demo/shuttle.sh test
```

实机终端的一键入口如下。开始前飞机须已落地、上锁、静止，现场操作员应确认处于 ACRO 空地模式。首次地面验证先拆桨，确认定位、地图、遥控器、应急接管、方向以及参考高度均符合当前现场条件。

```bash
bash /home/fast/LJT_software/src/ljt_trajectory_demo/shuttle.sh start
```

- 原厂桌面登录会通过 `/etc/xdg/autostart/myapp.desktop` 自动启动原厂栈。检查发现 `/goal_rc_node` 和 `/mavros` 均向 `/move_base_simple/goal` 注册。若 status 出现两者，start 会拒绝，原有进程不变。不能靠重复 start、停止单个 goal_rc 或重启整机消除冲突。
- 双发布者情况下，在地面上锁且确认能安全关闭整套软件后，先按现场原厂停机流程正常结束原有 START 启动会话，等待其 ROS Master 和各节点完全退出。不要在飞行中动这些进程。无法确认时只运行 status 和 test。
- 没有运行中的 ROS Master 时，start 会提示输入 `BOOT`。它调用厂家并行启动器的核心节点和 CPU 绑定函数，在内存中仅替换 MAVROS 的 launch 入口。单独将 MAVROS 的目标输出重映射到 `/ljt_isolated/mavros_goal`，保留串口和飞控反馈。使用现有串口权限，不调全局 chmod，不改原厂文件或开机自启。保留核心节点及 GUI 节点，未额外调用原厂的 bag、web_rviz 与 sunshine 辅助启动脚本。后台启动日志位于 `~/LJT_software/results/stock_stack_*/boot.log`。后台启动等待超时时禁止重复启动，先看日志和 status。
- 已有兼容栈时，跳过 BOOT。程序验证实际发布者、订阅者、有效地图、状态和静止条件，提示时输入 `GROUND`。只向路径与 PID 均通过核验的原厂 `/goal_rc_node` 请求关闭，再次检查无人抢占后进入 `shuttle>`。不切换或重映射 posctrl。未收到 GROUND 提示或看到 STOP 时保持上锁。
- 会话使用文件锁、ROS run_id 和核心节点 URI，不设 600 秒过期。若在地面退出了交互终端但尚未恢复遥控设点，使用 `bash /home/fast/LJT_software/src/ljt_trajectory_demo/shuttle.sh console` 重新进入。核心节点重启后在地面重新核查。
- 旧版 `ground_switch.py`、`line.py` 和 `dedicated_controller.py` 为历史对比，禁止与本流程混用。旧版 /ljt_line_posctrl 若仍在线，新入口会拒绝，需先在地面按旧版流程恢复原厂 posctrl。

## 二、数据流

FAST-LIO 使用 ikd-Tree 和 IEKF。点云经 Raycasting 与 tobe_grid 进入地图，原厂规划器进行 RRT* 搜索和 GCOPTER 优化，traj_server 用 MINCO 重建轨迹，posctrl 连接 MAVROS。程序通过话题关系与消息健康度检查这些接口，无法仅从节点名确认每一次规划的内部算法分支。

| 话题 | 数据流 |
|---|---|
| /Odometry、/cloud_registered | laserMapping → 位姿外推、tobe_grid |
| /Odometry_imu | odom_frequency_conversion → 原厂控制与规划、终端监测 |
| /tobe_grid/grid_map/mapodom | tobe_grid → global_planning_node |
| /move_base_simple/goal | 终端唯一目标源 → global_planning_node |
| /planning/traj | global_planning_node → traj_server_node |
| /setpoints_cmd | traj_server_node → posctrl_node |
| /mavros/setpoint_raw/local | posctrl_node → mavros |
| /cur_tar_pt、/preview_goal_marker | 终端 → GUI 目标坐标和绿色球 |
| /planner_state、/error_occurred、/ctrl_state、/mavros/state | 终端只读监测 |

`/goal_rc_node` 暂停期间不再由它执行规划器自动重启，也不再更新其遥控速度档显示。原厂规划参数保持不变。新程序不会自动重启规划器、解锁、起飞、降落或修改飞控模式。

## 三、交互指令

| 在 shuttle> 后输入 | 行为 |
|---|---|
| `status` | 查看模式、锁定状态、控制与规划状态、错误事件、地图频率与点数、坐标、速度、航向和过期话题 |
| `preview 2.0 body` | 从当时位置沿机头朝向预览 A 与 B，在 GUI 上发送目标坐标和标记，不向规划器发目标 |
| `preview 2.0 world` | 沿 world +X 预览 |
| `go` | 默认 2 m、1 周期、body，在正式执行时重新采样悬停原点与偏航 |
| `go 2.0 1 body` | 实际执行一次 A → B → A，两个目标均为初始 Z，默认保持偏航 |
| `go 2.0 3 body` | 同一组 A/B 重复 3 次，需先完成单次验证 |
| `stop` 或任务中 Ctrl+C | 取消尚未发出的回程和后续周期。已下发目标仍可能继续执行，不保证即时停车 |
| `quit` | 退出交互。若任务尚在进行，先取消后续目标并等待本程监测结束。不会自动恢复遥控设点 |

飞手先建立可控的稳定悬停并确认 GUIDED，操作员再检查 `status` 与 `preview`。实际执行前须确认屏幕、坐标方向和净空，地面预览不能代替空中复核。建议依次验证 0.8 m、1.5 m、2 m 单次往复，最后才测试多周期。首次实飞请由飞手和终端操作员分工。首选开放、无人员、无低可见度障碍物的区域。原厂规划器可生成绕行和高度起伏，A/B 同高不保证实际航迹始终严格水平或笔直。规划器也不能证明场地无障碍。

参数可以追加在 start 或 console 后。例如 `--distance 2 --frame body --cycles 1 --pause 1.5 --heading-deg 0 --yaw-mode hold`。距离 0.5～3 m，周期 1～10，停顿 0.5～5 s。body 以采样偏航为起点，world 以 +X 为起点，偏角单位为度。toward_goal 可使回程转向，默认 hold。

## 四、判断与记录

- 启动前检查 world 坐标、有限位置与速度、单位四元数、里程计时间连续性、地图点云非空及更新间隔。地图按单调接收时间判断，连续两个有效包间隔须小于 1 s。规划心跳须小于 0.5 s。原厂错误话题为事件上报，空闲期无消息时显示“暂无事件”，非零错误会中止当次任务。不修改机载时钟。
- 每次 go 要求 GUIDED、已解锁、AUTO_HOVER、IDLE，在 1.2 s 内相对起点的三维漂移小于 8 cm，记录 A 与偏航。无固定 1 m 高度要求。Z 为定位系坐标，不能直接解释为离地高度。
- 每程只发一次目标，等待 1.5 s 未观察到规划或跟踪响应且仍空闲时最多重试一次。规划异常、退出 GUIDED、里程计中断、地图失效、竞争目标源、高度偏差超过 0.40 m 或单程超过 20 s 均停止后续设点。程序停止发送不代表飞行器已停止。
- 必须观察到本程进入跟踪，之后规划回到 IDLE、控制回到 AUTO_HOVER、距端点水平误差不超过 0.35 m、速度小于 0.25 m/s 且停顿窗口内三维位置漂移小于 8 cm 并维持停顿时间，才进入下一程。记录在 `~/LJT_software/results/shuttle_*/log.csv`，包括周期、航程、时刻、目标、位置、速度、水平和高度偏差以及状态。水平误差是到端点的距离。
- 如需另开只读监视器，运行 `bash /home/fast/LJT_software/src/ljt_trajectory_demo/shuttle.sh watch`。如需采集话题数量与定位 CSV，使用 `cd /home/fast/LJT_software && source devel/setup.bash && rosrun ljt_trajectory_demo observe.py --seconds 5`。

## 五、退出与恢复

由飞手接管并按现场流程降落、上锁，确认静止且处于 ACRO。交互端输入 quit，回到 Shell 后运行以下命令并输入 RESTORE。

```bash
bash /home/fast/LJT_software/src/ljt_trajectory_demo/shuttle.sh restore
```

看到 RC RESTORED 后核查 status。该操作恢复原厂 goal_rc 遥控设点，当前冷启动会话内 MAVROS 的额外目标输出仍隔离。完全恢复原厂启动方式需在地面结束本次软件会话后采用原厂正常启动流程。不要在当前会话上叠加启动原厂程序。

## 六、验证范围

隔离回归使用真实的原厂 global_planning、traj_server_node、posctrl_node 和 goal_rc_node，使用合成地图、位姿、飞控状态与质点反馈。临时模拟配置将 RRT* 节点池由 10000000 调为 50000，以减少并行运行时的内存占用。测试不连接真实执行器，不验证真实传感器、场地、机身动力学和接管手感。测试结果在 `~/LJT_software/results/shuttle_*/summary.json`。
