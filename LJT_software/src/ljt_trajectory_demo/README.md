# ROFLY 当前高度 2 m 同平面往复（极简流程 · 严格保留原厂 9 模块）

工程目录：`/home/fast/LJT_software/src/ljt_trajectory_demo`（ROS 1 Noetic）。  
**不修改任何原厂文件，不需要关闭开机自启的 22 个原厂进程**——原厂 `FAST-LIO (ikd-Tree + IEKF)`、`Raycasting`、`tobe_grid`、`RRT*`、`GCOPTER`、`MINCO (traj_server)`、`posctrl`、Web GUI 和自动录包全部原样保持运行，仅在执行时自动静默停掉 `/goal_rc_node` 这 1 个遥控设点节点。

---

## 一、实机 4 步极简操作流程

1. **开机保持原厂系统正常跑着**（一个进程都不用关；可选先只读看一眼状态）：
   ```bash
   bash /home/fast/LJT_software/src/ljt_trajectory_demo/shuttle.sh status
   ```
2. **飞手手飞起飞并切自动模式**：
   - 在 `ACRO` 空地模式下解锁、手飞到你想要的**任意安全高度**（建议离地 0.8~1.5 m，沿运动方向预留 ≥ 3.5 m 净空）；
   - 稳悬后双摇杆回中不动，将 SF 拨杆拨至朝内切入 **`GUIDED`（自动模式）**。
3. **终端直接输入一条命令，核对起终点后按一下 `Enter` 就飞**：
   ```bash
   # 默认：当前高度、沿机头前方(body)、2.0 m 往复 1 次
   bash /home/fast/LJT_software/src/ljt_trajectory_demo/shuttle.sh go

   # 自定义示例：距离(米) 往复次数 方向(body|world)
   bash /home/fast/LJT_software/src/ljt_trajectory_demo/shuttle.sh go 0.8 1 body   # 首次验证建议先 0.8 m
   bash /home/fast/LJT_software/src/ljt_trajectory_demo/shuttle.sh go 2.0 1 body   # 2.0 m 单次往复
   bash /home/fast/LJT_software/src/ljt_trajectory_demo/shuttle.sh go 2.0 3 body   # 2.0 m 连续 3 次往复
   bash /home/fast/LJT_software/src/ljt_trajectory_demo/shuttle.sh go 2.0 1 world  # 沿 world +X 往复
   ```
   - 命令会自动校验原厂 9 模块健康与 `GUIDED` 稳悬、自动静默停掉 `/goal_rc_node`、在终端打印 **起点 A / 终点 B（锁定当前高度 Z）** 并在遥控器 GUI 上点亮绿色目标球；
   - **按一下 `Enter` 即开始飞行**（输入任意其他字符或按 `Ctrl+C` 立即取消）；
   - 飞行中按 `Ctrl+C` 可取消尚未下发的后续航程；**任何时候飞手拨回 `ACRO`/`ALT_HOLD` 立即最高优先级接管**。
4. **跑完手飞降落**：
   - 往复完成后无人机自动在原点悬停（`AUTO_HOVER`），飞手直接拨杆回 `ACRO` 手动降落上锁即可（手飞与降落不依赖 `/goal_rc_node`，无需额外操作）。

---

## 二、其他常用子命令

| 命令 | 用途 |
|---|---|
| `bash .../shuttle.sh status` | 只读查看全链状态、定位坐标、地图频率与目标发布者（不改动任何节点） |
| `bash .../shuttle.sh preview 2.0 body` | 仅在终端打印当前位置对应的 A → B 坐标（不发任何目标、不关节点） |
| `bash .../shuttle.sh console` | 驻留交互终端（`shuttle>`），适合空中连续多次执行 `go`（每次同样打印起终点按 `Enter` 确认） |
| `bash .../shuttle.sh watch` | 4 Hz 持续只读监视状态 |
| `bash .../shuttle.sh restore` | 落地未解锁 `ACRO` 下按需重新拉起原厂遥控设点 `/goal_rc_node`（仅在需要用遥控摇杆挪绿球时使用） |
| `bash .../shuttle.sh test` | 在隔离网络命名空间（仅 `lo` 回环）用原厂真实二进制跑全链回归测试 |

> 可选参数可追加在 `go` 或 `console` 后，例如：`--pause 1.5 --heading-deg 0 --yaw-mode hold`（`distance`: 0.5~3.0 m，`cycles`: 1~10，`pause`: 0.5~5.0 s，`yaw-mode`: `hold` 保持当前航向 / `toward_goal` 朝向目标）。

---

## 三、内置安全机制说明

- **严守 9 模块原厂闭环**：全程仅向 `/move_base_simple/goal` 发目标点，完整走原厂 `FAST-LIO → tobe_grid → RRT* + GCOPTER → MINCO → posctrl`；
- **放行静默 `/mavros` + 外部目标实时监控**：允许原厂开机栈中静默的 `/mavros`（`guided_target` 插件，未连 GCS 时 0 Hz）共存，无需杀全栈重启；但若飞行中意外检测到非本程序发出的任何目标消息，立即熔断中止后续航程；
- **多重自动熔断**：非 `GUIDED`、里程计跳变/过期、地图空包/断流、规划障碍报错（`/error_occurred != 0`）、高度偏离起点超过 `0.40 m`、单程超 `20 s` 或原厂核心节点重启均立刻中止后续设点；
- **抗噪声到位判据**：确认本程进入 `CMD_CTRL(2)` 后回到 `planner=IDLE(1)` + `ctrl=AUTO_HOVER(1)` + 水平距端点 `<= 0.35 m` + 速度 `< 0.25 m/s` 且在 `pause` 窗口内三维漂移 `< 0.08 m`，再自动下发返航点；
- **飞行日志**：每次任务记录于 `~/LJT_software/results/shuttle_*/log.csv`。
