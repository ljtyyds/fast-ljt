# ROFLY 当前高度短距（≤ 1.0 m）同平面往复（纯 C++ 极简版 · 严格保留原厂 9 模块）

工程目录：`/home/fast/LJT_software/src/ljt_trajectory_demo`（ROS 1 Noetic · 纯 C++ `roscpp`）。  
**不修改任何原厂文件，无需关闭开机自启的 22 个原厂进程**，无 Python 运行时开销；已取消 `2.0 m` 长距规划，默认并限定短距 **`0.5 ~ 1.0 m`**（默认 `1.0 m`）。

---

## 一、实机 4 步极简操作流程

1. **保持原厂系统运行**（无需关进程），起飞前只读看一眼确认 `就绪`：
   ```bash
   bash /home/fast/LJT_software/src/ljt_trajectory_demo/shuttle.sh status
   ```
2. **手飞到安全高度并切自动模式**：
   - `ACRO` 解锁手飞至目标高度（建议离地 `1.0 ~ 1.3 m`，前方净空 ≥ `2.0 m`）；
   - 稳悬后双摇杆回中，SF 拨杆切入 **`GUIDED`**。
3. **终端执行一条命令，核对起终点后按 `Enter` 开飞**：
   ```bash
   # 默认：当前高度、沿机头前方(body)、1.0 m 往复 1 次
   bash /home/fast/LJT_software/src/ljt_trajectory_demo/shuttle.sh go

   # 自定义示例：距离(0.5~1.0 m) 往复次数 方向(body|world)
   bash /home/fast/LJT_software/src/ljt_trajectory_demo/shuttle.sh go 0.8 1 body   # 0.8 m 单次往复
   bash /home/fast/LJT_software/src/ljt_trajectory_demo/shuttle.sh go 1.0 3 body   # 1.0 m 连续 3 次往复
   bash /home/fast/LJT_software/src/ljt_trajectory_demo/shuttle.sh go 1.0 1 world  # 沿 world +X 往复 1.0 m
   ```
   - 自动校验原厂 9 模块与 `GUIDED` 稳悬、自动停用 `/goal_rc_node`、打印 **起点 A / 终点 B（锁定当前 Z）** 并在遥控 GUI 显示绿色目标球；
   - **按一下 `Enter` 开飞**（输入其他字符或 `Ctrl+C` 取消）；飞行中随时拨回 `ACRO` 飞手最高优先级接管。
4. **往复完成后手飞降落**：
   - 返回原点自动 `AUTO_HOVER` 悬停，拨回 `ACRO` 手动降落上锁即可。

---

## 二、其他子命令

| 命令 | 用途 |
|---|---|
| `shuttle.sh status` | 只读检查全链状态、定位/地图健康及 C++ 进程内存占用 |
| `shuttle.sh preview 1.0 body` | 只读预览当前位置对应的 A → B 坐标（不发目标、不关节点） |
| `shuttle.sh console` | 驻留交互终端（`shuttle>`），适合空中多次执行 `go` |
| `shuttle.sh watch` | 4 Hz 持续只读监视状态 |
| `shuttle.sh restore` | 落地未解锁 `ACRO` 下按需重新拉起原厂 `/goal_rc_node` |
| `shuttle.sh test` | 隔离网络命名空间内用真实原厂二进制跑 10 项全链回归测试 |
