# fast-ljt

ROFLY 空地两栖机器人的机载软件与二次开发工程。仓库收录了原厂定位、建图与规划模块，以及基于 **ROS 1 Noetic 和 C++17** 开发的短距往复飞行示例。

## 短距往复飞行

[`ljt_trajectory_demo`](LJT_software/src/ljt_trajectory_demo/README.md) 以当前位置为起点 A，在相同高度沿机头方向或世界坐标系 +X 方向设置终点 B。单程距离可设为 **0.5～1.0 米**，默认沿机头方向前进 1 米后返回起点，完成一次往复。

程序接管原厂 `/goal_rc_node` 的设点功能，通过 `/move_base_simple/goal` 发布目标点。定位、路径规划和飞行控制仍由原厂模块负责。

## 工程导航

| 目录 | 用途 |
| --- | --- |
| [LJT_software](LJT_software/) | 往复飞行的 [C++ 源码](LJT_software/src/ljt_trajectory_demo/src/)、测试节点和实验记录 |
| [Rofly_Software2](Rofly_Software2/) | ROFLY 原厂软件，包含 FAST-LIO 定位建图、路径规划和可视化模块 |
| [livox_ws](livox_ws/src/) | Livox 激光雷达的两代 ROS 驱动 |
| [Livox-SDK-master](Livox-SDK-master/) 和 [Livox-SDK2](Livox-SDK2/) | Livox 雷达通信与数据采集开发库 |
| [bag_process](bag_process/) | 点云查看工具，配套 [录包转 PCD 脚本](run_bag2pcd.sh) |

仓库保留了机载端的 `build/` 和 `devel/` 目录，部分脚本使用 `/home/fast/` 下的绝对路径。迁移到其他设备时，请先核对路径与依赖，并在目标环境中重新编译。
