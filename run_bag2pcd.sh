#!/bin/bash

# 脚本用法: ./run_bag2pcd.sh <bag文件路径>

if [ $# -eq 0 ]; then
    echo "用法: $0 <bag文件路径>"
    echo "示例: $0 /home/fast/test.bag"
    exit 1
fi

BAG_PATH="$1"

# 检查文件是否存在
if [ ! -f "$BAG_PATH" ]; then
    echo "错误: 文件不存在: $BAG_PATH"
    exit 1
fi

source ~/bag_process/devel/setup.bash
# 运行 launch 文件并传递参数
roslaunch bag2pcd bag2pcd.launch bag_path:="$BAG_PATH"
