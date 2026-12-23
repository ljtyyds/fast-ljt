#!/bin/bash

# 1. 串口权限免密操作：
cd $HOME/Rofly_Software2/src
./chmod.sh

# 2. ompl环境配置
if [ -d "/usr/local/include/ompl" ]; then
    echo "检测到OMPL已存在，跳过OMPL环境配置步骤。"
else
    sudo apt-get -y update
    sudo apt-get -y upgrade
    sudo apt-get -y install g++ cmake pkg-config libboost-serialization-dev libboost-filesystem-dev libboost-system-dev libboost-program-options-dev libboost-test-dev libeigen3-dev libode-dev wget libyaml-cpp-dev
    cd $HOME/Rofly_Software2
    unzip ompl-1.6.0.zip
    cd ompl-1.6.0
    mkdir -p build/release
    cd build/release
    cmake ../..
    make -j8
    sudo make install
    if [ -d "/usr/local/include/ompl-1.6" ]; then
        sudo ln -s /usr/local/include/ompl-1.6/ompl /usr/local/include/ompl
    else
        echo "OMPL安装失败" >&2
        exit 1
    fi
fi

# 3. 检查 ~/livox_ws/build 是否存在
if [ -d "$HOME/livox_ws/build" ]; then
    echo "检测到 $HOME/livox_ws/build 已存在，跳过 livox_ros_driver 和 livox_ros_driver2 复制及编译步骤。"
else
    echo "未检测到 $HOME/livox_ws/build，执行 livox_ros_driver 和 livox_ros_driver2 复制及编译步骤。"
    # 3.1 将livox_ros_drivers移出工作空间并单独建立livox_ws
    mkdir -p ~/livox_ws/src
    cp -r ~/Rofly_Software2/src/rofly-software2/livox_ros_drivers/livox_ros_driver  ~/livox_ws/src
    cp -r ~/Rofly_Software2/src/rofly-software2/livox_ros_drivers/livox_ros_driver2  ~/livox_ws/src

    # 3.2 编译livox_ros_driver2
    cd ~/livox_ws/src/livox_ros_driver2
    ./build.sh ROS1
fi

# 4. 安装依赖
pip3 install pymavlink pyserial
sudo apt install libv4l-dev

# 5. 编译 rofly-software2
cd ~/Rofly_Software2
catkin_make --pkg mapmsgs
catkin_make -DCMAKE_BUILD_TYPE=Release -DCMAKE_EXPORT_COMPILE_COMMANDS=on -DPYTHON_EXECUTABLE=/usr/bin/python3

# 6. 开机自启动
sudo cp ~/Rofly_Software2/src/myapp.desktop /etc/xdg/autostart
sudo chmod 777 /etc/xdg/autostart/myapp.desktop

# 7. sunshine自启动
sudo cp ~/Rofly_Software2/src/sunshine.desktop /etc/xdg/autostart
sudo chmod 777 /etc/xdg/autostart/sunshine.desktop

# 8. 程序一键重启
sudo cp ~/Rofly_Software2/src/rofly_start.desktop /usr/share/applications
sudo chmod 777 /usr/share/applications/rofly_start.desktop

# 9. log_downloader一键启动
sudo cp ~/Rofly_Software2/src/log_downloader.desktop /usr/share/applications
sudo chmod 777 /usr/share/applications/log_downloader.desktop

echo "部署完成，请将菜单栏中的 ROFLY_START 和 log_downloader 软件添加到收藏栏中"
