#!/bin/bash

source ~/livox_ws/devel/setup.bash
roslaunch livox_ros_driver2 msg_MID360.launch & sleep 2;

source ~/Rofly_Software2/devel/setup.bash
roslaunch gstreamer_usb_cam usb_cam.launch & sleep 1;

# roslaunch nlink_parser tofsense.launch & sleep 1;

export LIBGL_ALWAYS_SOFTWARE=1
roslaunch fast_lio mapping_mid360.launch & sleep 2;
roslaunch rviz_text rviz_text.launch & sleep 2;
roslaunch system_monitor system_monitor.launch & sleep 2;
# roslaunch fast_lio rviz.launch & sleep 1;
roslaunch fast_lio targetPointZ.launch & sleep 1;
roslaunch fast_lio pc_clip.launch & sleep 1;
roslaunch cpu_monitor cpu_monitor.launch & sleep 1;

roslaunch odom_frequency_conversion odom_frequency_conversion.launch & sleep 2;

roslaunch usb_handler usb_handler.launch& sleep 2;

# rosrun rqt_reconfigure rqt_reconfigure & sleep 1;

~/Rofly_Software2/src/web_rviz.sh

wait;
