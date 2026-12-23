cmake_minimum_required(VERSION 3.0.2)
project(gstreamer_usb_cam)

find_package(catkin REQUIRED COMPONENTS
  rospy
  sensor_msgs
  cv_bridge
  image_transport
)

catkin_package()

catkin_install_python(PROGRAMS scripts/usb_cam_node.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY launch
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)

install(DIRECTORY calibrations
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)