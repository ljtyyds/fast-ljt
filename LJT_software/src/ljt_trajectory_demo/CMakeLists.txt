cmake_minimum_required(VERSION 3.0.2)
project(ljt_trajectory_demo)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

add_compile_options(-std=c++17 -O2 -Wall -Wextra)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  roslib
  geometry_msgs
  nav_msgs
  std_msgs
  mavros_msgs
  visualization_msgs
  sensor_msgs
  mapmsgs
  xmlrpcpp
)

catkin_package()

include_directories(
  src
  ${catkin_INCLUDE_DIRS}
)

add_executable(goal_shuttle_node src/goal_shuttle_node.cpp)
target_link_libraries(goal_shuttle_node ${catkin_LIBRARIES})

add_executable(test_goal_shuttle_node src/test_goal_shuttle_node.cpp)
target_link_libraries(test_goal_shuttle_node ${catkin_LIBRARIES})

install(TARGETS goal_shuttle_node test_goal_shuttle_node
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
install(PROGRAMS shuttle.sh run_sim.sh
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
