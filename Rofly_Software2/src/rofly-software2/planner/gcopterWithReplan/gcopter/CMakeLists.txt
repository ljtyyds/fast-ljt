cmake_minimum_required(VERSION 2.8.3)

project(gcopter)

set(CMAKE_CXX_FLAGS "-std=c++14")
# set(CMAKE_BUILD_TYPE "Debug")
set(CMAKE_BUILD_TYPE "Release")
# set(CMAKE_CXX_FLAGS_RELEASE "-O3 -Wall -fPIC")
set(CMAKE_CXX_FLAGS_DEBUG "-O0 -Wall -fPIC -g")
set(PCL_DIR /usr/lib/x86_64-linux-gnu/cmake/pcl)

# set(OMPL_LIBRARIES /usr/local/lib/libompl.so)
find_package(Eigen3 REQUIRED)
find_package(ompl REQUIRED)
find_package(PCL REQUIRED)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  std_msgs
  geometry_msgs
  sensor_msgs
  visualization_msgs
  mapmsgs
  pcl_ros
  pcl_conversions
  message_generation
  quadrotor_msgs
)

include_directories(
    ${catkin_INCLUDE_DIRS}
    ${OMPL_INCLUDE_DIRS}
    ${EIGEN3_INCLUDE_DIRS}
    ${PCL_INCLUDE_DIRS}
    include
)

add_message_files(
  FILES
  traj.msg
  fake_state.msg 
  traj_pva_yaw.msg
)

generate_messages(
  DEPENDENCIES
  std_msgs
)

# catkin_package(
#   INCLUDE_DIRS include
#   LIBRARIES gcopter
#   CATKIN_DEPENDS roscpp std_msgs geometry_msgs sensor_msgs visualization_msgs mapmsgs pcl_ros message_generation quadrotor_msgs
# )

catkin_package()

add_executable(global_planning 
  src/global_planning.cpp
  src/raycast.cpp
  src/quickhull.cpp
  src/kdtree.c
  )

target_link_libraries(global_planning
  ${OMPL_LIBRARIES}
  ${catkin_LIBRARIES}
  ${PCL_LIBRARIES}
)

add_executable(traj_server_node src/traj_server.cpp)

target_link_libraries(traj_server_node
  ${catkin_LIBRARIES}
)
