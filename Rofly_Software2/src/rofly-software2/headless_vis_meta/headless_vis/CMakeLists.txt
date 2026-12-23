cmake_minimum_required(VERSION 3.0.2)
project(headless_vis)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -O3")

## Find catkin and required ROS packages
find_package(catkin REQUIRED COMPONENTS
  roscpp
  cv_bridge
  sensor_msgs
  nav_msgs
  jsk_rviz_plugins
  image_transport
  pcl_ros
  pcl_conversions
)

## Find system dependencies
find_package(OpenCV REQUIRED)
find_package(PCL REQUIRED)

find_package(Freetype)

if(NOT FREETYPE_FOUND)
    message(FATAL_ERROR 
        "\n"
        "FreeType library not found! Please install it using:\n"
        "  Ubuntu/Debian: sudo apt-get install libfreetype6-dev\n"
        "  Fedora: sudo dnf install freetype-devel\n"
        "  Arch Linux: sudo pacman -S freetype2\n"
        "  macOS: brew install freetype\n"
    )
endif()
find_package(Eigen3 REQUIRED)
# find_package(ZLIB)




## Catkin specific configuration
catkin_package(
  INCLUDE_DIRS include
  LIBRARIES ${PROJECT_NAME}
  CATKIN_DEPENDS 
    roscpp 
    cv_bridge 
    sensor_msgs 
    nav_msgs 
    jsk_rviz_plugins 
    image_transport
    pcl_ros
    pcl_conversions
  DEPENDS 
    OpenCV
    PCL
)

## Include directories
include_directories(
  include
  ${catkin_INCLUDE_DIRS}
  ${OpenCV_INCLUDE_DIRS}
  ${PCL_INCLUDE_DIRS}
  ${FREETYPE_INCLUDE_DIRS}

  external/cpp-httplib-0.18.3/
  external/fmt-11.1.3/include
)

## Declare the library
add_library(${PROJECT_NAME}
  src/headless_visualizer.cpp
  src/font_renderer.cpp
)

target_link_libraries(${PROJECT_NAME}
  ${catkin_LIBRARIES}
  ${OpenCV_LIBRARIES}
  ${PCL_LIBRARIES}
  ${FREETYPE_LIBRARIES}
  Eigen3::Eigen
  # ZLIB::ZLIB
)

## Declare the executable
add_executable(${PROJECT_NAME}_node src/headless_visualizer_node.cpp)

target_link_libraries(${PROJECT_NAME}_node
  ${PROJECT_NAME}
  ${catkin_LIBRARIES}
  ${OpenCV_LIBRARIES}
  ${PCL_LIBRARIES}
  ${FREETYPE_LIBRARIES}
  Eigen3::Eigen
)

## Install
install(TARGETS ${PROJECT_NAME} ${PROJECT_NAME}_node
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY include/${PROJECT_NAME}/
  DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
  FILES_MATCHING PATTERN "*.h"
)

## Install launch files
install(DIRECTORY launch/
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/launch
  FILES_MATCHING PATTERN "*.launch"
)
