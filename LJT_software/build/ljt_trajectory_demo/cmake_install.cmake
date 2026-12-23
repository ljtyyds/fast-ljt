# Install script for directory: /home/fast/LJT_software/src/ljt_trajectory_demo

# Set the install prefix
if(NOT DEFINED CMAKE_INSTALL_PREFIX)
  set(CMAKE_INSTALL_PREFIX "/home/fast/LJT_software/install")
endif()
string(REGEX REPLACE "/$" "" CMAKE_INSTALL_PREFIX "${CMAKE_INSTALL_PREFIX}")

# Set the install configuration name.
if(NOT DEFINED CMAKE_INSTALL_CONFIG_NAME)
  if(BUILD_TYPE)
    string(REGEX REPLACE "^[^A-Za-z0-9_]+" ""
           CMAKE_INSTALL_CONFIG_NAME "${BUILD_TYPE}")
  else()
    set(CMAKE_INSTALL_CONFIG_NAME "")
  endif()
  message(STATUS "Install configuration: \"${CMAKE_INSTALL_CONFIG_NAME}\"")
endif()

# Set the component getting installed.
if(NOT CMAKE_INSTALL_COMPONENT)
  if(COMPONENT)
    message(STATUS "Install component: \"${COMPONENT}\"")
    set(CMAKE_INSTALL_COMPONENT "${COMPONENT}")
  else()
    set(CMAKE_INSTALL_COMPONENT)
  endif()
endif()

# Install shared libraries without execute permission?
if(NOT DEFINED CMAKE_INSTALL_SO_NO_EXE)
  set(CMAKE_INSTALL_SO_NO_EXE "1")
endif()

# Is this installation the result of a crosscompile?
if(NOT DEFINED CMAKE_CROSSCOMPILING)
  set(CMAKE_CROSSCOMPILING "FALSE")
endif()

if("x${CMAKE_INSTALL_COMPONENT}x" STREQUAL "xUnspecifiedx" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/lib/pkgconfig" TYPE FILE FILES "/home/fast/LJT_software/build/ljt_trajectory_demo/catkin_generated/installspace/ljt_trajectory_demo.pc")
endif()

if("x${CMAKE_INSTALL_COMPONENT}x" STREQUAL "xUnspecifiedx" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/share/ljt_trajectory_demo/cmake" TYPE FILE FILES
    "/home/fast/LJT_software/build/ljt_trajectory_demo/catkin_generated/installspace/ljt_trajectory_demoConfig.cmake"
    "/home/fast/LJT_software/build/ljt_trajectory_demo/catkin_generated/installspace/ljt_trajectory_demoConfig-version.cmake"
    )
endif()

if("x${CMAKE_INSTALL_COMPONENT}x" STREQUAL "xUnspecifiedx" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/share/ljt_trajectory_demo" TYPE FILE FILES "/home/fast/LJT_software/src/ljt_trajectory_demo/package.xml")
endif()

if("x${CMAKE_INSTALL_COMPONENT}x" STREQUAL "xUnspecifiedx" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/lib/ljt_trajectory_demo" TYPE PROGRAM FILES "/home/fast/LJT_software/build/ljt_trajectory_demo/catkin_generated/installspace/sim.py")
endif()

if("x${CMAKE_INSTALL_COMPONENT}x" STREQUAL "xUnspecifiedx" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/lib/ljt_trajectory_demo" TYPE PROGRAM FILES "/home/fast/LJT_software/build/ljt_trajectory_demo/catkin_generated/installspace/observe.py")
endif()

if("x${CMAKE_INSTALL_COMPONENT}x" STREQUAL "xUnspecifiedx" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/lib/ljt_trajectory_demo" TYPE PROGRAM FILES "/home/fast/LJT_software/build/ljt_trajectory_demo/catkin_generated/installspace/line.py")
endif()

if("x${CMAKE_INSTALL_COMPONENT}x" STREQUAL "xUnspecifiedx" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/lib/ljt_trajectory_demo" TYPE PROGRAM FILES "/home/fast/LJT_software/build/ljt_trajectory_demo/catkin_generated/installspace/test_line.py")
endif()

if("x${CMAKE_INSTALL_COMPONENT}x" STREQUAL "xUnspecifiedx" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/lib/ljt_trajectory_demo" TYPE PROGRAM FILES "/home/fast/LJT_software/build/ljt_trajectory_demo/catkin_generated/installspace/dedicated_controller.py")
endif()

if("x${CMAKE_INSTALL_COMPONENT}x" STREQUAL "xUnspecifiedx" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/lib/ljt_trajectory_demo" TYPE PROGRAM FILES "/home/fast/LJT_software/build/ljt_trajectory_demo/catkin_generated/installspace/ground_switch.py")
endif()

if("x${CMAKE_INSTALL_COMPONENT}x" STREQUAL "xUnspecifiedx" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/lib/ljt_trajectory_demo" TYPE PROGRAM FILES "/home/fast/LJT_software/build/ljt_trajectory_demo/catkin_generated/installspace/height_watch.py")
endif()

if("x${CMAKE_INSTALL_COMPONENT}x" STREQUAL "xUnspecifiedx" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/lib/ljt_trajectory_demo" TYPE PROGRAM FILES "/home/fast/LJT_software/build/ljt_trajectory_demo/catkin_generated/installspace/goal_shuttle.py")
endif()

if("x${CMAKE_INSTALL_COMPONENT}x" STREQUAL "xUnspecifiedx" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/lib/ljt_trajectory_demo" TYPE PROGRAM FILES "/home/fast/LJT_software/build/ljt_trajectory_demo/catkin_generated/installspace/goal_source_switch.py")
endif()

if("x${CMAKE_INSTALL_COMPONENT}x" STREQUAL "xUnspecifiedx" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/lib/ljt_trajectory_demo" TYPE PROGRAM FILES "/home/fast/LJT_software/build/ljt_trajectory_demo/catkin_generated/installspace/test_goal_shuttle.py")
endif()

if("x${CMAKE_INSTALL_COMPONENT}x" STREQUAL "xUnspecifiedx" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/lib/ljt_trajectory_demo" TYPE PROGRAM FILES "/home/fast/LJT_software/build/ljt_trajectory_demo/catkin_generated/installspace/boot_shuttle.py")
endif()

if("x${CMAKE_INSTALL_COMPONENT}x" STREQUAL "xUnspecifiedx" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/share/ljt_trajectory_demo/launch" TYPE DIRECTORY FILES "/home/fast/LJT_software/src/ljt_trajectory_demo/launch/")
endif()

if("x${CMAKE_INSTALL_COMPONENT}x" STREQUAL "xUnspecifiedx" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/lib/ljt_trajectory_demo" TYPE PROGRAM FILES
    "/home/fast/LJT_software/src/ljt_trajectory_demo/shuttle.sh"
    "/home/fast/LJT_software/src/ljt_trajectory_demo/run_sim.sh"
    )
endif()

