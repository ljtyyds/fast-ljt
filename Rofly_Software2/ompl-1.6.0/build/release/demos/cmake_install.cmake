# Install script for directory: /home/fast/Rofly_Software2/ompl-1.6.0/demos

# Set the install prefix
if(NOT DEFINED CMAKE_INSTALL_PREFIX)
  set(CMAKE_INSTALL_PREFIX "/usr/local")
endif()
string(REGEX REPLACE "/$" "" CMAKE_INSTALL_PREFIX "${CMAKE_INSTALL_PREFIX}")

# Set the install configuration name.
if(NOT DEFINED CMAKE_INSTALL_CONFIG_NAME)
  if(BUILD_TYPE)
    string(REGEX REPLACE "^[^A-Za-z0-9_]+" ""
           CMAKE_INSTALL_CONFIG_NAME "${BUILD_TYPE}")
  else()
    set(CMAKE_INSTALL_CONFIG_NAME "Release")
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

if("x${CMAKE_INSTALL_COMPONENT}x" STREQUAL "xomplx" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/share/ompl/demos" TYPE FILE FILES
    "/home/fast/Rofly_Software2/ompl-1.6.0/demos/CForestCircleGridBenchmark.cpp"
    "/home/fast/Rofly_Software2/ompl-1.6.0/demos/Diagonal.cpp"
    "/home/fast/Rofly_Software2/ompl-1.6.0/demos/GeometricCarPlanning.cpp"
    "/home/fast/Rofly_Software2/ompl-1.6.0/demos/HybridSystemPlanning.cpp"
    "/home/fast/Rofly_Software2/ompl-1.6.0/demos/HypercubeBenchmark.cpp"
    "/home/fast/Rofly_Software2/ompl-1.6.0/demos/KinematicChainBenchmark.cpp"
    "/home/fast/Rofly_Software2/ompl-1.6.0/demos/LTLWithTriangulation.cpp"
    "/home/fast/Rofly_Software2/ompl-1.6.0/demos/OpenDERigidBodyPlanning.cpp"
    "/home/fast/Rofly_Software2/ompl-1.6.0/demos/OptimalPlanning.cpp"
    "/home/fast/Rofly_Software2/ompl-1.6.0/demos/PlannerData.cpp"
    "/home/fast/Rofly_Software2/ompl-1.6.0/demos/PlannerProgressProperties.cpp"
    "/home/fast/Rofly_Software2/ompl-1.6.0/demos/Point2DPlanning.cpp"
    "/home/fast/Rofly_Software2/ompl-1.6.0/demos/RigidBodyPlanning.cpp"
    "/home/fast/Rofly_Software2/ompl-1.6.0/demos/RigidBodyPlanningWithControls.cpp"
    "/home/fast/Rofly_Software2/ompl-1.6.0/demos/RigidBodyPlanningWithIK.cpp"
    "/home/fast/Rofly_Software2/ompl-1.6.0/demos/RigidBodyPlanningWithIntegrationAndControls.cpp"
    "/home/fast/Rofly_Software2/ompl-1.6.0/demos/RigidBodyPlanningWithODESolverAndControls.cpp"
    "/home/fast/Rofly_Software2/ompl-1.6.0/demos/SpaceTimePlanning.cpp"
    "/home/fast/Rofly_Software2/ompl-1.6.0/demos/StateSampling.cpp"
    "/home/fast/Rofly_Software2/ompl-1.6.0/demos/ThunderLightning.cpp"
    "/home/fast/Rofly_Software2/ompl-1.6.0/demos/TriangulationDemo.cpp"
    )
endif()

if("x${CMAKE_INSTALL_COMPONENT}x" STREQUAL "xomplx" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/share/ompl/demos" TYPE DIRECTORY FILES "/home/fast/Rofly_Software2/ompl-1.6.0/demos/Koules")
endif()

if("x${CMAKE_INSTALL_COMPONENT}x" STREQUAL "xomplx" OR NOT CMAKE_INSTALL_COMPONENT)
  file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/share/ompl/demos" TYPE DIRECTORY FILES "/home/fast/Rofly_Software2/ompl-1.6.0/demos/VFRRT")
endif()

