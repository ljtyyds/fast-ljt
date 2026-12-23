cmake_minimum_required(VERSION 3.0.2)
project(ljt_trajectory_demo)
find_package(catkin REQUIRED)
catkin_package()
catkin_install_python(PROGRAMS scripts/sim.py scripts/observe.py scripts/line.py scripts/test_line.py scripts/dedicated_controller.py
  scripts/ground_switch.py scripts/height_watch.py scripts/goal_shuttle.py
  scripts/goal_source_switch.py scripts/test_goal_shuttle.py scripts/boot_shuttle.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(DIRECTORY launch/ DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/launch)
install(PROGRAMS shuttle.sh run_sim.sh DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
