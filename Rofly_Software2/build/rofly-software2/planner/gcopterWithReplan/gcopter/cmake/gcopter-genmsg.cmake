# generated from genmsg/cmake/pkg-genmsg.cmake.em

message(STATUS "gcopter: 3 messages, 0 services")

set(MSG_I_FLAGS "-Igcopter:/home/fast/Rofly_Software2/src/rofly-software2/planner/gcopterWithReplan/gcopter/msg;-Istd_msgs:/opt/ros/noetic/share/std_msgs/cmake/../msg")

# Find all generators
find_package(gencpp REQUIRED)
find_package(geneus REQUIRED)
find_package(genlisp REQUIRED)
find_package(gennodejs REQUIRED)
find_package(genpy REQUIRED)

add_custom_target(gcopter_generate_messages ALL)

# verify that message/service dependencies have not changed since configure



get_filename_component(_filename "/home/fast/Rofly_Software2/src/rofly-software2/planner/gcopterWithReplan/gcopter/msg/traj.msg" NAME_WE)
add_custom_target(_gcopter_generate_messages_check_deps_${_filename}
  COMMAND ${CATKIN_ENV} ${PYTHON_EXECUTABLE} ${GENMSG_CHECK_DEPS_SCRIPT} "gcopter" "/home/fast/Rofly_Software2/src/rofly-software2/planner/gcopterWithReplan/gcopter/msg/traj.msg" "std_msgs/Header"
)

get_filename_component(_filename "/home/fast/Rofly_Software2/src/rofly-software2/planner/gcopterWithReplan/gcopter/msg/fake_state.msg" NAME_WE)
add_custom_target(_gcopter_generate_messages_check_deps_${_filename}
  COMMAND ${CATKIN_ENV} ${PYTHON_EXECUTABLE} ${GENMSG_CHECK_DEPS_SCRIPT} "gcopter" "/home/fast/Rofly_Software2/src/rofly-software2/planner/gcopterWithReplan/gcopter/msg/fake_state.msg" "std_msgs/Header"
)

get_filename_component(_filename "/home/fast/Rofly_Software2/src/rofly-software2/planner/gcopterWithReplan/gcopter/msg/traj_pva_yaw.msg" NAME_WE)
add_custom_target(_gcopter_generate_messages_check_deps_${_filename}
  COMMAND ${CATKIN_ENV} ${PYTHON_EXECUTABLE} ${GENMSG_CHECK_DEPS_SCRIPT} "gcopter" "/home/fast/Rofly_Software2/src/rofly-software2/planner/gcopterWithReplan/gcopter/msg/traj_pva_yaw.msg" "std_msgs/Header"
)

#
#  langs = gencpp;geneus;genlisp;gennodejs;genpy
#

### Section generating for lang: gencpp
### Generating Messages
_generate_msg_cpp(gcopter
  "/home/fast/Rofly_Software2/src/rofly-software2/planner/gcopterWithReplan/gcopter/msg/traj.msg"
  "${MSG_I_FLAGS}"
  "/opt/ros/noetic/share/std_msgs/cmake/../msg/Header.msg"
  ${CATKIN_DEVEL_PREFIX}/${gencpp_INSTALL_DIR}/gcopter
)
_generate_msg_cpp(gcopter
  "/home/fast/Rofly_Software2/src/rofly-software2/planner/gcopterWithReplan/gcopter/msg/fake_state.msg"
  "${MSG_I_FLAGS}"
  "/opt/ros/noetic/share/std_msgs/cmake/../msg/Header.msg"
  ${CATKIN_DEVEL_PREFIX}/${gencpp_INSTALL_DIR}/gcopter
)
_generate_msg_cpp(gcopter
  "/home/fast/Rofly_Software2/src/rofly-software2/planner/gcopterWithReplan/gcopter/msg/traj_pva_yaw.msg"
  "${MSG_I_FLAGS}"
  "/opt/ros/noetic/share/std_msgs/cmake/../msg/Header.msg"
  ${CATKIN_DEVEL_PREFIX}/${gencpp_INSTALL_DIR}/gcopter
)

### Generating Services

### Generating Module File
_generate_module_cpp(gcopter
  ${CATKIN_DEVEL_PREFIX}/${gencpp_INSTALL_DIR}/gcopter
  "${ALL_GEN_OUTPUT_FILES_cpp}"
)

add_custom_target(gcopter_generate_messages_cpp
  DEPENDS ${ALL_GEN_OUTPUT_FILES_cpp}
)
add_dependencies(gcopter_generate_messages gcopter_generate_messages_cpp)

# add dependencies to all check dependencies targets
get_filename_component(_filename "/home/fast/Rofly_Software2/src/rofly-software2/planner/gcopterWithReplan/gcopter/msg/traj.msg" NAME_WE)
add_dependencies(gcopter_generate_messages_cpp _gcopter_generate_messages_check_deps_${_filename})
get_filename_component(_filename "/home/fast/Rofly_Software2/src/rofly-software2/planner/gcopterWithReplan/gcopter/msg/fake_state.msg" NAME_WE)
add_dependencies(gcopter_generate_messages_cpp _gcopter_generate_messages_check_deps_${_filename})
get_filename_component(_filename "/home/fast/Rofly_Software2/src/rofly-software2/planner/gcopterWithReplan/gcopter/msg/traj_pva_yaw.msg" NAME_WE)
add_dependencies(gcopter_generate_messages_cpp _gcopter_generate_messages_check_deps_${_filename})

# target for backward compatibility
add_custom_target(gcopter_gencpp)
add_dependencies(gcopter_gencpp gcopter_generate_messages_cpp)

# register target for catkin_package(EXPORTED_TARGETS)
list(APPEND ${PROJECT_NAME}_EXPORTED_TARGETS gcopter_generate_messages_cpp)

### Section generating for lang: geneus
### Generating Messages
_generate_msg_eus(gcopter
  "/home/fast/Rofly_Software2/src/rofly-software2/planner/gcopterWithReplan/gcopter/msg/traj.msg"
  "${MSG_I_FLAGS}"
  "/opt/ros/noetic/share/std_msgs/cmake/../msg/Header.msg"
  ${CATKIN_DEVEL_PREFIX}/${geneus_INSTALL_DIR}/gcopter
)
_generate_msg_eus(gcopter
  "/home/fast/Rofly_Software2/src/rofly-software2/planner/gcopterWithReplan/gcopter/msg/fake_state.msg"
  "${MSG_I_FLAGS}"
  "/opt/ros/noetic/share/std_msgs/cmake/../msg/Header.msg"
  ${CATKIN_DEVEL_PREFIX}/${geneus_INSTALL_DIR}/gcopter
)
_generate_msg_eus(gcopter
  "/home/fast/Rofly_Software2/src/rofly-software2/planner/gcopterWithReplan/gcopter/msg/traj_pva_yaw.msg"
  "${MSG_I_FLAGS}"
  "/opt/ros/noetic/share/std_msgs/cmake/../msg/Header.msg"
  ${CATKIN_DEVEL_PREFIX}/${geneus_INSTALL_DIR}/gcopter
)

### Generating Services

### Generating Module File
_generate_module_eus(gcopter
  ${CATKIN_DEVEL_PREFIX}/${geneus_INSTALL_DIR}/gcopter
  "${ALL_GEN_OUTPUT_FILES_eus}"
)

add_custom_target(gcopter_generate_messages_eus
  DEPENDS ${ALL_GEN_OUTPUT_FILES_eus}
)
add_dependencies(gcopter_generate_messages gcopter_generate_messages_eus)

# add dependencies to all check dependencies targets
get_filename_component(_filename "/home/fast/Rofly_Software2/src/rofly-software2/planner/gcopterWithReplan/gcopter/msg/traj.msg" NAME_WE)
add_dependencies(gcopter_generate_messages_eus _gcopter_generate_messages_check_deps_${_filename})
get_filename_component(_filename "/home/fast/Rofly_Software2/src/rofly-software2/planner/gcopterWithReplan/gcopter/msg/fake_state.msg" NAME_WE)
add_dependencies(gcopter_generate_messages_eus _gcopter_generate_messages_check_deps_${_filename})
get_filename_component(_filename "/home/fast/Rofly_Software2/src/rofly-software2/planner/gcopterWithReplan/gcopter/msg/traj_pva_yaw.msg" NAME_WE)
add_dependencies(gcopter_generate_messages_eus _gcopter_generate_messages_check_deps_${_filename})

# target for backward compatibility
add_custom_target(gcopter_geneus)
add_dependencies(gcopter_geneus gcopter_generate_messages_eus)

# register target for catkin_package(EXPORTED_TARGETS)
list(APPEND ${PROJECT_NAME}_EXPORTED_TARGETS gcopter_generate_messages_eus)

### Section generating for lang: genlisp
### Generating Messages
_generate_msg_lisp(gcopter
  "/home/fast/Rofly_Software2/src/rofly-software2/planner/gcopterWithReplan/gcopter/msg/traj.msg"
  "${MSG_I_FLAGS}"
  "/opt/ros/noetic/share/std_msgs/cmake/../msg/Header.msg"
  ${CATKIN_DEVEL_PREFIX}/${genlisp_INSTALL_DIR}/gcopter
)
_generate_msg_lisp(gcopter
  "/home/fast/Rofly_Software2/src/rofly-software2/planner/gcopterWithReplan/gcopter/msg/fake_state.msg"
  "${MSG_I_FLAGS}"
  "/opt/ros/noetic/share/std_msgs/cmake/../msg/Header.msg"
  ${CATKIN_DEVEL_PREFIX}/${genlisp_INSTALL_DIR}/gcopter
)
_generate_msg_lisp(gcopter
  "/home/fast/Rofly_Software2/src/rofly-software2/planner/gcopterWithReplan/gcopter/msg/traj_pva_yaw.msg"
  "${MSG_I_FLAGS}"
  "/opt/ros/noetic/share/std_msgs/cmake/../msg/Header.msg"
  ${CATKIN_DEVEL_PREFIX}/${genlisp_INSTALL_DIR}/gcopter
)

### Generating Services

### Generating Module File
_generate_module_lisp(gcopter
  ${CATKIN_DEVEL_PREFIX}/${genlisp_INSTALL_DIR}/gcopter
  "${ALL_GEN_OUTPUT_FILES_lisp}"
)

add_custom_target(gcopter_generate_messages_lisp
  DEPENDS ${ALL_GEN_OUTPUT_FILES_lisp}
)
add_dependencies(gcopter_generate_messages gcopter_generate_messages_lisp)

# add dependencies to all check dependencies targets
get_filename_component(_filename "/home/fast/Rofly_Software2/src/rofly-software2/planner/gcopterWithReplan/gcopter/msg/traj.msg" NAME_WE)
add_dependencies(gcopter_generate_messages_lisp _gcopter_generate_messages_check_deps_${_filename})
get_filename_component(_filename "/home/fast/Rofly_Software2/src/rofly-software2/planner/gcopterWithReplan/gcopter/msg/fake_state.msg" NAME_WE)
add_dependencies(gcopter_generate_messages_lisp _gcopter_generate_messages_check_deps_${_filename})
get_filename_component(_filename "/home/fast/Rofly_Software2/src/rofly-software2/planner/gcopterWithReplan/gcopter/msg/traj_pva_yaw.msg" NAME_WE)
add_dependencies(gcopter_generate_messages_lisp _gcopter_generate_messages_check_deps_${_filename})

# target for backward compatibility
add_custom_target(gcopter_genlisp)
add_dependencies(gcopter_genlisp gcopter_generate_messages_lisp)

# register target for catkin_package(EXPORTED_TARGETS)
list(APPEND ${PROJECT_NAME}_EXPORTED_TARGETS gcopter_generate_messages_lisp)

### Section generating for lang: gennodejs
### Generating Messages
_generate_msg_nodejs(gcopter
  "/home/fast/Rofly_Software2/src/rofly-software2/planner/gcopterWithReplan/gcopter/msg/traj.msg"
  "${MSG_I_FLAGS}"
  "/opt/ros/noetic/share/std_msgs/cmake/../msg/Header.msg"
  ${CATKIN_DEVEL_PREFIX}/${gennodejs_INSTALL_DIR}/gcopter
)
_generate_msg_nodejs(gcopter
  "/home/fast/Rofly_Software2/src/rofly-software2/planner/gcopterWithReplan/gcopter/msg/fake_state.msg"
  "${MSG_I_FLAGS}"
  "/opt/ros/noetic/share/std_msgs/cmake/../msg/Header.msg"
  ${CATKIN_DEVEL_PREFIX}/${gennodejs_INSTALL_DIR}/gcopter
)
_generate_msg_nodejs(gcopter
  "/home/fast/Rofly_Software2/src/rofly-software2/planner/gcopterWithReplan/gcopter/msg/traj_pva_yaw.msg"
  "${MSG_I_FLAGS}"
  "/opt/ros/noetic/share/std_msgs/cmake/../msg/Header.msg"
  ${CATKIN_DEVEL_PREFIX}/${gennodejs_INSTALL_DIR}/gcopter
)

### Generating Services

### Generating Module File
_generate_module_nodejs(gcopter
  ${CATKIN_DEVEL_PREFIX}/${gennodejs_INSTALL_DIR}/gcopter
  "${ALL_GEN_OUTPUT_FILES_nodejs}"
)

add_custom_target(gcopter_generate_messages_nodejs
  DEPENDS ${ALL_GEN_OUTPUT_FILES_nodejs}
)
add_dependencies(gcopter_generate_messages gcopter_generate_messages_nodejs)

# add dependencies to all check dependencies targets
get_filename_component(_filename "/home/fast/Rofly_Software2/src/rofly-software2/planner/gcopterWithReplan/gcopter/msg/traj.msg" NAME_WE)
add_dependencies(gcopter_generate_messages_nodejs _gcopter_generate_messages_check_deps_${_filename})
get_filename_component(_filename "/home/fast/Rofly_Software2/src/rofly-software2/planner/gcopterWithReplan/gcopter/msg/fake_state.msg" NAME_WE)
add_dependencies(gcopter_generate_messages_nodejs _gcopter_generate_messages_check_deps_${_filename})
get_filename_component(_filename "/home/fast/Rofly_Software2/src/rofly-software2/planner/gcopterWithReplan/gcopter/msg/traj_pva_yaw.msg" NAME_WE)
add_dependencies(gcopter_generate_messages_nodejs _gcopter_generate_messages_check_deps_${_filename})

# target for backward compatibility
add_custom_target(gcopter_gennodejs)
add_dependencies(gcopter_gennodejs gcopter_generate_messages_nodejs)

# register target for catkin_package(EXPORTED_TARGETS)
list(APPEND ${PROJECT_NAME}_EXPORTED_TARGETS gcopter_generate_messages_nodejs)

### Section generating for lang: genpy
### Generating Messages
_generate_msg_py(gcopter
  "/home/fast/Rofly_Software2/src/rofly-software2/planner/gcopterWithReplan/gcopter/msg/traj.msg"
  "${MSG_I_FLAGS}"
  "/opt/ros/noetic/share/std_msgs/cmake/../msg/Header.msg"
  ${CATKIN_DEVEL_PREFIX}/${genpy_INSTALL_DIR}/gcopter
)
_generate_msg_py(gcopter
  "/home/fast/Rofly_Software2/src/rofly-software2/planner/gcopterWithReplan/gcopter/msg/fake_state.msg"
  "${MSG_I_FLAGS}"
  "/opt/ros/noetic/share/std_msgs/cmake/../msg/Header.msg"
  ${CATKIN_DEVEL_PREFIX}/${genpy_INSTALL_DIR}/gcopter
)
_generate_msg_py(gcopter
  "/home/fast/Rofly_Software2/src/rofly-software2/planner/gcopterWithReplan/gcopter/msg/traj_pva_yaw.msg"
  "${MSG_I_FLAGS}"
  "/opt/ros/noetic/share/std_msgs/cmake/../msg/Header.msg"
  ${CATKIN_DEVEL_PREFIX}/${genpy_INSTALL_DIR}/gcopter
)

### Generating Services

### Generating Module File
_generate_module_py(gcopter
  ${CATKIN_DEVEL_PREFIX}/${genpy_INSTALL_DIR}/gcopter
  "${ALL_GEN_OUTPUT_FILES_py}"
)

add_custom_target(gcopter_generate_messages_py
  DEPENDS ${ALL_GEN_OUTPUT_FILES_py}
)
add_dependencies(gcopter_generate_messages gcopter_generate_messages_py)

# add dependencies to all check dependencies targets
get_filename_component(_filename "/home/fast/Rofly_Software2/src/rofly-software2/planner/gcopterWithReplan/gcopter/msg/traj.msg" NAME_WE)
add_dependencies(gcopter_generate_messages_py _gcopter_generate_messages_check_deps_${_filename})
get_filename_component(_filename "/home/fast/Rofly_Software2/src/rofly-software2/planner/gcopterWithReplan/gcopter/msg/fake_state.msg" NAME_WE)
add_dependencies(gcopter_generate_messages_py _gcopter_generate_messages_check_deps_${_filename})
get_filename_component(_filename "/home/fast/Rofly_Software2/src/rofly-software2/planner/gcopterWithReplan/gcopter/msg/traj_pva_yaw.msg" NAME_WE)
add_dependencies(gcopter_generate_messages_py _gcopter_generate_messages_check_deps_${_filename})

# target for backward compatibility
add_custom_target(gcopter_genpy)
add_dependencies(gcopter_genpy gcopter_generate_messages_py)

# register target for catkin_package(EXPORTED_TARGETS)
list(APPEND ${PROJECT_NAME}_EXPORTED_TARGETS gcopter_generate_messages_py)



if(gencpp_INSTALL_DIR AND EXISTS ${CATKIN_DEVEL_PREFIX}/${gencpp_INSTALL_DIR}/gcopter)
  # install generated code
  install(
    DIRECTORY ${CATKIN_DEVEL_PREFIX}/${gencpp_INSTALL_DIR}/gcopter
    DESTINATION ${gencpp_INSTALL_DIR}
  )
endif()
if(TARGET std_msgs_generate_messages_cpp)
  add_dependencies(gcopter_generate_messages_cpp std_msgs_generate_messages_cpp)
endif()

if(geneus_INSTALL_DIR AND EXISTS ${CATKIN_DEVEL_PREFIX}/${geneus_INSTALL_DIR}/gcopter)
  # install generated code
  install(
    DIRECTORY ${CATKIN_DEVEL_PREFIX}/${geneus_INSTALL_DIR}/gcopter
    DESTINATION ${geneus_INSTALL_DIR}
  )
endif()
if(TARGET std_msgs_generate_messages_eus)
  add_dependencies(gcopter_generate_messages_eus std_msgs_generate_messages_eus)
endif()

if(genlisp_INSTALL_DIR AND EXISTS ${CATKIN_DEVEL_PREFIX}/${genlisp_INSTALL_DIR}/gcopter)
  # install generated code
  install(
    DIRECTORY ${CATKIN_DEVEL_PREFIX}/${genlisp_INSTALL_DIR}/gcopter
    DESTINATION ${genlisp_INSTALL_DIR}
  )
endif()
if(TARGET std_msgs_generate_messages_lisp)
  add_dependencies(gcopter_generate_messages_lisp std_msgs_generate_messages_lisp)
endif()

if(gennodejs_INSTALL_DIR AND EXISTS ${CATKIN_DEVEL_PREFIX}/${gennodejs_INSTALL_DIR}/gcopter)
  # install generated code
  install(
    DIRECTORY ${CATKIN_DEVEL_PREFIX}/${gennodejs_INSTALL_DIR}/gcopter
    DESTINATION ${gennodejs_INSTALL_DIR}
  )
endif()
if(TARGET std_msgs_generate_messages_nodejs)
  add_dependencies(gcopter_generate_messages_nodejs std_msgs_generate_messages_nodejs)
endif()

if(genpy_INSTALL_DIR AND EXISTS ${CATKIN_DEVEL_PREFIX}/${genpy_INSTALL_DIR}/gcopter)
  install(CODE "execute_process(COMMAND \"/usr/bin/python3\" -m compileall \"${CATKIN_DEVEL_PREFIX}/${genpy_INSTALL_DIR}/gcopter\")")
  # install generated code
  install(
    DIRECTORY ${CATKIN_DEVEL_PREFIX}/${genpy_INSTALL_DIR}/gcopter
    DESTINATION ${genpy_INSTALL_DIR}
  )
endif()
if(TARGET std_msgs_generate_messages_py)
  add_dependencies(gcopter_generate_messages_py std_msgs_generate_messages_py)
endif()
