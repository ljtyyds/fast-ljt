#!/bin/bash

# 主目录路径
BASE_DIR="$HOME"
BAG_PREFIX="rofly-bag-"
BAG_EXTENSION=".bag"
ACTIVE_EXTENSION=".active"
MAX_BAGS=20

# 获取现有rosbag文件编号
get_existing_bag_numbers() {
  ls "$BASE_DIR" | grep -oP "${BAG_PREFIX}\\d+(${BAG_EXTENSION}|${BAG_EXTENSION}${ACTIVE_EXTENSION})" | \
    grep -oP "\\d+" | sort -n
}

# 补齐缺失的bag编号（确保编号连续）
normalize_bag_numbers() {
  local numbers=($(get_existing_bag_numbers))
  local expected_number=1
  
  for number in "${numbers[@]}"; do
    if [ "$number" -ne "$expected_number" ]; then
      if [ -f "$BASE_DIR/${BAG_PREFIX}${number}${BAG_EXTENSION}" ]; then
        mv "$BASE_DIR/${BAG_PREFIX}${number}${BAG_EXTENSION}" "$BASE_DIR/${BAG_PREFIX}${expected_number}${BAG_EXTENSION}"
      fi
      if [ -f "$BASE_DIR/${BAG_PREFIX}${number}${BAG_EXTENSION}${ACTIVE_EXTENSION}" ]; then
        mv "$BASE_DIR/${BAG_PREFIX}${number}${BAG_EXTENSION}${ACTIVE_EXTENSION}" "$BASE_DIR/${BAG_PREFIX}${expected_number}${BAG_EXTENSION}${ACTIVE_EXTENSION}"
      fi
    fi
    ((expected_number++))
  done
}

# 删除最旧的bag文件（包括 .active）
shift_bag_files() {
  local numbers=($(get_existing_bag_numbers))
  local oldest_number=${numbers[0]}
  
  rm -f "$BASE_DIR/${BAG_PREFIX}${oldest_number}${BAG_EXTENSION}"
  rm -f "$BASE_DIR/${BAG_PREFIX}${oldest_number}${BAG_EXTENSION}${ACTIVE_EXTENSION}"
}

# 获取当前bag文件编号
get_next_bag_number() {
  normalize_bag_numbers  # 先确保编号连续
  local numbers=($(get_existing_bag_numbers))
  if [ ${#numbers[@]} -eq 0 ]; then
    echo 1
  elif [ ${#numbers[@]} -ge $MAX_BAGS ]; then
    shift_bag_files
    normalize_bag_numbers  # 再次确保编号连续
    echo $MAX_BAGS
  else
    echo $((numbers[-1] + 1))
  fi
}

# 主函数
main() {
  local next_number=$(get_next_bag_number)
  local bag_filename="${BAG_PREFIX}${next_number}${BAG_EXTENSION}"

  echo "Start to Record: $bag_filename"
  rosbag record -O "$BASE_DIR/$bag_filename" -e "(.*)cpu_monitor(.*)" \
    /error_occurred /emer_state /tobe_grid/grid_map/mapodom /move_base_simple/goal \
    /move_base_simple/from_odom_goal /cpu_temp /cloud_registered /Odometry_imu \
    /global_planning_node/surface /visualizer/trajectory /visualizer/mesh \
    /visualizer/edge /mavros/distance_sensor/rangefinder_pub \
    /mavros/local_position/odom /setpoints_cmd /mavros/setpoint_raw/local \
    /planner_state /mavros/setpoint_raw/target_local /livox/lidar /livox/imu \
    /mavros/imu/data_raw /ctrl_state /camera0/image_raw/compressed \
    /camera2/image_raw/compressed /Odometry /sleep_time1 /sleep_time2 /rofly/ground_air_flag \
    /down/usb_cam/image_raw/compressed /forward/usb_cam/image_raw/compressed \
    --tcpnodelay __name:=bag_record

  echo "Recording Completed: $BASE_DIR/$bag_filename"
}

# 执行主函数
main
