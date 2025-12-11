#!/bin/bash

# =======================================================
#      Cartographer Map Saving Script - Enhanced
# =======================================================
# 使用方法:
#   ./save_map_pro.sh <your-map-name>
# 示例:
#   ./save_map_pro.sh my_office_map
# =======================================================

# --- 检查输入 ---
if [ -z "$1" ]; then
  echo "Error: No map name provided."
  echo "Usage: $0 <map_name>"
  exit 1
fi

# --- 配置区 ---
MAP_NAME=$1
SAVE_DIR="/home/qijiu/ros2_clean_ws/src/esp32_robot_slam/maps"

# 检查保存目录是否存在，如果不存在则创建
mkdir -p ${SAVE_DIR}

PBSTREAM_FILE="${SAVE_DIR}/${MAP_NAME}.pbstream"
MAP_FILESTEM="${SAVE_DIR}/${MAP_NAME}"

# --- 执行区 ---
echo "Starting map saving process for map: ${MAP_NAME}"

# 步骤 1: 结束轨迹
echo "Step 1/3: Finishing trajectory 0..."
ros2 service call /finish_trajectory cartographer_ros_msgs/srv/FinishTrajectory "{trajectory_id: 0}"
if [ $? -ne 0 ]; then
    echo "Error: Failed to finish trajectory. Is Cartographer running? Aborting."
    exit 1
fi
echo "Trajectory finished successfully."
sleep 2

# 步骤 2: 写入.pbstream
echo "Step 2/3: Writing state to ${PBSTREAM_FILE}..."
ros2 service call /write_state cartographer_ros_msgs/srv/WriteState "{filename: '${PBSTREAM_FILE}', include_unfinished_submaps: false}"
if [ $? -ne 0 ]; then
    echo "Error: Failed to write state. Aborting."
    exit 1
fi
echo "State written successfully."

# 步骤 3: 转换地图
echo "Step 3/3: Converting .pbstream to .pgm and .yaml files..."
ros2 run cartographer_ros cartographer_pbstream_to_ros_map -pbstream_filename=${PBSTREAM_FILE} -map_filestem=${MAP_FILESTEM}
if [ $? -ne 0 ]; then
    echo "Error: Failed to convert pbstream to map. Please check for errors above."
    exit 1
fi

echo "-------------------------------------------------------"
echo "Map saving process completed!"
echo "Navigation map saved as:"
echo "  - ${MAP_FILESTEM}.pgm"
echo "  - ${MAP_FILESTEM}.yaml"
echo "-------------------------------------------------------"

exit 0