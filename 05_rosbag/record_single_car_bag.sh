#!/usr/bin/env bash
set +u
export AMENT_TRACE_SETUP_FILES=""
export COLCON_TRACE=""
export ROS_DOMAIN_ID=0

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
BAG_DIR="${SCRIPT_DIR}/final_submission_bag"

source /opt/ros/humble/setup.bash

rm -rf "${BAG_DIR}"

exec ros2 bag record -o "${BAG_DIR}" \
  /autodrive/f1tenth_1/ips \
  /autodrive/f1tenth_1/lidar \
  /autodrive/f1tenth_1/speed \
  /autodrive/f1tenth_1/imu \
  /autodrive/f1tenth_1/throttle_command \
  /autodrive/f1tenth_1/steering_command \
  /tf \
  /tf_static \
  /map
