#!/usr/bin/env bash
set +u
export AMENT_TRACE_SETUP_FILES=""
export COLCON_TRACE=""
export ROS_DOMAIN_ID=0

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
BAG_NAME="${1:-final_submission_bag}"
BAG_DIR="${SCRIPT_DIR}/${BAG_NAME}"

source /opt/ros/humble/setup.bash

rm -rf "${BAG_DIR}"

exec ros2 bag record -o "${BAG_DIR}" \
  -e "/autodrive/f1tenth_1/.*|/autodrive/f1tenth_2/.*|/f1tenth_1/race_status|/f1tenth_2/race_status|/track4_race_hud|/tf|/tf_static|/map"
