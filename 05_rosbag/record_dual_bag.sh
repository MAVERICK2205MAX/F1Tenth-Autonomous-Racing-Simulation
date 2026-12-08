#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
BAG_DIR="${SCRIPT_DIR}/final_submission_bag"

if [ -d "${BAG_DIR}" ]; then
  BACKUP_DIR="${BAG_DIR}.bak_$(date +%Y%m%d_%H%M%S)"
  echo "Backing up existing bag to ${BACKUP_DIR}"
  mv "${BAG_DIR}" "${BACKUP_DIR}"
fi

source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=0
if [ -f "${HOME}/autodrive_ws/install/setup.bash" ]; then
  source "${HOME}/autodrive_ws/install/setup.bash"
fi

echo "Recording dual-car Track 4 run into ${BAG_DIR} (Ctrl+C to stop)..."
ros2 bag record -o "${BAG_DIR}" \
  /autodrive/f1tenth_1/lidar \
  /autodrive/f1tenth_1/ips \
  /autodrive/f1tenth_1/speed \
  /autodrive/f1tenth_1/throttle_command \
  /autodrive/f1tenth_1/steering_command \
  /autodrive/f1tenth_2/lidar \
  /autodrive/f1tenth_2/ips \
  /autodrive/f1tenth_2/speed \
  /autodrive/f1tenth_2/throttle_command \
  /autodrive/f1tenth_2/steering_command \
  /tf \
  /tf_static
