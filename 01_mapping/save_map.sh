#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
MAP_DIR="${SCRIPT_DIR}/maps"
mkdir -p "${MAP_DIR}"

source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=0
ros2 run nav2_map_server map_saver_cli -f "${MAP_DIR}/track4_map"
echo "Saved map to ${MAP_DIR}/track4_map.pgm and ${MAP_DIR}/track4_map.yaml"
