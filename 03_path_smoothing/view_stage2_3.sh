#!/usr/bin/env bash
set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"

export ROS_DOMAIN_ID=0
source /opt/ros/humble/setup.bash

PIDS=()
cleanup() {
    for pid in "${PIDS[@]:-}"; do
        kill "$pid" 2>/dev/null || true
    done
}
trap cleanup EXIT INT TERM

ros2 run nav2_map_server map_server --ros-args -p yaml_filename:="${ROOT_DIR}/01_mapping/maps/track4_map.yaml" &
PIDS+=($!)

sleep 2
ros2 lifecycle set /map_server configure
ros2 lifecycle set /map_server activate

python3 "${ROOT_DIR}/03_path_smoothing/visualize_comparison.py" &
PIDS+=($!)

rviz2 -d "${ROOT_DIR}/02_path_planning/rviz/path_planning.rviz"
