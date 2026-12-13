#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
MAP_DIR="${SCRIPT_DIR}/maps"
mkdir -p "${MAP_DIR}"

source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=0
ros2 run nav2_map_server map_saver_cli -f "${MAP_DIR}/track4_map"

# Clean hazy near-free / faint-wall pixels in track4_map.pgm
python3 - "${MAP_DIR}/track4_map.pgm" <<'PYEOF'
import sys, cv2, numpy as np
path = sys.argv[1]
img = cv2.imread(path, cv2.IMREAD_GRAYSCALE)
if img is not None:
    img[img >= 220] = 254
    img[img <= 100] = 0
    cv2.imwrite(path, img)
    print(f"Sharpened {path} (walls=0, free=254)")
PYEOF

echo "Saved map to ${MAP_DIR}/track4_map.pgm and ${MAP_DIR}/track4_map.yaml"
