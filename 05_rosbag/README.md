# 05 — Rosbag2 Recording (`final_submission_bag`)

## Overview
One-command `ros2 bag record` script for capturing the final dual-car autonomous run on Track 4.

## Recorded Topics (10)
- `/autodrive/f1tenth_1/lidar`, `/autodrive/f1tenth_1/ips`, `/autodrive/f1tenth_1/throttle_command`, `/autodrive/f1tenth_1/steering_command`
- `/autodrive/f1tenth_2/lidar`, `/autodrive/f1tenth_2/ips`, `/autodrive/f1tenth_2/throttle_command`, `/autodrive/f1tenth_2/steering_command`
- `/tf`, `/tf_static`

## How to Run
```bash
cd "/home/admin1/Documents/Drive Simulator Environment Installation"
./05_rosbag/record_dual_bag.sh
```
Press `Ctrl+C` after completing 10+ clean laps to finalize `05_rosbag/final_submission_bag/`.
