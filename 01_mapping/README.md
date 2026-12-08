# 01 — Mapping (`slam_toolbox` on Track 4)

## Overview
This module configures `slam_toolbox` (online asynchronous mode) to build a 2D occupancy grid map of **Track 4 (`Track4_F1Tenth.fbx`)** in the AutoDRIVE Simulator.

## AutoDRIVE TF & Topic Configuration
In AutoDRIVE, the simulator publishes:
- **LiDAR topic:** `/autodrive/f1tenth_1/lidar` (`sensor_msgs/msg/LaserScan`, `frame_id: lidar`)
- **Odometry TF:** `map -> f1tenth_1`

To avoid a frame name collision with AutoDRIVE's `map` frame, `slam_toolbox` is configured in [`config/mapper_params_online_async.yaml`](config/mapper_params_online_async.yaml) with:
- `odom_frame: map`
- `map_frame: slam_map`
- `base_frame: f1tenth_1`
- `scan_topic: /autodrive/f1tenth_1/lidar`

Resulting TF chain:
```text
slam_map -> map -> f1tenth_1 -> lidar
```

## Files
- [`config/mapper_params_online_async.yaml`](config/mapper_params_online_async.yaml): `slam_toolbox` parameters tuned for AutoDRIVE.
- [`launch/slam_mapping.launch.py`](launch/slam_mapping.launch.py): Launch file for online asynchronous SLAM.
- [`save_map.sh`](save_map.sh): Saves the generated map to `maps/track4_map.pgm` and `maps/track4_map.yaml`.
- `maps/`: Output directory for the saved Track 4 occupancy grid.

## How to Run
1. **Start AutoDRIVE Simulator** with `Track4_F1Tenth.fbx` loaded.
2. **Start the AutoDRIVE ROS 2 Bridge & Teleop** (in `~/autodrive_ws`):
   ```bash
   source /opt/ros/humble/setup.bash
   source ~/autodrive_ws/install/setup.bash
   ros2 launch autodrive_f1tenth simulator_bringup_rviz.launch.py
   ```
3. **Launch SLAM Mapping** (from this repo root):
   ```bash
   source /opt/ros/humble/setup.bash
   ros2 launch 01_mapping/launch/slam_mapping.launch.py
   ```
4. **Drive slowly** around Track 4 (1–2 full laps) using teleop until the map is clean and closed.
5. **Save the map**:
   ```bash
   ./01_mapping/save_map.sh
   ```
