# Stage 1: Mapping (`01_mapping/`) — 10 Points

## Overview
Generates the Track 4 2D occupancy grid map (`track4_map.pgm` / `track4_map.yaml`) at `0.05 m/pixel` resolution (`origin: [-7.5, -11.5, 0.0]`) in the AutoDRIVE ROS 2 coordinate frame (`ros_x = unity_z`, `ros_y = -unity_x`).

## Method & Pipeline
1. **Online Async SLAM (`slam_toolbox`):** Configured in `config/mapper_params_online_async.yaml` and launched via `launch/slam_mapping.launch.py` using `/autodrive/f1tenth_1/lidar` and odometry TF on `ROS_DOMAIN_ID=0`.
2. **Autonomous Exploration (`auto_mapper_driver.py`):** Safely drives 1 full loop around Track 4 with LiDAR wall repulsion while `slam_toolbox` builds the grid, then saves via `save_map.sh`.
3. **Closed-Loop & Planning Grids:**
   - `maps/track4.pgm` / `maps/track4.yaml`: Base wall occupancy grid from `Track4_F1Tenth.fbx`.
   - `maps/track4_map.pgm` / `maps/track4_map.yaml`: Cleaned closed-loop occupancy grid (`254` free, `0` wall, `205` unknown).
   - `maps/track4_map_closed.pgm`, `maps/track4_planning.pgm`: Inflation-ready maps for Stage 2 planning.
   - Verification images: `track4_full_map.png`, `track4_walls_check.png`, `track4_centerline_check.png`.

## Video & Run
- **Video:** [`06_videos/Track4_Final_Project_Complete.mp4`](../06_videos/Track4_Final_Project_Complete.mp4) (`00:00 – 01:22`)
```bash
ROS_DOMAIN_ID=0 ros2 launch 01_mapping/launch/slam_mapping.launch.py
```
