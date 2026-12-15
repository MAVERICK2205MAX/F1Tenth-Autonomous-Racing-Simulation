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
- **Video:** [Watch on YouTube (`00:00 – 00:41`)](https://youtu.be/oaNBOavfYBI?t=0)
```bash
ROS_DOMAIN_ID=0 ros2 launch 01_mapping/launch/slam_mapping.launch.py
```

## All Files in `01_mapping/`

| File | Type | Details |
| :--- | :--- | :--- |
| [`auto_mapper_driver.py`](auto_mapper_driver.py) | Python **[MAIN]** | Autonomous 1-lap exploration driver with LiDAR wall repulsion |
| [`launch/slam_mapping.launch.py`](launch/slam_mapping.launch.py) | Launch **[MAIN]** | Launches `slam_toolbox` online async SLAM node |
| [`config/mapper_params_online_async.yaml`](config/mapper_params_online_async.yaml) | Config | `slam_toolbox` parameters (`0.05 m` resolution, scan/odom topics) |
| [`rviz/slam_mapping.rviz`](rviz/slam_mapping.rviz) | RViz2 | RViz2 visualization layout for live SLAM mapping |
| [`save_map.sh`](save_map.sh) | Script | Saves the live `/map` topic to `.pgm` + `.yaml` |
| [`slam_mapping.png`](slam_mapping.png) | PNG | Live SLAM mapping screenshot |
| [`track4_map.png`](track4_map.png) | PNG | `Track4_Exact.pgm` converted to PNG |
| [`Main Map.png`](Main%20Map.png) | PNG | Full Track 4 map overview |
| [`track4_full_map.png`](track4_full_map.png) | PNG | Full occupancy grid preview |
| [`track4_walls_check.png`](track4_walls_check.png) | PNG | Wall boundary verification image |
| [`track4_centerline_check.png`](track4_centerline_check.png) | PNG | Centerline extraction verification image |
| [`track4_closed_preview.png`](track4_closed_preview.png) | PNG | Closed-loop occupancy grid preview |
| [`track4_centerline.csv`](track4_centerline.csv) | CSV | Extracted track centerline coordinates |
| [`maps/track4.pgm`](maps/track4.pgm) / [`.yaml`](maps/track4.yaml) | Map | Base wall occupancy grid + metadata |
| [`maps/track4_map.pgm`](maps/track4_map.pgm) / [`.yaml`](maps/track4_map.yaml) | Map | Cleaned closed-loop occupancy grid |
| [`maps/track4_map_closed.pgm`](maps/track4_map_closed.pgm) / [`.yaml`](maps/track4_map_closed.yaml) | Map | Closed-loop map for planning |
| [`maps/track4_planning.pgm`](maps/track4_planning.pgm) / [`.yaml`](maps/track4_planning.yaml) | Map | Inflation-ready planning map |
| [`maps/track4_map_obstacles.pgm`](maps/track4_map_obstacles.pgm) | Map | Obstacle layer occupancy grid |
| [`maps/track4_map_live.png`](maps/track4_map_live.png) | PNG | Live map capture |

## Preview
![SLAM Mapping](slam_mapping.png)
![Track 4 Map](track4_map.png)
