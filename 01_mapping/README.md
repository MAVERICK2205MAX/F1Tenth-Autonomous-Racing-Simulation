# Stage 1: Mapping (`01_mapping/`)

## Overview
Generates the Track 4 occupancy grid map (`track4_map.pgm` / `track4_map.yaml`) at `0.05 m/px` resolution (`origin: [-7.5, -11.5, 0.0]`) in the AutoDRIVE ROS 2 frame (`ros_x = unity_z`, `ros_y = -unity_x`).

## Key Files
- `maps/track4.pgm`, `maps/track4.yaml`: Raw wall occupancy grid rasterized from `Barreras_Collider` in `Track4_F1Tenth.fbx`.
- `maps/track4_map.pgm`, `maps/track4_map.yaml`: Active closed-loop Track 4 occupancy map (`254` free space, `0` walls, `205` unknown).
- `launch/slam_mapping.launch.py`, `config/mapper_params_online_async.yaml`, `rviz/slam_mapping.rviz`: `slam_toolbox` online async SLAM configuration on `/autodrive/f1tenth_1/lidar` (`ROS_DOMAIN_ID=0`).
- `auto_mapper_driver.py`: Autonomous 1-lap mapping driver with wall safety and `save_map.sh` auto-save.

## Run
```bash
ROS_DOMAIN_ID=0 ros2 launch 01_mapping/launch/slam_mapping.launch.py
```
