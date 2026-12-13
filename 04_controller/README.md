# Stage 4: Single-Car Autonomous Controller & Lap Timer (`04_controller/`)

## Overview
Drives `f1tenth_1` along `03_path_smoothing/smoothed_waypoints.csv` using Pure Pursuit + PD steering (`wheelbase = 0.324 m`) and LiDAR wall-safety repulsion while keeping `f1tenth_2` parked (`0.0` throttle/steering).

## ROS 2 Topics (`ROS_DOMAIN_ID=0`)
- **Inputs:** `/autodrive/f1tenth_1/ips`, `/autodrive/f1tenth_1/lidar`, `/autodrive/f1tenth_1/speed`, `/autodrive/f1tenth_1/imu`
- **Outputs:** `/autodrive/f1tenth_1/throttle_command`, `/autodrive/f1tenth_1/steering_command`

## Key Files
- `single_car_control.launch.py`: Launches `f1tenth_1` controller, `f1tenth_2` parker, and `lap_timer_hud.py` with `speed_scale` argument.
- `car_controller_node.py`: Pure Pursuit + PD + LiDAR safety controller.
- `lap_timer_hud.py`: Live terminal HUD showing lap #, elapsed time, completed lap times, collisions, and fastest lap.
- `controller_params.yaml`: Tuned controller gains and speed parameters.

## Run
```bash
# Test 1: 10 consecutive collision-free laps
ROS_DOMAIN_ID=0 ros2 launch 04_controller/single_car_control.launch.py speed_scale:=1.0

# Test 2: Fastest single lap
ROS_DOMAIN_ID=0 ros2 launch 04_controller/single_car_control.launch.py speed_scale:=1.30
```
