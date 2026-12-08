# 04 — Dual-Car Controller & Lap Timer HUD (`Track 4`)

## Overview
Runs two independent controllers simultaneously on **Track 4 (`Track4_F1Tenth.fbx`)** in a single AutoDRIVE Simulator instance, plus a live terminal **Lap Timer HUD**.

- **`f1tenth_1` (Primary Racer):** Pure-Pursuit + PD steering + curvature-aware throttle + LiDAR forward-sector dynamic overtaking (`±0.55 m` lateral shift) + side-wall repulsion.
- **`f1tenth_2` (Steady Cruise Car):** Independent Pure-Pursuit + PD controller at steady cruise pace (`base_throttle: 0.20`, `lane_offset: 0.15 m`) with emergency braking.
- **`lap_timer_hud`:** Live terminal HUD displaying current lap, individual lap history, `0/10` clean streak, and fastest lap for both cars.

## Files
- [`car_controller_node.py`](car_controller_node.py): Parameterized controller node (`ROS_DOMAIN_ID=0`).
- [`lap_timer_hud.py`](lap_timer_hud.py): Live terminal Lap Timer HUD node.
- [`dual_teleop.py`](dual_teleop.py): Single-terminal dual-car keyboard teleop (`WASD+Q` / `IJKL+U`).
- [`controller_params.yaml`](controller_params.yaml): Tuned parameters for `f1tenth_1`, `f1tenth_2`, and `lap_timer_hud`.
- [`dual_car_control.launch.py`](dual_car_control.launch.py): Launches both controllers + HUD (`throttle_scale:=1.0` for Test 1, `throttle_scale:=1.25` for Test 2).

## How to Run
```bash
cd "/home/admin1/Documents/Drive Simulator Environment Installation"
source /opt/ros/humble/setup.bash
# Test 1 (10 clean laps):
ros2 launch 04_controller/dual_car_control.launch.py
# Test 2 (Fastest lap):
ros2 launch 04_controller/dual_car_control.launch.py throttle_scale:=1.25
```
