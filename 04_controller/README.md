# Stage 4: Dual-Car Autonomous Control & Telemetry (`04_controller/`) — 10 Points

## Overview
Drives both `f1tenth_1` and `f1tenth_2` simultaneously along the closed-loop Track 4 trajectory (`03_path_smoothing/track4_dual_path.csv`) with zero wall or car-to-car collisions, dynamic straightaway overtaking, and real-time terminal telemetry.

## Control Architecture (`car_controller_node.py`)
1. **50 Hz Command-History Smith Predictor:** Compensates the ~215 ms Unity IPS/IMU update period and ~150 ms steering servo lag by rolling forward the last 16 `(throttle, steering)` commands using the identified vehicle model (`acc = 60*th - 2.2*v - 0.8*|st|`, `wheelbase = 0.324 m`).
2. **Lag-Tolerant Adaptive Pure Pursuit:** Uses speed-scaled lookahead (`0.92–2.05 m`), yaw-rate damping (`0.05`), low-pass filtering, slew-rate limiting (`±0.10`/tick), and LiDAR side-wall repulsion (`< 0.28 m`) to eliminate straightaway S-weaving.
3. **Feedforward-Dominant Smooth Speed Control:** Combines curvature-preview speed scheduling (`2.0 m` ahead), aerodynamic/steering feedforward, and gentle PI feedback (`kp = 0.016, ki = 0.008`, `±0.008`/tick throttle slew limit).
   - **`stability` mode (Test 1 — 10 laps):** `0.90 m/s` corners, `1.35 – 1.90 m/s` straights.
   - **`fast` mode (Test 2 — Fastest lap):** `1.00 m/s` corners, `1.50 – 2.10 m/s` straights.
4. **Path-Coordinate Anti-Collision & Overtaking:** Checks `2.2 m` wall-clearance lookahead (`0.42 m` wall margin fused with live LiDAR), selects the wider passing lane (`±0.62 m`), yields single-file in narrow pinches, and enforces a `0.90 m` front emergency brake bubble.

## Terminal Telemetry (`race_hud_popup.py`)
Prints a clean 1 Hz dashboard showing **Test Mode**, **Car 1 & Car 2 Lap / Speed / State / Best Lap**, **Fastest Lap**, **Average Speed** (Overall, C1, C2), **Collisions** (Total, C1 Wall, C2 Wall, Car-Car), **Overtakes**, and **Rosbag2 Path**.

## Key Files, Video & Run Commands
- **Combined Video:** [Watch on YouTube — Test 1 (`01:16 – 05:47`)](https://youtu.be/oaNBOavfYBI?t=76) | [Dual-Car 10-Lap Overtaking (`05:47 – 15:16`)](https://youtu.be/oaNBOavfYBI?t=347)
- `run_complete_race.sh` / `runsim tree`: One-command launcher (Unity Sim + Bridge + Rosbag2 + Dual Controllers + Terminal Telemetry).
- `dual_car_race.launch.py`: ROS 2 launch file accepting `race_mode`, `target_laps`, and `bag_path`.

```bash
# Test 1: 10 collision-free laps (stability mode)
runsim tree

# Test 2: Fastest lap (fast mode, 10 laps)
runsim tree fast
```

## All Files in `04_controller/`

| File | Type | Details |
| :--- | :--- | :--- |
| [`car_controller_node.py`](car_controller_node.py) | Python **[MAIN]** | Adaptive Pure Pursuit + PI speed + LiDAR safety controller |
| [`single_car_control.launch.py`](single_car_control.launch.py) | Launch **[MAIN]** | Launches single-car autonomous controller |
| [`dual_car_race.launch.py`](dual_car_race.launch.py) | Launch **[MAIN]** | Launches dual-car racing & overtaking |
| [`dual_car_control.launch.py`](dual_car_control.launch.py) | Launch | Dual-car control launch file |
| [`controller_params.yaml`](controller_params.yaml) | Config | Controller gains, lookahead, and speed limits |
| [`planned_path_follower.py`](planned_path_follower.py) | Python | Planned path follower node |
| [`follow_path_lidar.py`](follow_path_lidar.py) | Python | Path follower with LiDAR obstacle avoidance |
| [`lap_timer_hud.py`](lap_timer_hud.py) | Python | Terminal lap timer & collision tracker |
| [`race_hud_popup.py`](race_hud_popup.py) | Python | Pop-up telemetry HUD |
| [`green_path_viewer.py`](green_path_viewer.py) | Python | RViz2 green path marker publisher |
| [`show_green_path.py`](show_green_path.py) | Python | Green path display helper |
| [`dual_teleop.py`](dual_teleop.py) | Python | Dual-car manual teleop |
| [`one_car_test.py`](one_car_test.py) | Python | Single-car test script |
| [`planned_180_lidar.py`](planned_180_lidar.py) | Python | 180° LiDAR test |
| [`rotate_180.py`](rotate_180.py) | Python | 180° rotation test |
| [`single_car_map_test.py`](single_car_map_test.py) | Python | Single-car map verification |
| [`run_complete_race.sh`](run_complete_race.sh) | Script | Full race runner |
| [`start_10lap_race.sh`](start_10lap_race.sh) | Script | 10-lap race starter |
