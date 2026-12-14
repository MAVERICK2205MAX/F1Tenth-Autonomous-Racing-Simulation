# F1TENTH Autonomous Racing Final Project — Track 4 (Dual-Car)

- **Student Name:** Islam Qaj Mazarul
- **Assigned Track:** Group 4 — `Track4_F1Tenth.fbx`
- **Platform:** Ubuntu 22.04 | ROS 2 Humble | AutoDRIVE Simulator (`ROS_DOMAIN_ID=0`)

## Repository Structure (40 + 10 pts Rubric)

| Folder | Rubric Points | Description |
| :--- | :---: | :--- |
| [`01_mapping/`](01_mapping/README.md) | **10 pts** | `slam_toolbox` launch/config, RViz2 setup, Track 4 `.pgm`/`.yaml` occupancy grid maps, verification plots |
| [`02_path_planning/`](02_path_planning/README.md) | **10 pts** | EDT wall-clearance global path planner (`plan_global_path.py`), `raw_waypoints.csv`, RViz2 visualization |
| [`03_path_smoothing/`](03_path_smoothing/README.md) | **10 pts** | Periodic PCHIP spline smoother (`smooth_path.py`), `smoothed_waypoints.csv`, dual-car `track4_dual_path.csv` with clearances |
| [`04_controller/`](04_controller/README.md) | **10 pts** | Dual-car 50 Hz Smith-predictor Pure Pursuit + feedforward speed + overtaking controller (`car_controller_node.py`) & terminal telemetry |
| [`05_rosbag/`](05_rosbag/README.md) | **10 pts** | `record_dual_bag.sh` capturing both cars' sensors/commands, `/tf`, `/map`, `/f1tenth_{1,2}/race_status`, `/track4_race_hud` |
| [`06_videos/`](06_videos/README.md) | **Videos** | Stage 1 Mapping, Stages 2 & 3 Planning/Smoothing, and Test 1 / Test 2 run recordings |

## Quick Run Commands

```bash
# Test 1: 10 Consecutive Collision-Free Laps (records 05_rosbag/final_submission_bag)
runsim tree

# Test 2: Fastest Lap Run, 10 Laps (records 05_rosbag/test2_fastest_bag)
runsim tree fast
```

Both commands launch the Track 4 Unity simulator, AutoDRIVE ROS 2 bridge, `ros2 bag record`, both car controllers (`f1tenth_1`, `f1tenth_2`), and the 1 Hz terminal telemetry showing **Fastest Lap**, **Average Speed**, **Collisions** (C1 Wall / C2 Wall / Car-Car), and **Overtakes**. Press `Ctrl+C` after completion to cleanly stop and finalize the rosbag.

## Videos & Rosbag Index

- **Mapping Video (10 pts):** [06_videos/Mapping (10 pts).webm](06_videos/Mapping%20(10%20pts).webm)
- **Path Planning & PCHIP Smoothing Video (20 pts):** [06_videos/2 & 3: Global Path Planning & PCHIP Smoothing.webm](06_videos/2%20%26%203%3A%20Global%20Path%20Planning%20%26%20PCHIP%20Smoothing.webm)
- **Test 1 — 10 Collision-Free Laps Video:** [06_videos/10 lap compleate.mkv](06_videos/10%20lap%20compleate.mkv)
- **Dual-Car 10-Lap Run & Overtaking Video:** [06_videos/2 car run same track.webm](06_videos/2%20car%20run%20same%20track.webm)
- **Rosbag2 Archives:** `05_rosbag/final_submission_bag/` & `05_rosbag/test2_fastest_bag/` (CSV exports in `05_rosbag/csv_export/`)

## Test Results (`Track4_Sim` Dual-Car — Verified 10-Lap Run)

| Metric | Car 1 (`f1tenth_1`) | Car 2 (`f1tenth_2`) | Overall / Combined |
| :--- | :---: | :---: | :---: |
| **Completed Laps** | `10 / 10` | `10 / 10` | **Both cars finished (`0` collisions)** |
| **Best Lap Time** | `47.60 s` (Lap 8) | **`47.12 s`** (Lap 2) | **`47.12 s`** |
| **Average Speed** | `0.73 m/s` | `0.78 m/s` | **`0.76 m/s`** |
| **Clean Overtakes** | — | — | **`5`** |
| **Total Collisions** | `0` | `0` | **`0`** |

### Per-Lap Breakdown (seconds)

| Lap | 1 | 2 | 3 | 4 | 5 | 6 | 7 | 8 | 9 | 10 | Best |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **Car 1 (`f1tenth_1`)** | 53.60 | 54.74 | 56.98 | 48.22 | 52.96 | 58.78 | 55.74 | **47.60** | 55.12 | 50.62 | **47.60 s** |
| **Car 2 (`f1tenth_2`)** | 58.64 | **47.12** | 56.42 | 55.74 | 52.94 | 51.10 | 55.90 | 55.46 | 51.32 | 52.26 | **47.12 s** |
