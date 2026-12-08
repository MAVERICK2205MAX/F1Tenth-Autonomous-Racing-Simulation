# F1TENTH Autonomous Racing Final Project — Track 4 (Dual-Car)

- **Student Name:** Islam Qaj Mazarul
- **Assigned Track:** Group 4 — `Track4_F1Tenth.fbx`
- **Platform:** Ubuntu 22.04 | ROS 2 Humble | AutoDRIVE Simulator (`ROS_DOMAIN_ID=0`)

## Repository Structure (40 + 10 pts Rubric)

| Folder | Rubric Component | Description |
| :--- | :--- | :--- |
| [`01_mapping/`](01_mapping/README.md) | Mapping (10 pts) | `slam_toolbox` launch/config, RViz2 config, saved Track 4 `.pgm`/`.yaml` map |
| [`02_path_planning/`](02_path_planning/README.md) | Path Planning (10 pts) | A\* + EDT global path planner, `raw_waypoints.csv`, RViz2 visualization |
| [`03_path_smoothing/`](03_path_smoothing/README.md) | Path Smoothing (10 pts) | Periodic PCHIP smoother, `smoothed_waypoints.csv`, raw-vs-smoothed plot |
| [`04_controller/`](04_controller/README.md) | Dual-Car Control (10 pts) | Independent `f1tenth_1` (overtaking) & `f1tenth_2` controllers + Lap Timer HUD |
| [`05_rosbag/`](05_rosbag/README.md) | Rosbag2 File (10 pts) | One-command `record_dual_bag.sh` recording both cars + `/tf` |
| [`06_videos/`](06_videos/README.md) | Videos | Demonstration videos (10 clean laps + fastest lap with HUD) |

## Submission Links
- **Video 1 — Stage 1 SLAM Mapping:** `<ADD_LINK_HERE>`
- **Video 2 — Stages 2 & 3 Global Planning & PCHIP Smoothing (RViz2):** `<ADD_LINK_HERE>`
- **Video 3 — Test 1: 10 Consecutive Collision-Free Laps (with Lap Timer HUD):** `<ADD_LINK_HERE>`
- **Video 4 — Test 2: Fastest Single Lap (with Lap Timer HUD):** `<ADD_LINK_HERE>`
- **Rosbag2 Archive (`final_submission_bag`):** `<ADD_LINK_HERE>`

## Lap Time Results (`f1tenth_1` — Track 4)

| Lap | Time (s) | Status |
| :---: | :---: | :---: |
| 1 | `--` | `--` |
| 2 | `--` | `--` |
| 3 | `--` | `--` |
| 4 | `--` | `--` |
| 5 | `--` | `--` |
| 6 | `--` | `--` |
| 7 | `--` | `--` |
| 8 | `--` | `--` |
| 9 | `--` | `--` |
| 10 | `--` | `--` |
| **Fastest Lap** | **`--`** | **Test 2** |
