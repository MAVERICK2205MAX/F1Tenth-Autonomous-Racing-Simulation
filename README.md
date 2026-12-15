# F1TENTH Autonomous Racing Simulation — Track 4 Dual-Car (ROS 2 Humble)

> **FINAL PROJECT VIDEO SUBMISSION (ALL 4 STAGES IN 1 COMBINED VIDEO — `15:16`):**  
> [![Watch on YouTube — F1TENTH Track 4 Autonomous Racing Complete Submission](https://img.youtube.com/vi/oaNBOavfYBI/maxresdefault.jpg)](https://youtu.be/oaNBOavfYBI)  
> **[Watch on YouTube — F1TENTH Track 4 Autonomous Racing Complete Submission](https://youtu.be/oaNBOavfYBI)**  
> - **[`00:00 – 00:41`](https://youtu.be/oaNBOavfYBI?t=0) | Part 1 — Stage 1 SLAM Mapping (10 pts):** `slam_toolbox` autonomous 1-lap mapping of Track 4  
> - **[`00:41 – 01:16`](https://youtu.be/oaNBOavfYBI?t=41) | Part 2 — Stages 2 & 3 Global Path Planning & PCHIP Smoothing (20 pts):** EDT global planner + periodic PCHIP trajectory in RViz2  
> - **[`01:16 – 05:47`](https://youtu.be/oaNBOavfYBI?t=76) | Part 3 — Test 1: 10 Consecutive Collision-Free Laps:** Stability & trajectory-tracking precision evaluation  
> - **[`05:47 – 15:16`](https://youtu.be/oaNBOavfYBI?t=347) | Part 4 — Test 2 / Dual-Car 10-Lap Racing & Overtaking (10 pts):** Both `f1tenth_1` & `f1tenth_2` completing `10/10` laps (`47.12 s` fastest lap, `5` clean overtakes, `0` collisions)

---

## Assignment — Explanations and Source Code (40 points)

The four required technical sections are indexed directly below. Each section links to its explanation and Python source.

| Required category | Explanation | Code | Source status |
| :--- | :--- | :--- | :--- |
| Mapping (10) | [SLAM map representation & processing](01_mapping/README.md) | [`auto_mapper_driver.py`](01_mapping/auto_mapper_driver.py), [`slam_mapping.launch.py`](01_mapping/launch/slam_mapping.launch.py) | Verified (`Track4_Exact.pgm`, `slam_mapping.png`) |
| Path planning (10) | [Dijkstra global path planner](02_path_planning/README.md) | [`plan_global_path.py`](02_path_planning/plan_global_path.py) | Verified (`raw_waypoints.csv`, `dijkstra_raw_path.png`) |
| Path smoothing (10) | [PCHIP spline smoothing](03_path_smoothing/README.md) | [`smooth_path.py`](03_path_smoothing/smooth_path.py) | Verified (`smoothed_waypoints.csv`, `pchip_smoothed_path.png`) |
| Control (10) | [Adaptive Pure Pursuit, PI & LiDAR](04_controller/README.md) | [`car_controller_node.py`](04_controller/car_controller_node.py), [`single_car_control.launch.py`](04_controller/single_car_control.launch.py), [`dual_car_race.launch.py`](04_controller/dual_car_race.launch.py) | Verified (10/10 laps, 0 collisions, rosbag2 recorded) |

---

## Student & Project Information
- **Course:** Autonomous Vehicles (II PAO 2026)
- **Student:** ISLAM KAZI MD MAJHARUL | Student ID: `20251588` | GitHub: [`MAVERICK2205MAX`](https://github.com/MAVERICK2205MAX)
- **Group:** Group 4
- **Assigned Circuit:** **Track 4** (`Track4_F1Tenth.fbx` / `track4_map.pgm`, `39.94 m` lap length, `0.05 m/px` resolution)
- **ROS 2 Distribution:** ROS 2 Humble Hawksbill (Ubuntu 22.04 LTS, `ROS_DOMAIN_ID=0`)
- **Simulator Base:** AutoDRIVE F1TENTH Simulator (`Track4_Sim` + `autodrive_f1tenth` ROS 2 bridge)

---

## Table of Contents
1. [Algorithm Overview (4-Stage Autonomous Pipeline)](#1-algorithm-overview-4-stage-autonomous-pipeline)
2. [Verified 10-Lap Dual-Car Results](#2-verified-10-lap-dual-car-results)
3. [Repository & Code Structure (40 + 10 pts Rubric)](#3-repository--code-structure-40--10-pts-rubric)
4. [Dual-Car Controller Architecture](#4-dual-car-controller-architecture)
5. [Execution Instructions (Test 1 & Test 2)](#5-execution-instructions-test-1--test-2)
6. [ROS 2 Bag Recording, CSV Export & Playback](#6-ros-2-bag-recording-csv-export--playback)

---

## 1. Algorithm Overview (4-Stage Autonomous Pipeline)

1. **Stage 1 — SLAM Mapping ([`01_mapping/`](01_mapping/README.md)):**
   - Runs `slam_toolbox` (`online_async`) on `/autodrive/f1tenth_1/lidar` and odometry TF while `auto_mapper_driver.py` explores one full loop around Track 4.
   - Generates `track4_map.pgm` / `track4_map.yaml` (`0.05 m/px`, `origin: [-7.5, -11.5, 0.0]`) in the AutoDRIVE ROS 2 frame (`ros_x = unity_z`, `ros_y = -unity_x`).
2. **Stage 2 — Global Path Planning ([`02_path_planning/`](02_path_planning/README.md)):**
   - Builds an Euclidean Distance Transform (EDT) clearance field over `track4_map.pgm` enforcing `>= 0.35 m` wall clearance and extracts 65 ordered clockwise waypoints (`raw_waypoints.csv`).
3. **Stage 3 — Periodic PCHIP Smoothing ([`03_path_smoothing/`](03_path_smoothing/README.md)):**
   - Smooths the coarse waypoints via periodic `PchipInterpolator` (`smoothed_waypoints.csv`, 327 pts) and generates the verified 399-point dual-car closed-loop racing path [`track4_dual_path.csv`](03_path_smoothing/track4_dual_path.csv) (`39.94 m`, `0.100 m` spacing) with precomputed `curvature`, `left_clear`, and `right_clear` (`245/399` wide overtaking points).
4. **Stage 4 — Lag-Compensated Dual-Car Control ([`04_controller/`](04_controller/README.md)):**
   - **50 Hz Command-History Smith Predictor:** Compensates the ~215 ms Unity IPS/IMU period and ~150 ms steering servo lag (`acc = 60*th - 2.2*v - 0.8*|st|`, `wheelbase = 0.324 m`).
   - **Adaptive Pure Pursuit + Yaw-Rate Damping:** Uses speed-scaled lookahead (`0.92–2.05 m`), yaw-rate damping (`0.05`), steering slew-rate clamp (`±0.10`/tick), and LiDAR side-wall guard (`< 0.28 m`).
   - **Feedforward-Dominant Speed Control:** Combines `2.0 m` curvature preview with gentle PI (`kp = 0.016, ki = 0.008`, `±0.008`/tick slew limit) — `stability` (`0.90–1.90 m/s`) and `fast` (`1.00–2.10 m/s`).
   - **Anti-Collision & Straightaway Overtaking:** Checks `2.2 m` wall-clearance lookahead (`0.42 m` wall margin fused with live LiDAR), executes `±0.62 m` lateral passes on wide straights, yields single-file in narrow pinches, and enforces a `0.90 m` front emergency brake bubble.

---

## 2. Verified 10-Lap Dual-Car Results

Verified from [`05_rosbag/final_submission_bag/`](05_rosbag/README.md) (`640.66 s`, `202,315` messages, `24` topics) and [`05_rosbag/csv_export/lap_summary.csv`](05_rosbag/csv_export/lap_summary.csv) (`39.94 m` closed-loop Track 4 length):

### Dual-Car Summary (Both Vehicles Complete 10 Laps)

| Vehicle | Role | Laps Completed | Fastest Lap | 10-Lap Total Time | Avg Speed (IPS) | Avg Velocity (`vx`, `vy`) / Peak | Fastest-Lap Velocity | Collisions |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| `f1tenth_1` | Dual-Car Racer (`offset = -0.20 m`) | **`10 / 10`** | `47.60 s` (Lap 8) | `534.36 s` | **`0.74 m/s`** | `(|vx|=0.34, |vy|=0.57) m/s` / Peak `1.84 m/s` | `0.84 m/s` | **`0`** |
| `f1tenth_2` | Dual-Car Racer (`offset = +0.20 m`) | **`10 / 10`** | **`47.12 s`** (Lap 2) | `536.90 s` | **`0.79 m/s`** | `(|vx|=0.37, |vy|=0.61) m/s` / Peak `1.82 m/s` | **`0.85 m/s`** | **`0`** |
| **Combined** | **5 Clean Overtakes (`FINISHED - STOPPED`)** | **`20 / 20`** | **`47.12 s`** | — | **`0.77 m/s`** | Peak `1.84 m/s` | **`0.85 m/s`** | **`0`** |

### Per-Lap Split Times & Lap Velocities (`39.94 m` per lap)

| Vehicle / Metric | 1 | 2 | 3 | 4 | 5 | 6 | 7 | 8 | 9 | 10 | **Fastest** | **Avg Speed** | **Avg Lap Velocity** | **Collisions** |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **`f1tenth_1` Time (s)** | `53.60` | `54.74` | `56.98` | `48.22` | `52.96` | `58.78` | `55.74` | **`47.60`** | `55.12` | `50.62` | **`47.60 s`** | **`0.74 m/s`** | **`0.75 m/s`** | **`0`** |
| **`f1tenth_1` Velocity (m/s)** | `0.75` | `0.73` | `0.70` | `0.83` | `0.75` | `0.68` | `0.72` | **`0.84`** | `0.72` | `0.79` | **`0.84 m/s`** | **`0.74 m/s`** | **`0.75 m/s`** | **`0`** |
| **`f1tenth_2` Time (s)** | `58.64` | **`47.12`** | `56.42` | `55.74` | `52.94` | `51.10` | `55.90` | `55.46` | `51.32` | `52.26` | **`47.12 s`** | **`0.79 m/s`** | **`0.74 m/s`** | **`0`** |
| **`f1tenth_2` Velocity (m/s)** | `0.68` | **`0.85`** | `0.71` | `0.72` | `0.75` | `0.78` | `0.71` | `0.72` | `0.78` | `0.76` | **`0.85 m/s`** | **`0.79 m/s`** | **`0.74 m/s`** | **`0`** |

---

## 3. Repository & Code Structure (40 + 10 pts Rubric)

| Folder | Rubric Points | Description |
| :--- | :---: | :--- |
| [`01_mapping/`](01_mapping/README.md) | **10 pts** | `slam_toolbox` launch/config, RViz2 setup, Track 4 `.pgm`/`.yaml` occupancy maps, verification plots |
| [`02_path_planning/`](02_path_planning/README.md) | **10 pts** | EDT wall-clearance global path planner (`plan_global_path.py`), `raw_waypoints.csv`, RViz2 visualization |
| [`03_path_smoothing/`](03_path_smoothing/README.md) | **10 pts** | Periodic PCHIP spline smoother (`smooth_path.py`), `smoothed_waypoints.csv`, dual-car `track4_dual_path.csv` |
| [`04_controller/`](04_controller/README.md) | **10 pts** | Dual-car 50 Hz Smith-predictor Pure Pursuit + overtaking controller (`car_controller_node.py`) & terminal telemetry |
| [`05_rosbag/`](05_rosbag/README.md) | **10 pts** | `record_dual_bag.sh`, `export_bag_to_csv.py`, and all 24 topic CSVs + `lap_summary.csv` in `csv_export/` |
| [`06_videos/`](06_videos/README.md) | **Videos** | Stage 1 Mapping, Stages 2 & 3 Planning/Smoothing, 10-Lap Stability, and Dual-Car Overtaking videos |

```text
F1Tenth-Autonomous-Racing-Simulation/
├── README.md
├── 01_mapping/                         # Stage 1: SLAM Toolbox & Track 4 maps (10 pts)
│   ├── auto_mapper_driver.py           # Autonomous 1-lap mapping driver
│   ├── config/mapper_params_online_async.yaml
│   ├── launch/slam_mapping.launch.py
│   └── maps/track4_map.{pgm,yaml}      # Active Track 4 occupancy grid (0.05 m/px)
├── 02_path_planning/                   # Stage 2: EDT global path planning (10 pts)
│   ├── plan_global_path.py             # Clockwise collision-free waypoint planner
│   ├── raw_waypoints.csv               # 65 global control waypoints
│   └── visualize_path.py               # RViz2 nav_msgs/Path visualizer
├── 03_path_smoothing/                  # Stage 3: Periodic PCHIP smoothing (10 pts)
│   ├── smooth_path.py                  # PCHIP spline trajectory smoother
│   ├── smoothed_waypoints.csv          # 327 smoothed centerline points
│   ├── track4_dual_path.csv            # 399 dual-car waypoints + curvature + L/R clearance
│   └── view_stage2_3.sh                # RViz2 stage 2 & 3 comparison launcher
├── 04_controller/                      # Stage 4: Dual-car controller & HUD (10 pts)
│   ├── car_controller_node.py          # 50 Hz Smith-predictor Pure Pursuit + overtaking node
│   ├── race_hud_popup.py               # Clean 1 Hz terminal telemetry (fastest lap, avg speed, col)
│   ├── dual_car_race.launch.py         # Launches f1tenth_1, f1tenth_2 & terminal monitor
│   └── run_complete_race.sh            # One-command launcher (Sim + Bridge + Bag + Control)
├── 05_rosbag/                          # Stage 5: Rosbag2 recording & CSV exports (10 pts)
│   ├── record_dual_bag.sh              # Records all 24 dual-car, status, HUD & TF topics
│   ├── export_bag_to_csv.py            # Exports all topics in final_submission_bag to CSV
│   └── csv_export/                     # 24 topic CSVs + lap_summary.csv (git-tracked)
└── 06_videos/                          # Stage 6: Single combined submission video + source clips
    ├── Track4_Final_Project_Complete.mp4  # Local combined MP4 (YouTube upload: 15:16)
    ├── Mapping (10 pts).webm              # Source Part 1 (YouTube 00:00 - 00:41)
    ├── 2 & 3: Global Path Planning & PCHIP Smoothing.webm  # Source Part 2 (YouTube 00:41 - 01:16)
    ├── 10 lap compleate.mkv               # Source Part 3 (YouTube 01:16 - 05:47)
    └── 2 car run same track.webm          # Source Part 4 (YouTube 05:47 - 15:16)
```

---

## 4. Dual-Car Controller Architecture

- **Shared Controller (1 Codebase, 2 Independent Nodes):** Both cars run [`car_controller_node.py`](04_controller/car_controller_node.py) launched via [`dual_car_race.launch.py`](04_controller/dual_car_race.launch.py) under namespaces `f1tenth_1` (`initial_lane_offset:=-0.20`, `pace_phase:=0.0`) and `f1tenth_2` (`initial_lane_offset:=+0.20`, `pace_phase:=3.14159`).
- **Terminal Telemetry Monitor ([`race_hud_popup.py`](04_controller/race_hud_popup.py)):** Prints a clean 1 Hz dashboard showing live lap progress (`01/10 -> 10/10`), **Fastest Lap**, **Average Speed** (`Overall`, `C1`, `C2`), **Collisions** (`C1 Wall`, `C2 Wall`, `Car-Car`), **Overtakes**, and active **Rosbag2** path.

---

## 5. Execution Instructions (Test 1 & Test 2)

```bash
# Test 1 — 10 Collision-Free Laps (stability mode -> 05_rosbag/final_submission_bag)
runsim tree

# Test 2 — Fastest Lap, 10 Laps (fast mode -> 05_rosbag/test2_fastest_bag)
runsim tree fast
```

Both commands cleanly clear port `4567`, start the AutoDRIVE ROS 2 bridge, launch the fullscreen `1920x1080` `Ultra` Track 4 simulator, start `ros2 bag record`, and open the 1 Hz terminal telemetry. Press **`Ctrl + C`** after both cars finish Lap 10 to finalize the rosbag cleanly.

---

## 6. ROS 2 Bag Recording, CSV Export & Playback

All 24 recorded topics are available in CSV format inside [`05_rosbag/csv_export/`](05_rosbag/csv_export/) (including [`lap_summary.csv`](05_rosbag/csv_export/lap_summary.csv), IPS, IMU, LiDAR, wheel encoders, throttle/steering commands, `/f1tenth_{1,2}/race_status`, `/track4_race_hud`, and `/tf`).

```bash
# Inspect or replay the 10-lap rosbag2 archive
ros2 bag info 05_rosbag/final_submission_bag
ros2 bag play 05_rosbag/final_submission_bag

# Re-export all 24 topics to CSV
python3 05_rosbag/export_bag_to_csv.py
```


---

## Vehicle Controller & Project Architecture

### Pipeline Overview
```mermaid
flowchart LR
    A["01_mapping (SLAM Toolbox)"] --> B["02_path_planning (Dijkstra)"]
    B --> C["03_path_smoothing (PCHIP)"]
    C --> D["04_controller (Pure Pursuit + PI + LiDAR)"]
    D --> E["05_rosbag + HUD (10-Lap Telemetry)"]
```

### Shared Vehicle Controller & Dual-Car Setup
- **Primary Controller (`04_controller/`):** `car_controller_node.py` + `planned_path_follower.py` + `follow_path_lidar.py`, launched via `single_car_control.launch.py` or `dual_car_control.launch.py` / `dual_car_race.launch.py` (with `dual_teleop.py` for manual override).
- **Supporting ROS 2 & HUD Nodes:** `lap_timer_hud.py` & `race_hud_popup.py` (lap timer, fastest/average lap, collision tracker & pop-up HUD), `green_path_viewer.py` & `show_green_path.py` (RViz2 planned path markers), `export_bag_to_csv.py` (rosbag2 telemetry exporter).

### Total Python Modules (`24` Python files total)
- **`01_mapping/` (2 files):**
  - `auto_mapper_driver.py` **[MAIN]** — Autonomous SLAM exploration driver.
  - `launch/slam_mapping.launch.py` **[MAIN]** — SLAM Toolbox mapping launch file.
- **`02_path_planning/` (2 files):**
  - `plan_global_path.py` **[MAIN]** — Dijkstra global path planner on occupancy grid.
  - `visualize_path.py` — Planned path visualizer (`dijkstra_raw_path.png`).
- **`03_path_smoothing/` (4 files):**
  - `smooth_path.py` **[MAIN]**, `plan_path.py`, `plan_track4_path.py`, `visualize_comparison.py` — PCHIP path smoothing & comparison (`pchip_smoothed_path.png`).
- **`04_controller/` (15 files):**
  - `car_controller_node.py` **[MAIN]**, `planned_path_follower.py`, `follow_path_lidar.py`, `one_car_test.py`, `planned_180_lidar.py`, `rotate_180.py`, `single_car_map_test.py` — Pure Pursuit + PI speed + LiDAR obstacle avoidance.
  - `lap_timer_hud.py`, `race_hud_popup.py`, `green_path_viewer.py`, `show_green_path.py`, `dual_teleop.py` — Live telemetry HUD & RViz2 visualization.
  - `single_car_control.launch.py` **[MAIN]**, `dual_car_control.launch.py`, `dual_car_race.launch.py` **[MAIN]** — Launch files.
- **`05_rosbag/` (1 file):**
  - `export_bag_to_csv.py` **[MAIN]** — Exports recorded rosbag2 topics to CSV.

### Controller & Config File Locations
- **SLAM Config:** `01_mapping/config/mapper_params_online_async.yaml`
- **Track 4 Map & Metadata:** `01_mapping/maps/track4_planning.yaml`
- **Single-Car Launch:** `04_controller/single_car_control.launch.py`
- **Dual-Car Race Launch:** `04_controller/dual_car_race.launch.py`

### 10-Lap Benchmark Summary
| Metric | Result |
| :--- | :--- |
| Total Laps | 10 |
| Collisions | 0 |
| Fastest Lap | 24.75 s (Lap 9) |
| Average Lap | 25.32 s |
| Total Duration | 262.22 s |


## How to Run on Another PC

Full setup guide: [`06_setup_and_run/README.md`](06_setup_and_run/README.md)

```bash
# Terminal 1 — ROS 2 AutoDRIVE Bridge (port 4567)
source /opt/ros/humble/setup.bash
source ~/autodrive_ws/install/setup.bash
ros2 launch autodrive_f1tenth simulator_bringup_headless.launch.py

# Terminal 2 — Track 4 Unity Simulator
~/Downloads/Track4_Sim/Track4_Sim.x86_64

# Terminal 3 — Controller (wait ~5s after simulator opens)
source /opt/ros/humble/setup.bash
source ~/autodrive_ws/install/setup.bash
ros2 launch 04_controller/single_car_control.launch.py
```

