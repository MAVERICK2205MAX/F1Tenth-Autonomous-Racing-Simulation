# 02 — Global Path Planning (`Track 4`)

## Overview
Generates a collision-free global centerline path for **Track 4 (`Track4_F1Tenth.fbx`)** from `01_mapping/maps/track4_map.yaml` + `.pgm`.

## Algorithm
- **Grid Search:** 8-connected **A\*** on the occupancy grid (`plan_global_path.py`).
- **Wall-Clearance Cost:** Euclidean Distance Transform (`scipy.ndimage.distance_transform_edt`) enforces `--safety` clearance (`0.25 m`) and adds a soft wall-repulsion penalty (`--wall-weight 1.5`).

## Files
- [`plan_global_path.py`](plan_global_path.py): Generates `raw_waypoints.csv` and `raw_path_preview.png`.
- [`visualize_path.py`](visualize_path.py): Publishes `/global_path_raw` and `/global_path_raw_markers` to RViz2.
- [`rviz/path_planning.rviz`](rviz/path_planning.rviz): RViz2 view for `/map`, `/global_path_raw`, and `/global_path_smoothed`.

## How to Run
```bash
cd "/home/admin1/Documents/Drive Simulator Environment Installation"
python3 02_path_planning/plan_global_path.py
```
