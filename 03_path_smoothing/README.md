# 03 — Path Smoothing (`PchipInterpolator` on Track 4)

## Overview
Smooths `02_path_planning/raw_waypoints.csv` into a continuous, differentiable closed-loop racing line using **PCHIP** (`scipy.interpolate.PchipInterpolator`).

## Files
- [`smooth_path.py`](smooth_path.py): Generates `smoothed_waypoints.csv` (`index,x,y,yaw_rad`) and `raw_vs_smoothed.png`.
- [`visualize_comparison.py`](visualize_comparison.py): Publishes `/global_path_raw` and `/global_path_smoothed` (`nav_msgs/Path`) to RViz2.

## How to Run
```bash
cd "/home/admin1/Documents/Drive Simulator Environment Installation"
python3 03_path_smoothing/smooth_path.py
```
