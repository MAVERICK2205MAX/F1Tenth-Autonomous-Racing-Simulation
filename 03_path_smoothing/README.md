# Stage 3: Path Smoothing (`03_path_smoothing/`) — 10 Points

## Overview
Transforms the coarse global waypoints into a $C^1$-continuous, overshoot-free closed-loop trajectory with precomputed curvature and per-waypoint wall clearances for high-speed dual-car tracking.

## Method & Pipeline
1. **Periodic PCHIP Spline (`smooth_path.py`):** Applies Piecewise Cubic Hermite Interpolating Polynomial (`PchipInterpolator`) parameterized by arc length, eliminating corner overshoot and grid-staircase oscillations (`smoothed_waypoints.csv`, `raw_vs_smoothed.png`, `track4_smoothed_path.png`).
2. **Dual-Car Racing Path (`track4_dual_path.csv`):**
   - `399` closed-loop waypoints (`39.94 m` length, `0.100 m` uniform spacing), aligned forward from the Track 4 start/finish grid `(-0.992, -7.565)`.
   - Precomputes tangent heading (`yaw_rad`), smoothed path curvature (`curvature`), and raycast left/right wall clearances (`left_clear`, `right_clear`) on `Track4_Exact.pgm` (`min_left = 0.52 m`, `min_right = 0.48 m`, `245/399` wide overtaking points).
3. **RViz2 Verification (`view_stage2_3.sh`):** Displays the raw vs. smoothed paths over the Track 4 map.

## Video & Run
- **Video:** [`06_videos/2 & 3: Global Path Planning & PCHIP Smoothing.webm`](../06_videos/2%20%26%203%3A%20Global%20Path%20Planning%20%26%20PCHIP%20Smoothing.webm)
```bash
python3 03_path_smoothing/smooth_path.py
bash 03_path_smoothing/view_stage2_3.sh
```
