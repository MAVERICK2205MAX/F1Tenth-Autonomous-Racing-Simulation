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
- **Video:** [Watch on YouTube (`00:41 – 01:16`)](https://youtu.be/oaNBOavfYBI?t=41)
```bash
python3 03_path_smoothing/smooth_path.py
bash 03_path_smoothing/view_stage2_3.sh
```

## All Files in `03_path_smoothing/`

| File | Type | Details |
| :--- | :--- | :--- |
| [`smooth_path.py`](smooth_path.py) | Python **[MAIN]** | Periodic PCHIP path smoother |
| [`plan_path.py`](plan_path.py) | Python | Path planning & smoothing helper |
| [`plan_track4_path.py`](plan_track4_path.py) | Python | Track 4 specific path generator |
| [`visualize_comparison.py`](visualize_comparison.py) | Python | Compares raw vs smoothed trajectories |
| [`view_stage2_3.sh`](view_stage2_3.sh) | Script | Launches RViz2 for Stages 2 & 3 |
| [`smoothed_waypoints.csv`](smoothed_waypoints.csv) | CSV | Final PCHIP smoothed waypoints |
| [`planned_track4_path.csv`](planned_track4_path.csv) | CSV | Planned Track 4 trajectory |
| [`live_track4_waypoints.csv`](live_track4_waypoints.csv) | CSV | Live Track 4 waypoints |
| [`track4_dual_path.csv`](track4_dual_path.csv) | CSV | Dual-car racing trajectory |
| [`pchip_smoothed_path.png`](pchip_smoothed_path.png) | PNG | PCHIP smoothed path visualization |
| [`raw_vs_smoothed.png`](raw_vs_smoothed.png) | PNG | Raw vs smoothed comparison plot |
| [`track4_smoothed_path.png`](track4_smoothed_path.png) | PNG | Track 4 smoothed path preview |

## Preview
![PCHIP Smoothed Path](pchip_smoothed_path.png)
![Raw vs Smoothed](raw_vs_smoothed.png)
