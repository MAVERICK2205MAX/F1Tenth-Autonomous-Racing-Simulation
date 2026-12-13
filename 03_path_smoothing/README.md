# Stage 3: Path Smoothing (`03_path_smoothing/`)

## Overview
Applies periodic PCHIP interpolation to `02_path_planning/raw_waypoints.csv` to produce a smooth, curvature-feasible closed-loop racing trajectory (`03_path_smoothing/smoothed_waypoints.csv`, 327 points, `0.492 m` minimum wall clearance).

## Key Files
- `smooth_path.py`: Periodic PCHIP trajectory smoother and clearance verifier.
- `smoothed_waypoints.csv`: Final smoothed `(x, y)` trajectory for the controller.
- `raw_vs_smoothed.png`: Comparison plot of raw vs. smoothed waypoints.
- `view_stage2_3.sh`: One-command RViz2 launcher for `nav2_map_server` + raw/smoothed paths.

## Run
```bash
python3 03_path_smoothing/smooth_path.py
bash 03_path_smoothing/view_stage2_3.sh
```
