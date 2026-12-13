# Stage 2: Global Path Planning (`02_path_planning/`)

## Overview
Computes a collision-free, clockwise global waypoint loop around Track 4 starting at `(-3.38, -7.01)` using `01_mapping/maps/track4_map.pgm` and distance-transform clearance refinement.

## Key Files
- `raw_waypoints.csv`: 65 ordered clockwise `(x, y)` control waypoints with `>= 0.35 m` wall clearance.
- `plan_global_path.py`, `visualize_path.py`, `rviz/path_planning.rviz`: Waypoint planning and RViz2 `nav_msgs/Path` visualization.

## Run
```bash
ROS_DOMAIN_ID=0 python3 02_path_planning/visualize_path.py
```
