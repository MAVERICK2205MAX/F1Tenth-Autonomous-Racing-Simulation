# Stage 2: Global Path Planning (`02_path_planning/`) — 10 Points

## Overview
Computes a collision-free closed-loop global path around Track 4 from the occupancy grid (`01_mapping/maps/track4_map.pgm`) using Euclidean Distance Transform (EDT) clearance optimization and graph search.

## Method & Pipeline
1. **Wall Distance Field (EDT):** Converts occupied cells (`< 100`) to a continuous distance-to-wall field in meters (`0.05 m/px`), inflating obstacles to enforce safe vehicle clearance (`>= 0.35 m`).
2. **Global Waypoint Generation (`plan_global_path.py`):** Extracts ordered clockwise `(x, y)` control waypoints along the track centerline/racing corridor (`raw_waypoints.csv`, 65 control points).
3. **RViz2 Visualization (`visualize_path.py`, `rviz/path_planning.rviz`):** Publishes `/planned_path` (`nav_msgs/Path`) over the `nav2_map_server` occupancy grid for inspection.

## Video & Run
- **Video:** [Watch on YouTube (`00:41 – 01:16`)](https://youtu.be/oaNBOavfYBI?t=41)
```bash
ROS_DOMAIN_ID=0 python3 02_path_planning/plan_global_path.py
ROS_DOMAIN_ID=0 python3 02_path_planning/visualize_path.py
```

## All Files in `02_path_planning/`

| File | Type | Details |
| :--- | :--- | :--- |
| [`plan_global_path.py`](plan_global_path.py) | Python **[MAIN]** | Dijkstra global path planner on inflated occupancy grid |
| [`visualize_path.py`](visualize_path.py) | Python | Renders planned path over occupancy grid |
| [`raw_waypoints.csv`](raw_waypoints.csv) | CSV | Raw Dijkstra waypoint coordinates |
| [`rviz/path_planning.rviz`](rviz/path_planning.rviz) | RViz2 | RViz2 layout for viewing global path |
| [`dijkstra_raw_path.png`](dijkstra_raw_path.png) | PNG | Planned Dijkstra path visualization |

## Preview
![Dijkstra Raw Path](dijkstra_raw_path.png)
