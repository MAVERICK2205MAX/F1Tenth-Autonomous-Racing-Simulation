# Stage 5: Rosbag2 Recording & CSV Exports (`05_rosbag/`) — 10 Points

## Overview
Captures complete synchronized ROS 2 bag archives for both Test 1 (10-lap stability) and Test 2 (fastest lap) via `record_dual_bag.sh`, and provides `export_bag_to_csv.py` to convert all 24 recorded topics into CSV files in `csv_export/`.

## Recorded Topics (24)
- **Vehicle 1 (`f1tenth_1`):** `/autodrive/f1tenth_1/ips`, `imu`, `lidar`, `left_encoder`, `right_encoder`, `front_camera`, `steering`, `throttle`, `steering_command`, `throttle_command`, `/f1tenth_1/race_status`
- **Vehicle 2 (`f1tenth_2`):** `/autodrive/f1tenth_2/ips`, `imu`, `lidar`, `left_encoder`, `right_encoder`, `front_camera`, `steering`, `throttle`, `steering_command`, `throttle_command`, `/f1tenth_2/race_status`
- **Race & Transforms:** `/track4_race_hud`, `/tf`

## Output Directories & CSV Data
- **Test 1 / Final Submission Rosbag2:** `05_rosbag/final_submission_bag/` (`5.2 GiB`, `640.66 s`, `202,315` msgs, 10/10 laps both cars, `0` collisions, `5` overtakes, fastest `47.12 s`)
- **Test 2 Rosbag2:** `05_rosbag/test2_fastest_bag/`
- **All Topics in CSV Format:** `05_rosbag/csv_export/` (24 topic CSVs + `lap_summary.csv`)

```bash
# Record dual-car rosbag2
./05_rosbag/record_dual_bag.sh final_submission_bag

# Export all rosbag2 topics to CSV
python3 05_rosbag/export_bag_to_csv.py

# Inspect or replay recorded rosbag2
ros2 bag info 05_rosbag/final_submission_bag
ros2 bag play 05_rosbag/final_submission_bag
```
