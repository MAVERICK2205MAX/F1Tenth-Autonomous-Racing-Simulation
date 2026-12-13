#!/usr/bin/env bash
set +u
export AMENT_TRACE_SETUP_FILES=""
export COLCON_TRACE=""
export ROS_DOMAIN_ID=0

PROJ_DIR="/home/admin1/Documents/Drive Simulator Environment Installation"

cleanup() {
    echo ""
    echo "Stopping Rosbag, Controllers, Bridge, and Simulator cleanly..."
    pkill -INT -f "ros2 bag record" 2>/dev/null || true
    sleep 2
    pkill -f "car_controller_node.py" 2>/dev/null || true
    pkill -f "race_hud_popup.py" 2>/dev/null || true
    pkill -f "simulator_bringup_headless.launch.py" 2>/dev/null || true
    pkill -f "AutoDRIVE Simulator.x86_64" 2>/dev/null || true
    echo "All processes stopped and rosbag saved."
}
trap cleanup EXIT INT TERM

# Clean any leftover processes from earlier runs
pkill -f "car_controller_node.py" 2>/dev/null || true
pkill -f "race_hud_popup.py" 2>/dev/null || true
pkill -f "simulator_bringup_headless.launch.py" 2>/dev/null || true
pkill -f "AutoDRIVE Simulator.x86_64" 2>/dev/null || true
sleep 1

echo "[1/4] Starting Track 4 Simulator..."
"$PROJ_DIR/sim_build/Track4_Sim/AutoDRIVE Simulator.x86_64" -screen-fullscreen 0 -screen-width 860 -screen-height 484 -screen-quality Fastest >/dev/null 2>&1 &
sleep 3

echo "[2/4] Starting AutoDRIVE ROS 2 Bridge..."
(
    cd ~/autodrive_ws
    source /opt/ros/humble/setup.bash
    source venv/bin/activate
    source install/setup.bash
    ros2 launch autodrive_f1tenth simulator_bringup_headless.launch.py
) >/dev/null 2>&1 &
sleep 2

echo "[3/4] Starting Stage 5 Rosbag2 Recorder..."
(
    cd "$PROJ_DIR"
    source /opt/ros/humble/setup.bash
    ./05_rosbag/record_dual_bag.sh
) >/dev/null 2>&1 &
sleep 1

echo "[4/4] Starting Dual-Car 10-Lap Controller & Popup HUD..."
cd "$PROJ_DIR"
source /opt/ros/humble/setup.bash
ros2 launch ./04_controller/dual_car_race.launch.py
