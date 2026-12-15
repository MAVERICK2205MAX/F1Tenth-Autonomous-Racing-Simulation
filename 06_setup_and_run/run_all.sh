#!/bin/bash
# Quick-launch helper for Track 4 on another PC
set -e
source /opt/ros/humble/setup.bash
[ -f "$HOME/autodrive_ws/install/setup.bash" ] && source "$HOME/autodrive_ws/install/setup.bash"

python3 "$(dirname "$0")/check_env.py"
echo "Launch Terminal 1: ros2 launch autodrive_f1tenth simulator_bringup_headless.launch.py"
echo "Launch Terminal 2: ~/Downloads/Track4_Sim/Track4_Sim.x86_64"
echo "Launch Terminal 3: ros2 launch 04_controller/single_car_control.launch.py"
