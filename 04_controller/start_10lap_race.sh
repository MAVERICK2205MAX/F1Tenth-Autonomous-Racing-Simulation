#!/usr/bin/env bash
set +u
export AMENT_TRACE_SETUP_FILES=""
export COLCON_TRACE=""
export ROS_DOMAIN_ID=0
source /opt/ros/humble/setup.bash
cd "/home/admin1/Documents/Drive Simulator Environment Installation"
exec ros2 launch ./04_controller/dual_car_race.launch.py
