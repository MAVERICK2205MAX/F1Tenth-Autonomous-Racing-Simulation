#!/usr/bin/env python3
import os
from launch import LaunchDescription
from launch.actions import ExecuteProcess


def generate_launch_description():
    base_dir = "/home/admin1/Documents/Drive Simulator Environment Installation/04_controller"
    env = {"ROS_DOMAIN_ID": "0"}

    car1 = ExecuteProcess(
        cmd=[
            "python3", os.path.join(base_dir, "car_controller_node.py"),
            "--ros-args",
            "-p", "car_namespace:=f1tenth_1",
            "-p", "target_laps:=10",
            "-p", "pace_phase:=0.0",
            "-p", "initial_lane_offset:=-0.20",
            "-p", "enable_overtake:=true",
        ],
        additional_env=env,
        output="screen",
    )

    car2 = ExecuteProcess(
        cmd=[
            "python3", os.path.join(base_dir, "car_controller_node.py"),
            "--ros-args",
            "-p", "car_namespace:=f1tenth_2",
            "-p", "target_laps:=10",
            "-p", "pace_phase:=3.14159",
            "-p", "initial_lane_offset:=0.20",
            "-p", "enable_overtake:=true",
        ],
        additional_env=env,
        output="screen",
    )

    hud = ExecuteProcess(
        cmd=["python3", os.path.join(base_dir, "race_hud_popup.py")],
        additional_env=env,
        output="screen",
    )

    return LaunchDescription([car1, car2, hud])
