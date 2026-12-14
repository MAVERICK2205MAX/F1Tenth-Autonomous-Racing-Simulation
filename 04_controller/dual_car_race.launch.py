#!/usr/bin/env python3
import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    base_dir = "/home/admin1/Desktop/Track4_Complete/04_controller"
    env = {"ROS_DOMAIN_ID": "0"}

    race_mode = LaunchConfiguration("race_mode")
    target_laps = LaunchConfiguration("target_laps")
    bag_path = LaunchConfiguration("bag_path")

    car1 = ExecuteProcess(
        cmd=[
            "python3", os.path.join(base_dir, "car_controller_node.py"),
            "--ros-args",
            "-p", "car_namespace:=f1tenth_1",
            "-p", ["target_laps:=", target_laps],
            "-p", "pace_phase:=0.0",
            "-p", "initial_lane_offset:=-0.20",
            "-p", "enable_overtake:=true",
            "-p", ["race_mode:=", race_mode],
        ],
        additional_env=env,
        output="log",
    )

    car2 = ExecuteProcess(
        cmd=[
            "python3", os.path.join(base_dir, "car_controller_node.py"),
            "--ros-args",
            "-p", "car_namespace:=f1tenth_2",
            "-p", ["target_laps:=", target_laps],
            "-p", "pace_phase:=3.14159",
            "-p", "initial_lane_offset:=0.20",
            "-p", "enable_overtake:=true",
            "-p", ["race_mode:=", race_mode],
        ],
        additional_env=env,
        output="log",
    )

    hud = ExecuteProcess(
        cmd=[
            "python3", os.path.join(base_dir, "race_hud_popup.py"),
            "--ros-args",
            "-p", ["target_laps:=", target_laps],
            "-p", ["race_mode:=", race_mode],
            "-p", ["bag_path:=", bag_path],
        ],
        additional_env=env,
        output="screen",
    )

    return LaunchDescription([
        DeclareLaunchArgument("race_mode", default_value="stability"),
        DeclareLaunchArgument("target_laps", default_value="10"),
        DeclareLaunchArgument("bag_path", default_value="/home/admin1/Desktop/Track4_Complete/05_rosbag/final_submission_bag"),
        car1,
        car2,
        hud,
    ])
