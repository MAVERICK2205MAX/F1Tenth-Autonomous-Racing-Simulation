import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    ctrl_dir = os.path.dirname(os.path.abspath(__file__))
    repo_root = os.path.abspath(os.path.join(ctrl_dir, ".."))
    params_file = os.path.join(ctrl_dir, "controller_params.yaml")
    default_csv = os.path.join(repo_root, "03_path_smoothing", "smoothed_waypoints.csv")

    waypoints_arg = DeclareLaunchArgument(
        "waypoints_csv",
        default_value=default_csv,
        description="Path to smoothed_waypoints.csv",
    )

    throttle_scale_arg = DeclareLaunchArgument(
        "throttle_scale",
        default_value="1.0",
        description="Throttle multiplier for f1tenth_1 (e.g., 1.0 for 10 clean laps, 1.25 for Test 2 fastest lap)",
    )

    car1_node = Node(
        package=None,
        executable="python3",
        name="f1tenth_1_controller",
        arguments=[os.path.join(ctrl_dir, "car_controller_node.py")],
        parameters=[
            params_file,
            {
                "waypoints_csv": LaunchConfiguration("waypoints_csv"),
                "throttle_scale": LaunchConfiguration("throttle_scale"),
            },
        ],
        output="screen",
    )

    car2_node = Node(
        package=None,
        executable="python3",
        name="f1tenth_2_controller",
        arguments=[os.path.join(ctrl_dir, "car_controller_node.py")],
        parameters=[params_file, {"waypoints_csv": LaunchConfiguration("waypoints_csv")}],
        output="screen",
    )

    hud_node = Node(
        package=None,
        executable="python3",
        name="lap_timer_hud",
        arguments=[os.path.join(ctrl_dir, "lap_timer_hud.py")],
        parameters=[params_file],
        output="screen",
    )

    return LaunchDescription([
        SetEnvironmentVariable(name="ROS_DOMAIN_ID", value="0"),
        waypoints_arg,
        throttle_scale_arg,
        car1_node,
        car2_node,
        hud_node,
    ])
