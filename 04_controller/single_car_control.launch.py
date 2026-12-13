import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_dir = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    controller_script = os.path.join(pkg_dir, "04_controller", "car_controller_node.py")
    hud_script = os.path.join(pkg_dir, "04_controller", "lap_timer_hud.py")
    params_file = os.path.join(pkg_dir, "04_controller", "controller_params.yaml")
    waypoints_file = os.path.join(pkg_dir, "03_path_smoothing", "smoothed_waypoints.csv")

    speed_scale_arg = DeclareLaunchArgument(
        "speed_scale",
        default_value="1.0",
        description="Velocity scale factor (1.0 = 10-lap safe, 1.30 = fastest lap)",
    )
    speed_scale = LaunchConfiguration("speed_scale")

    car1_node = Node(
        package=None,
        executable="python3",
        name="f1tenth_1_controller",
        output="screen",
        arguments=[
            controller_script,
            "--ros-args",
            "--params-file",
            params_file,
            "-p",
            "car_id:=f1tenth_1",
            "-p",
            f"waypoints_file:={waypoints_file}",
            "-p",
            ["speed_scale:=", speed_scale],
        ],
    )

    # Keep f1tenth_2 parked at 0.0 throttle and 0.0 steering
    park_car2 = ExecuteProcess(
        cmd=[
            "python3",
            "-c",
            (
                "import rclpy; from rclpy.node import Node; from std_msgs.msg import Float32; "
                "rclpy.init(); n=Node('f1tenth_2_parker'); "
                "tp=n.create_publisher(Float32,'/autodrive/f1tenth_2/throttle_command',10); "
                "sp=n.create_publisher(Float32,'/autodrive/f1tenth_2/steering_command',10); "
                "n.create_timer(0.1, lambda: (tp.publish(Float32(data=0.0)), sp.publish(Float32(data=0.0)))); "
                "rclpy.spin(n)"
            ),
        ],
        output="screen",
    )

    hud_node = ExecuteProcess(
        cmd=["python3", hud_script],
        output="screen",
    )

    return LaunchDescription([
        SetEnvironmentVariable("ROS_DOMAIN_ID", "0"),
        speed_scale_arg,
        car1_node,
        park_car2,
        hud_node,
    ])
