#!/usr/bin/env python3
"""
RViz2 Comparison Visualizer for Stage 3 (03_path_smoothing)
Publishes both /global_path_raw and /global_path_smoothed (nav_msgs/Path)
so raw vs. PCHIP-smoothed trajectories can be compared side-by-side in RViz2.
"""

import argparse
import csv
import math
import os

import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile


def load_csv(path: str, has_yaw: bool):
    pts = []
    with open(path, "r") as f:
        reader = csv.DictReader(f)
        for row in reader:
            yaw = float(row["yaw_rad"]) if has_yaw and "yaw_rad" in row else 0.0
            pts.append((float(row["x"]), float(row["y"]), yaw))
    return pts


class ComparisonVisualizer(Node):
    def __init__(self, raw_csv: str, smooth_csv: str, frame_id: str):
        super().__init__("path_comparison_visualizer")
        self.frame_id = frame_id
        self.raw_pts = load_csv(raw_csv, has_yaw=False) if os.path.exists(raw_csv) else []
        self.smooth_pts = load_csv(smooth_csv, has_yaw=True) if os.path.exists(smooth_csv) else []

        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.raw_pub = self.create_publisher(Path, "/global_path_raw", qos)
        self.smooth_pub = self.create_publisher(Path, "/global_path_smoothed", qos)

        self.publish_all()
        self.create_timer(1.0, self.publish_all)
        self.get_logger().info(
            f"Publishing raw ({len(self.raw_pts)} pts) & smoothed ({len(self.smooth_pts)} pts) in '{self.frame_id}'"
        )

    def _to_path(self, pts, z_offset: float):
        msg = Path()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id
        for x, y, yaw in pts:
            ps = PoseStamped()
            ps.header = msg.header
            ps.pose.position.x = x
            ps.pose.position.y = y
            ps.pose.position.z = z_offset
            ps.pose.orientation.z = math.sin(yaw * 0.5)
            ps.pose.orientation.w = math.cos(yaw * 0.5)
            msg.poses.append(ps)
        return msg

    def publish_all(self):
        if self.raw_pts:
            self.raw_pub.publish(self._to_path(self.raw_pts, 0.02))
        if self.smooth_pts:
            self.smooth_pub.publish(self._to_path(self.smooth_pts, 0.05))


def main():
    repo_root = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
    default_raw = os.path.join(repo_root, "02_path_planning", "raw_waypoints.csv")
    default_smooth = os.path.join(os.path.dirname(__file__), "smoothed_waypoints.csv")

    parser = argparse.ArgumentParser(description="Visualize raw vs smoothed paths in RViz2")
    parser.add_argument("--raw", default=default_raw)
    parser.add_argument("--smoothed", default=default_smooth)
    parser.add_argument("--frame", default="map")
    args, ros_args = parser.parse_known_args()

    rclpy.init(args=ros_args)
    node = ComparisonVisualizer(args.raw, args.smoothed, args.frame)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
