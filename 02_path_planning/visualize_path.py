#!/usr/bin/env python3
"""
RViz2 Path Visualizer for Stage 2 (02_path_planning)
Publishes raw_waypoints.csv as nav_msgs/Path (/global_path_raw)
and visualization_msgs/Marker (/global_path_raw_markers).
"""

import argparse
import csv
import os

import rclpy
from geometry_msgs.msg import Point, PoseStamped
from nav_msgs.msg import Path
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from visualization_msgs.msg import Marker


class PathVisualizer(Node):
    def __init__(self, csv_path: str, frame_id: str):
        super().__init__("raw_path_visualizer")
        self.frame_id = frame_id
        self.points = self._load_csv(csv_path)

        latched_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.path_pub = self.create_publisher(Path, "/global_path_raw", latched_qos)
        self.marker_pub = self.create_publisher(Marker, "/global_path_raw_markers", latched_qos)

        self.publish_path()
        self.timer = self.create_timer(1.0, self.publish_path)
        self.get_logger().info(f"Publishing {len(self.points)} raw waypoints in frame '{self.frame_id}'")

    @staticmethod
    def _load_csv(csv_path: str):
        pts = []
        with open(csv_path, "r") as f:
            reader = csv.DictReader(f)
            for row in reader:
                pts.append((float(row["x"]), float(row["y"])))
        return pts

    def publish_path(self):
        now = self.get_clock().now().to_msg()

        path_msg = Path()
        path_msg.header.stamp = now
        path_msg.header.frame_id = self.frame_id

        marker = Marker()
        marker.header.stamp = now
        marker.header.frame_id = self.frame_id
        marker.ns = "raw_global_path"
        marker.id = 0
        marker.type = Marker.LINE_STRIP
        marker.action = Marker.ADD
        marker.scale.x = 0.08
        marker.color.r = 0.0
        marker.color.g = 0.9
        marker.color.b = 1.0
        marker.color.a = 1.0

        for x, y in self.points:
            ps = PoseStamped()
            ps.header = path_msg.header
            ps.pose.position.x = x
            ps.pose.position.y = y
            ps.pose.orientation.w = 1.0
            path_msg.poses.append(ps)

            pt = Point(x=x, y=y, z=0.05)
            marker.points.append(pt)

        self.path_pub.publish(path_msg)
        self.marker_pub.publish(marker)


def main():
    default_csv = os.path.join(os.path.dirname(__file__), "raw_waypoints.csv")
    parser = argparse.ArgumentParser(description="Visualize raw waypoints in RViz2")
    parser.add_argument("--csv", default=default_csv, help="Path to raw_waypoints.csv")
    parser.add_argument("--frame", default="map", help="TF frame ID (map or slam_map)")
    args, ros_args = parser.parse_known_args()

    rclpy.init(args=ros_args)
    node = PathVisualizer(args.csv, args.frame)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
