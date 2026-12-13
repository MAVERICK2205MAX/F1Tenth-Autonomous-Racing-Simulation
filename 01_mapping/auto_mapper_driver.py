#!/usr/bin/env python3
"""
Clockwise Centerline Pure-Pursuit + 1-Lap Auto-Stop/Save SLAM Driver — Stage 1 (01_mapping)
Follows 01_mapping/track4_centerline.csv (250 pts, clockwise from (-3.38, -7.01))
with Pure Pursuit (L_d=0.80m, L=0.324m), symmetric LiDAR wall repulsion, short 0.45s
non-spinning reverse recovery, and automatic stop + save_map.sh after 1 full lap.
"""

import csv
import math
import os
import signal
import subprocess
import sys
import time

os.environ.setdefault("ROS_DOMAIN_ID", "0")

import numpy as np
import rclpy
from geometry_msgs.msg import Point
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Imu, LaserScan
from std_msgs.msg import Float32


def quat_to_yaw(q) -> float:
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def normalize_angle(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


class ClockwiseAutoMapper(Node):
    def __init__(self):
        super().__init__("auto_mapper_driver")

        csv_path = os.path.join(os.path.dirname(os.path.abspath(__file__)), "track4_centerline.csv")
        self.waypoints = self._load_centerline(csv_path)
        self.n_wp = len(self.waypoints)

        qos = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST, depth=1)

        self.pub_th1 = self.create_publisher(Float32, "/autodrive/f1tenth_1/throttle_command", qos)
        self.pub_st1 = self.create_publisher(Float32, "/autodrive/f1tenth_1/steering_command", qos)
        self.pub_th2 = self.create_publisher(Float32, "/autodrive/f1tenth_2/throttle_command", qos)
        self.pub_st2 = self.create_publisher(Float32, "/autodrive/f1tenth_2/steering_command", qos)

        self.create_subscription(Point, "/autodrive/f1tenth_1/ips", self._ips_cb, qos)
        self.create_subscription(Imu, "/autodrive/f1tenth_1/imu", self._imu_cb, qos)
        self.create_subscription(LaserScan, "/autodrive/f1tenth_1/lidar", self._scan_cb, qos)

        self.pos = None
        self.prev_ips_for_yaw = None
        self.yaw = 0.0
        self.has_ips_yaw = False

        self.spawn_xy = (-3.38, -7.01)
        self.prev_xy = None
        self.traveled_dist = 0.0
        self.map_complete = False

        self.scan = None
        self.last_lidar_t = None
        self.last_steer = 0.0
        self.last_throttle = 0.0
        self.reverse_until = 0.0
        self.reverse_steer = 0.0
        self.cooldown_until = 0.0

        self.lookahead_dist = 0.78
        self.wheelbase = 0.324
        self.max_steer_rad = 0.52

        self.create_timer(1.0 / 30.0, self._control_loop)
        self.create_timer(1.0, self._watchdog_cb)

        self.get_logger().info(
            f"ClockwiseAutoMapper loaded {self.n_wp} pts (ROS_DOMAIN_ID={os.environ.get('ROS_DOMAIN_ID', '0')})"
        )

    @staticmethod
    def _load_centerline(path: str) -> np.ndarray:
        pts = []
        with open(path, "r") as f:
            for row in csv.DictReader(f):
                pts.append([float(row["x"]), float(row["y"])])
        return np.asarray(pts, dtype=float)

    def _ips_cb(self, msg: Point):
        if self.map_complete:
            return
        cur = np.array([msg.x, msg.y], dtype=float)

        if self.prev_xy is None:
            self.prev_xy = (float(msg.x), float(msg.y))
        else:
            step = math.hypot(msg.x - self.prev_xy[0], msg.y - self.prev_xy[1])
            if step > 0.01:
                self.traveled_dist += step
                self.prev_xy = (float(msg.x), float(msg.y))

        if self.prev_ips_for_yaw is not None:
            dx = cur[0] - self.prev_ips_for_yaw[0]
            dy = cur[1] - self.prev_ips_for_yaw[1]
            if math.hypot(dx, dy) > 0.025:
                self.yaw = math.atan2(dy, dx)
                self.has_ips_yaw = True
                self.prev_ips_for_yaw = cur
        else:
            self.prev_ips_for_yaw = cur

        self.pos = cur

        dist_to_spawn = math.hypot(msg.x - self.spawn_xy[0], msg.y - self.spawn_xy[1])
        if self.traveled_dist >= 28.0 and dist_to_spawn <= 1.25:
            self.map_complete = True
            self._finish_and_save()

    def _imu_cb(self, msg: Imu):
        if not self.has_ips_yaw:
            self.yaw = quat_to_yaw(msg.orientation)

    def _scan_cb(self, msg: LaserScan):
        self.scan = msg
        self.last_lidar_t = time.monotonic()

    def publish_stop_all(self):
        zero = Float32(data=0.0)
        for pub in (self.pub_th1, self.pub_st1, self.pub_th2, self.pub_st2):
            pub.publish(zero)

    def _finish_and_save(self):
        for _ in range(25):
            self.publish_stop_all()
            time.sleep(0.02)
        save_script = os.path.join(os.path.dirname(os.path.abspath(__file__)), "save_map.sh")
        subprocess.run(["bash", save_script], check=False)
        self.get_logger().info(
            f"[MAP COMPLETE] 1 full lap finished (dist={self.traveled_dist:.1f}m). Map saved and Car 1 stopped!"
        )
        if rclpy.ok():
            rclpy.shutdown()

    def _watchdog_cb(self):
        if self.map_complete:
            return
        now = time.monotonic()
        if self.last_lidar_t is None or (now - self.last_lidar_t) > 1.5 or self.pos is None:
            self.get_logger().warn(
                "[WAITING] Waiting for /autodrive/f1tenth_1/lidar and /ips on ROS_DOMAIN_ID=0..."
            )
        else:
            self.get_logger().info(
                f"[MAPPING ACTIVE] dist={self.traveled_dist:.1f}m | pos=({self.pos[0]:.2f}, {self.pos[1]:.2f}) | "
                f"th={self.last_throttle:+.3f} | st={self.last_steer:+.2f}"
            )

    def _lidar_safety(self):
        if self.scan is None:
            return 10.0, 0.0, 0.0
        ranges = np.asarray(self.scan.ranges, dtype=float)
        n = len(ranges)
        if n == 0:
            return 10.0, 0.0, 0.0
        angles = self.scan.angle_min + np.arange(n) * self.scan.angle_increment
        valid = np.isfinite(ranges) & (ranges > 0.05)

        def sec_min(lo_deg, hi_deg):
            m = valid & (angles >= math.radians(lo_deg)) & (angles <= math.radians(hi_deg))
            return float(np.min(ranges[m])) if np.any(m) else 10.0

        front_min = sec_min(-40.0, 40.0)
        left_min = sec_min(20.0, 75.0)
        right_min = sec_min(-75.0, -20.0)

        repulsion = 0.0
        if left_min < 0.55:
            repulsion -= 1.0 * (0.55 - left_min)
        if right_min < 0.55:
            repulsion += 1.0 * (0.55 - right_min)

        return front_min, repulsion, (left_min - right_min)

    def _control_loop(self):
        self.pub_th2.publish(Float32(data=0.0))
        self.pub_st2.publish(Float32(data=0.0))

        if self.map_complete or self.pos is None:
            return

        now = time.monotonic()
        front_min, wall_repulsion, side_diff = self._lidar_safety()

        if front_min < 0.35 and now >= self.reverse_until and now >= self.cooldown_until:
            self.reverse_until = now + 0.45
            self.cooldown_until = now + 2.5
            self.reverse_steer = -0.40 if side_diff >= 0.0 else 0.40

        if now < self.reverse_until:
            self.last_throttle = -0.18
            self.last_steer = self.reverse_steer
            self.pub_th1.publish(Float32(data=-0.18))
            self.pub_st1.publish(Float32(data=float(self.reverse_steer)))
            return

        dists = np.linalg.norm(self.waypoints - self.pos, axis=1)
        nearest_idx = int(np.argmin(dists))

        target_idx = nearest_idx
        accum = 0.0
        for step in range(1, self.n_wp):
            i0 = (nearest_idx + step - 1) % self.n_wp
            i1 = (nearest_idx + step) % self.n_wp
            accum += float(np.linalg.norm(self.waypoints[i1] - self.waypoints[i0]))
            if accum >= self.lookahead_dist:
                target_idx = i1
                break

        target_pt = self.waypoints[target_idx]
        desired_yaw = math.atan2(target_pt[1] - self.pos[1], target_pt[0] - self.pos[0])
        alpha = normalize_angle(desired_yaw - self.yaw)

        delta = math.atan2(2.0 * self.wheelbase * math.sin(alpha), self.lookahead_dist)
        steer = float(np.clip((delta / self.max_steer_rad) + wall_repulsion, -0.95, 0.95))
        throttle = 0.045 if abs(steer) > 0.35 else 0.058

        self.last_steer = steer
        self.last_throttle = throttle
        self.pub_th1.publish(Float32(data=float(throttle)))
        self.pub_st1.publish(Float32(data=float(steer)))


def main():
    rclpy.init()
    node = ClockwiseAutoMapper()

    def _shutdown_handler(signum, frame):
        node.publish_stop_all()
        if rclpy.ok():
            rclpy.shutdown()
        sys.exit(0)

    signal.signal(signal.SIGINT, _shutdown_handler)
    signal.signal(signal.SIGTERM, _shutdown_handler)

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.publish_stop_all()
        if rclpy.ok():
            node.destroy_node()
            rclpy.shutdown()


if __name__ == "__main__":
    main()
