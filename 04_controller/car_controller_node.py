#!/usr/bin/env python3
"""
Custom Dual-Car Controller Node for Track 4 — Stage 4 (04_controller)
Combines Pure-Pursuit lookahead + PD steering + curvature-based throttle
with LiDAR-based dynamic obstacle detection & lateral-shift overtaking.
"""

import csv
import math
import os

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


class DualCarController(Node):
    def __init__(self):
        super().__init__("car_controller_node")

        default_csv = os.path.abspath(
            os.path.join(os.path.dirname(__file__), "..", "03_path_smoothing", "smoothed_waypoints.csv")
        )

        self.declare_parameter("car_id", "f1tenth_1")
        self.declare_parameter("other_car_id", "f1tenth_2")
        self.declare_parameter("waypoints_csv", default_csv)
        self.declare_parameter("overtake_enabled", True)
        self.declare_parameter("base_throttle", 0.34)
        self.declare_parameter("min_throttle", 0.18)
        self.declare_parameter("corner_throttle_gain", 0.22)
        self.declare_parameter("lookahead_min", 0.75)
        self.declare_parameter("lookahead_max", 1.45)
        self.declare_parameter("kp_steer", 1.35)
        self.declare_parameter("kd_steer", 0.18)
        self.declare_parameter("ki_steer", 0.0)
        self.declare_parameter("lane_offset", 0.0)
        self.declare_parameter("overtake_trigger_dist", 2.3)
        self.declare_parameter("overtake_offset_m", 0.55)
        self.declare_parameter("emergency_stop_dist", 0.48)
        self.declare_parameter("throttle_scale", 1.0)
        self.declare_parameter("control_rate_hz", 30.0)

        self.car_id = self.get_parameter("car_id").value
        self.other_car_id = self.get_parameter("other_car_id").value
        self.waypoints_csv = self.get_parameter("waypoints_csv").value
        self.overtake_enabled = bool(self.get_parameter("overtake_enabled").value)
        self.base_throttle = float(self.get_parameter("base_throttle").value)
        self.min_throttle = float(self.get_parameter("min_throttle").value)
        self.corner_gain = float(self.get_parameter("corner_throttle_gain").value)
        self.ld_min = float(self.get_parameter("lookahead_min").value)
        self.ld_max = float(self.get_parameter("lookahead_max").value)
        self.kp = float(self.get_parameter("kp_steer").value)
        self.kd = float(self.get_parameter("kd_steer").value)
        self.ki = float(self.get_parameter("ki_steer").value)
        self.base_lane_offset = float(self.get_parameter("lane_offset").value)
        self.overtake_trigger = float(self.get_parameter("overtake_trigger_dist").value)
        self.overtake_offset = float(self.get_parameter("overtake_offset_m").value)
        self.estop_dist = float(self.get_parameter("emergency_stop_dist").value)
        self.throttle_scale = float(self.get_parameter("throttle_scale").value)
        rate_hz = float(self.get_parameter("control_rate_hz").value)

        self.waypoints = self._load_waypoints(self.waypoints_csv)
        self.n_wp = len(self.waypoints)

        self.pos = None
        self.yaw = 0.0
        self.has_imu = False
        self.scan = None
        self.other_pos = None

        self.prev_err = 0.0
        self.int_err = 0.0
        self.prev_time = self.get_clock().now()
        self.active_shift = self.base_lane_offset

        qos = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST, depth=1)
        self.create_subscription(Point, f"/autodrive/{self.car_id}/ips", self._ips_cb, qos)
        self.create_subscription(Imu, f"/autodrive/{self.car_id}/imu", self._imu_cb, qos)
        self.create_subscription(LaserScan, f"/autodrive/{self.car_id}/lidar", self._lidar_cb, qos)
        self.create_subscription(Point, f"/autodrive/{self.other_car_id}/ips", self._other_ips_cb, qos)

        self.throttle_pub = self.create_publisher(Float32, f"/autodrive/{self.car_id}/throttle_command", qos)
        self.steering_pub = self.create_publisher(Float32, f"/autodrive/{self.car_id}/steering_command", qos)

        self.create_timer(1.0 / max(rate_hz, 1.0), self._control_loop)
        self.get_logger().info(
            f"[{self.car_id}] Controller ready: {self.n_wp} waypoints, overtake={self.overtake_enabled}, base_throttle={self.base_throttle}"
        )

    @staticmethod
    def _load_waypoints(path: str) -> np.ndarray:
        if not os.path.exists(path):
            raise FileNotFoundError(f"Waypoints CSV not found: {path}")
        pts = []
        with open(path, "r") as f:
            reader = csv.DictReader(f)
            for row in reader:
                pts.append([float(row["x"]), float(row["y"])])
        return np.asarray(pts, dtype=float)

    def _ips_cb(self, msg: Point):
        self.pos = np.array([msg.x, msg.y], dtype=float)

    def _imu_cb(self, msg: Imu):
        self.yaw = quat_to_yaw(msg.orientation)
        self.has_imu = True

    def _lidar_cb(self, msg: LaserScan):
        self.scan = msg

    def _other_ips_cb(self, msg: Point):
        self.other_pos = np.array([msg.x, msg.y], dtype=float)

    def _sector_min_mean(self, ranges: np.ndarray, angles: np.ndarray, deg_lo: float, deg_hi: float):
        lo, hi = math.radians(deg_lo), math.radians(deg_hi)
        mask = (angles >= lo) & (angles <= hi) & np.isfinite(ranges) & (ranges > 0.08)
        if not np.any(mask):
            return 10.0, 10.0
        vals = ranges[mask]
        return float(np.min(vals)), float(np.mean(vals))

    def _compute_dynamic_offset(self):
        if self.scan is None:
            return self.base_lane_offset, 10.0

        ranges = np.asarray(self.scan.ranges, dtype=float)
        n = len(ranges)
        angles = self.scan.angle_min + np.arange(n) * self.scan.angle_increment
        front_min, _ = self._sector_min_mean(ranges, angles, -18.0, 18.0)

        target_shift = self.base_lane_offset
        if self.overtake_enabled and front_min < self.overtake_trigger:
            # Check if other car or obstacle is ahead; shift toward wider side gap
            _, left_mean = self._sector_min_mean(ranges, angles, 15.0, 65.0)
            _, right_mean = self._sector_min_mean(ranges, angles, -65.0, -15.0)
            if left_mean >= right_mean:
                target_shift = +self.overtake_offset
            else:
                target_shift = -self.overtake_offset

        # Smooth lateral shift transition
        self.active_shift = 0.85 * self.active_shift + 0.15 * target_shift

        # Wall-repulsion centering guard for 10-lap collision-free stability
        left_wall_min, _ = self._sector_min_mean(ranges, angles, 25.0, 90.0)
        right_wall_min, _ = self._sector_min_mean(ranges, angles, -90.0, -25.0)
        wall_repulsion = 0.0
        if left_wall_min < 0.35:
            wall_repulsion -= 0.45 * (0.35 - left_wall_min)
        if right_wall_min < 0.35:
            wall_repulsion += 0.45 * (0.35 - right_wall_min)

        return self.active_shift + wall_repulsion, front_min

    def _publish_cmd(self, throttle: float, steering: float):
        t_msg = Float32()
        t_msg.data = float(np.clip(throttle, -1.0, 1.0))
        s_msg = Float32()
        s_msg.data = float(np.clip(steering, -1.0, 1.0))
        self.throttle_pub.publish(t_msg)
        self.steering_pub.publish(s_msg)

    def _control_loop(self):
        if self.pos is None or not self.has_imu or self.n_wp < 4:
            return

        now = self.get_clock().now()
        dt = max((now - self.prev_time).nanoseconds * 1e-9, 1e-3)
        self.prev_time = now

        # Nearest waypoint
        dists = np.linalg.norm(self.waypoints - self.pos, axis=1)
        nearest_idx = int(np.argmin(dists))

        # Dynamic lateral shift + front LiDAR safety
        lat_shift, front_min = self._compute_dynamic_offset()

        # Lookahead index
        ld = self.ld_min + 0.5 * (self.ld_max - self.ld_min)
        target_idx = nearest_idx
        accum = 0.0
        for step in range(1, self.n_wp):
            i0 = (nearest_idx + step - 1) % self.n_wp
            i1 = (nearest_idx + step) % self.n_wp
            accum += float(np.linalg.norm(self.waypoints[i1] - self.waypoints[i0]))
            if accum >= ld:
                target_idx = i1
                break

        # Apply lateral shift normal to local path tangent
        p_prev = self.waypoints[(target_idx - 1) % self.n_wp]
        p_next = self.waypoints[(target_idx + 1) % self.n_wp]
        tangent = p_next - p_prev
        norm = float(np.linalg.norm(tangent))
        if norm > 1e-6:
            tangent /= norm
        normal_left = np.array([-tangent[1], tangent[0]])
        target_pt = self.waypoints[target_idx] + lat_shift * normal_left

        # Heading error to lookahead point
        dx = target_pt[0] - self.pos[0]
        dy = target_pt[1] - self.pos[1]
        desired_yaw = math.atan2(dy, dx)
        alpha = normalize_angle(desired_yaw - self.yaw)

        # PID steering
        self.int_err = float(np.clip(self.int_err + alpha * dt, -0.5, 0.5))
        d_err = (alpha - self.prev_err) / dt
        self.prev_err = alpha
        steering = self.kp * alpha + self.ki * self.int_err + self.kd * d_err

        # Curvature-aware & obstacle-aware throttle
        throttle = (self.base_throttle * self.throttle_scale) - self.corner_gain * min(abs(steering), 1.0)
        throttle = max(throttle, self.min_throttle)

        if front_min < self.estop_dist:
            throttle = -0.15  # Emergency brake to prevent collision
        elif front_min < self.estop_dist * 1.6 and not self.overtake_enabled:
            throttle = min(throttle, 0.12)

        self._publish_cmd(throttle, steering)


def main():
    rclpy.init()
    node = DualCarController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node._publish_cmd(0.0, 0.0)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
