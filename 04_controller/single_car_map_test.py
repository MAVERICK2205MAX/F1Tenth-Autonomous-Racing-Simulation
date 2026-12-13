#!/usr/bin/env python3
import csv
import math
import os
import time

os.environ.setdefault("ROS_DOMAIN_ID", "0")

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Point
from sensor_msgs.msg import Imu, LaserScan
from std_msgs.msg import Float32


def quat_to_yaw(q):
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def wrap_angle(a):
    return math.atan2(math.sin(a), math.cos(a))


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


def load_saved_waypoints(csv_path):
    rows = []
    if not os.path.isfile(csv_path):
        return []
    with open(csv_path, "r", newline="") as f:
        reader = csv.reader(f)
        for row in reader:
            vals = []
            for cell in row:
                try:
                    v = float(cell.strip())
                    if math.isfinite(v):
                        vals.append(v)
                except ValueError:
                    break
            if len(vals) >= 2:
                rows.append(vals)
    if len(rows) < 10:
        return []
    x_col, y_col = 0, 1
    if len(rows[0]) >= 3 and all(abs(rows[i][0] - i) < 1e-3 for i in range(min(10, len(rows)))):
        x_col, y_col = 1, 2
    pts = []
    for r in rows:
        x, y = r[x_col], r[y_col]
        if not pts or math.hypot(x - pts[-1][0], y - pts[-1][1]) > 1e-4:
            pts.append((x, y))
    return pts


class SingleCarMapTest(Node):
    def __init__(self):
        super().__init__("single_car_map_test")
        wp_path = "/home/admin1/Documents/Drive Simulator Environment Installation/03_path_smoothing/smoothed_waypoints.csv"
        self.raw_wps = load_saved_waypoints(wp_path)
        if len(self.raw_wps) < 20:
            self.raw_wps = load_saved_waypoints(
                "/home/admin1/Documents/Drive Simulator Environment Installation/01_mapping/track4_centerline.csv"
            )

        self.wps = list(self.raw_wps)
        self.ready = False
        self.pos = None
        self.yaw = None
        self.speed = 0.0
        self.lidar = None

        self.start_idx = 0
        self.prev_idx = 0
        self.steps_advanced = 0
        self.lap_start_t = None
        self.finished = False
        self.collisions = 0
        self.last_col_t = -10.0

        self.create_subscription(Point, "/autodrive/f1tenth_1/ips", self.on_ips, 10)
        self.create_subscription(Imu, "/autodrive/f1tenth_1/imu", self.on_imu, 10)
        self.create_subscription(LaserScan, "/autodrive/f1tenth_1/lidar", self.on_lidar, 10)
        self.create_subscription(Float32, "/autodrive/f1tenth_1/speed", self.on_speed, 10)

        self.pub_t1 = self.create_publisher(Float32, "/autodrive/f1tenth_1/throttle_command", 10)
        self.pub_s1 = self.create_publisher(Float32, "/autodrive/f1tenth_1/steering_command", 10)
        self.pub_t2 = self.create_publisher(Float32, "/autodrive/f1tenth_2/throttle_command", 10)
        self.pub_s2 = self.create_publisher(Float32, "/autodrive/f1tenth_2/steering_command", 10)

        self.create_timer(0.05, self.step)
        self.get_logger().info(f"Loaded {len(self.raw_wps)} saved map waypoints. Waiting for f1tenth_1 sensors...")

    def on_ips(self, msg):
        new_p = (float(msg.x), float(msg.y))
        if self.pos is not None and math.hypot(new_p[0] - self.pos[0], new_p[1] - self.pos[1]) > 2.5:
            # Simulator Reset clicked
            self.ready = False
            self.finished = False
            self.steps_advanced = 0
            self.collisions = 0
        self.pos = new_p
        self._init_alignment()

    def on_imu(self, msg):
        self.yaw = quat_to_yaw(msg.orientation)
        self._init_alignment()

    def on_lidar(self, msg):
        self.lidar = msg

    def on_speed(self, msg):
        self.speed = float(msg.data)

    def _init_alignment(self):
        if self.ready or self.pos is None or self.yaw is None or len(self.raw_wps) < 10:
            return

        pts = list(self.raw_wps)
        n = len(pts)

        # Find nearest waypoint on saved map
        best_i = min(range(n), key=lambda i: math.hypot(pts[i][0] - self.pos[0], pts[i][1] - self.pos[1]))
        dist_to_map = math.hypot(pts[best_i][0] - self.pos[0], pts[best_i][1] - self.pos[1])

        # Ensure forward index order matches car's nose heading
        pa = pts[best_i]
        pb = pts[(best_i + 3) % n]
        fwd_yaw = math.atan2(pb[1] - pa[1], pb[0] - pa[0])
        if math.cos(wrap_angle(fwd_yaw - self.yaw)) < 0.0:
            pts.reverse()
            best_i = min(range(n), key=lambda i: math.hypot(pts[i][0] - self.pos[0], pts[i][1] - self.pos[1]))

        if dist_to_map < 1.2:
            # Saved map coordinates already match Simulator world coordinates
            self.wps = pts
            self.start_idx = best_i
        else:
            # Align nearest straight waypoint onto car's live checkered start position & heading
            pa = pts[best_i]
            pb = pts[(best_i + 2) % n]
            wp_yaw = math.atan2(pb[1] - pa[1], pb[0] - pa[0])
            d_th = wrap_angle(self.yaw - wp_yaw)
            c_t, s_t = math.cos(d_th), math.sin(d_th)
            self.wps = [
                (
                    self.pos[0] + c_t * (wx - pa[0]) - s_t * (wy - pa[1]),
                    self.pos[1] + s_t * (wx - pa[0]) + c_t * (wy - pa[1]),
                )
                for wx, wy in pts
            ]
            self.start_idx = best_i

        self.prev_idx = self.start_idx
        self.steps_advanced = 0
        self.lap_start_t = time.time()
        self.ready = True
        self.get_logger().info(
            f"Map locked (dist={dist_to_map:.2f}m, start_wp={self.start_idx}/{n}). Running 1 slow lap on f1tenth_1..."
        )

    def _send(self, pub_t, pub_s, t, s):
        mt, ms = Float32(), Float32()
        mt.data = float(clamp(t, -1.0, 1.0))
        ms.data = float(clamp(s, -1.0, 1.0))
        pub_t.publish(mt)
        pub_s.publish(ms)

    def _closest_idx(self):
        n = len(self.wps)
        best_i = self.prev_idx
        best_d2 = float("inf")
        for step in range(-15, 35):
            idx = (self.prev_idx + step) % n
            wx, wy = self.wps[idx]
            d2 = (wx - self.pos[0]) ** 2 + (wy - self.pos[1]) ** 2
            if d2 < best_d2:
                best_d2 = d2
                best_i = idx
        if best_d2 > 2.25:
            for idx, (wx, wy) in enumerate(self.wps):
                d2 = (wx - self.pos[0]) ** 2 + (wy - self.pos[1]) ** 2
                if d2 < best_d2:
                    best_d2 = d2
                    best_i = idx
        return best_i

    def _lidar_walls(self):
        if self.lidar is None or not self.lidar.ranges:
            return 0.8, 0.8, 3.0
        n = len(self.lidar.ranges)
        inc = self.lidar.angle_increment if abs(self.lidar.angle_increment) > 1e-6 else (
            (self.lidar.angle_max - self.lidar.angle_min) / max(1, n - 1)
        )
        front, left, right = [], [], []
        for i, r in enumerate(self.lidar.ranges):
            if not (math.isfinite(r) and r > 0.03):
                continue
            a = self.lidar.angle_min + i * inc
            if -0.22 <= a <= 0.22:
                front.append(r)
            elif 0.65 <= a <= 1.50:
                left.append(r)
            elif -1.50 <= a <= -0.65:
                right.append(r)
        return (
            sorted(left)[len(left) // 2] if left else 0.8,
            sorted(right)[len(right) // 2] if right else 0.8,
            min(front) if front else 3.0,
        )

    def step(self):
        # Keep Car 2 completely stopped
        self._send(self.pub_t2, self.pub_s2, 0.0, 0.0)

        if self.finished or not self.ready or self.pos is None or self.yaw is None:
            self._send(self.pub_t1, self.pub_s1, 0.0, 0.0)
            return

        now = time.time()
        n = len(self.wps)
        idx = self._closest_idx()
        delta = (idx - self.prev_idx) % n
        if 0 < delta < 30:
            self.steps_advanced += delta
        self.prev_idx = idx

        # Check 1-lap completion back at start_idx
        if self.steps_advanced >= int(0.88 * n) and ((idx - self.start_idx) % n) <= 12:
            lap_t = now - self.lap_start_t
            self.finished = True
            self._send(self.pub_t1, self.pub_s1, 0.0, 0.0)
            self.get_logger().info(
                f"SUCCESS: f1tenth_1 completed 1 full lap in {lap_t:.2f}s with {self.collisions} collisions — STOPPED!"
            )
            return

        d_left, d_right, front_min = self._lidar_walls()
        if front_min < 0.20 and (now - self.lap_start_t) > 2.0 and (now - self.last_col_t) > 2.5:
            self.collisions += 1
            self.last_col_t = now

        # Look ahead 0.65 m along saved map waypoints
        target_idx = idx
        acc = 0.0
        while acc < 0.65:
            nxt = (target_idx + 1) % n
            acc += math.hypot(self.wps[nxt][0] - self.wps[target_idx][0], self.wps[nxt][1] - self.wps[target_idx][1])
            target_idx = nxt

        tx, ty = self.wps[target_idx]
        alpha = wrap_angle(math.atan2(ty - self.pos[1], tx - self.pos[0]) - self.yaw)
        ld = max(0.30, math.hypot(tx - self.pos[0], ty - self.pos[1]))
        pp_steer = math.atan2(2.0 * 0.324 * math.sin(alpha), ld)

        # Gentle wall-safety guard only if within 0.32m of a barrier
        wall_guard = 0.0
        if min(d_left, d_right) < 0.32:
            wall_guard = 0.45 * (clamp(d_left, 0.15, 0.80) - clamp(d_right, 0.15, 0.80))

        steering = clamp(1.25 * pp_steer + wall_guard, -0.95, 0.95)

        # Low, safe speed: 0.72 m/s in turns, 0.92 m/s on straights
        target_v = 0.72 if (abs(steering) > 0.22 or front_min < 1.6) else 0.92
        cur_v = abs(self.speed)
        if cur_v < 0.12:
            throttle = 0.25
        elif cur_v > target_v + 0.15:
            throttle = -0.10
        elif cur_v > target_v:
            throttle = 0.0
        else:
            throttle = clamp(0.14 + 0.10 * (target_v - cur_v), 0.14, 0.22)

        self._send(self.pub_t1, self.pub_s1, throttle, steering)


def main():
    rclpy.init()
    node = SingleCarMapTest()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node._send(node.pub_t1, node.pub_s1, 0.0, 0.0)
        node._send(node.pub_t2, node.pub_s2, 0.0, 0.0)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
