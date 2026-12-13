#!/usr/bin/env python3
import json
import math
import os
import time

os.environ.setdefault("ROS_DOMAIN_ID", "0")

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Point
from sensor_msgs.msg import Imu, LaserScan
from std_msgs.msg import Float32, String


def quat_to_yaw(q):
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


class DualCarControllerNode(Node):
    def __init__(self):
        super().__init__("car_controller_node")

        self.declare_parameter("car_namespace", "f1tenth_1")
        self.declare_parameter("target_laps", 10)
        self.declare_parameter("pace_phase", 0.0)
        self.declare_parameter("initial_lane_offset", 0.0)
        self.declare_parameter("enable_overtake", True)

        self.ns = str(self.get_parameter("car_namespace").value)
        self.other_ns = "f1tenth_2" if self.ns == "f1tenth_1" else "f1tenth_1"
        self.target_laps = int(self.get_parameter("target_laps").value)
        self.pace_phase = float(self.get_parameter("pace_phase").value)
        self.enable_overtake = bool(self.get_parameter("enable_overtake").value)

        self.pos = None
        self.other_pos = None
        self.yaw = None
        self.speed = 0.0
        self.lidar = None

        self.start_origin = None
        self.start_fwd = None
        self.s_prev = None
        self.lap_dist = 0.0

        self.race_start_t = None
        self.lap = 0
        self.lap_start_t = None
        self.current_lap_t = 0.0
        self.lap_times = []
        self.finished = False
        self.state = "WAITING"

        self.overtakes = 0
        self.last_overtake_t = -10.0
        self.was_behind = False

        self.collisions = 0
        self.last_collision_t = -10.0
        self.stuck_since = None
        self.unstick_until = 0.0
        self.unstick_steer = 0.0
        self.prev_steer = 0.0

        self.other_hud = {
            "lap": 0,
            "current_lap_time": 0.0,
            "speed_mps": 0.0,
            "state": "WAITING",
            "lap_times": [],
            "collisions": 0,
            "overtakes": 0,
            "finished": False,
        }

        self.create_subscription(Point, f"/autodrive/{self.ns}/ips", self.on_ips, 10)
        self.create_subscription(Point, f"/autodrive/{self.other_ns}/ips", self.on_other_ips, 10)
        self.create_subscription(Imu, f"/autodrive/{self.ns}/imu", self.on_imu, 10)
        self.create_subscription(LaserScan, f"/autodrive/{self.ns}/lidar", self.on_lidar, 10)
        self.create_subscription(Float32, f"/autodrive/{self.ns}/speed", self.on_speed, 10)

        self.pub_t = self.create_publisher(Float32, f"/autodrive/{self.ns}/throttle_command", 10)
        self.pub_s = self.create_publisher(Float32, f"/autodrive/{self.ns}/steering_command", 10)

        self.status_pub = self.create_publisher(String, f"/{self.ns}/race_status", 10)
        if self.ns == "f1tenth_1":
            self.create_subscription(String, f"/{self.other_ns}/race_status", self.on_other_status, 10)
            self.hud_pub = self.create_publisher(String, "/track4_race_hud", 10)
        else:
            self.hud_pub = None

        self.create_timer(0.05, self.step)  # 20 Hz
        self.get_logger().info(f"[{self.ns}] Permanent 10-lap controller ready on ROS_DOMAIN_ID=0")

    def _reset_race_state(self, now):
        self.start_origin = None
        self.start_fwd = None
        self.s_prev = None
        self.lap_dist = 0.0
        self.race_start_t = now
        self.lap = 0
        self.lap_start_t = now
        self.current_lap_t = 0.0
        self.lap_times = []
        self.finished = False
        self.collisions = 0
        self.overtakes = 0
        self.was_behind = False
        self.stuck_since = None
        self.unstick_until = 0.0
        self.prev_steer = 0.0

    def on_ips(self, msg):
        now = time.time()
        new_p = (float(msg.x), float(msg.y))
        if self.pos is not None:
            step_d = math.hypot(new_p[0] - self.pos[0], new_p[1] - self.pos[1])
            if step_d > 2.5:
                self.pos = new_p
                self._reset_race_state(now)
                self._try_init_start_line(now)
                return
            self.lap_dist += step_d
        self.pos = new_p
        self._try_init_start_line(now)
        self._update_lap_counter(now)

    def on_other_ips(self, msg):
        self.other_pos = (float(msg.x), float(msg.y))

    def on_imu(self, msg):
        now = time.time()
        self.yaw = quat_to_yaw(msg.orientation)
        self._try_init_start_line(now)

    def on_lidar(self, msg):
        self.lidar = msg

    def on_speed(self, msg):
        self.speed = float(msg.data)

    def on_other_status(self, msg):
        try:
            self.other_hud = json.loads(msg.data)
        except Exception:
            pass

    def _try_init_start_line(self, now):
        if self.start_origin is None and self.pos is not None and self.yaw is not None:
            self.start_origin = self.pos
            self.start_fwd = (math.cos(self.yaw), math.sin(self.yaw))
            self.race_start_t = now
            self.lap_start_t = now
            self.get_logger().info(
                f"[{self.ns}] Start/finish line locked at ({self.pos[0]:.2f}, {self.pos[1]:.2f})"
            )

    def _update_lap_counter(self, now):
        if self.finished or self.start_origin is None or self.start_fwd is None or self.pos is None:
            return
        if self.lap_start_t is None:
            self.lap_start_t = now
        self.current_lap_t = now - self.lap_start_t

        dx = self.pos[0] - self.start_origin[0]
        dy = self.pos[1] - self.start_origin[1]
        fx, fy = self.start_fwd
        s_now = dx * fx + dy * fy
        lat_now = abs(-dx * fy + dy * fx)

        if self.s_prev is not None:
            if self.s_prev < 0.0 and s_now >= 0.0 and lat_now < 3.0:
                if self.lap_dist >= 22.0 and self.current_lap_t >= 8.0:
                    self.lap += 1
                    self.lap_times.append(round(self.current_lap_t, 2))
                    self.lap_dist = 0.0
                    self.lap_start_t = now
                    self.current_lap_t = 0.0
                    if self.lap >= self.target_laps:
                        self.finished = True
                        self.state = "FINISHED - STOPPED"
                        self._publish_cmd(0.0, 0.0)
                        self.get_logger().info(f"[{self.ns}] COMPLETED {self.target_laps} LAPS - STOPPED!")
        self.s_prev = s_now

    def _publish_cmd(self, throttle, steering):
        mt = Float32()
        ms = Float32()
        mt.data = float(clamp(throttle, -1.0, 1.0))
        ms.data = float(clamp(steering, -1.0, 1.0))
        self.pub_t.publish(mt)
        self.pub_s.publish(ms)

    def _compute_throttle(self, target_speed):
        cur_v = abs(self.speed)
        if cur_v < 0.20:
            return 0.30  # guaranteed breakaway torque from standstill
        if cur_v > target_speed + 0.25:
            return -0.15  # gentle braking so speed never runs away
        if cur_v > target_speed:
            return 0.0    # coast
        return clamp(0.22 + 0.12 * (target_speed - cur_v), 0.22, 0.34)

    def step(self):
        now = time.time()

        if self.finished:
            self.state = "FINISHED - STOPPED"
            self._publish_cmd(0.0, 0.0)
            self._publish_telemetry()
            return

        if self.lidar is None or not self.lidar.ranges or self.pos is None or self.yaw is None:
            self.state = "WAITING"
            self._publish_cmd(0.0, 0.0)
            self._publish_telemetry()
            return

        if self.race_start_t is None:
            self.race_start_t = now
        elapsed = now - self.race_start_t

        scan = self.lidar
        n_total = len(scan.ranges)
        inc = scan.angle_increment if abs(scan.angle_increment) > 1e-6 else (
            (scan.angle_max - scan.angle_min) / max(1, n_total - 1)
        )

        # Full front +/- 115 deg LiDAR field so immediate turns off start line are seen
        max_r = 4.2
        angles = []
        raw = []
        front_vals = []
        left_vals = []
        right_vals = []

        for i, r in enumerate(scan.ranges):
            ang = scan.angle_min + i * inc
            if -2.00 <= ang <= 2.00:
                val = r if (math.isfinite(r) and r > 0.03) else max_r
                val_c = min(val, max_r)
                angles.append(ang)
                raw.append(val_c)
                if -0.26 <= ang <= 0.26:
                    front_vals.append(val_c)
                elif 0.80 <= ang <= 1.60:
                    left_vals.append(val_c)
                elif -1.60 <= ang <= -0.80:
                    right_vals.append(val_c)

        n = len(raw)
        if n < 12:
            self._publish_cmd(0.0, 0.0)
            self._publish_telemetry()
            return

        front_min = min(front_vals) if front_vals else max_r
        d_left = sorted(left_vals)[len(left_vals) // 2] if left_vals else 0.80
        d_right = sorted(right_vals)[len(right_vals) // 2] if right_vals else 0.80

        # Active reverse recovery (-0.55 throttle) if blocked or stalled against a wall
        if now < self.unstick_until:
            self.state = "RECOVERING"
            self._publish_cmd(-0.55, self.unstick_steer)
            self._publish_telemetry()
            return

        is_blocked = (front_min < 0.25 and elapsed > 1.2) or (abs(self.speed) < 0.08 and elapsed > 1.8)
        if is_blocked:
            if self.stuck_since is None:
                self.stuck_since = now
            elif (now - self.stuck_since) > 0.70:
                if (now - self.last_collision_t) > 3.5:
                    self.collisions += 1
                    self.last_collision_t = now
                self.unstick_until = now + 1.25
                # Reverse steering opposite to open side so nose swings toward open corridor
                self.unstick_steer = -0.90 if d_left > d_right else 0.90
                self.stuck_since = None
                self.state = "RECOVERING"
                self._publish_cmd(-0.55, self.unstick_steer)
                self._publish_telemetry()
                return
        else:
            self.stuck_since = None

        # Disparity Extender: pad sharp corner edges by 0.26m so cars clear inner apexes
        proc = list(raw)
        bubble_r = 0.26
        for i in range(n - 1):
            if abs(raw[i + 1] - raw[i]) > 0.25:
                r_close = min(raw[i], raw[i + 1])
                if r_close < 0.50 and abs(angles[i]) > 1.15:
                    continue
                span = int(math.ceil(math.atan2(bubble_r, max(r_close, 0.20)) / max(abs(inc), 1e-4)))
                span = max(1, min(span, n // 4))
                lo = max(0, i - span)
                hi = min(n - 1, i + 1 + span)
                for k in range(lo, hi + 1):
                    if r_close < proc[k]:
                        proc[k] = r_close

        # Select widest & deepest contiguous track corridor (ignores narrow side bay gap)
        thresh = 0.70
        best_score = -1.0
        best_mid = n // 2
        i = 0
        while i < n:
            if proc[i] >= thresh:
                j = i
                depth_sum = 0.0
                while j < n and proc[j] >= thresh:
                    depth_sum += proc[j]
                    j += 1
                width = j - i
                mid = (i + j - 1) // 2
                mean_d = depth_sum / max(1, width)
                fwd_bias = max(0.30, math.cos(0.60 * angles[mid]))
                score = (width ** 1.25) * mean_d * fwd_bias
                if score > best_score:
                    best_score = score
                    best_mid = mid
                i = j
            else:
                i += 1

        if best_score < 0.0:
            best_mid = max(range(n), key=lambda idx: proc[idx])

        target_ang = angles[best_mid]
        center_corr = 0.32 * (clamp(d_left, 0.18, 0.90) - clamp(d_right, 0.18, 0.90))

        # Alternating pace + straightaway overtaking
        wave = 0.5 + 0.5 * math.sin(0.35 * elapsed + self.pace_phase)
        target_speed = 1.40 + 0.45 * wave
        overtake_bias = 0.0
        self.state = "RACING"

        if self.enable_overtake and self.other_pos is not None:
            dx_o = self.other_pos[0] - self.pos[0]
            dy_o = self.other_pos[1] - self.pos[1]
            dist_cars = math.hypot(dx_o, dy_o)
            dx_body = math.cos(self.yaw) * dx_o + math.sin(self.yaw) * dy_o
            dy_body = -math.sin(self.yaw) * dx_o + math.cos(self.yaw) * dy_o
            other_stopped = bool(self.other_hud.get("finished", False))

            if 0.25 < dx_body < 2.2 and abs(dy_body) < 0.75:
                self.was_behind = True
                self.state = "OVERTAKING"
                if other_stopped or (front_min > 1.75 and (d_left + d_right) > 0.85):
                    overtake_bias = 0.18 if d_left >= d_right else -0.18
                    target_speed = 2.00
                else:
                    target_speed = 1.15
            else:
                if self.was_behind and dx_body < -0.45 and dist_cars < 3.5:
                    if (now - self.last_overtake_t) > 5.0:
                        self.overtakes += 1
                        self.last_overtake_t = now
                    self.was_behind = False
                if -2.0 < dx_body < -0.25 and abs(dy_body) < 0.75 and front_min > 1.75:
                    overtake_bias = -0.10 if dy_body >= 0.0 else 0.10
                    target_speed = 1.15

        raw_steer = clamp(1.30 * (target_ang + center_corr + overtake_bias), -1.0, 1.0)
        steering = 0.75 * raw_steer + 0.25 * self.prev_steer
        self.prev_steer = steering

        if front_min < 2.1:
            corner_v = clamp(1.05 + 0.75 * ((front_min - 0.45) / 1.65), 1.05, 1.80)
            target_speed = min(target_speed, corner_v)
        if abs(steering) > 0.30:
            target_speed = min(target_speed, 1.15)

        throttle = self._compute_throttle(target_speed)
        self._publish_cmd(throttle, steering)
        self._publish_telemetry()

    def _publish_telemetry(self):
        my_data = {
            "lap": self.lap,
            "current_lap_time": round(self.current_lap_t, 2),
            "speed_mps": round(abs(self.speed), 2),
            "state": self.state,
            "lap_times": list(self.lap_times),
            "collisions": self.collisions,
            "overtakes": self.overtakes,
            "finished": self.finished,
        }
        s_msg = String()
        s_msg.data = json.dumps(my_data)
        self.status_pub.publish(s_msg)

        if self.hud_pub is not None:
            c1 = my_data
            c2 = self.other_hud
            best_t = None
            best_car = "-"
            for name, cd in (("f1tenth_1", c1), ("f1tenth_2", c2)):
                for lt in cd.get("lap_times", []):
                    if best_t is None or lt < best_t:
                        best_t = lt
                        best_car = name

            hud_payload = {
                "car1": {
                    "lap": c1["lap"],
                    "current_lap_time": c1["current_lap_time"],
                    "speed_mps": c1["speed_mps"],
                    "state": c1["state"],
                    "lap_times": c1["lap_times"],
                },
                "car2": {
                    "lap": c2.get("lap", 0),
                    "current_lap_time": c2.get("current_lap_time", 0.0),
                    "speed_mps": c2.get("speed_mps", 0.0),
                    "state": c2.get("state", "WAITING"),
                    "lap_times": c2.get("lap_times", []),
                },
                "fastest_lap_time": best_t,
                "fastest_car": best_car,
                "collisions": c1["collisions"] + c2.get("collisions", 0),
                "clean_overtakes": c1["overtakes"] + c2.get("overtakes", 0),
                "race_finished": bool(c1["finished"] and c2.get("finished", False)),
            }
            h_msg = String()
            h_msg.data = json.dumps(hud_payload)
            self.hud_pub.publish(h_msg)


def main():
    rclpy.init()
    node = DualCarControllerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node._publish_cmd(0.0, 0.0)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
