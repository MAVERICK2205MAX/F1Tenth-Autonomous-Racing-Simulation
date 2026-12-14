#!/usr/bin/env python3
"""
Dual-Car Path-Following & Collision-Free Overtaking Controller — Track 4
- Tracks verified closed-loop Track 4 centerline with precomputed wall clearances
- Command-history Smith predictor compensating ~215ms IPS/IMU lag + ~150ms servo lag
- Feedforward-dominant smooth throttle (acc ~ 60*th - 2.2*v - 0.8*|st|)
- Speed-scaled lookahead + yaw-rate damping to eliminate straightaway S-weaving
- Path-coordinate dual-car spacing, lane-yield, and wide-zone overtaking
"""

import csv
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


def wrap_angle(a):
    return math.atan2(math.sin(a), math.cos(a))


class DualCarControllerNode(Node):
    def __init__(self):
        super().__init__("car_controller_node")

        self.declare_parameter("car_namespace", "f1tenth_1")
        self.declare_parameter("target_laps", 10)
        self.declare_parameter("pace_phase", 0.0)
        self.declare_parameter("initial_lane_offset", 0.0)
        self.declare_parameter("enable_overtake", True)
        self.declare_parameter("race_mode", "stability")
        self.declare_parameter(
            "waypoints_file",
            "/home/admin1/Desktop/Track4_Complete/03_path_smoothing/track4_dual_path.csv",
        )

        self.ns = str(self.get_parameter("car_namespace").value)
        self.other_ns = "f1tenth_2" if self.ns == "f1tenth_1" else "f1tenth_1"
        self.target_laps = int(self.get_parameter("target_laps").value)
        self.pace_phase = float(self.get_parameter("pace_phase").value)
        self.base_lane_offset = float(self.get_parameter("initial_lane_offset").value)
        self.enable_overtake = bool(self.get_parameter("enable_overtake").value)
        self.race_mode = str(self.get_parameter("race_mode").value).strip().lower()
        self.waypoints_file = str(self.get_parameter("waypoints_file").value)

        # Load Track 4 closed-loop path with precomputed left/right wall clearances
        self.waypoints, self.yaws, self.curvs, self.left_clear, self.right_clear = self._load_path(
            self.waypoints_file
        )
        self.n_wp = len(self.waypoints)
        self.wp_spacing = self._compute_wp_spacing()
        self.track_length = self.n_wp * self.wp_spacing

        # Path progress & overtake state
        self.wp_idx = None
        self.other_wp_idx = None
        self.dir_checked = False
        self.progress_since_lap = 0
        self.search_window = 40
        self.cur_lane_offset = self.base_lane_offset
        self.overtake_side = 0  # -1 right, +1 left, 0 none

        # Optimal calibrated Track4_Sim parameters (stress-tested under 200-320ms lag)
        self.wheelbase = 0.324
        self.max_steer = 0.5236
        self.lookahead_min = 0.92
        self.lookahead_max = 2.05
        if self.race_mode == "fast":
            self.min_speed = 1.00
            self.cruise_slow = 1.50
            self.cruise_fast = 2.10
            self.curv_gain = 0.52
            self.max_throttle = 0.135
        else:
            self.min_speed = 0.90
            self.cruise_slow = 1.35
            self.cruise_fast = 1.90
            self.curv_gain = 0.55
            self.max_throttle = 0.125
        self.kp = 0.016
        self.ki = 0.008

        # PID & Smith Predictor command-history buffer (last 16 ticks = 320 ms at 50 Hz)
        self.integral_err = 0.0
        self.prev_time = time.monotonic()
        self.last_steer_cmd = 0.0
        self.last_throttle_cmd = 0.0
        self.prev_steer = 0.0
        self.prev_throttle = 0.0
        self.recent_cmds = [(0.0, 0.0)] * 16

        # Sensor state
        self.pos = None
        self.prev_ips_pos = None
        self.prev_ips_time = None
        self.last_ips_time = None
        self.yaw = None
        self.speed = 0.0
        self.speed_pred = 0.0
        self.speed_topic_seen = False

        self.other_pos = None
        self.prev_other_pos = None
        self.prev_other_time = None
        self.other_speed = 0.0

        self.front_min = 10.0
        self.left_min = 10.0
        self.right_min = 10.0
        self.lidar_seen = False

        # Lap timing & race status
        self.race_start_t = None
        self.lap = 0
        self.lap_start_t = None
        self.current_lap_t = 0.0
        self.lap_times = []
        self.finished = False
        self.stopping_until = None
        self.state = "WAITING"

        self.overtakes = 0
        self.last_overtake_t = -10.0
        self.was_behind = False

        self.collisions = 0
        self.last_collision_t = -10.0
        self.reverse_until = 0.0
        self.reverse_steer = 0.0
        self.last_check_time = time.monotonic()
        self.last_check_pos = None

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

        # ROS 2 Subscriptions
        self.create_subscription(Point, f"/autodrive/{self.ns}/ips", self.on_ips, 10)
        self.create_subscription(Point, f"/autodrive/{self.other_ns}/ips", self.on_other_ips, 10)
        self.create_subscription(Imu, f"/autodrive/{self.ns}/imu", self.on_imu, 10)
        self.create_subscription(LaserScan, f"/autodrive/{self.ns}/lidar", self.on_lidar, 10)
        self.create_subscription(Float32, f"/autodrive/{self.ns}/speed", self.on_speed, 10)

        # ROS 2 Publishers
        self.pub_t = self.create_publisher(Float32, f"/autodrive/{self.ns}/throttle_command", 10)
        self.pub_s = self.create_publisher(Float32, f"/autodrive/{self.ns}/steering_command", 10)

        self.status_pub = self.create_publisher(String, f"/{self.ns}/race_status", 10)
        if self.ns == "f1tenth_1":
            self.create_subscription(String, f"/{self.other_ns}/race_status", self.on_other_status, 10)
            self.hud_pub = self.create_publisher(String, "/track4_race_hud", 10)
        else:
            self.hud_pub = None

        self.last_telemetry_t = 0.0
        self.create_timer(0.02, self.step)  # 50 Hz control + Smith predictor
        self.get_logger().info(
            f"[{self.ns}] Track4 Dual-Car Smooth Racing Controller ready "
            f"({self.n_wp} pts, speed={self.min_speed:.2f}-{self.cruise_fast:.2f} m/s)"
        )

    def _load_path(self, path):
        pts, yaws, curvs, lc, rc = [], [], [], [], []
        with open(path, "r") as f:
            reader = csv.DictReader(f)
            for row in reader:
                x = float(row.get("x", row.get("x_m")))
                y = float(row.get("y", row.get("y_m")))
                pts.append((x, y))
                yaws.append(float(row.get("yaw_rad", 0.0)))
                curvs.append(float(row.get("curvature", 0.0)))
                lc.append(float(row.get("left_clear", 0.70)))
                rc.append(float(row.get("right_clear", 0.70)))
        if len(pts) > 2 and math.hypot(pts[0][0] - pts[-1][0], pts[0][1] - pts[-1][1]) < 1e-3:
            pts.pop(); yaws.pop(); curvs.pop(); lc.pop(); rc.pop()
        if len(curvs) >= 5:
            curvs = [sum(curvs[(i + k) % len(curvs)] for k in range(-2, 3)) / 5.0 for i in range(len(curvs))]
        return pts, yaws, curvs, lc, rc

    def _compute_wp_spacing(self):
        if self.n_wp < 2:
            return 0.10
        tot = sum(
            math.hypot(self.waypoints[i][0] - self.waypoints[i - 1][0],
                       self.waypoints[i][1] - self.waypoints[i - 1][1])
            for i in range(self.n_wp)
        )
        return max(0.04, tot / self.n_wp)

    def _reset_race_state(self, now_m):
        self.wp_idx = None
        self.dir_checked = False
        self.progress_since_lap = 0
        self.race_start_t = now_m
        self.lap = 0
        self.lap_start_t = now_m
        self.current_lap_t = 0.0
        self.lap_times = []
        self.finished = False
        self.stopping_until = None
        self.collisions = 0
        self.overtakes = 0
        self.was_behind = False
        self.overtake_side = 0
        self.integral_err = 0.0
        self.speed = 0.0
        self.speed_pred = 0.0
        self.last_throttle_cmd = 0.0
        self.last_steer_cmd = 0.0
        self.prev_steer = 0.0
        self.prev_throttle = 0.0
        self.recent_cmds = [(0.0, 0.0)] * 16
        self.prev_ips_pos = None
        self.prev_ips_time = None
        self.reverse_until = 0.0
        self.cur_lane_offset = self.base_lane_offset

    def on_ips(self, msg):
        now = time.monotonic()
        new_p = (float(msg.x), float(msg.y))

        if self.pos is not None and math.hypot(new_p[0] - self.pos[0], new_p[1] - self.pos[1]) > 3.0:
            self.pos = new_p
            self._reset_race_state(now)
            self.get_logger().info(f"[{self.ns}] Simulator reset detected -> re-initializing")
            return

        if not self.speed_topic_seen:
            if self.prev_ips_pos is None or self.prev_ips_time is None or (now - self.prev_ips_time) >= 2.5:
                self.prev_ips_pos = new_p
                self.prev_ips_time = now
            else:
                dt_ips = now - self.prev_ips_time
                if dt_ips >= 0.12:
                    dx = new_p[0] - self.prev_ips_pos[0]
                    dy = new_p[1] - self.prev_ips_pos[1]
                    v_mag = math.hypot(dx, dy) / dt_ips
                    dot = (dx * math.cos(self.yaw) + dy * math.sin(self.yaw)) if self.yaw is not None else 1.0
                    v_signed = v_mag if dot >= 0.0 else -v_mag
                    self.speed = 0.50 * v_signed + 0.50 * self.speed
                    self.speed_pred = max(0.0, self.speed)
                    self.prev_ips_pos = new_p
                    self.prev_ips_time = now

        self.pos = new_p
        self.last_ips_time = now
        if self.race_start_t is None:
            self.race_start_t = now
            self.lap_start_t = now
            self.last_check_pos = new_p
            self.last_check_time = now

    def on_other_ips(self, msg):
        now = time.monotonic()
        p = (float(msg.x), float(msg.y))
        if self.prev_other_pos is not None and self.prev_other_time is not None:
            dt = now - self.prev_other_time
            if 0.12 <= dt < 2.0:
                v = math.hypot(p[0] - self.prev_other_pos[0], p[1] - self.prev_other_pos[1]) / dt
                self.other_speed = 0.50 * v + 0.50 * self.other_speed
                self.prev_other_pos = p
                self.prev_other_time = now
            elif dt >= 2.0:
                self.prev_other_pos = p
                self.prev_other_time = now
        else:
            self.prev_other_pos = p
            self.prev_other_time = now
        self.other_pos = p

    def on_imu(self, msg):
        self.yaw = quat_to_yaw(msg.orientation)

    def on_lidar(self, msg):
        if not msg.ranges:
            return
        self.lidar_seen = True
        n = len(msg.ranges)
        inc = msg.angle_increment if abs(msg.angle_increment) > 1e-6 else (
            (msg.angle_max - msg.angle_min) / max(1, n - 1)
        )
        fmin, lmin, rmin = 10.0, 10.0, 10.0
        for i, r in enumerate(msg.ranges):
            if not math.isfinite(r) or r <= 0.03:
                continue
            ang = msg.angle_min + i * inc
            if -0.16 <= ang <= 0.16:
                if r < fmin:
                    fmin = r
            if 0.25 <= ang <= 1.25:
                if r < lmin:
                    lmin = r
            if -1.25 <= ang <= -0.25:
                if r < rmin:
                    rmin = r
        self.front_min = fmin
        self.left_min = lmin
        self.right_min = rmin

    def on_speed(self, msg):
        self.speed_topic_seen = True
        self.speed = float(msg.data)
        self.speed_pred = max(0.0, self.speed)

    def on_other_status(self, msg):
        try:
            self.other_hud = json.loads(msg.data)
        except Exception:
            pass

    def _predict_state(self, now):
        """Command-history Smith Predictor across IPS age + servo lead (~140 ms)."""
        px, py = self.pos
        pyaw = self.yaw
        pv = max(0.0, self.speed)
        if self.last_ips_time is None:
            return px, py, pyaw, pv
        dt_sim = 0.02
        age = max(0.0, min(0.32, now - self.last_ips_time))
        age_ticks = int(clamp(round(age / dt_sim) + 8, 1, len(self.recent_cmds)))
        for th_h, st_h in self.recent_cmds[-age_ticks:]:
            acc_p = 60.0 * th_h - 2.2 * pv - (0.8 * abs(st_h) if pv > 0.05 else 0.0)
            pv = clamp(pv + acc_p * dt_sim, 0.0, 3.0)
            pyaw = wrap_angle(pyaw + (pv / self.wheelbase) * math.tan(st_h * self.max_steer) * dt_sim)
            px += pv * math.cos(pyaw) * dt_sim
            py += pv * math.sin(pyaw) * dt_sim
        self.speed_pred = pv
        return px, py, pyaw, pv

    def _nearest_index(self, px, py, hint=None):
        if hint is None:
            return min(
                range(self.n_wp),
                key=lambda i: (self.waypoints[i][0] - px) ** 2 + (self.waypoints[i][1] - py) ** 2,
            )
        best_i = hint
        best_d2 = float("inf")
        for off in range(-15, 30):
            idx = (hint + off) % self.n_wp
            dx = self.waypoints[idx][0] - px
            dy = self.waypoints[idx][1] - py
            d2 = dx * dx + dy * dy
            if d2 < best_d2:
                best_d2 = d2
                best_i = idx
        if best_d2 > 4.0:
            return self._nearest_index(px, py, hint=None)
        return best_i

    def _init_path_index(self, px, py, pyaw):
        ni = self._nearest_index(px, py)
        p0 = self.waypoints[ni]
        p5 = self.waypoints[(ni + 5) % self.n_wp]
        dot = math.cos(pyaw) * (p5[0] - p0[0]) + math.sin(pyaw) * (p5[1] - p0[1])
        if dot < 0.0:
            self.waypoints.reverse()
            self.yaws = [wrap_angle(y + math.pi) for y in reversed(self.yaws)]
            self.curvs.reverse()
            self.left_clear, self.right_clear = list(reversed(self.right_clear)), list(reversed(self.left_clear))
            ni = self._nearest_index(px, py)
            self.get_logger().info(f"[{self.ns}] Reversed path direction to align with start heading")
        self.wp_idx = ni
        self.progress_since_lap = 0
        self.dir_checked = True
        self.get_logger().info(f"[{self.ns}] Locked onto path index {ni}/{self.n_wp - 1}")

    def _advance_index(self, px, py, now):
        best_k = 0
        best_d2 = float("inf")
        for k in range(self.search_window + 1):
            idx = (self.wp_idx + k) % self.n_wp
            dx = self.waypoints[idx][0] - px
            dy = self.waypoints[idx][1] - py
            d2 = dx * dx + dy * dy
            if d2 < best_d2:
                best_d2 = d2
                best_k = k
        if best_d2 > 6.25:
            self.wp_idx = self._nearest_index(px, py)
            return
        if best_k == 0:
            return
        new_idx = (self.wp_idx + best_k) % self.n_wp
        wrapped = new_idx < self.wp_idx
        self.wp_idx = new_idx
        self.progress_since_lap += best_k
        if wrapped:
            self._on_index_wrap(now)

    def _on_index_wrap(self, now):
        if self.progress_since_lap < self.n_wp // 2:
            self.progress_since_lap = 0
            self.lap_start_t = now
            return
        lap_t = now - (self.lap_start_t if self.lap_start_t is not None else now)
        if lap_t < 12.0:
            return
        self.lap += 1
        self.lap_times.append(round(lap_t, 2))
        self.lap_start_t = now
        self.current_lap_t = 0.0
        self.progress_since_lap = 0
        print(
            f"lap {self.lap} : {int(round(lap_t)):02d}sec | ~collision:{self.collisions:02d}",
            flush=True,
        )
        if self.lap >= self.target_laps:
            self.stopping_until = now + 1.0
            self.get_logger().info(f"[{self.ns}] FINISHED {self.target_laps} LAPS!")

    def _lateral_offset_at(self, idx, px, py):
        wx, wy = self.waypoints[idx]
        yaw = self.yaws[idx]
        return -(px - wx) * math.sin(yaw) + (py - wy) * math.cos(yaw)

    def _shifted_waypoint(self, idx, offset):
        wx, wy = self.waypoints[idx]
        yaw = self.yaws[idx]
        max_l = max(0.0, self.left_clear[idx] - 0.42)
        max_r = max(0.0, self.right_clear[idx] - 0.42)
        d = clamp(offset, -max_r, max_l)
        return (wx - math.sin(yaw) * d, wy + math.cos(yaw) * d)

    def _find_lookahead_point(self, px, py, lookahead, lane_offset):
        max_steps = int(math.ceil(2.0 * self.lookahead_max / self.wp_spacing)) + 6
        prev_wp = self._shifted_waypoint(self.wp_idx, lane_offset)
        prev_d = math.hypot(prev_wp[0] - px, prev_wp[1] - py)
        for off in range(1, max_steps):
            idx = (self.wp_idx + off) % self.n_wp
            curr_wp = self._shifted_waypoint(idx, lane_offset)
            curr_d = math.hypot(curr_wp[0] - px, curr_wp[1] - py)
            if curr_d >= lookahead:
                if curr_d > prev_d + 1e-6 and prev_d < lookahead:
                    t = clamp((lookahead - prev_d) / (curr_d - prev_d), 0.0, 1.0)
                    return (
                        prev_wp[0] + t * (curr_wp[0] - prev_wp[0]),
                        prev_wp[1] + t * (curr_wp[1] - prev_wp[1]),
                    )
                return curr_wp
            prev_wp = curr_wp
            prev_d = curr_d
        fb = int(math.ceil(lookahead / self.wp_spacing))
        return self._shifted_waypoint((self.wp_idx + fb) % self.n_wp, lane_offset)

    def _preview_curvature(self):
        # Smooth curvature preview over next ~2.0 m (20 waypoints) for early braking before corners
        ks = [self.curvs[(self.wp_idx + off) % self.n_wp] for off in range(2, 22, 1)]
        return 0.45 * (sum(ks) / len(ks)) + 0.55 * max(ks)

    def _window_clearances(self, steps_ahead=22, wall_margin=0.42):
        min_l = min(self.left_clear[(self.wp_idx + k) % self.n_wp] for k in range(steps_ahead))
        min_r = min(self.right_clear[(self.wp_idx + k) % self.n_wp] for k in range(steps_ahead))
        return max(0.0, min_l - wall_margin), max(0.0, min_r - wall_margin)

    def _publish_cmd(self, throttle, steering, min_throttle=-0.035, max_throttle=None):
        upper = self.max_throttle if max_throttle is None else max_throttle
        t_c = float(clamp(throttle, min_throttle, upper))
        s_c = float(clamp(steering, -1.0, 1.0))
        self.last_throttle_cmd = t_c
        self.last_steer_cmd = s_c
        self.recent_cmds.append((t_c, s_c))
        if len(self.recent_cmds) > 16:
            self.recent_cmds.pop(0)
        mt = Float32()
        ms = Float32()
        mt.data = t_c
        ms.data = s_c
        self.pub_t.publish(mt)
        self.pub_s.publish(ms)

    def step(self):
        now = time.monotonic()
        dt = clamp(now - self.prev_time, 1e-3, 0.1)
        self.prev_time = now

        if self.finished:
            self.state = "FINISHED - STOPPED"
            self._publish_cmd(0.0, 0.0, min_throttle=0.0, max_throttle=0.0)
            self._maybe_publish_telemetry(now)
            return

        if self.stopping_until is not None:
            if now < self.stopping_until:
                brake = -0.025 if self.speed > 0.25 else 0.0
                self._publish_cmd(brake, 0.0, min_throttle=-0.025, max_throttle=0.0)
            else:
                self.finished = True
                self.state = "FINISHED - STOPPED"
                self._publish_cmd(0.0, 0.0, min_throttle=0.0, max_throttle=0.0)
            self._maybe_publish_telemetry(now)
            return

        if self.pos is None or self.yaw is None or not self.lidar_seen:
            self.state = "WAITING"
            self._publish_cmd(0.0, 0.0, min_throttle=0.0, max_throttle=0.0)
            self._maybe_publish_telemetry(now)
            return

        elapsed = now - self.race_start_t
        self.current_lap_t = now - (self.lap_start_t if self.lap_start_t is not None else now)

        if not self.dir_checked or self.wp_idx is None:
            self._init_path_index(self.pos[0], self.pos[1], self.yaw)

        # Gentle reverse recovery ONLY if physically blocked (< 0.18 m) or truly stalled > 4.5 s
        if now < self.reverse_until:
            if self.front_min > 0.45:
                self.reverse_until = 0.0
                self.speed_pred = 0.0
                self.integral_err = 0.0
                self.prev_throttle = 0.0
            else:
                self.state = "RECOVERING"
                self._publish_cmd(-0.08, self.reverse_steer, min_throttle=-0.12, max_throttle=0.0)
                self.last_check_time = now
                self.last_check_pos = self.pos
                self._maybe_publish_telemetry(now)
                return

        if self.front_min < 0.18 and elapsed > 1.5:
            if (now - self.last_collision_t) > 3.5:
                self.collisions += 1
                self.last_collision_t = now
            self.reverse_steer = -0.60 if self.left_min > self.right_min else 0.60
            self.reverse_until = now + 0.55
            self.last_check_time = self.reverse_until
            self.last_check_pos = self.pos
            self.integral_err = 0.0
            self.prev_throttle = -0.08
            self.state = "RECOVERING"
            self._publish_cmd(-0.08, self.reverse_steer, min_throttle=-0.12, max_throttle=0.0)
            self._maybe_publish_telemetry(now)
            return

        if self.last_check_pos is not None and (now - self.last_check_time) > 4.5:
            moved = math.hypot(self.pos[0] - self.last_check_pos[0], self.pos[1] - self.last_check_pos[1])
            self.last_check_time = now
            self.last_check_pos = self.pos
            waiting_for_car = (self.state == "FOLLOWING")
            if moved < 0.15 and not waiting_for_car:
                self.reverse_steer = -0.60 if self.left_min > self.right_min else 0.60
                self.reverse_until = now + 0.55
                self.last_check_time = self.reverse_until
                self.integral_err = 0.0
                self.prev_throttle = -0.08
                self.state = "RECOVERING"
                self._publish_cmd(-0.08, self.reverse_steer, min_throttle=-0.12, max_throttle=0.0)
                self._maybe_publish_telemetry(now)
                return

        # Command-history Smith Predictor for ~350 ms total pipeline lag compensation
        px, py, pyaw, pv = self._predict_state(now)

        # Advance forward-only waypoint index & detect lap wrap
        self._advance_index(px, py, now)
        if self.stopping_until is not None or self.finished:
            self._publish_cmd(0.0, 0.0, min_throttle=-0.025, max_throttle=0.0)
            self._maybe_publish_telemetry(now)
            return

        # Alternating race pace (1.35-1.90 m/s smooth racing with clean straightaway overtakes)
        wave = 0.5 + 0.5 * math.cos(0.085 * elapsed + self.pace_phase + 1.55)
        pace_speed = self.cruise_slow + wave * (self.cruise_fast - self.cruise_slow)
        preview_curv = self._preview_curvature()

        # Dual-car path-coordinate anti-collision & overtaking coordinator
        max_l_win, max_r_win = self._window_clearances(steps_ahead=22, wall_margin=0.42)
        if self.left_min < 0.65:
            max_l_win = min(max_l_win, max(0.0, self.left_min - 0.32))
        if self.right_min < 0.65:
            max_r_win = min(max_r_win, max(0.0, self.right_min - 0.32))
        desired_offset = clamp(self.base_lane_offset * 0.55, -max_r_win, max_l_win)
        speed_cap = pace_speed
        emergency_brake = False
        self.state = "RACING"

        if self.other_pos is not None:
            self.other_wp_idx = self._nearest_index(self.other_pos[0], self.other_pos[1], hint=self.other_wp_idx)
            d_self = self._lateral_offset_at(self.wp_idx, px, py)
            d_other = self._lateral_offset_at(self.other_wp_idx, self.other_pos[0], self.other_pos[1])

            di = (self.other_wp_idx - self.wp_idx) % self.n_wp
            if di > self.n_wp // 2:
                di -= self.n_wp
            ds_ahead = di * self.wp_spacing

            dx_o = self.other_pos[0] - px
            dy_o = self.other_pos[1] - py
            dist_cars = math.hypot(dx_o, dy_o)
            dx_body = math.cos(pyaw) * dx_o + math.sin(pyaw) * dy_o
            dy_body = -math.sin(pyaw) * dx_o + math.cos(pyaw) * dy_o
            other_stopped = bool(self.other_hud.get("finished", False))

            if 0.35 < ds_ahead < 3.5:
                self.was_behind = True
            elif self.was_behind and ds_ahead < -0.50 and dist_cars < 4.5:
                if (now - self.last_overtake_t) > 5.0:
                    self.overtakes += 1
                    self.last_overtake_t = now
                    self.get_logger().info(f"[{self.ns}] CLEAN OVERTAKE #{self.overtakes}!")
                self.was_behind = False
                self.overtake_side = 0

            # Rubber-band gap control so cars stay within ~1-4m across all 10 laps for continuous overtakes
            if ds_ahead < -3.50:
                speed_cap = min(speed_cap, self.cruise_slow * 0.90)
            elif ds_ahead > 3.50:
                speed_cap = max(speed_cap, self.cruise_fast)

            # Case 1: Other car is ahead within 4.5 m
            if 0.10 < ds_ahead < 4.50:
                pass_l = clamp(d_other + 0.62, -max_r_win, max_l_win)
                pass_r = clamp(d_other - 0.62, -max_r_win, max_l_win)
                gap_l = pass_l - d_other
                gap_r = d_other - pass_r
                can_pass_l = gap_l >= 0.48
                can_pass_r = gap_r >= 0.48
                wants_pass = self.enable_overtake and (
                    other_stopped or (pace_speed > self.other_speed - 0.05) or (self.overtake_side != 0 and ds_ahead < 2.8)
                )

                if wants_pass and (max_l_win + max_r_win) >= 0.44 and preview_curv < 0.95 and (can_pass_l or can_pass_r):
                    self.state = "OVERTAKING"
                    if self.overtake_side == 1 and can_pass_l and (not can_pass_r or gap_l + 0.25 >= gap_r):
                        chosen = 1
                    elif self.overtake_side == -1 and can_pass_r and (not can_pass_l or gap_r + 0.25 >= gap_l):
                        chosen = -1
                    elif can_pass_l and (not can_pass_r or gap_l >= gap_r):
                        chosen = 1
                    else:
                        chosen = -1
                    self.overtake_side = chosen
                    desired_offset = pass_l if chosen == 1 else pass_r

                    lat_sep = abs(d_self - d_other)
                    if lat_sep < 0.45 and ds_ahead < 1.50:
                        speed_cap = min(speed_cap, max(0.55, 0.90 * (ds_ahead - 0.50)))
                    else:
                        speed_cap = max(pace_speed, min(2.05, self.other_speed + 0.65))
                else:
                    self.state = "FOLLOWING"
                    self.overtake_side = 0
                    desired_offset = clamp(0.0, -max_r_win, max_l_win)
                    safe_v = clamp(0.95 * (ds_ahead - 0.75), 0.0, pace_speed)
                    speed_cap = min(speed_cap, safe_v)

            # Case 2: Side-by-side or being overtaken -> yield laterally + lift on straights, or go single-file in pinches
            elif -3.50 < ds_ahead <= 0.10 and dist_cars < 4.0:
                self.overtake_side = 0
                if (max_l_win + max_r_win) < 0.56 and -0.90 < ds_ahead <= 0.10 and (ds_ahead > -0.05 or pace_speed < self.other_speed):
                    self.state = "FOLLOWING"
                    desired_offset = clamp(0.0, -max_r_win, max_l_win)
                    speed_cap = min(speed_cap, max(0.50, self.other_speed - 0.40))
                else:
                    if d_other >= d_self:
                        desired_offset = clamp(d_other - 0.62, -max_r_win, max_l_win)
                    else:
                        desired_offset = clamp(d_other + 0.62, -max_r_win, max_l_win)
                    if elapsed > 4.0 and (self.other_speed > pace_speed - 0.15 or pace_speed < 1.65):
                        speed_cap = min(speed_cap, 0.85)
            else:
                self.overtake_side = 0

            # Hard anti-collision safety bubble scaled for higher speeds
            if dist_cars < 0.90 and dx_body > 0.15 and abs(dy_body) < 0.45:
                speed_cap = 0.0
                emergency_brake = True
                self.state = "FOLLOWING"

        # Fast lateral tuck-in back toward centerline (1.25 m/s), smooth outward shift (0.75 m/s)
        lat_rate = 0.025 if abs(desired_offset) < abs(self.cur_lane_offset) else 0.015
        self.cur_lane_offset += clamp(desired_offset - self.cur_lane_offset, -lat_rate, lat_rate)
        self.cur_lane_offset = clamp(self.cur_lane_offset, -max_r_win, max_l_win)

        # Speed-scaled longer lookahead + yaw-rate damping (stable under high Unity lag)
        lookahead = clamp(0.92 + 0.46 * pv, self.lookahead_min, self.lookahead_max)
        target = self._find_lookahead_point(px, py, lookahead, self.cur_lane_offset)

        dx = target[0] - px
        dy = target[1] - py
        local_x = math.cos(-pyaw) * dx - math.sin(-pyaw) * dy
        local_y = math.sin(-pyaw) * dx + math.cos(-pyaw) * dy

        ld_sq = max(local_x * local_x + local_y * local_y, 0.05)
        curvature = 2.0 * local_y / ld_sq
        raw_st = math.atan(self.wheelbase * curvature) / self.max_steer

        omega_est = (pv / self.wheelbase) * math.tan(self.prev_steer * self.max_steer)
        damped_st = clamp(raw_st - 0.05 * (omega_est - curvature * pv), -0.95, 0.95)

        # Gentle LiDAR side-wall clearance guard
        if self.left_min < 0.28:
            damped_st -= 0.45 * (0.28 - self.left_min) / 0.28
        if self.right_min < 0.28:
            damped_st += 0.45 * (0.28 - self.right_min) / 0.28

        damped_st = clamp(damped_st, -0.95, 0.95)
        filt_st = 0.45 * damped_st + 0.55 * self.prev_steer
        steering = clamp(filt_st, self.prev_steer - 0.10, self.prev_steer + 0.10)
        self.prev_steer = steering

        # Curvature-preview speed target (preserve corner safety during overtakes)
        min_v = 0.0 if emergency_brake else min(self.min_speed, speed_cap)
        cg = (0.85 * self.curv_gain) if self.state == "OVERTAKING" else self.curv_gain
        target_speed = clamp(speed_cap / (1.0 + cg * preview_curv), min_v, speed_cap)

        if self.front_min < 0.60:
            target_speed = min(target_speed, max(0.0 if emergency_brake else 0.45, 1.30 * (self.front_min - 0.22)))

        # Feedforward-dominant smooth throttle with slew-rate limit
        if emergency_brake:
            self.integral_err = 0.0
            th_cmd = -0.035 if pv > 0.20 else 0.0
            self.prev_throttle = th_cmd
            self._publish_cmd(th_cmd, steering, min_throttle=-0.035, max_throttle=0.0)
        else:
            err = target_speed - pv
            self.integral_err = clamp(self.integral_err + err * dt, -0.6, 0.6)
            ff = (2.2 / 60.0) * target_speed + (0.8 / 60.0) * abs(steering)
            th_raw = ff + self.kp * err + self.ki * self.integral_err
            min_th = -0.025 if (self.speed > 0.35 and pv > target_speed + 0.18) else 0.0
            eff_max = 0.135 if self.state == "OVERTAKING" else self.max_throttle
            th_raw = clamp(th_raw, min_th, eff_max)
            th_cmd = clamp(th_raw, self.prev_throttle - 0.008, self.prev_throttle + 0.008)
            self.prev_throttle = th_cmd
            self._publish_cmd(th_cmd, steering, min_throttle=min_th, max_throttle=eff_max)

        self._maybe_publish_telemetry(now)

    def _maybe_publish_telemetry(self, now):
        if (now - self.last_telemetry_t) < 0.05:
            return
        self.last_telemetry_t = now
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
        node._publish_cmd(0.0, 0.0, min_throttle=0.0, max_throttle=0.0)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
