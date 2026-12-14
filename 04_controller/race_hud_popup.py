#!/usr/bin/env python3
"""
Clean Terminal Race Monitor & Collision Reporter — Track 4 Dual-Car Race
Prints 1 Hz race telemetry, per-car wall collisions, car-to-car collisions,
overtakes, and recent events cleanly to stdout without any GUI popup window.
"""

import json
import math
import os
import sys
import time
from collections import deque

os.environ.setdefault("ROS_DOMAIN_ID", "0")

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Point
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String


class TerminalRaceMonitor(Node):
    def __init__(self, target_laps: int = 10):
        super().__init__("race_hud_popup")
        self.declare_parameter("target_laps", target_laps)
        self.declare_parameter("race_mode", "stability")
        self.declare_parameter("bag_path", "/home/admin1/Desktop/Track4_Complete/05_rosbag/final_submission_bag")
        self.target_laps = int(self.get_parameter("target_laps").value)
        self.race_mode = str(self.get_parameter("race_mode").value).strip().lower()
        self.bag_path = str(self.get_parameter("bag_path").value)
        self.t_start = time.monotonic()

        self.cars = {
            "f1tenth_1": {
                "pos": None,
                "prev_vel_pos": None,
                "prev_vel_t": None,
                "vx": 0.0,
                "vy": 0.0,
                "spawn": None,
                "moved": False,
                "wall_col": 0,
                "last_wall_t": -10.0,
                "lap": 0,
                "current_lap_time": 0.0,
                "speed_mps": 0.0,
                "speed_sum": 0.0,
                "speed_cnt": 0,
                "state": "WAITING",
                "lap_times": [],
            },
            "f1tenth_2": {
                "pos": None,
                "prev_vel_pos": None,
                "prev_vel_t": None,
                "vx": 0.0,
                "vy": 0.0,
                "spawn": None,
                "moved": False,
                "wall_col": 0,
                "last_wall_t": -10.0,
                "lap": 0,
                "current_lap_time": 0.0,
                "speed_mps": 0.0,
                "speed_sum": 0.0,
                "speed_cnt": 0,
                "state": "WAITING",
                "lap_times": [],
            },
        }

        self.car_car_col = 0
        self.last_car_car_t = -10.0
        self.clean_overtakes = 0
        self.fastest_lap_time = None
        self.fastest_car = "-"
        self.race_finished = False
        self.events = deque(maxlen=4)
        self._last_laps = {"f1tenth_1": 0, "f1tenth_2": 0}
        self._last_overtakes = 0

        self.create_subscription(String, "/track4_race_hud", self._on_hud, 10)
        for ns in ("f1tenth_1", "f1tenth_2"):
            self.create_subscription(Point, f"/autodrive/{ns}/ips", lambda m, n=ns: self._on_ips(n, m), 10)
            self.create_subscription(LaserScan, f"/autodrive/{ns}/lidar", lambda m, n=ns: self._on_lidar(n, m), 10)

        self.create_timer(1.0, self._render_terminal)

    def _elapsed(self) -> float:
        return time.monotonic() - self.t_start

    def _log_event(self, text: str):
        self.events.append(f"[{self._elapsed():6.1f}s] {text}")

    def _inter_car_dist(self):
        p1 = self.cars["f1tenth_1"]["pos"]
        p2 = self.cars["f1tenth_2"]["pos"]
        if p1 is None or p2 is None:
            return None
        return math.hypot(p1[0] - p2[0], p1[1] - p2[1])

    def _reset_car_tracking(self, ns: str, pos):
        c = self.cars[ns]
        c["pos"] = pos
        c["spawn"] = pos
        c["moved"] = False
        c["wall_col"] = 0
        c["last_wall_t"] = -10.0
        c["speed_sum"] = 0.0
        c["speed_cnt"] = 0
        c["prev_vel_pos"] = pos
        c["prev_vel_t"] = time.monotonic()
        c["vx"] = 0.0
        c["vy"] = 0.0

    def _on_ips(self, ns: str, msg: Point):
        now = time.monotonic()
        p = (float(msg.x), float(msg.y))
        c = self.cars[ns]

        if c["pos"] is not None and math.hypot(p[0] - c["pos"][0], p[1] - c["pos"][1]) > 2.5:
            self._reset_car_tracking(ns, p)
            if ns == "f1tenth_1":
                self.car_car_col = 0
                self.last_car_car_t = -10.0
                self._log_event("Simulator reset detected -> counters reset")
            return

        if c["spawn"] is None:
            c["spawn"] = p
        if c["prev_vel_pos"] is not None and c["prev_vel_t"] is not None:
            dt_v = now - c["prev_vel_t"]
            if dt_v >= 0.10:
                c["vx"] = 0.5 * ((p[0] - c["prev_vel_pos"][0]) / dt_v) + 0.5 * c["vx"]
                c["vy"] = 0.5 * ((p[1] - c["prev_vel_pos"][1]) / dt_v) + 0.5 * c["vy"]
                c["prev_vel_pos"] = p
                c["prev_vel_t"] = now
        else:
            c["prev_vel_pos"] = p
            c["prev_vel_t"] = now
        c["pos"] = p
        if not c["moved"] and math.hypot(p[0] - c["spawn"][0], p[1] - c["spawn"][1]) > 0.30:
            c["moved"] = True

        other = self.cars["f1tenth_2" if ns == "f1tenth_1" else "f1tenth_1"]
        if c["moved"] and other["moved"]:
            d = self._inter_car_dist()
            if d is not None and d < 0.36 and (now - self.last_car_car_t) > 3.0:
                self.car_car_col += 1
                self.last_car_car_t = now
                self._log_event(f"CAR-TO-CAR COLLISION #{self.car_car_col} (dist={d:.2f}m)")

    def _on_lidar(self, ns: str, msg: LaserScan):
        if not msg.ranges:
            return
        c = self.cars[ns]
        if not c["moved"]:
            return

        now = time.monotonic()
        n = len(msg.ranges)
        inc = msg.angle_increment if abs(msg.angle_increment) > 1e-6 else (
            (msg.angle_max - msg.angle_min) / max(1, n - 1)
        )
        min_r = 10.0
        for i, r in enumerate(msg.ranges):
            ang = msg.angle_min + i * inc
            if -1.57 <= ang <= 1.57 and math.isfinite(r) and r > 0.03:
                if r < min_r:
                    min_r = r

        d_cars = self._inter_car_dist()
        if min_r < 0.16 and (d_cars is None or d_cars > 0.55) and (now - c["last_wall_t"]) > 3.0:
            c["wall_col"] += 1
            c["last_wall_t"] = now
            label = "Car 1" if ns == "f1tenth_1" else "Car 2"
            self._log_event(f"{label} WALL COLLISION #{c['wall_col']} (lidar={min_r:.2f}m)")

    def _on_hud(self, msg: String):
        try:
            payload = json.loads(msg.data)
        except Exception:
            return

        for key, ns in (("car1", "f1tenth_1"), ("car2", "f1tenth_2")):
            cd = payload.get(key)
            if not isinstance(cd, dict):
                continue
            c = self.cars[ns]
            lap = int(cd.get("lap", c["lap"]))
            lap_times = list(cd.get("lap_times", c["lap_times"]))
            if lap > self._last_laps[ns]:
                last_t = f"{lap_times[-1]:.2f}s" if lap_times else "--"
                label = "Car 1" if ns == "f1tenth_1" else "Car 2"
                self._log_event(f"{label} completed Lap {lap}/{self.target_laps} in {last_t}")
                self._last_laps[ns] = lap
            c["lap"] = lap
            c["current_lap_time"] = float(cd.get("current_lap_time", 0.0))
            spd = float(cd.get("speed_mps", 0.0))
            c["speed_mps"] = spd
            if spd > 0.05:
                c["speed_sum"] += spd
                c["speed_cnt"] += 1
            c["state"] = str(cd.get("state", "WAITING"))
            c["lap_times"] = lap_times

        ot = int(payload.get("clean_overtakes", self.clean_overtakes))
        if ot > self._last_overtakes:
            self._log_event(f"Clean overtake #{ot}")
            self._last_overtakes = ot
        self.clean_overtakes = ot
        self.fastest_lap_time = payload.get("fastest_lap_time", self.fastest_lap_time)
        self.fastest_car = str(payload.get("fastest_car", "-"))
        self.race_finished = bool(payload.get("race_finished", False))

    def format_terminal_report(self) -> str:
        c1 = self.cars["f1tenth_1"]
        c2 = self.cars["f1tenth_2"]
        total_col = c1["wall_col"] + c2["wall_col"] + self.car_car_col
        d_cars = self._inter_car_dist()
        dist_str = f"{d_cars:.2f} m" if d_cars is not None else "--"

        b1 = f"{min(c1['lap_times']):.2f}s" if c1["lap_times"] else "--"
        b2 = f"{min(c2['lap_times']):.2f}s" if c2["lap_times"] else "--"
        avg1 = (c1["speed_sum"] / c1["speed_cnt"]) if c1["speed_cnt"] else 0.0
        avg2 = (c2["speed_sum"] / c2["speed_cnt"]) if c2["speed_cnt"] else 0.0
        tot_cnt = c1["speed_cnt"] + c2["speed_cnt"]
        avg_all = ((c1["speed_sum"] + c2["speed_sum"]) / tot_cnt) if tot_cnt else 0.0

        if self.fastest_lap_time is not None:
            fast_str = f"{self.fastest_lap_time:.2f}s ({self.fastest_car})"
        else:
            fast_str = "--"

        mode_hdr = "TEST 2: FASTEST LAP" if self.race_mode == "fast" else "TEST 1: 10-LAP STABILITY"
        lines = [
            f"================ TRACK 4 DUAL-CAR ({mode_hdr}) ================",
            f"Car 1 | Lap: {c1['lap']:02d}/{self.target_laps:02d} ({c1['current_lap_time']:5.1f}s) | "
            f"Spd: {c1['speed_mps']:4.2f} (Avg {avg1:4.2f}) m/s | Vel: ({c1['vx']:+5.2f},{c1['vy']:+5.2f}) | {c1['state']:10s} | Col: {c1['wall_col']} | Best: {b1}",
            f"Car 2 | Lap: {c2['lap']:02d}/{self.target_laps:02d} ({c2['current_lap_time']:5.1f}s) | "
            f"Spd: {c2['speed_mps']:4.2f} (Avg {avg2:4.2f}) m/s | Vel: ({c2['vx']:+5.2f},{c2['vy']:+5.2f}) | {c2['state']:10s} | Col: {c2['wall_col']} | Best: {b2}",
            "--------------------------------------------------------------------",
            f"Fastest Lap : {fast_str} | Avg Speed: {avg_all:.2f} m/s (C1: {avg1:.2f} | C2: {avg2:.2f})",
            f"Velocity 2D : C1 ({c1['vx']:+5.2f}, {c1['vy']:+5.2f}) m/s | C2 ({c2['vx']:+5.2f}, {c2['vy']:+5.2f}) m/s",
            f"Collisions  : Total: {total_col} (C1 Wall: {c1['wall_col']} | C2 Wall: {c2['wall_col']} | Car-Car: {self.car_car_col})",
            f"Race Stats  : Dist: {dist_str} | Overtakes: {self.clean_overtakes}",
            f"Rosbag2 Rec : {self.bag_path}",
        ]
        if self.race_finished:
            lines.append("Status     -> RACE FINISHED (BOTH CARS STOPPED)")
        if self.events:
            lines.append("Recent Events:")
            for ev in self.events:
                lines.append(f"  {ev}")
        lines.append("====================================================================")
        return "\n".join(lines)

    def _render_terminal(self):
        report = self.format_terminal_report()
        if sys.stdout.isatty():
            sys.stdout.write("\033[2J\033[H" + report + "\n")
        else:
            sys.stdout.write(report + "\n")
        sys.stdout.flush()


def main():
    rclpy.init()
    node = TerminalRaceMonitor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
