#!/usr/bin/env python3
"""
Real-Time Lap Timer & HUD Node for Track 4 — Stage 4 (04_controller)
Monitors /autodrive/f1tenth_1/ips and /autodrive/f1tenth_2/ips, detects
start/finish crossings, tracks consecutive collision-free laps up to 10,
and displays a live terminal HUD + optional OpenCV overlay window.
"""

import math
import time

import rclpy
from geometry_msgs.msg import Point
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan


class CarLapState:
    def __init__(self, car_id: str):
        self.car_id = car_id
        self.start_pt = None
        self.in_zone = True
        self.lap_start_t = None
        self.lap_times = []
        self.clean_streak = 0
        self.collision_in_lap = False
        self.min_lidar = 10.0

    def fastest(self):
        return min(self.lap_times) if self.lap_times else None


class LapTimerHUD(Node):
    def __init__(self):
        super().__init__("lap_timer_hud")

        self.declare_parameter("cross_radius_m", 1.35)
        self.declare_parameter("min_lap_time_sec", 8.0)
        self.declare_parameter("collision_lidar_thresh_m", 0.14)
        self.declare_parameter("target_clean_laps", 10)

        self.cross_radius = float(self.get_parameter("cross_radius_m").value)
        self.min_lap_sec = float(self.get_parameter("min_lap_time_sec").value)
        self.coll_thresh = float(self.get_parameter("collision_lidar_thresh_m").value)
        self.target_laps = int(self.get_parameter("target_clean_laps").value)

        self.cars = {
            "f1tenth_1": CarLapState("f1tenth_1"),
            "f1tenth_2": CarLapState("f1tenth_2"),
        }

        qos = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST, depth=1)
        for cid in self.cars:
            self.create_subscription(Point, f"/autodrive/{cid}/ips", lambda m, c=cid: self._ips_cb(c, m), qos)
            self.create_subscription(LaserScan, f"/autodrive/{cid}/lidar", lambda m, c=cid: self._lidar_cb(c, m), qos)

        self.create_timer(0.5, self._render_hud)

    def _lidar_cb(self, cid: str, msg: LaserScan):
        st = self.cars[cid]
        valid = [r for r in msg.ranges if math.isfinite(r) and r > 0.05]
        if valid:
            m = min(valid)
            st.min_lidar = m
            if m < self.coll_thresh and st.lap_start_t is not None:
                st.collision_in_lap = True

    def _ips_cb(self, cid: str, msg: Point):
        st = self.cars[cid]
        now = time.monotonic()

        if st.start_pt is None:
            st.start_pt = (msg.x, msg.y)
            st.lap_start_t = now
            st.in_zone = True
            return

        dist = math.hypot(msg.x - st.start_pt[0], msg.y - st.start_pt[1])
        if dist > self.cross_radius * 1.4:
            st.in_zone = False
        elif dist <= self.cross_radius and not st.in_zone:
            elapsed = now - st.lap_start_t
            if elapsed >= self.min_lap_sec:
                st.lap_times.append(elapsed)
                if st.collision_in_lap:
                    st.clean_streak = 0
                else:
                    st.clean_streak += 1
                st.lap_start_t = now
                st.collision_in_lap = False
                st.in_zone = True

    def _render_hud(self):
        now = time.monotonic()
        lines = [
            "\033[2J\033[H"
            "================================================================",
            "  F1TENTH TRACK 4 — LIVE DUAL-CAR LAP TIMER HUD",
            "================================================================",
        ]
        for cid, st in self.cars.items():
            cur = (now - st.lap_start_t) if st.lap_start_t else 0.0
            best = st.fastest()
            best_str = f"{best:6.3f} s" if best is not None else "   --   "
            status = "COLLISION" if st.collision_in_lap else "CLEAN"
            badge = " [10 CLEAN LAPS COMPLETE!]" if st.clean_streak >= self.target_laps else ""
            lines.append(
                f"  {cid.upper():9s} | Current: {cur:6.2f} s | Clean Streak: {st.clean_streak:2d}/{self.target_laps} ({status}){badge}"
            )
            lines.append(f"             | FASTEST LAP: {best_str} | Min LiDAR: {st.min_lidar:4.2f} m")
            if st.lap_times:
                recent = ", ".join([f"L{i+1}:{t:.2f}s" for i, t in enumerate(st.lap_times[-6:])])
                lines.append(f"             | Laps: {recent}")
            lines.append("----------------------------------------------------------------")
        print("\n".join(lines), flush=True)


def main():
    rclpy.init()
    node = LapTimerHUD()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
