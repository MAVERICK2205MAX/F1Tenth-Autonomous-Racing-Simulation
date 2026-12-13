#!/usr/bin/env python3
import json
import os
import threading
import tkinter as tk

os.environ.setdefault("ROS_DOMAIN_ID", "0")

import rclpy
from rclpy.node import Node
from std_msgs.msg import String


class RaceHudNode(Node):
    def __init__(self):
        super().__init__("race_hud_popup")
        self.lock = threading.Lock()
        self.data = {
            "car1": {"lap": 0, "current_lap_time": 0.0, "speed_mps": 0.0, "state": "WAITING", "lap_times": []},
            "car2": {"lap": 0, "current_lap_time": 0.0, "speed_mps": 0.0, "state": "WAITING", "lap_times": []},
            "fastest_lap_time": None,
            "fastest_car": "-",
            "collisions": 0,
            "clean_overtakes": 0,
            "race_finished": False,
        }
        self.create_subscription(String, "/track4_race_hud", self.on_hud, 10)

    def on_hud(self, msg):
        try:
            parsed = json.loads(msg.data)
            with self.lock:
                self.data = parsed
        except Exception:
            pass

    def snapshot(self):
        with self.lock:
            return dict(self.data)


def main():
    rclpy.init()
    node = RaceHudNode()
    spin_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin_thread.start()

    root = tk.Tk()
    root.title("Track 4 Dual-Car Race Telemetry HUD")
    root.geometry("470x520+900+60")
    root.configure(bg="#11161d")
    root.attributes("-topmost", True)

    tk.Label(
        root, text="TRACK 4 — 10-LAP DUAL-CAR RACE HUD",
        font=("DejaVu Sans", 13, "bold"), fg="#38bdf8", bg="#11161d"
    ).pack(pady=(10, 4))

    status_lbl = tk.Label(
        root, text="LIVE CLOCKWISE RACE (10 LAPS)",
        font=("DejaVu Sans", 11, "bold"), fg="#4ade80", bg="#1e293b", padx=10, pady=4
    )
    status_lbl.pack(fill="x", padx=12, pady=4)

    c1_lbl = tk.Label(
        root, text="Car 1: Lap 0/10 | 0.00s | 0.00 m/s | WAITING",
        font=("DejaVu Sans Mono", 10, "bold"), fg="#f8fafc", bg="#11161d", anchor="w"
    )
    c1_lbl.pack(fill="x", padx=14, pady=(6, 2))

    c2_lbl = tk.Label(
        root, text="Car 2: Lap 0/10 | 0.00s | 0.00 m/s | WAITING",
        font=("DejaVu Sans Mono", 10, "bold"), fg="#facc15", bg="#11161d", anchor="w"
    )
    c2_lbl.pack(fill="x", padx=14, pady=(2, 6))

    metrics_lbl = tk.Label(
        root, text="Clean Overtakes: 0   |   Collisions: 0",
        font=("DejaVu Sans", 11, "bold"), fg="#e2e8f0", bg="#1e293b", pady=5
    )
    metrics_lbl.pack(fill="x", padx=12, pady=4)

    fastest_lbl = tk.Label(
        root, text="FASTEST LAP: --.-- s",
        font=("DejaVu Sans", 12, "bold"), fg="#fbbf24", bg="#11161d"
    )
    fastest_lbl.pack(pady=4)

    table_lbl = tk.Label(
        root, text="", font=("DejaVu Sans Mono", 10),
        fg="#cbd5e1", bg="#0f172a", justify="left", anchor="nw", padx=12, pady=8
    )
    table_lbl.pack(fill="both", expand=True, padx=12, pady=(4, 12))

    def refresh():
        if not rclpy.ok():
            return
        d = node.snapshot()
        c1, c2 = d["car1"], d["car2"]

        if d.get("race_finished"):
            status_lbl.config(text="BOTH CARS FINISHED 10 LAPS - STOPPED", fg="#11161d", bg="#4ade80")
        else:
            status_lbl.config(text="LIVE CLOCKWISE RACE (10 LAPS)", fg="#4ade80", bg="#1e293b")

        c1_lbl.config(
            text=f"Car 1: Lap {c1['lap']:2d}/10 | {c1['current_lap_time']:5.2f}s | {c1['speed_mps']:4.2f} m/s | {c1['state']}"
        )
        c2_lbl.config(
            text=f"Car 2: Lap {c2['lap']:2d}/10 | {c2['current_lap_time']:5.2f}s | {c2['speed_mps']:4.2f} m/s | {c2['state']}"
        )
        metrics_lbl.config(
            text=f"Clean Overtakes: {d['clean_overtakes']}   |   Collisions: {d['collisions']}"
        )
        if d["fastest_lap_time"] is not None:
            fastest_lbl.config(text=f"FASTEST LAP: {d['fastest_lap_time']:.2f} s ({d['fastest_car']})")

        lines = ["LAP   |   CAR 1 (s)   |   CAR 2 (s)", "-" * 37]
        for idx in range(10):
            t1_str = f"{c1['lap_times'][idx]:7.2f}s" if idx < len(c1["lap_times"]) else "    --  "
            t2_str = f"{c2['lap_times'][idx]:7.2f}s" if idx < len(c2["lap_times"]) else "    --  "
            lines.append(f"Lap {idx+1:2d}|   {t1_str}   |   {t2_str}")
        table_lbl.config(text="\n".join(lines))

        root.after(80, refresh)

    root.after(80, refresh)
    try:
        root.mainloop()
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
