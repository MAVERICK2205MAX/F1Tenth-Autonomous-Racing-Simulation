#!/usr/bin/env python3
"""Export all topics from final_submission_bag (sqlite3 .db3) to clean CSV files."""

import csv
import json
import math
import os
import sqlite3
import sys

from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message


def topic_to_filename(topic_name: str) -> str:
    return topic_name.lstrip("/").replace("/", "_") + ".csv"


def export_bag(db_path: str, out_dir: str):
    os.makedirs(out_dir, exist_ok=True)
    conn = sqlite3.connect(f"file:{db_path}?mode=ro", uri=True)
    cur = conn.cursor()

    topics = {}
    for tid, name, ttype in cur.execute("SELECT id, name, type FROM topics ORDER BY name"):
        topics[tid] = (name, get_message(ttype))

    tmin = cur.execute("SELECT MIN(timestamp) FROM messages").fetchone()[0]
    if tmin is None:
        print("Empty bag.")
        return

    writers = {}
    files = {}
    counts = {tid: 0 for tid in topics}

    def get_writer(tid, header):
        if tid not in writers:
            name, _ = topics[tid]
            fp = open(os.path.join(out_dir, topic_to_filename(name)), "w", newline="")
            w = csv.writer(fp)
            w.writerow(header)
            files[tid] = fp
            writers[tid] = w
        return writers[tid]

    last_hud = None

    for tid, ts, data in cur.execute("SELECT topic_id, timestamp, data FROM messages ORDER BY timestamp"):
        name, msg_cls = topics[tid]
        t_sec = round((ts - tmin) * 1e-9, 6)
        msg = deserialize_message(data, msg_cls)
        counts[tid] += 1

        if name.endswith("/ips"):
            w = get_writer(tid, ["t_sec", "x", "y", "z"])
            w.writerow([t_sec, msg.x, msg.y, msg.z])

        elif name.endswith("/imu"):
            q = msg.orientation
            yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
            w = get_writer(tid, ["t_sec", "qx", "qy", "qz", "qw", "yaw_rad", "wx", "wy", "wz", "ax", "ay", "az"])
            w.writerow([
                t_sec, q.x, q.y, q.z, q.w, round(yaw, 6),
                msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z,
                msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z,
            ])

        elif name.endswith("/lidar"):
            n = len(msg.ranges)
            inc = msg.angle_increment if abs(msg.angle_increment) > 1e-6 else (
                (msg.angle_max - msg.angle_min) / max(1, n - 1)
            )
            f_vals, l_vals, r_vals, all_valid = [], [], [], []
            for i, r in enumerate(msg.ranges):
                if math.isfinite(r) and r > 0.03:
                    all_valid.append(r)
                    ang = msg.angle_min + i * inc
                    if -0.26 <= ang <= 0.26:
                        f_vals.append(r)
                    elif 0.50 <= ang <= 1.55:
                        l_vals.append(r)
                    elif -1.55 <= ang <= -0.50:
                        r_vals.append(r)
            fmin = round(min(f_vals), 4) if f_vals else ""
            lmin = round(min(l_vals), 4) if l_vals else ""
            rmin = round(min(r_vals), 4) if r_vals else ""
            rmin_all = round(min(all_valid), 4) if all_valid else ""
            w = get_writer(tid, ["t_sec", "front_min", "left_min", "right_min", "min_range", "valid_beams"])
            w.writerow([t_sec, fmin, lmin, rmin, rmin_all, len(all_valid)])

        elif name.endswith("_encoder"):
            pos = msg.position[0] if msg.position else ""
            vel = msg.velocity[0] if msg.velocity else ""
            w = get_writer(tid, ["t_sec", "position", "velocity"])
            w.writerow([t_sec, pos, vel])

        elif name.endswith("/front_camera"):
            w = get_writer(tid, ["t_sec", "width", "height", "encoding"])
            w.writerow([t_sec, msg.width, msg.height, msg.encoding])

        elif name in ("/tf", "/tf_static"):
            w = get_writer(tid, ["t_sec", "parent_frame", "child_frame", "tx", "ty", "tz", "qx", "qy", "qz", "qw"])
            for tr in msg.transforms:
                t = tr.transform.translation
                q = tr.transform.rotation
                w.writerow([t_sec, tr.header.frame_id, tr.child_frame_id, t.x, t.y, t.z, q.x, q.y, q.z, q.w])

        elif name.endswith("/race_status") or name == "/track4_race_hud":
            w = get_writer(tid, ["t_sec", "json_data"])
            w.writerow([t_sec, msg.data])
            if name == "/track4_race_hud":
                try:
                    last_hud = json.loads(msg.data)
                except Exception:
                    pass

        else:
            # Float32 scalar topics: steering, throttle, steering_command, throttle_command, speed
            val = getattr(msg, "data", str(msg))
            w = get_writer(tid, ["t_sec", "data"])
            w.writerow([t_sec, val])

    for fp in files.values():
        fp.close()

    # Write empty header CSV for topics with 0 messages (e.g. f1tenth_2/front_camera)
    for tid, (name, _) in topics.items():
        if counts[tid] == 0:
            p = os.path.join(out_dir, topic_to_filename(name))
            with open(p, "w", newline="") as fp:
                w = csv.writer(fp)
                if name.endswith("/front_camera"):
                    w.writerow(["t_sec", "width", "height", "encoding"])
                else:
                    w.writerow(["t_sec", "data"])

    # Generate lap_summary.csv from final HUD snapshot (with per-lap velocity & car avg speed)
    if last_hud:
        track_len_m = 39.94
        avg_spds = {}
        peak_vels = {}
        for car_id in ("f1tenth_1", "f1tenth_2"):
            ips_csv = os.path.join(out_dir, f"autodrive_{car_id}_ips.csv")
            spds = []
            if os.path.exists(ips_csv):
                with open(ips_csv, "r") as rfp:
                    rows = list(csv.DictReader(rfp))
                for i in range(1, len(rows)):
                    dt = float(rows[i]["t_sec"]) - float(rows[i - 1]["t_sec"])
                    if dt > 0.05:
                        dx = float(rows[i]["x"]) - float(rows[i - 1]["x"])
                        dy = float(rows[i]["y"]) - float(rows[i - 1]["y"])
                        v = math.hypot(dx, dy) / dt
                        if 0.05 < v < 4.0:
                            spds.append(v)
            avg_spds[car_id] = round(sum(spds) / len(spds), 3) if spds else 0.0
            peak_vels[car_id] = round(max(spds), 3) if spds else 0.0

        summary_path = os.path.join(out_dir, "lap_summary.csv")
        with open(summary_path, "w", newline="") as fp:
            w = csv.writer(fp)
            w.writerow([
                "car", "lap", "lap_time_sec", "lap_velocity_mps",
                "car_avg_speed_mps", "car_peak_velocity_mps",
                "fastest_lap_sec", "collisions", "clean_overtakes",
            ])
            c1 = last_hud.get("car1", {})
            c2 = last_hud.get("car2", {})
            for car_id, cd in (("f1tenth_1", c1), ("f1tenth_2", c2)):
                lts = cd.get("lap_times", [])
                best = min(lts) if lts else ""
                for idx, lt in enumerate(lts, start=1):
                    lap_vel = round(track_len_m / lt, 3) if lt > 0 else 0.0
                    w.writerow([
                        car_id, idx, lt, lap_vel,
                        avg_spds[car_id], peak_vels[car_id],
                        best,
                        last_hud.get("collisions", 0),
                        last_hud.get("clean_overtakes", 0),
                    ])

    print(f"Exported {len(topics)} topics to {out_dir}")


if __name__ == "__main__":
    db = sys.argv[1] if len(sys.argv) > 1 else "/home/admin1/Desktop/Track4_Complete/05_rosbag/final_submission_bag/final_submission_bag_0.db3"
    out = sys.argv[2] if len(sys.argv) > 2 else "/home/admin1/Desktop/Track4_Complete/05_rosbag/csv_export"
    export_bag(db, out)
