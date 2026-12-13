#!/usr/bin/env python3
import csv
import math
import os
import threading
import time
import tkinter as tk
import numpy as np

os.environ.setdefault("ROS_DOMAIN_ID", "0")

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Point, PoseStamped
from nav_msgs.msg import Path
from sensor_msgs.msg import Imu, LaserScan
from std_msgs.msg import Float32


def quat_to_yaw(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def yaw_to_quat(yaw):
    return (0.0, 0.0, math.sin(0.5 * yaw), math.cos(0.5 * yaw))


def wrap_angle(a):
    return math.atan2(math.sin(a), math.cos(a))


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


def load_map_and_path(base_dir):
    yaml_path = os.path.join(base_dir, "01_mapping/maps/track4_map.yaml")
    res, ox, oy = 0.05, 0.0, 0.0
    pgm_name = "track4_map.pgm"
    with open(yaml_path, "r") as f:
        for line in f:
            line = line.strip()
            if ":" not in line or line.startswith("#"):
                continue
            k, v = [x.strip() for x in line.split(":", 1)]
            if k == "image":
                pgm_name = v.strip("\"'")
            elif k == "resolution":
                res = float(v)
            elif k == "origin":
                nums = v.strip("[]").split(",")
                ox, oy = float(nums[0]), float(nums[1])

    pgm_path = os.path.join(os.path.dirname(yaml_path), pgm_name)
    with open(pgm_path, "rb") as f:
        magic = f.readline().strip()
        tokens = []
        while len(tokens) < 3:
            line = f.readline().split(b"#", 1)[0].strip()
            if line:
                tokens.extend(line.split())
        w, h, _ = int(tokens[0]), int(tokens[1]), int(tokens[2])
        if magic == b"P5":
            img = np.frombuffer(f.read(w * h), dtype=np.uint8).reshape((h, w))
        else:
            vals = [int(x) for x in f.read().split()]
            img = np.array(vals[: w * h], dtype=np.uint8).reshape((h, w))

    free = img > 215
    occ = img < 100
    try:
        from scipy.ndimage import distance_transform_edt
        wall_dist = distance_transform_edt(~occ) * res
        free_clearance = distance_transform_edt(free) * res
    except ImportError:
        wall_dist = np.where(occ, 0.0, 0.5).astype(np.float32)
        free_clearance = np.where(free, 0.5, 0.0).astype(np.float32)

    path_csv = os.path.join(base_dir, "03_path_smoothing/planned_track4_path.csv")
    wps = []
    with open(path_csv, "r", newline="") as f:
        reader = csv.reader(f)
        next(reader, None)
        for row in reader:
            if len(row) >= 2:
                wps.append((float(row[0]), float(row[1])))

    return {
        "w": w, "h": h, "res": res, "ox": ox, "oy": oy,
        "img": img, "wall_dist": wall_dist, "free_clearance": free_clearance,
        "map_wps": np.array(wps, dtype=np.float64),
    }


def localize_scan_on_map(map_data, scan):
    w, h, res = map_data["w"], map_data["h"], map_data["res"]
    ox, oy = map_data["ox"], map_data["oy"]
    wall_dist = map_data["wall_dist"]
    free_clr = map_data["free_clearance"]

    inc = scan.angle_increment or (scan.angle_max - scan.angle_min) / max(1, len(scan.ranges) - 1)
    pts_local = []
    for i in range(0, len(scan.ranges), 3):
        r = scan.ranges[i]
        a = scan.angle_min + i * inc
        if math.isfinite(r) and 0.12 < r < 6.5 and -2.35 <= a <= 2.35:
            pts_local.append((r * math.cos(a), r * math.sin(a)))
    pts_local = np.array(pts_local, dtype=np.float64)
    lx, ly = pts_local[:, 0], pts_local[:, 1]

    cand_py, cand_px = np.where(free_clr >= 0.22)
    cand_py = cand_py[::2]
    cand_px = cand_px[::2]
    cx = ox + (cand_px + 0.5) * res
    cy = oy + ((h - 1 - cand_py) + 0.5) * res

    best_err = float("inf")
    best_pose = (float(cx[0]), float(cy[0]), 0.0)

    for deg in range(0, 360, 5):
        th = math.radians(deg)
        ct, st = math.cos(th), math.sin(th)
        rx = ct * lx - st * ly
        ry = st * lx + ct * ly
        wx = cx[:, None] + rx[None, :]
        wy = cy[:, None] + ry[None, :]
        px = np.clip(np.round((wx - ox) / res - 0.5).astype(np.int32), 0, w - 1)
        py = np.clip(h - 1 - np.round((wy - oy) / res - 0.5).astype(np.int32), 0, h - 1)
        errs = np.mean(wall_dist[py, px], axis=1)
        idx = int(np.argmin(errs))
        if errs[idx] < best_err:
            best_err = float(errs[idx])
            best_pose = (float(cx[idx]), float(cy[idx]), th)

    bx, by, bth = best_pose
    for dx in (-0.10, -0.05, 0.0, 0.05, 0.10):
        for dy in (-0.10, -0.05, 0.0, 0.05, 0.10):
            tx, ty = bx + dx, by + dy
            cpx = int(np.clip(round((tx - ox) / res - 0.5), 0, w - 1))
            cpy = int(np.clip(h - 1 - round((ty - oy) / res - 0.5), 0, h - 1))
            if free_clr[cpy, cpx] < 0.18:
                continue
            for ddeg in range(-6, 7):
                th = bth + math.radians(ddeg)
                ct, st = math.cos(th), math.sin(th)
                wx = tx + ct * lx - st * ly
                wy = ty + st * lx + ct * ly
                px = np.clip(np.round((wx - ox) / res - 0.5).astype(np.int32), 0, w - 1)
                py = np.clip(h - 1 - np.round((wy - oy) / res - 0.5).astype(np.int32), 0, h - 1)
                err = float(np.mean(wall_dist[py, px]))
                if err < best_err:
                    best_err = err
                    best_pose = (tx, ty, th)

    return best_pose, best_err


class Planned180LidarNode(Node):
    def __init__(self):
        super().__init__("planned_180_lidar")
        base_dir = "/home/admin1/Documents/Drive Simulator Environment Installation"
        self.map_data = load_map_and_path(base_dir)
        self.lock = threading.Lock()

        self.pos = None
        self.yaw = None
        self.speed = 0.0
        self.lidar = None

        # Phase: WAITING -> ROTATING_180 -> SETTLE -> FOLLOWING -> DONE
        self.phase = "WAITING"
        self.yaw_start = None
        self.yaw_goal = None
        self.turn_dir = 1.0
        self.turn_leg = "FWD"
        self.leg_start_t = 0.0
        self.settle_until = 0.0

        self.wps = None
        self.curv = None
        self.prev_idx = 0
        self.steps_done = 0
        self.t0 = None
        self.last_log = 0.0
        self.cols = 0
        self.last_col = -10.0

        # Map-frame telemetry for live green-path + LiDAR canvas
        self.map_tf = None  # (mx0, my0, myaw0, ux0, uy0, uyaw0)
        self.viz_car_map = None
        self.viz_target_map = None
        self.viz_lidar_hits = []
        self.viz_pct = 0

        self.create_subscription(Point, "/autodrive/f1tenth_1/ips", self.cb_ips, 10)
        self.create_subscription(Imu, "/autodrive/f1tenth_1/imu", self.cb_imu, 10)
        self.create_subscription(LaserScan, "/autodrive/f1tenth_1/lidar", self.cb_lidar, 10)
        self.create_subscription(Float32, "/autodrive/f1tenth_1/speed", self.cb_speed, 10)

        self.pt1 = self.create_publisher(Float32, "/autodrive/f1tenth_1/throttle_command", 10)
        self.ps1 = self.create_publisher(Float32, "/autodrive/f1tenth_1/steering_command", 10)
        self.pt2 = self.create_publisher(Float32, "/autodrive/f1tenth_2/throttle_command", 10)
        self.ps2 = self.create_publisher(Float32, "/autodrive/f1tenth_2/steering_command", 10)
        self.path_pub = self.create_publisher(Path, "/planned_path", 10)

        self.create_timer(0.05, self.step)
        self.create_timer(0.50, self.publish_ros_path)
        print("READY: Green planned path loaded. Connect Simulator & set F1TENTH 1 to Autonomous (M)...", flush=True)

    def send(self, pt, ps, t, s):
        mt, ms = Float32(), Float32()
        mt.data, ms.data = float(clamp(t, -1.0, 1.0)), float(clamp(s, -1.0, 1.0))
        pt.publish(mt)
        ps.publish(ms)

    def publish_ros_path(self):
        msg = Path()
        msg.header.frame_id = "map"
        msg.header.stamp = self.get_clock().now().to_msg()
        pts = self.wps if self.wps is not None else self.map_data["map_wps"]
        for wx, wy in pts:
            ps = PoseStamped()
            ps.header = msg.header
            ps.pose.position.x = float(wx)
            ps.pose.position.y = float(wy)
            ps.pose.orientation.w = 1.0
            msg.poses.append(ps)
        self.path_pub.publish(msg)

    def cb_ips(self, m):
        np_xy = (float(m.x), float(m.y))
        with self.lock:
            if self.pos is not None and math.hypot(np_xy[0] - self.pos[0], np_xy[1] - self.pos[1]) > 2.5:
                # Simulator Reset clicked -> restart 180-degree rotation + lap cleanly
                self.phase = "WAITING"
                self.yaw_start = None
                self.yaw_goal = None
                self.wps = None
                self.map_tf = None
                self.steps_done = 0
                self.cols = 0
                self.viz_pct = 0
            self.pos = np_xy

    def cb_imu(self, m):
        with self.lock:
            self.yaw = quat_to_yaw(m.orientation)

    def cb_lidar(self, m):
        with self.lock:
            self.lidar = m

    def cb_speed(self, m):
        with self.lock:
            self.speed = float(m.data)

    def _lidar_sectors(self, scan):
        inc = scan.angle_increment or (scan.angle_max - scan.angle_min) / max(1, len(scan.ranges) - 1)
        angs, raw, fr, lf, rt = [], [], [], [], []
        for i, r in enumerate(scan.ranges):
            a = scan.angle_min + i * inc
            if -1.90 <= a <= 1.90:
                v = min(r if (math.isfinite(r) and r > 0.03) else 4.0, 4.0)
                angs.append(a)
                raw.append(v)
                if -0.26 <= a <= 0.26:
                    fr.append(v)
                elif 0.65 <= a <= 1.55:
                    lf.append(v)
                elif -1.55 <= a <= -0.65:
                    rt.append(v)
        fmin = min(fr) if fr else 4.0
        dl = sorted(lf)[len(lf) // 2] if lf else 0.8
        dr = sorted(rt)[len(rt) // 2] if rt else 0.8
        return inc, angs, raw, fmin, dl, dr

    def _align_planned_path_after_180(self):
        (mx0, my0, myaw0), fit_err = localize_scan_on_map(self.map_data, self.lidar)
        d_th = wrap_angle(self.yaw - myaw0)
        ct, st = math.cos(d_th), math.sin(d_th)

        raw_wps = self.map_data["map_wps"]
        dx = raw_wps[:, 0] - mx0
        dy = raw_wps[:, 1] - my0
        tx = self.pos[0] + ct * dx - st * dy
        ty = self.pos[1] + st * dx + ct * dy
        pts = [(float(tx[i]), float(ty[i])) for i in range(len(tx))]
        n = len(pts)

        best_i = min(range(n), key=lambda i: math.hypot(pts[i][0] - self.pos[0], pts[i][1] - self.pos[1]))
        pts = pts[best_i:] + pts[:best_i]

        # Orient waypoint order in the car's post-180° forward heading
        fwd_vec = (pts[3][0] - pts[0][0], pts[3][1] - pts[0][1])
        if fwd_vec[0] * math.cos(self.yaw) + fwd_vec[1] * math.sin(self.yaw) < 0.0:
            pts = [pts[0]] + list(reversed(pts[1:]))

        curv = []
        for i in range(n):
            p0, p1, p2 = pts[(i - 2) % n], pts[i], pts[(i + 2) % n]
            a1 = math.atan2(p1[1] - p0[1], p1[0] - p0[0])
            a2 = math.atan2(p2[1] - p1[1], p2[0] - p1[0])
            ds = max(0.05, math.hypot(p2[0] - p0[0], p2[1] - p0[1]))
            curv.append(abs(wrap_angle(a2 - a1)) / ds)

        self.wps = pts
        self.curv = curv
        self.prev_idx = 0
        self.steps_done = 0
        self.t0 = time.time()
        self.map_tf = (mx0, my0, myaw0, self.pos[0], self.pos[1], self.yaw)
        print(
            f"ALIGNED GREEN PATH AFTER 180° TURN: FitErr={fit_err:.3f}m | Waypoints={n}. Running 1 lap...",
            flush=True,
        )

    def _update_viz_pose(self, target_unity_xy=None):
        if self.pos is None or self.yaw is None:
            return
        if self.map_tf is not None:
            mx0, my0, myaw0, ux0, uy0, uyaw0 = self.map_tf
            d_th = wrap_angle(myaw0 - uyaw0)
            ct, st = math.cos(d_th), math.sin(d_th)
            dx, dy = self.pos[0] - ux0, self.pos[1] - uy0
            cmx = mx0 + ct * dx - st * dy
            cmy = my0 + st * dx + ct * dy
            cmyaw = wrap_angle(self.yaw + d_th)
            self.viz_car_map = (cmx, cmy, cmyaw)
            if target_unity_xy is not None:
                tdx, tdy = target_unity_xy[0] - ux0, target_unity_xy[1] - uy0
                self.viz_target_map = (mx0 + ct * tdx - st * tdy, my0 + st * tdx + ct * tdy)
        elif self.lidar is not None:
            (mx, my, myaw), _ = localize_scan_on_map(self.map_data, self.lidar)
            self.viz_car_map = (mx, my, myaw)

        if self.viz_car_map is not None and self.lidar is not None:
            cmx, cmy, cmyaw = self.viz_car_map
            inc = self.lidar.angle_increment or (self.lidar.angle_max - self.lidar.angle_min) / max(1, len(self.lidar.ranges) - 1)
            hits = []
            for i in range(0, len(self.lidar.ranges), 6):
                r = self.lidar.ranges[i]
                a = self.lidar.angle_min + i * inc
                if math.isfinite(r) and 0.05 < r < 3.5 and -2.1 <= a <= 2.1:
                    wa = cmyaw + a
                    hits.append((cmx + r * math.cos(wa), cmy + r * math.sin(wa), r < 0.36))
            self.viz_lidar_hits = hits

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

    def step(self):
        now = time.time()
        with self.lock:
            self.send(self.pt2, self.ps2, 0.0, 0.0)  # keep Car 2 stopped

            if self.phase == "DONE":
                self.send(self.pt1, self.ps1, 0.0, 0.0)
                return

            if self.pos is None or self.yaw is None or self.lidar is None:
                self.send(self.pt1, self.ps1, 0.0, 0.0)
                if now - self.last_log > 2.5:
                    self.last_log = now
                    print("WAITING: In Unity click Connected (127.0.0.1:4567) & set F1TENTH 1 to Autonomous (press M)", flush=True)
                return

            inc, angs, raw, fmin, dl, dr = self._lidar_sectors(self.lidar)

            # PHASE 1: Rotate car 180 degrees via tight 3-point turn
            if self.phase == "WAITING":
                self.yaw_start = self.yaw
                self.yaw_goal = wrap_angle(self.yaw_start + math.pi)
                self.turn_dir = 1.0 if dl >= dr else -1.0
                self.turn_leg = "FWD" if fmin > 0.34 else "REV"
                self.leg_start_t = now
                self.phase = "ROTATING_180"
                print(
                    f"ROTATING 180 DEG: Start={math.degrees(self.yaw_start):.1f} deg -> Goal={math.degrees(self.yaw_goal):.1f} deg",
                    flush=True,
                )

            if self.phase == "ROTATING_180":
                yaw_err = abs(wrap_angle(self.yaw - self.yaw_goal))
                self._update_viz_pose()
                if yaw_err < 0.22:  # within 12.6 deg of 180-degree turnaround
                    self.phase = "SETTLE"
                    self.settle_until = now + 0.35
                    self.send(self.pt1, self.ps1, 0.0, 0.0)
                    print(f"180 DEG ROTATION COMPLETE (err={math.degrees(yaw_err):.1f} deg). Aligning green path...", flush=True)
                    return

                if now - self.last_log > 1.0:
                    self.last_log = now
                    print(f"ROTATING 180 DEG: Remaining={math.degrees(yaw_err):.1f} deg ({self.turn_leg})", flush=True)

                if self.turn_leg == "FWD":
                    if fmin < 0.28 or (now - self.leg_start_t) > 0.70:
                        self.turn_leg = "REV"
                        self.leg_start_t = now
                        self.send(self.pt1, self.ps1, -0.32, -self.turn_dir)
                    else:
                        self.send(self.pt1, self.ps1, 0.25, self.turn_dir)
                else:
                    if (now - self.leg_start_t) > 0.65:
                        self.turn_leg = "FWD"
                        self.leg_start_t = now
                        self.send(self.pt1, self.ps1, 0.25, self.turn_dir)
                    else:
                        self.send(self.pt1, self.ps1, -0.32, -self.turn_dir)
                return

            if self.phase == "SETTLE":
                self.send(self.pt1, self.ps1, 0.0, 0.0)
                if now >= self.settle_until:
                    self._align_planned_path_after_180()
                    self.phase = "FOLLOWING"
                return

            # PHASE 2: Follow Green Planned Path + Active LiDAR Collision Avoidance
            n = len(self.wps)
            idx = self._closest_idx()
            delta = (idx - self.prev_idx) % n
            if 0 < delta < 30:
                self.steps_done += delta
            self.prev_idx = idx

            pct = min(100, int(100 * self.steps_done / max(1, int(0.92 * n))))
            self.viz_pct = pct

            if fmin < 0.16 and (now - self.t0) > 1.5 and (now - self.last_col) > 3.0:
                self.cols += 1
                self.last_col = now

            if now - self.last_log > 1.5:
                self.last_log = now
                print(
                    f"FOLLOWING GREEN PATH: {pct:3d}% | Speed={abs(self.speed):4.2f}m/s | L={dl:.2f} F={fmin:.2f} R={dr:.2f} | Col={self.cols}",
                    flush=True,
                )

            if self.steps_done >= int(0.92 * n) and idx <= 8:
                self.phase = "DONE"
                for _ in range(5):
                    self.send(self.pt1, self.ps1, 0.0, 0.0)
                print(
                    f"SUCCESS: 180° turn + Green Path lap completed in {now - self.t0:.2f}s (Collisions: {self.cols}) — STOPPED!",
                    flush=True,
                )
                return

            # Pure Pursuit on green planned path
            max_k = max(self.curv[(idx + k) % n] for k in range(0, 14))
            ld_target = 0.54 if max_k > 0.65 else 0.74
            t_idx = idx
            acc = 0.0
            while acc < ld_target:
                nxt = (t_idx + 1) % n
                acc += math.hypot(self.wps[nxt][0] - self.wps[t_idx][0], self.wps[nxt][1] - self.wps[t_idx][1])
                t_idx = nxt

            tx, ty = self.wps[t_idx]
            self._update_viz_pose((tx, ty))
            alpha = wrap_angle(math.atan2(ty - self.pos[1], tx - self.pos[0]) - self.yaw)
            ld = max(0.28, math.hypot(tx - self.pos[0], ty - self.pos[1]))
            pp_steer = math.atan2(2.0 * 0.324 * math.sin(alpha), ld)

            # LiDAR Disparity-Extender safe gap angle for active obstacle/wall avoidance
            proc = list(raw)
            m_rays = len(raw)
            for i in range(m_rays - 1):
                if abs(raw[i + 1] - raw[i]) > 0.24:
                    rc = min(raw[i], raw[i + 1])
                    sp = max(1, min(int(math.ceil(math.atan2(0.28, max(rc, 0.20)) / max(abs(inc), 1e-4))), m_rays // 3))
                    for k in range(max(0, i - sp), min(m_rays - 1, i + 1 + sp) + 1):
                        if rc < proc[k]:
                            proc[k] = rc

            bsc, bm, i = -1.0, m_rays // 2, 0
            while i < m_rays:
                if proc[i] >= 0.65:
                    j = i
                    ds = 0.0
                    while j < m_rays and proc[j] >= 0.65:
                        ds += proc[j]
                        j += 1
                    w_gap = j - i
                    mid = (i + j - 1) // 2
                    scv = (w_gap ** 1.15) * (ds / w_gap) * max(0.25, math.cos(0.65 * angs[mid]))
                    if scv > bsc:
                        bsc, bm = scv, mid
                    i = j
                else:
                    i += 1
            lidar_gap_steer = 1.20 * angs[bm]

            # LiDAR side-wall repulsion shield
            wall_push = (-1.15 * (0.34 - dl) if dl < 0.34 else 0.0) + (1.15 * (0.34 - dr) if dr < 0.34 else 0.0)

            # Blend Pure Pursuit + LiDAR collision avoidance (higher LiDAR weight when close to walls/obstacles)
            min_clear = min(fmin, dl, dr)
            lidar_weight = clamp((0.65 - min_clear) / 0.35, 0.20, 0.85)
            path_steer = 1.25 * pp_steer
            steer = clamp((1.0 - lidar_weight) * path_steer + lidar_weight * lidar_gap_steer + wall_push, -0.95, 0.95)

            # Controlled low speed (0.68 m/s turns, 0.90 m/s straights)
            v_tgt = 0.68 if (max_k > 0.60 or abs(steer) > 0.22 or fmin < 1.35) else 0.90
            v_cur = abs(self.speed)
            if v_cur < 0.12:
                th = 0.20
            elif v_cur > v_tgt + 0.08:
                th = 0.0
            else:
                th = 0.14 if v_tgt < 0.78 else 0.16

            self.send(self.pt1, self.ps1, th, steer)


def run_green_path_window(node):
    md = node.map_data
    h, w, res, ox, oy = md["h"], md["w"], md["res"], md["ox"], md["oy"]
    img = md["img"]
    map_wps = md["map_wps"]

    # Crop tightly around Track 4 free area for crisp display
    ys, xs = np.where(img > 215)
    pad = 16
    x0 = max(0, int(xs.min()) - pad)
    x1 = min(w, int(xs.max()) + pad)
    y0 = max(0, int(ys.min()) - pad)
    y1 = min(h, int(ys.max()) + pad)
    cw, ch = max(1, x1 - x0), max(1, y1 - y0)

    canvas_size = 500
    scale = min(canvas_size / cw, canvas_size / ch)
    off_x = 0.5 * (canvas_size - cw * scale)
    off_y = 0.5 * (canvas_size - ch * scale)

    def map_to_canvas(mx, my):
        px = (mx - ox) / res - 0.5
        py = (h - 1) - ((my - oy) / res - 0.5)
        cx = off_x + (px - x0) * scale
        cy = off_y + (py - y0) * scale
        return cx, cy

    root = tk.Tk()
    root.title("Track 4 — Planned Path (Green Line) & LiDAR Avoidance")
    root.geometry("520x585+880+40")
    root.configure(bg="#0f172a")
    root.attributes("-topmost", True)

    tk.Label(
        root, text="TRACK 4 — GREEN PLANNED PATH & LIDAR",
        font=("DejaVu Sans", 12, "bold"), fg="#4ade80", bg="#0f172a"
    ).pack(pady=(8, 2))

    status_lbl = tk.Label(
        root, text="GREEN PATH READY — WAITING FOR UNITY CONNECTION",
        font=("DejaVu Sans", 10, "bold"), fg="#f8fafc", bg="#1e293b", padx=8, pady=4
    )
    status_lbl.pack(fill="x", padx=10, pady=4)

    cv = tk.Canvas(root, width=canvas_size, height=canvas_size, bg="#1e293b", highlightthickness=0)
    cv.pack(padx=10, pady=4)

    # Render track walls & free floor once into PhotoImage
    sub = img[y0:y1, x0:x1]
    sw, sh = int(cw * scale), int(ch * scale)
    photo = tk.PhotoImage(width=sw, height=sh)
    rows_hex = []
    for sy in range(sh):
        iy = min(ch - 1, int(sy / scale))
        row_colors = []
        for sx in range(sw):
            ix = min(cw - 1, int(sx / scale))
            val = int(sub[iy, ix])
            if val > 215:
                row_colors.append("#e2e8f0")  # drivable track
            elif val < 100:
                row_colors.append("#0f172a")  # track barrier walls
            else:
                row_colors.append("#334155")
        rows_hex.append("{" + " ".join(row_colors) + "}")
    photo.put(" ".join(rows_hex))
    cv.create_image(off_x, off_y, anchor="nw", image=photo)

    # Draw bright green planned path line immediately at startup!
    green_coords = []
    for wx, wy in map_wps:
        cx, cy = map_to_canvas(wx, wy)
        green_coords.extend([cx, cy])
    if len(green_coords) >= 4:
        green_coords.extend([green_coords[0], green_coords[1]])
        cv.create_line(*green_coords, fill="#00e640", width=3, smooth=True)

    def refresh():
        if not rclpy.ok():
            return
        cv.delete("dyn")
        with node.lock:
            ph = node.phase
            car = node.viz_car_map
            tgt = node.viz_target_map
            hits = list(node.viz_lidar_hits)
            pct = node.viz_pct
            cols = node.cols

        if ph == "WAITING":
            status_lbl.config(text="GREEN PATH DRAWN — CLICK CONNECTED & PRESS M IN UNITY", bg="#1e293b", fg="#4ade80")
        elif ph == "ROTATING_180":
            status_lbl.config(text="STEP 1: ROTATING CAR 180 DEGREES...", bg="#b45309", fg="#ffffff")
        elif ph == "SETTLE":
            status_lbl.config(text="ALIGNING GREEN PATH TO POST-180° HEADING...", bg="#0369a1", fg="#ffffff")
        elif ph == "FOLLOWING":
            status_lbl.config(text=f"STEP 2: FOLLOWING GREEN PATH ({pct}%) | COLLISIONS: {cols}", bg="#15803d", fg="#ffffff")
        elif ph == "DONE":
            status_lbl.config(text=f"COMPLETE! 1 LAP FINISHED | COLLISIONS: {cols} — STOPPED", bg="#4ade80", fg="#0f172a")

        if car is not None:
            cx, cy = map_to_canvas(car[0], car[1])
            for hx, hy, danger in hits:
                hcx, hcy = map_to_canvas(hx, hy)
                cv.create_line(cx, cy, hcx, hcy, fill="#ef4444" if danger else "#38bdf8", width=1, tags="dyn")
            if tgt is not None:
                tx, ty = map_to_canvas(tgt[0], tgt[1])
                cv.create_oval(tx - 4, ty - 4, tx + 4, ty + 4, fill="#facc15", outline="#000000", tags="dyn")
            # Car marker + heading arrow
            cv.create_oval(cx - 6, cy - 6, cx + 6, cy + 6, fill="#2563eb", outline="#ffffff", width=2, tags="dyn")
            ax = cx + 16 * math.cos(car[2])
            ay = cy - 16 * math.sin(car[2])
            cv.create_line(cx, cy, ax, ay, fill="#ef4444", width=3, arrow=tk.LAST, tags="dyn")

        root.after(80, refresh)

    root.after(80, refresh)
    try:
        root.mainloop()
    finally:
        node.send(node.pt1, node.ps1, 0.0, 0.0)


def main():
    rclpy.init()
    node = Planned180LidarNode()
    t = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    t.start()
    try:
        run_green_path_window(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.send(node.pt1, node.ps1, 0.0, 0.0)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
