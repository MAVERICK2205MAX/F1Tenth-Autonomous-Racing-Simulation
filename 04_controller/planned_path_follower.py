import csv, glob, math, os, threading, time
import tkinter as tk
import numpy as np
os.environ["ROS_DOMAIN_ID"] = "0"

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Point
from sensor_msgs.msg import Imu, LaserScan
from std_msgs.msg import Float32

wrap = lambda a: math.atan2(math.sin(a), math.cos(a))
clamp = lambda v, lo, hi: max(lo, min(hi, v))

def load_data():
    base = "/home/admin1/Documents/Drive Simulator Environment Installation"
    yp = os.path.join(base, "01_mapping/maps/track4_map.yaml")
    if not os.path.isfile(yp):
        yp = sorted(glob.glob(os.path.join(base, "01_mapping/**/*.yaml"), recursive=True))[0]
    res, ox, oy, pgm = 0.05, 0.0, 0.0, "track4_map.pgm"
    with open(yp) as f:
        for line in f:
            s = line.strip()
            if ":" in s and not s.startswith("#"):
                k, v = [x.strip() for x in s.split(":", 1)]
                if k == "image": pgm = v.strip("\"'")
                elif k == "resolution": res = float(v)
                elif k == "origin": ox, oy = [float(x) for x in v.strip("[]").split(",")[:2]]
    with open(os.path.join(os.path.dirname(yp), pgm), "rb") as f:
        magic = f.readline().strip(); toks = []
        while len(toks) < 3:
            ln = f.readline().split(b"#", 1)[0].strip()
            if ln: toks.extend(ln.split())
        w, h = int(toks[0]), int(toks[1])
        img = np.frombuffer(f.read(w*h), dtype=np.uint8).reshape((h, w)) if magic == b"P5" else np.array([int(x) for x in f.read().split()][:w*h], dtype=np.uint8).reshape((h, w))

    def edt(mask):
        d = np.where(mask, 1e6, 0.0).astype(np.float32)
        for y in range(1, h):
            for x in range(1, w - 1):
                if d[y, x] > 0: d[y, x] = min(d[y, x], d[y-1, x]+1, d[y, x-1]+1, d[y-1, x-1]+1.414, d[y-1, x+1]+1.414)
        for y in range(h - 2, -1, -1):
            for x in range(w - 2, 0, -1):
                if d[y, x] > 0: d[y, x] = min(d[y, x], d[y+1, x]+1, d[y, x+1]+1, d[y+1, x+1]+1.414, d[y+1, x-1]+1.414)
        return d * res

    wps = []
    with open(os.path.join(base, "03_path_smoothing/planned_track4_path.csv")) as f:
        rd = csv.reader(f); next(rd, None)
        for r in rd:
            if len(r) >= 2: wps.append((float(r[0]), float(r[1])))
    return {"w": w, "h": h, "res": res, "ox": ox, "oy": oy, "img": img, "wall_d": edt(~(img < 100)), "free_d": edt(img > 215), "wps": np.array(wps)}

def localize(md, scan):
    w, h, res, ox, oy, wd, fd = md["w"], md["h"], md["res"], md["ox"], md["oy"], md["wall_d"], md["free_d"]
    inc = scan.angle_increment or (scan.angle_max - scan.angle_min) / max(1, len(scan.ranges) - 1)
    pts = np.array([(r*math.cos(scan.angle_min+i*inc), r*math.sin(scan.angle_min+i*inc)) for i in range(0, len(scan.ranges), 3) for r in [scan.ranges[i]] if math.isfinite(r) and 0.12 < r < 6.5 and -2.35 <= scan.angle_min+i*inc <= 2.35])
    lx, ly = pts[:, 0], pts[:, 1]
    cpy, cpx = np.where(fd >= 0.22); cpy, cpx = cpy[::2], cpx[::2]
    cx, cy = ox + (cpx + 0.5)*res, oy + ((h - 1 - cpy) + 0.5)*res
    berr, bpose = float("inf"), (float(cx[0]), float(cy[0]), 0.0)
    for deg in range(0, 360, 5):
        th = math.radians(deg); ct, st = math.cos(th), math.sin(th)
        px = np.clip(np.round((cx[:,None] + (ct*lx - st*ly)[None,:] - ox)/res - 0.5).astype(np.int32), 0, w - 1)
        py = np.clip(h - 1 - np.round((cy[:,None] + (st*lx + ct*ly)[None,:] - oy)/res - 0.5).astype(np.int32), 0, h - 1)
        errs = np.mean(wd[py, px], axis=1); idx = int(np.argmin(errs))
        if errs[idx] < berr: berr, bpose = float(errs[idx]), (float(cx[idx]), float(cy[idx]), th)
    return bpose, berr

class Follower(Node):
    def __init__(self):
        super().__init__("planned_path_follower")
        self.md = load_data(); self.lock = threading.Lock()
        self.pos = self.yaw = self.lidar = self.wps = self.curv = self.tf = None
        self.vcar = self.vtgt = None; self.vhits = []
        self.spd = self.tlog = 0.0; self.pidx = self.sdone = self.pct = self.cols = 0
        self.lcol = -10.0; self.t0 = None; self.done = False
        self.create_subscription(Point, "/autodrive/f1tenth_1/ips", self.cb_ips, 10)
        self.create_subscription(Imu, "/autodrive/f1tenth_1/imu", self.cb_imu, 10)
        self.create_subscription(LaserScan, "/autodrive/f1tenth_1/lidar", self.cb_lid, 10)
        self.create_subscription(Float32, "/autodrive/f1tenth_1/speed", self.cb_spd, 10)
        self.pt1 = self.create_publisher(Float32, "/autodrive/f1tenth_1/throttle_command", 10)
        self.ps1 = self.create_publisher(Float32, "/autodrive/f1tenth_1/steering_command", 10)
        self.pt2 = self.create_publisher(Float32, "/autodrive/f1tenth_2/throttle_command", 10)
        self.ps2 = self.create_publisher(Float32, "/autodrive/f1tenth_2/steering_command", 10)
        self.create_timer(0.05, self.step)
        print("READY: Green path drawn. Click Connected & press M (Autonomous) in Unity...", flush=True)

    def send(self, pt, ps, t, s):
        mt, ms = Float32(), Float32()
        mt.data, ms.data = float(clamp(t, -1, 1)), float(clamp(s, -1, 1))
        pt.publish(mt); ps.publish(ms)

    def cb_ips(self, m):
        p = (float(m.x), float(m.y))
        with self.lock:
            if self.pos and math.hypot(p[0]-self.pos[0], p[1]-self.pos[1]) > 2.5:
                self.wps = self.tf = None; self.done = False; self.sdone = self.pct = self.cols = 0
            self.pos = p

    def cb_imu(self, m):
        q = m.orientation
        with self.lock: self.yaw = math.atan2(2*(q.w*q.z + q.x*q.y), 1 - 2*(q.y*q.y + q.z*q.z))

    def cb_lid(self, m):
        with self.lock: self.lidar = m

    def cb_spd(self, m):
        with self.lock: self.spd = float(m.data)

    def step(self):
        now = time.time()
        with self.lock:
            self.send(self.pt2, self.ps2, 0.0, 0.0)
            if self.done: self.send(self.pt1, self.ps1, 0.0, 0.0); return
            if not (self.pos and self.yaw is not None and self.lidar):
                self.send(self.pt1, self.ps1, 0.0, 0.0)
                if now - self.tlog > 2.5:
                    self.tlog = now; print("WAITING: Click Connected (127.0.0.1:4567) & press M (Autonomous) in Unity", flush=True)
                return
            if self.wps is None:
                (mx0, my0, myaw0), err = localize(self.md, self.lidar)
                dth = wrap(self.yaw - myaw0); ct, st = math.cos(dth), math.sin(dth)
                rw = self.md["wps"]; dx, dy = rw[:,0] - mx0, rw[:,1] - my0
                pts = [(float(self.pos[0] + ct*dx[i] - st*dy[i]), float(self.pos[1] + st*dx[i] + ct*dy[i])) for i in range(len(dx))]
                n = len(pts); bi = min(range(n), key=lambda i: math.hypot(pts[i][0]-self.pos[0], pts[i][1]-self.pos[1]))
                pts = pts[bi:] + pts[:bi]
                if (pts[3][0]-pts[0][0])*math.cos(self.yaw) + (pts[3][1]-pts[0][1])*math.sin(self.yaw) < 0:
                    pts = [pts[0]] + list(reversed(pts[1:]))
                self.curv = [abs(wrap(math.atan2(pts[(i+2)%n][1]-pts[i][1], pts[(i+2)%n][0]-pts[i][0]) - math.atan2(pts[i][1]-pts[(i-2)%n][1], pts[i][0]-pts[(i-2)%n][0]))) / max(0.05, math.hypot(pts[(i+2)%n][0]-pts[(i-2)%n][0], pts[(i+2)%n][1]-pts[(i-2)%n][1])) for i in range(n)]
                self.wps, self.pidx, self.sdone, self.t0 = pts, 0, 0, now
                self.tf = (mx0, my0, myaw0, self.pos[0], self.pos[1], self.yaw)
                print(f"LOCKED GREEN PATH: FitErr={err:.3f}m | Waypoints={n}. Driving 1 lap...", flush=True)

            n = len(self.wps); bi, bd2 = self.pidx, float("inf")
            for s in range(-15, 35):
                idx = (self.pidx + s) % n
                d2 = (self.wps[idx][0]-self.pos[0])**2 + (self.wps[idx][1]-self.pos[1])**2
                if d2 < bd2: bd2, bi = d2, idx
            if bd2 > 2.25:
                for idx, (wx, wy) in enumerate(self.wps):
                    d2 = (wx-self.pos[0])**2 + (wy-self.pos[1])**2
                    if d2 < bd2: bd2, bi = d2, idx
            dl_idx = (bi - self.pidx) % n
            if 0 < dl_idx < 30: self.sdone += dl_idx
            self.pidx = bi; self.pct = min(100, int(100 * self.sdone / max(1, int(0.92 * n))))

            inc = self.lidar.angle_increment or (self.lidar.angle_max - self.lidar.angle_min) / max(1, len(self.lidar.ranges) - 1)
            angs, raw, fr, lf, rt = [], [], [], [], []
            for i, r in enumerate(self.lidar.ranges):
                a = self.lidar.angle_min + i*inc
                if -1.90 <= a <= 1.90:
                    v = min(r if math.isfinite(r) and r > 0.03 else 4.0, 4.0)
                    angs.append(a); raw.append(v)
                    if -0.25 <= a <= 0.25: fr.append(v)
                    elif 0.65 <= a <= 1.55: lf.append(v)
                    elif -1.55 <= a <= -0.65: rt.append(v)
            fmin = min(fr) if fr else 4.0
            dl = sorted(lf)[len(lf)//2] if lf else 0.8; dr = sorted(rt)[len(rt)//2] if rt else 0.8
            if fmin < 0.16 and (now - self.t0) > 1.5 and (now - self.lcol) > 3.0: self.cols += 1; self.lcol = now
            if now - self.tlog > 1.5:
                self.tlog = now; print(f"GREEN PATH: {self.pct:3d}% | v={abs(self.spd):4.2f}m/s | L={dl:.2f} F={fmin:.2f} R={dr:.2f} | Col={self.cols}", flush=True)

            if self.sdone >= int(0.92 * n) and bi <= 8:
                self.done = True
                for _ in range(5): self.send(self.pt1, self.ps1, 0.0, 0.0)
                print(f"SUCCESS: 1 LAP COMPLETED IN {now - self.t0:.2f}s (Collisions: {self.cols}) — STOPPED!", flush=True)
                return

            mk = max(self.curv[(bi + k) % n] for k in range(14))
            ti, acc = bi, 0.0
            while acc < (0.54 if mk > 0.65 else 0.74):
                nxt = (ti + 1) % n; acc += math.hypot(self.wps[nxt][0]-self.wps[ti][0], self.wps[nxt][1]-self.wps[ti][1]); ti = nxt
            tx, ty = self.wps[ti]

            mx0, my0, myaw0, ux0, uy0, uyaw0 = self.tf
            dth = wrap(myaw0 - uyaw0); ct, st = math.cos(dth), math.sin(dth)
            cmx, cmy, cmyaw = mx0 + ct*(self.pos[0]-ux0) - st*(self.pos[1]-uy0), my0 + st*(self.pos[0]-ux0) + ct*(self.pos[1]-uy0), wrap(self.yaw + dth)
            self.vcar = (cmx, cmy, cmyaw)
            self.vtgt = (mx0 + ct*(tx-ux0) - st*(ty-uy0), my0 + st*(tx-ux0) + ct*(ty-uy0))
            self.vhits = [(cmx + self.lidar.ranges[i]*math.cos(cmyaw + self.lidar.angle_min + i*inc), cmy + self.lidar.ranges[i]*math.sin(cmyaw + self.lidar.angle_min + i*inc), self.lidar.ranges[i] < 0.35) for i in range(0, len(self.lidar.ranges), 6) if math.isfinite(self.lidar.ranges[i]) and 0.05 < self.lidar.ranges[i] < 3.5 and -2.1 <= self.lidar.angle_min + i*inc <= 2.1]

            alpha = wrap(math.atan2(ty - self.pos[1], tx - self.pos[0]) - self.yaw)
            pp = math.atan2(2.0 * 0.324 * math.sin(alpha), max(0.28, math.hypot(tx - self.pos[0], ty - self.pos[1])))

            proc = list(raw); mr = len(raw)
            for i in range(mr - 1):
                if abs(raw[i+1] - raw[i]) > 0.24:
                    rc = min(raw[i], raw[i+1]); sp = max(1, min(int(math.ceil(math.atan2(0.28, max(rc, 0.2))/max(abs(inc), 1e-4))), mr//3))
                    for k in range(max(0, i-sp), min(mr-1, i+1+sp)+1):
                        if rc < proc[k]: proc[k] = rc
            bsc, bm, i = -1.0, mr // 2, 0
            while i < mr:
                if proc[i] >= 0.65:
                    j = i; ds = 0.0
                    while j < mr and proc[j] >= 0.65: ds += proc[j]; j += 1
                    wg = j - i; mid = (i + j - 1) // 2; scv = (wg**1.15)*(ds/wg)*max(0.25, math.cos(0.65*angs[mid]))
                    if scv > bsc: bsc, bm = scv, mid
                    i = j
                else: i += 1
            wpush = (-1.15*(0.34 - dl) if dl < 0.34 else 0.0) + (1.15*(0.34 - dr) if dr < 0.34 else 0.0)
            wl = clamp((0.65 - min(fmin, dl, dr)) / 0.35, 0.20, 0.85)
            steer = clamp((1.0 - wl)*(1.25*pp) + wl*(1.20*angs[bm]) + wpush, -0.95, 0.95)
            vt = 0.70 if (mk > 0.60 or abs(steer) > 0.22 or fmin < 1.35) else 0.92
            vc = abs(self.spd)
            th = 0.20 if vc < 0.12 else (0.0 if vc > vt + 0.08 else (0.14 if vt < 0.80 else 0.16))
            self.send(self.pt1, self.ps1, th, steer)

rclpy.init(); node = Follower()
threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()

md = node.md; h, w, res, ox, oy, img, mw = md["h"], md["w"], md["res"], md["ox"], md["oy"], md["img"], md["wps"]
ys, xs = np.where(img > 215); pad = 16
x0, x1, y0, y1 = max(0, int(xs.min())-pad), min(w, int(xs.max())+pad), max(0, int(ys.min())-pad), min(h, int(ys.max())+pad)
cw, ch = max(1, x1 - x0), max(1, y1 - y0); csz = 480; sc = min(csz / cw, csz / ch)
ox_c, oy_c = 0.5*(csz - cw*sc), 0.5*(csz - ch*sc)
to_cv = lambda mx, my: (ox_c + ((mx - ox)/res - 0.5 - x0)*sc, oy_c + ((h - 1) - ((my - oy)/res - 0.5) - y0)*sc)

root = tk.Tk(); root.title("Track 4 — Green Planned Path & LiDAR"); root.geometry("500x555+890+40"); root.configure(bg="#0f172a"); root.attributes("-topmost", True)
tk.Label(root, text="TRACK 4 — GREEN PLANNED PATH & LIDAR", font=("DejaVu Sans", 12, "bold"), fg="#4ade80", bg="#0f172a").pack(pady=(8, 2))
slbl = tk.Label(root, text="GREEN PATH DRAWN — CLICK CONNECTED & PRESS M IN UNITY", font=("DejaVu Sans", 9, "bold"), fg="#4ade80", bg="#1e293b", pady=4); slbl.pack(fill="x", padx=10, pady=4)
cv = tk.Canvas(root, width=csz, height=csz, bg="#1e293b", highlightthickness=0); cv.pack(padx=10, pady=4)

sub = img[y0:y1, x0:x1]; sw, sh = int(cw*sc), int(ch*sc); photo = tk.PhotoImage(width=sw, height=sh)
photo.put(" ".join("{" + " ".join("#e2e8f0" if int(sub[min(ch-1, int(sy/sc)), min(cw-1, int(sx/sc))]) > 215 else ("#0f172a" if int(sub[min(ch-1, int(sy/sc)), min(cw-1, int(sx/sc))]) < 100 else "#334155") for sx in range(sw)) + "}" for sy in range(sh)))
cv.create_image(ox_c, oy_c, anchor="nw", image=photo)
gp = [c for wx, wy in mw for c in to_cv(wx, wy)]
if len(gp) >= 4: gp.extend([gp[0], gp[1]]); cv.create_line(*gp, fill="#00e640", width=3, smooth=True)

def tick():
    if not rclpy.ok(): return
    cv.delete("dyn")
    with node.lock: car, tgt, hits, pct, cols, done = node.vcar, node.vtgt, list(node.vhits), node.pct, node.cols, node.done
    if done: slbl.config(text=f"SUCCESS: 1 LAP COMPLETED | COLLISIONS: {cols} — STOPPED", bg="#4ade80", fg="#0f172a")
    elif car: slbl.config(text=f"FOLLOWING GREEN PATH: {pct}% | COLLISIONS: {cols}", bg="#15803d", fg="#ffffff")
    if car:
        cx, cy = to_cv(car[0], car[1])
        for hx, hy, dng in hits:
            hcx, hcy = to_cv(hx, hy); cv.create_line(cx, cy, hcx, hcy, fill="#ef4444" if dng else "#38bdf8", width=1, tags="dyn")
        if tgt:
            tx, ty = to_cv(tgt[0], tgt[1]); cv.create_oval(tx-4, ty-4, tx+4, ty+4, fill="#facc15", outline="#000", tags="dyn")
        cv.create_oval(cx-6, cy-6, cx+6, cy+6, fill="#2563eb", outline="#fff", width=2, tags="dyn")
        cv.create_line(cx, cy, cx + 16*math.cos(car[2]), cy - 16*math.sin(car[2]), fill="#ef4444", width=3, arrow=tk.LAST, tags="dyn")
    root.after(80, tick)

root.after(80, tick)
try: root.mainloop()
finally: node.send(node.pt1, node.ps1, 0.0, 0.0); node.destroy_node(); rclpy.shutdown()
