import csv, glob, math, os, time
import numpy as np
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Point
from sensor_msgs.msg import Imu, LaserScan
from std_msgs.msg import Float32

wrap = lambda a: math.atan2(math.sin(a), math.cos(a))
clamp = lambda v, lo, hi: max(lo, min(hi, v))

def load_map():
    base = "/home/admin1/Documents/Drive Simulator Environment Installation"
    yp = sorted(glob.glob(base + "/01_mapping/**/*.yaml", recursive=True))[0]
    res, ox, oy, pgm = 0.05, 0.0, 0.0, "track4_map.pgm"
    for line in open(yp):
        if ":" in line and not line.startswith("#"):
            k, v = [x.strip() for x in line.split(":", 1)]
            if k == "image": pgm = v.strip("\"'")
            elif k == "resolution": res = float(v)
            elif k == "origin": ox, oy = [float(x) for x in v.strip("[]").split(",")[:2]]
    with open(os.path.join(os.path.dirname(yp), pgm), "rb") as f:
        f.readline(); toks = []
        while len(toks) < 3:
            ln = f.readline().split(b"#", 1)[0].strip()
            if ln: toks.extend(ln.split())
        w, h = int(toks[0]), int(toks[1])
        img = np.frombuffer(f.read(w*h), dtype=np.uint8).reshape((h, w))
    wd = np.where(~(img < 100), 1e6, 0.0).astype(np.float32)
    fd = np.where(img > 215, 1e6, 0.0).astype(np.float32)
    for a in (wd, fd):
        for y in range(1, h):
            for x in range(1, w-1):
                if a[y,x] > 0: a[y,x] = min(a[y,x], a[y-1,x]+1, a[y,x-1]+1)
        for y in range(h-2, -1, -1):
            for x in range(w-2, 0, -1):
                if a[y,x] > 0: a[y,x] = min(a[y,x], a[y+1,x]+1, a[y,x+1]+1)
    r = csv.reader(open(base + "/03_path_smoothing/planned_track4_path.csv"))
    next(r, None)
    wps = np.array([(float(x[0]), float(x[1])) for x in r if len(x) >= 2])
    return w, h, res, ox, oy, wd*res, fd*res, wps

def localize(w, h, res, ox, oy, wd, fd, scan):
    inc = scan.angle_increment or 0.0058
    pts = []
    for i in range(0, len(scan.ranges), 4):
        r, a = scan.ranges[i], scan.angle_min + i*inc
        if math.isfinite(r) and 0.12 < r < 6.5 and -2.3 <= a <= 2.3:
            pts.append((r*math.cos(a), r*math.sin(a)))
    pts = np.array(pts); lx, ly = pts[:,0], pts[:,1]
    cpy, cpx = np.where(fd >= 0.22); cpy, cpx = cpy[::2], cpx[::2]
    cx, cy = ox + (cpx+0.5)*res, oy + ((h-1-cpy)+0.5)*res
    berr, bpose = 1e9, (float(cx[0]), float(cy[0]), 0.0)
    for deg in range(0, 360, 5):
        th = math.radians(deg); ct, st = math.cos(th), math.sin(th)
        px = np.clip(np.round((cx[:,None]+(ct*lx-st*ly)[None,:]-ox)/res).astype(np.int32), 0, w-1)
        py = np.clip(h-1-np.round((cy[:,None]+(st*lx+ct*ly)[None,:]-oy)/res).astype(np.int32), 0, h-1)
        fx = np.clip(np.round((cx+0.9*ct-ox)/res).astype(np.int32), 0, w-1)
        fy = np.clip(h-1-np.round((cy+0.9*st-oy)/res).astype(np.int32), 0, h-1)
        errs = np.mean(wd[py, px], axis=1) + np.where(fd[fy, fx] < 0.15, 2.0, 0.0)
        idx = int(np.argmin(errs))
        if errs[idx] < berr: berr, bpose = float(errs[idx]), (float(cx[idx]), float(cy[idx]), th)
    return bpose, berr

class PathLidar(Node):
    def __init__(self):
        super().__init__("follow_path_lidar")
        self.mp = load_map()
        self.pos = self.yaw = self.lid = self.wps = None
        self.spd = self.tlog = 0.0; self.pidx = self.sdone = self.cols = 0
        self.lcol = -10.0; self.t0 = time.time(); self.done = False
        self.create_subscription(Point, "/autodrive/f1tenth_1/ips", self.cb_p, 10)
        self.create_subscription(Imu, "/autodrive/f1tenth_1/imu", self.cb_y, 10)
        self.create_subscription(LaserScan, "/autodrive/f1tenth_1/lidar", lambda m: setattr(self, "lid", m), 10)
        self.create_subscription(Float32, "/autodrive/f1tenth_1/speed", lambda m: setattr(self, "spd", float(m.data)), 10)
        self.pt1 = self.create_publisher(Float32, "/autodrive/f1tenth_1/throttle_command", 10)
        self.ps1 = self.create_publisher(Float32, "/autodrive/f1tenth_1/steering_command", 10)
        self.pt2 = self.create_publisher(Float32, "/autodrive/f1tenth_2/throttle_command", 10)
        self.ps2 = self.create_publisher(Float32, "/autodrive/f1tenth_2/steering_command", 10)
        self.create_timer(0.05, self.step)
        print("READY: Waiting for Unity sensors...", flush=True)

    def send(self, pt, ps, t, s):
        mt, ms = Float32(), Float32()
        mt.data, ms.data = float(clamp(t, -1, 1)), float(clamp(s, -1, 1))
        pt.publish(mt); ps.publish(ms)

    def cb_p(self, m):
        p = (float(m.x), float(m.y))
        if self.pos and math.hypot(p[0]-self.pos[0], p[1]-self.pos[1]) > 2.0:
            self.wps = None; self.done = False; self.sdone = self.cols = 0
        self.pos = p

    def cb_y(self, m):
        q = m.orientation
        self.yaw = math.atan2(2*(q.w*q.z + q.x*q.y), 1 - 2*(q.y*q.y + q.z*q.z))

    def step(self):
        now = time.time(); self.send(self.pt2, self.ps2, 0.0, 0.0)
        if self.done or not (self.pos and self.yaw is not None and self.lid):
            self.send(self.pt1, self.ps1, 0.0, 0.0); return
        if self.wps is None:
            w, h, res, ox, oy, wd, fd, rw = self.mp
            (mx0, my0, myaw0), err = localize(w, h, res, ox, oy, wd, fd, self.lid)
            dth = wrap(self.yaw - myaw0); ct, st = math.cos(dth), math.sin(dth)
            pts = [(self.pos[0]+ct*(wx-mx0)-st*(wy-my0), self.pos[1]+st*(wx-mx0)+ct*(wy-my0)) for wx, wy in rw]
            n = len(pts)
            bi = min(range(n), key=lambda i: math.hypot(pts[i][0]-self.pos[0], pts[i][1]-self.pos[1]))
            pts = pts[bi:] + pts[:bi]
            if (pts[5][0]-pts[0][0])*math.cos(self.yaw) + (pts[5][1]-pts[0][1])*math.sin(self.yaw) < 0:
                pts = [pts[0]] + list(reversed(pts[1:]))
            self.wps, self.pidx, self.sdone, self.t0 = pts, 0, 0, now
            print(f"LOCKED PATH (Err={err:.3f}m): Driving 1 lap...", flush=True)

        n = len(self.wps)
        bi = min(range(n), key=lambda i: (self.wps[i][0]-self.pos[0])**2 + (self.wps[i][1]-self.pos[1])**2)
        dl_i = (bi - self.pidx) % n
        if 0 < dl_i < 40: self.sdone += dl_i
        self.pidx = bi; pct = min(100, int(100 * self.sdone / max(1, int(0.90 * n))))

        inc = self.lid.angle_increment or 0.0058
        angs, raw, fr, lf, rt = [], [], [], [], []
        for i, r in enumerate(self.lid.ranges):
            a = self.lid.angle_min + i*inc
            if -1.85 <= a <= 1.85:
                v = min(r if math.isfinite(r) and r > 0.03 else 4.0, 4.0)
                angs.append(a); raw.append(v)
                if -0.25 <= a <= 0.25: fr.append(v)
                elif 0.65 <= a <= 1.55: lf.append(v)
                elif -1.55 <= a <= -0.65: rt.append(v)
        fmin = min(fr) if fr else 4.0
        dl = sorted(lf)[len(lf)//2] if lf else 0.8; dr = sorted(rt)[len(rt)//2] if rt else 0.8
        if fmin < 0.16 and (now - self.t0) > 1.5 and (now - self.lcol) > 3.0:
            self.cols += 1; self.lcol = now
        if now - self.tlog > 1.5:
            self.tlog = now
            print(f"Lap: {pct:3d}% | Speed: {abs(self.spd):4.2f}m/s | Front: {fmin:.2f}m | Col: {self.cols}", flush=True)
        if self.sdone >= int(0.90 * n) and bi <= 15:
            self.done = True
            for _ in range(5): self.send(self.pt1, self.ps1, 0.0, 0.0)
            print(f"SUCCESS: 1 Lap in {now - self.t0:.2f}s (Col: {self.cols}) — STOPPED!", flush=True)
            raise SystemExit(0)

        ti, acc = bi, 0.0
        while acc < 1.15:
            nxt = (ti + 1) % n
            acc += math.hypot(self.wps[nxt][0]-self.wps[ti][0], self.wps[nxt][1]-self.wps[ti][1])
            ti = nxt
        tx, ty = self.wps[ti]
        alpha = wrap(math.atan2(ty - self.pos[1], tx - self.pos[0]) - self.yaw)
        pp = 0.0 if abs(alpha) > 1.4 else math.atan2(0.648*math.sin(alpha), max(0.8, math.hypot(tx-self.pos[0], ty-self.pos[1])))

        best_a = max((a for a in angs if -1.1 <= a <= 1.1), key=lambda a: raw[angs.index(a)]*math.cos(0.7*a), default=0.0)
        wpush = (-1.1*(0.35 - dl) if dl < 0.35 else 0.0) + (1.1*(0.35 - dr) if dr < 0.35 else 0.0)
        wl = 0.70 if abs(alpha) > 1.4 else clamp((0.75 - min(fmin, dl, dr))/0.40, 0.35, 0.85)
        steer = clamp((1.0 - wl)*(1.15*pp) + wl*(1.10*best_a) + wpush, -0.58, 0.58)
        vt = 0.70 if (abs(steer) > 0.22 or fmin < 1.35) else 0.90
        vc = abs(self.spd)
        th = 0.20 if vc < 0.12 else (0.0 if vc > vt + 0.06 else (0.14 if vt < 0.78 else 0.16))
        self.send(self.pt1, self.ps1, th, steer)

rclpy.init(); node = PathLidar()
try: rclpy.spin(node)
except (KeyboardInterrupt, SystemExit): pass
node.send(node.pt1, node.ps1, 0.0, 0.0); node.destroy_node()
if rclpy.ok(): rclpy.shutdown()
