import csv, math, time, rclpy
from rclpy.node import Node
from geometry_msgs.msg import Point
from sensor_msgs.msg import Imu, LaserScan
from std_msgs.msg import Float32

clamp = lambda v, lo, hi: max(lo, min(hi, v))

class OneCar(Node):
    def __init__(self):
        super().__init__("one_car")
        self.p = self.y = self.sc = self.s0 = self.f0 = self.sp = None
        self.v = self.d = self.t_log = self.st = 0.0
        self.done = False; self.t0 = time.time(); self.cols = 0; self.last_col = -10.0
        self.stuck_t = None; self.rev_until = 0.0; self.rev_st = 0.0
        self.wps = []

        self.create_subscription(Point, "/autodrive/f1tenth_1/ips", self.ips, 10)
        self.create_subscription(Imu, "/autodrive/f1tenth_1/imu", self.imu, 10)
        self.create_subscription(LaserScan, "/autodrive/f1tenth_1/lidar", self.lid, 10)
        self.create_subscription(Float32, "/autodrive/f1tenth_1/speed", self.spd, 10)

        self.pt1 = self.create_publisher(Float32, "/autodrive/f1tenth_1/throttle_command", 10)
        self.ps1 = self.create_publisher(Float32, "/autodrive/f1tenth_1/steering_command", 10)
        self.pt2 = self.create_publisher(Float32, "/autodrive/f1tenth_2/throttle_command", 10)
        self.ps2 = self.create_publisher(Float32, "/autodrive/f1tenth_2/steering_command", 10)
        self.create_timer(0.05, self.loop)
        print("READY: Waiting for Simulator connection...", flush=True)

    def pub(self, pt, ps, t, s):
        mt, ms = Float32(), Float32()
        mt.data, ms.data = float(clamp(t, -1, 1)), float(clamp(s, -1, 1))
        pt.publish(mt); ps.publish(ms)

    def ips(self, m):
        np = (float(m.x), float(m.y))
        if self.p and not self.done:
            step = math.hypot(np[0] - self.p[0], np[1] - self.p[1])
            if step > 2.5:
                self.s0 = self.sp = None; self.d = 0.0; self.cols = 0; self.wps = []
            else:
                self.d += step
        self.p = np
        if not self.s0 and self.y is not None:
            self.s0, self.f0, self.t0 = self.p, (math.cos(self.y), math.sin(self.y)), time.time()
            self.wps = [self.p]
            print(f"LOCKED START: ({self.p[0]:.2f}, {self.p[1]:.2f})", flush=True)
        elif self.s0 and not self.done:
            if not self.wps or math.hypot(np[0]-self.wps[-1][0], np[1]-self.wps[-1][1]) >= 0.15:
                self.wps.append(np)

    def imu(self, m):
        q = m.orientation
        self.y = math.atan2(2*(q.w*q.z + q.x*q.y), 1 - 2*(q.y*q.y + q.z*q.z))

    def lid(self, m): self.sc = m
    def spd(self, m): self.v = float(m.data)

    def loop(self):
        now = time.time()
        self.pub(self.pt2, self.ps2, 0.0, 0.0)

        if self.done:
            self.pub(self.pt1, self.ps1, 0.0, 0.0)
            return

        if not (self.sc and self.p and self.y is not None and self.s0):
            self.pub(self.pt1, self.ps1, 0.0, 0.0)
            if now - self.t_log > 2.5:
                self.t_log = now
                print("WAITING: In Simulator click Connected (127.0.0.1:4567) & press M for Autonomous", flush=True)
            return

        dx, dy = self.p[0] - self.s0[0], self.p[1] - self.s0[1]
        sn = dx * self.f0[0] + dy * self.f0[1]
        lat = abs(-dx * self.f0[1] + dy * self.f0[0])
        if self.sp is not None and self.sp < 0.0 and sn >= 0.0 and lat < 3.2 and self.d > 24.0:
            self.done = True
            for _ in range(5):
                self.pub(self.pt1, self.ps1, 0.0, 0.0)
            with open("03_path_smoothing/live_track4_waypoints.csv", "w", newline="") as f:
                w = csv.writer(f)
                for wx, wy in self.wps:
                    w.writerow([round(wx, 4), round(wy, 4)])
            print(f"SUCCESS: 1 LAP COMPLETED IN {now - self.t0:.2f}s (Collisions: {self.cols}) — STOPPED!", flush=True)
            raise SystemExit(0)
        self.sp = sn

        inc = self.sc.angle_increment or (self.sc.angle_max - self.sc.angle_min) / max(1, len(self.sc.ranges) - 1)
        angs, raw, fr, lf, rt = [], [], [], [], []
        for i, r in enumerate(self.sc.ranges):
            a = self.sc.angle_min + i * inc
            if -1.83 <= a <= 1.83:
                v = min(r if math.isfinite(r) and r > 0.03 else 4.0, 4.0)
                angs.append(a); raw.append(v)
                if -0.24 <= a <= 0.24: fr.append(v)
                elif 0.70 <= a <= 1.55: lf.append(v)
                elif -1.55 <= a <= -0.70: rt.append(v)

        n = len(raw)
        fmin = min(fr) if fr else 4.0
        dl = sorted(lf)[len(lf)//2] if lf else 0.8
        dr = sorted(rt)[len(rt)//2] if rt else 0.8

        if fmin < 0.17 and (now - self.t0) > 1.5 and (now - self.last_col) > 3.0:
            self.cols += 1; self.last_col = now

        if now - self.t_log > 1.5:
            self.t_log = now
            print(f"DRIVING: Dist={self.d:4.1f}m | Speed={abs(self.v):4.2f}m/s | L={dl:.2f} F={fmin:.2f} R={dr:.2f} | Col={self.cols}", flush=True)

        if now < self.rev_until:
            self.pub(self.pt1, self.ps1, -0.35, self.rev_st); return
        if (fmin < 0.17 or abs(self.v) < 0.04) and (now - self.t0) > 2.0:
            if self.stuck_t is None: self.stuck_t = now
            elif now - self.stuck_t > 1.0:
                self.rev_until = now + 0.85; self.rev_st = -0.85 if dl > dr else 0.85; self.stuck_t = None
                self.pub(self.pt1, self.ps1, -0.35, self.rev_st); return
        else:
            self.stuck_t = None

        proc = list(raw)
        for i in range(n - 1):
            if abs(raw[i+1] - raw[i]) > 0.24:
                rc = min(raw[i], raw[i+1])
                sp = max(1, min(int(math.ceil(math.atan2(0.28, max(rc, 0.20)) / max(abs(inc), 1e-4))), n // 3))
                for k in range(max(0, i - sp), min(n - 1, i + 1 + sp) + 1):
                    if rc < proc[k]: proc[k] = rc

        bsc, bm, i = -1.0, n // 2, 0
        while i < n:
            if proc[i] >= 0.65:
                j = i; ds = 0.0
                while j < n and proc[j] >= 0.65: ds += proc[j]; j += 1
                w = j - i; m = (i + j - 1) // 2
                scv = (w ** 1.15) * (ds / w) * max(0.25, math.cos(0.65 * angs[m]))
                if scv > bsc: bsc, bm = scv, m
                i = j
            else:
                i += 1

        center = 0.45 * (clamp(dl, 0.20, 0.90) - clamp(dr, 0.20, 0.90))
        wall_push = (-1.1 * (0.35 - dl) if dl < 0.35 else 0.0) + (1.1 * (0.35 - dr) if dr < 0.35 else 0.0)
        st = clamp(1.25 * (angs[bm] + center) + wall_push, -0.95, 0.95)
        self.st = 0.72 * st + 0.28 * self.st

        vt = 0.65 if (abs(self.st) > 0.22 or fmin < 1.8) else 0.85
        vc = abs(self.v)
        th = 0.20 if vc < 0.12 else (0.0 if vc > vt + 0.08 else (0.14 if vt < 0.75 else 0.16))
        self.pub(self.pt1, self.ps1, th, self.st)

rclpy.init(); node = OneCar()
try: rclpy.spin(node)
except (KeyboardInterrupt, SystemExit): pass
node.pub(node.pt1, node.ps1, 0.0, 0.0); node.destroy_node(); rclpy.shutdown()
