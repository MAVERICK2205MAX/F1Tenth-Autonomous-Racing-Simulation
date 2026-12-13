import csv, glob, math, os, subprocess, threading
import tkinter as tk
import numpy as np
os.environ["ROS_DOMAIN_ID"] = "0"

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Point
from sensor_msgs.msg import Imu, LaserScan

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

wps = []
with open(os.path.join(base, "03_path_smoothing/planned_track4_path.csv")) as f:
    rd = csv.reader(f); next(rd, None)
    for r in rd:
        if len(r) >= 2: wps.append((float(r[0]), float(r[1])))

# Launch Unity Simulator automatically
sim_bins = sorted(glob.glob(os.path.join(base, "sim_build/**/*.x86_64"), recursive=True), key=os.path.getmtime, reverse=True)
if sim_bins:
    subprocess.Popen([sim_bins[0], "-screen-fullscreen", "0", "-screen-width", "860", "-screen-height", "484", "-screen-quality", "Fastest"],
                     stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)

class ViewerNode(Node):
    def __init__(self):
        super().__init__("green_path_viewer")
        self.pos = self.yaw = self.scan = self.tf = None
        self.create_subscription(Point, "/autodrive/f1tenth_1/ips", self.cb_p, 10)
        self.create_subscription(Imu, "/autodrive/f1tenth_1/imu", self.cb_y, 10)
        self.create_subscription(LaserScan, "/autodrive/f1tenth_1/lidar", self.cb_s, 10)
    def cb_p(self, m):
        p = (float(m.x), float(m.y))
        if self.pos and math.hypot(p[0]-self.pos[0], p[1]-self.pos[1]) > 2.5: self.tf = None
        self.pos = p
    def cb_y(self, m):
        q = m.orientation
        self.yaw = math.atan2(2*(q.w*q.z + q.x*q.y), 1 - 2*(q.y*q.y + q.z*q.z))
    def cb_s(self, m): self.scan = m

rclpy.init(); node = ViewerNode()
threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()

ys, xs = np.where(img > 215); pad = 16
x0, x1, y0, y1 = max(0, int(xs.min())-pad), min(w, int(xs.max())+pad), max(0, int(ys.min())-pad), min(h, int(ys.max())+pad)
cw, ch = max(1, x1 - x0), max(1, y1 - y0); csz = 470; sc = min(csz / cw, csz / ch)
ox_c, oy_c = 0.5*(csz - cw*sc), 0.5*(csz - ch*sc)
to_cv = lambda mx, my: (ox_c + ((mx - ox)/res - 0.5 - x0)*sc, oy_c + ((h - 1) - ((my - oy)/res - 0.5) - y0)*sc)

root = tk.Tk(); root.title("Track 4 — Green Path Plan"); root.geometry("490x530+890+40"); root.configure(bg="#0f172a"); root.attributes("-topmost", True)
tk.Label(root, text="TRACK 4 — PLANNED PATH (GREEN LINE)", font=("DejaVu Sans", 11, "bold"), fg="#4ade80", bg="#0f172a").pack(pady=6)
cv = tk.Canvas(root, width=csz, height=csz, bg="#1e293b", highlightthickness=0); cv.pack()

sub = img[y0:y1, x0:x1]; sw, sh = int(cw*sc), int(ch*sc); photo = tk.PhotoImage(width=sw, height=sh)
photo.put(" ".join("{" + " ".join("#e2e8f0" if int(sub[min(ch-1, int(sy/sc)), min(cw-1, int(sx/sc))]) > 215 else ("#0f172a" if int(sub[min(ch-1, int(sy/sc)), min(cw-1, int(sx/sc))]) < 100 else "#334155") for sx in range(sw)) + "}" for sy in range(sh)))
cv.create_image(ox_c, oy_c, anchor="nw", image=photo)

gp = [c for wx, wy in wps for c in to_cv(wx, wy)]
if len(gp) >= 4:
    gp.extend([gp[0], gp[1]])
    cv.create_line(*gp, fill="#00e640", width=3, smooth=True)

root.mainloop()
node.destroy_node(); rclpy.shutdown()
