import math, time, rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu, LaserScan
from std_msgs.msg import Float32

wrap = lambda a: math.atan2(math.sin(a), math.cos(a))

class Rotate180(Node):
    def __init__(self):
        super().__init__("rotate_180")
        self.yaw = self.yaw0 = self.goal = self.sc = None
        self.dir = 1.0
        self.leg = "FWD"
        self.leg_t = self.t_log = 0.0
        self.done = False

        self.create_subscription(Imu, "/autodrive/f1tenth_1/imu", self.cb_imu, 10)
        self.create_subscription(LaserScan, "/autodrive/f1tenth_1/lidar", self.cb_lidar, 10)
        self.pt = self.create_publisher(Float32, "/autodrive/f1tenth_1/throttle_command", 10)
        self.ps = self.create_publisher(Float32, "/autodrive/f1tenth_1/steering_command", 10)
        self.create_timer(0.05, self.step)
        print("READY: Waiting for Simulator connection & Autonomous mode (M)...", flush=True)

    def send(self, t, s):
        mt, ms = Float32(), Float32()
        mt.data, ms.data = float(t), float(s)
        self.pt.publish(mt)
        self.ps.publish(ms)

    def cb_imu(self, m):
        q = m.orientation
        self.yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))

    def cb_lidar(self, m):
        self.sc = m

    def step(self):
        now = time.time()
        if self.done:
            self.send(0.0, 0.0)
            return
        if self.yaw is None or self.sc is None:
            self.send(0.0, 0.0)
            if now - self.t_log > 2.5:
                self.t_log = now
                print("WAITING: Click Connected (127.0.0.1:4567) & press M for Autonomous", flush=True)
            return

        inc = self.sc.angle_increment or (self.sc.angle_max - self.sc.angle_min) / max(1, len(self.sc.ranges) - 1)
        fr, bk, lf, rt = [], [], [], []
        for i, r in enumerate(self.sc.ranges):
            if not (math.isfinite(r) and r > 0.04):
                continue
            a = self.sc.angle_min + i * inc
            if -0.35 <= a <= 0.35:
                fr.append(r)
            elif abs(a) >= 2.75:
                bk.append(r)
            elif 0.70 <= a <= 1.60:
                lf.append(r)
            elif -1.60 <= a <= -0.70:
                rt.append(r)

        fmin = min(fr) if fr else 2.0
        bmin = min(bk) if bk else 2.0
        dl = sum(lf) / len(lf) if lf else 0.6
        dr = sum(rt) / len(rt) if rt else 0.6

        if self.yaw0 is None:
            self.yaw0 = self.yaw
            self.goal = wrap(self.yaw0 + math.pi)
            self.dir = 1.0 if dl >= dr else -1.0
            self.leg = "FWD" if fmin > 0.35 else "REV"
            self.leg_t = now
            print(f"START 180 TURN: Current={math.degrees(self.yaw0):.1f} deg -> Target={math.degrees(self.goal):.1f} deg", flush=True)

        err = abs(wrap(self.yaw - self.goal))
        if err < 0.14:
            self.done = True
            for _ in range(5):
                self.send(0.0, 0.0)
            print(f"SUCCESS: Rotated 180 degrees! Final yaw={math.degrees(self.yaw):.1f} deg — STOPPED.", flush=True)
            raise SystemExit(0)

        if now - self.t_log > 1.0:
            self.t_log = now
            print(f"TURNING: Remaining={math.degrees(err):.1f} deg | Leg={self.leg} | F={fmin:.2f}m B={bmin:.2f}m", flush=True)

        if self.leg == "FWD":
            if fmin < 0.30 or (now - self.leg_t) > 0.85:
                self.leg = "REV"
                self.leg_t = now
                self.send(-0.38, -self.dir)
            else:
                self.send(0.28, self.dir)
        else:
            if bmin < 0.30 or (now - self.leg_t) > 0.85:
                self.leg = "FWD"
                self.leg_t = now
                self.send(0.28, self.dir)
            else:
                self.send(-0.38, -self.dir)

rclpy.init()
node = Rotate180()
try:
    rclpy.spin(node)
except (KeyboardInterrupt, SystemExit):
    pass
node.send(0.0, 0.0)
node.destroy_node()
if rclpy.ok():
    rclpy.shutdown()
