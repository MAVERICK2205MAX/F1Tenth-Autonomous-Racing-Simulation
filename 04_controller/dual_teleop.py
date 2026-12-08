#!/usr/bin/env python3
"""
Single-Terminal Dual-Car Keyboard Controller — Stage 4 (04_controller)
Controls f1tenth_1 (WASD + Q) and f1tenth_2 (IJKL + U) independently.
Space = emergency stop both cars; Ctrl+C = zero all commands and exit cleanly.
"""

import os
import select
import sys
import termios
import tty

os.environ.setdefault("ROS_DOMAIN_ID", "0")

import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Float32


class DualTeleopNode(Node):
    def __init__(self):
        super().__init__("dual_teleop")
        qos = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST, depth=1)

        self.pub_th1 = self.create_publisher(Float32, "/autodrive/f1tenth_1/throttle_command", qos)
        self.pub_st1 = self.create_publisher(Float32, "/autodrive/f1tenth_1/steering_command", qos)
        self.pub_th2 = self.create_publisher(Float32, "/autodrive/f1tenth_2/throttle_command", qos)
        self.pub_st2 = self.create_publisher(Float32, "/autodrive/f1tenth_2/steering_command", qos)

        self.th1 = 0.0
        self.st1 = 0.0
        self.th2 = 0.0
        self.st2 = 0.0

    def publish_car1(self):
        self.pub_th1.publish(Float32(data=float(self.th1)))
        self.pub_st1.publish(Float32(data=float(self.st1)))

    def publish_car2(self):
        self.pub_th2.publish(Float32(data=float(self.th2)))
        self.pub_st2.publish(Float32(data=float(self.st2)))

    def publish_all(self):
        self.publish_car1()
        self.publish_car2()

    def zero_all(self):
        self.th1 = self.st1 = self.th2 = self.st2 = 0.0
        self.publish_all()


def clamp(v: float, lo: float = -1.0, hi: float = 1.0) -> float:
    return max(lo, min(hi, round(v, 2)))


def main():
    rclpy.init()
    node = DualTeleopNode()

    th_step = 0.10
    st_step = 0.20

    print(
        "\n====================================================================\n"
        "  DUAL-CAR TELEOP (ROS_DOMAIN_ID=" + os.environ.get("ROS_DOMAIN_ID", "0") + ")\n"
        "  Car 1 (f1tenth_1): W/S = throttle/brake | A/D = left/right | Q = stop\n"
        "  Car 2 (f1tenth_2): I/K = throttle/brake | J/L = left/right | U = stop\n"
        "  Both Cars:         SPACE = emergency stop | Ctrl+C = quit\n"
        "===================================================================="
    )

    fd = sys.stdin.fileno()
    old_settings = termios.tcgetattr(fd)
    try:
        tty.setraw(fd)
        while rclpy.ok():
            rlist, _, _ = select.select([sys.stdin], [], [], 0.05)
            if rlist:
                ch = sys.stdin.read(1)
                if ch == "\x03":  # Ctrl+C
                    break
                k = ch.lower()

                # Car 1 (f1tenth_1)
                if k == "w":
                    node.th1 = clamp(node.th1 + th_step)
                    node.publish_car1()
                elif k == "s":
                    node.th1 = clamp(node.th1 - th_step)
                    node.publish_car1()
                elif k == "a":
                    node.st1 = clamp(node.st1 + st_step)
                    node.publish_car1()
                elif k == "d":
                    node.st1 = clamp(node.st1 - st_step)
                    node.publish_car1()
                elif k == "q":
                    node.th1 = 0.0
                    node.st1 = 0.0
                    node.publish_car1()

                # Car 2 (f1tenth_2)
                elif k == "i":
                    node.th2 = clamp(node.th2 + th_step)
                    node.publish_car2()
                elif k == "k":
                    node.th2 = clamp(node.th2 - th_step)
                    node.publish_car2()
                elif k == "j":
                    node.st2 = clamp(node.st2 + st_step)
                    node.publish_car2()
                elif k == "l":
                    node.st2 = clamp(node.st2 - st_step)
                    node.publish_car2()
                elif k == "u":
                    node.th2 = 0.0
                    node.st2 = 0.0
                    node.publish_car2()

                # Emergency stop both
                elif ch == " ":
                    node.zero_all()

                sys.stdout.write(
                    f"\r  Car 1 [th={node.th1:+0.2f}, st={node.st1:+0.2f}]  |  "
                    f"Car 2 [th={node.th2:+0.2f}, st={node.st2:+0.2f}]   "
                )
                sys.stdout.flush()

            rclpy.spin_once(node, timeout_sec=0.0)
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old_settings)
        node.zero_all()
        print("\nZeroed all commands and exited cleanly.")
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
