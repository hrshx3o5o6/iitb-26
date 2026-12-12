#!/usr/bin/env python3
"""Measure wheel-odometry error against Gazebo ground truth (run inside the container, sim only).

Drives a fixed cmd_vel sequence and compares /odom with the model pose reported by
`gz model -p` (ground truth is used for this diagnostic only, never by runtime nodes).
Usage: python3 odom_slip_test.py   (with `ros2 launch resq_simulation sim.launch.py` running)
"""
import math
import re
import subprocess
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node

SEQUENCE = [("straight 0.2 m/s", 0.2, 0.0, 6.0), ("stop", 0.0, 0.0, 1.5),
            ("spin 0.6 rad/s", 0.0, 0.6, 6.0), ("stop", 0.0, 0.0, 1.5),
            ("arc 0.15 m/s 0.4 rad/s", 0.15, 0.4, 6.0), ("stop", 0.0, 0.0, 1.5)]


def truth():
    out = subprocess.run(["gz", "model", "-m", "resq", "-p"], capture_output=True, text=True, timeout=20).stdout
    nums = re.findall(r"\[([-\d.e ]+)\]", out.split("Pose")[-1])
    x, y, _ = map(float, nums[0].split())
    _, _, yaw = map(float, nums[1].split())
    return x, y, yaw


class Probe(Node):
    def __init__(self):
        super().__init__("odom_slip_test")
        self.odom = None
        self.create_subscription(Odometry, "/odom", self.on_odom, 10)
        self.pub = self.create_publisher(Twist, "/cmd_vel", 10)

    def on_odom(self, m):
        q = m.pose.pose.orientation
        self.odom = (m.pose.pose.position.x, m.pose.pose.position.y,
                     math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))

    def drive(self, v, w, secs):
        tw = Twist()
        tw.linear.x, tw.angular.z = v, w
        end = time.time() + secs
        while time.time() < end:
            self.pub.publish(tw)
            rclpy.spin_once(self, timeout_sec=0.05)


def main():
    rclpy.init()
    n = Probe()
    while n.odom is None:
        rclpy.spin_once(n, timeout_sec=0.1)
    o0, t0 = n.odom, truth()
    for name, v, w, secs in SEQUENCE:
        n.drive(v, w, secs)
        if v == 0.0 and w == 0.0:
            continue
        n.drive(0.0, 0.0, 1.5)
        o, t = n.odom, truth()
        do = math.hypot(o[0] - o0[0], o[1] - o0[1])
        dt = math.hypot(t[0] - t0[0], t[1] - t0[1])
        dyo = math.atan2(math.sin(o[2] - o0[2]), math.cos(o[2] - o0[2]))
        dyt = math.atan2(math.sin(t[2] - t0[2]), math.cos(t[2] - t0[2]))
        print(f"{name:24s} odom: moved {do:5.2f} m turned {math.degrees(dyo):7.1f} deg | "
              f"truth: moved {dt:5.2f} m turned {math.degrees(dyt):7.1f} deg")
        o0, t0 = o, t
    n.drive(0.0, 0.0, 0.5)


if __name__ == "__main__":
    main()
