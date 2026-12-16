#!/usr/bin/env python3
"""Live check that the evaluation contact sensor works. Run inside the container by contact_self_test.sh.

The simulator, the evaluation bridge and contact_logger.py (writing --contacts) must be running.
  1. spin and creep forward on bare floor: expect no episode (the floor must not count)
  2. drive into a post beside the left wheel guard: expect an episode with guard_left
  3. reverse into a box: expect an episode with that box
Prints PASS or FAIL for each and exits 1 on any failure.
"""
import argparse
import json
import math
import subprocess
import sys
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node


def spawn(world, name, x, y, yaw, sx, sy, sz):
    sdf = (f"<sdf version='1.9'><model name='{name}'><static>true</static><pose>{x} {y} {sz / 2} 0 0 {yaw}</pose>"
           f"<link name='l'><collision name='c'><geometry><box><size>{sx} {sy} {sz}</size></box></geometry></collision>"
           f"<visual name='v'><geometry><box><size>{sx} {sy} {sz}</size></box></geometry></visual></link></model></sdf>")
    out = subprocess.run(["gz", "service", "-s", f"/world/{world}/create", "--reqtype", "gz.msgs.EntityFactory",
                          "--reptype", "gz.msgs.Boolean", "--timeout", "5000", "--req", f'sdf: "{sdf}"'],
                         capture_output=True, text=True)
    print(f"spawned {name} at ({x:.2f}, {y:.2f}) size {sx}x{sy}x{sz}: {out.stdout.strip() or out.stderr.strip()}",
          flush=True)
    return "true" in out.stdout


class SelfTest(Node):
    def __init__(self, world, contacts):
        super().__init__("contact_self_test", parameter_overrides=[
            rclpy.parameter.Parameter("use_sim_time", rclpy.Parameter.Type.BOOL, True)])
        self.world, self.contacts_path = world, contacts
        self.pose = None
        self.create_subscription(Odometry, "/odom", self.on_odom, 10)
        self.pub = self.create_publisher(Twist, "/cmd_vel", 10)

    def on_odom(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        self.pose = (p.x, p.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))

    def sim(self):
        return self.get_clock().now().nanoseconds / 1e9

    def wait_for(self, cond, wall_timeout):
        end = time.time() + wall_timeout
        while time.time() < end and not cond():
            rclpy.spin_once(self, timeout_sec=0.05)
        return cond()

    def hold(self, v, w, sim_sec):
        t0 = self.sim()
        while self.sim() - t0 < sim_sec:
            msg = Twist()
            msg.linear.x, msg.angular.z = float(v), float(w)
            self.pub.publish(msg)
            rclpy.spin_once(self, timeout_sec=0.05)
        self.pub.publish(Twist())

    def rest(self, sim_sec):
        self.hold(0.0, 0.0, sim_sec)

    def contacts(self):
        try:
            return json.load(open(self.contacts_path))
        except (OSError, ValueError):
            return None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--world", default="resq_disaster_eval")
    ap.add_argument("--contacts", required=True)
    args = ap.parse_args()
    rclpy.init()
    t = SelfTest(args.world, args.contacts)
    ok = True

    def report(name, passed, detail):
        nonlocal ok
        ok &= passed
        print(f"{'PASS' if passed else 'FAIL'} {name}: {detail}", flush=True)

    if not t.wait_for(lambda: t.pose is not None and t.sim() > 1.0, 120):
        report("setup", False, "no /odom or no sim clock within 120 s")
        return 1
    t.rest(3.0)
    doc = t.contacts()
    advertised = bool(doc and doc["sensor_advertised"])

    # 1. bare floor
    t.hold(0.0, 0.6, 5.0)
    x0, y0, _ = t.pose
    deadline = t.sim() + 10.0
    while math.hypot(t.pose[0] - x0, t.pose[1] - y0) < 0.2 and t.sim() < deadline:
        t.hold(0.1, 0.0, 0.3)
    t.rest(3.0)
    doc = t.contacts()
    advertised = bool(doc and doc["sensor_advertised"])
    n = len(doc["episodes"]) if doc else None
    report("floor_not_counted", advertised and n == 0,
           f"sensor_advertised={advertised}, episodes={n}, messages={doc and doc['messages']}")

    # 2. post beside the left wheel guard
    x, y, yaw = t.pose
    px = x + 0.5 * math.cos(yaw) - 0.225 * math.sin(yaw)
    py = y + 0.5 * math.sin(yaw) + 0.225 * math.cos(yaw)
    spawned = spawn(args.world, "selftest_post", round(px, 3), round(py, 3), round(yaw, 3), 0.1, 0.1, 0.5)
    t.hold(0.15, 0.0, 5.0)
    t.rest(4.0)
    doc = t.contacts() or {"episodes": [], "messages": None}
    left = [e for e in doc["episodes"] if e["model"] == "selftest_post" and "guard_left" in e["robot_collision"]]
    report("guard_left_post", spawned and bool(left), f"episodes={doc['episodes']}")

    # 3. reverse into a box
    x, y, yaw = t.pose
    bx, by = x - 0.7 * math.cos(yaw), y - 0.7 * math.sin(yaw)
    spawned = spawn(args.world, "selftest_box", round(bx, 3), round(by, 3), round(yaw, 3), 0.3, 1.0, 0.5)
    t.hold(-0.15, 0.0, 5.0)
    t.rest(4.0)
    doc = t.contacts() or {"episodes": []}
    box = [e for e in doc["episodes"] if e["model"] == "selftest_box"]
    report("reverse_box", spawned and bool(box), f"episodes={doc['episodes']}")
    t.destroy_node()
    rclpy.shutdown()
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
