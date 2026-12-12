#!/usr/bin/env python3
"""A04/A19 live check: spawn a new obstacle on a known route and send a Nav2 goal past it.

The obstacle is not in the SLAM map when it appears; Nav2 must see it with the LiDAR
(costmap obstacle layer) and either replan around it or fail without colliding.
Run inside the container while the full stack is up and the mission is finished:
  python3 obstacle_test.py partial   # 0.5 m box leaving a gap: expect success around it
  python3 obstacle_test.py full      # wall across the corridor: expect a reported failure
"""
import math
import subprocess
import sys
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Path
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener

WORLD = "resq_disaster"
# name, obstacle x, y, size x, size y, goal (the full case runs second, from the far side)
CASES = {"partial": ("blk_partial", 2.0, 0.35, 0.5, 0.6, (3.5, 0.0)),
         "full": ("blk_full", 1.6, 0.0, 0.3, 1.85, (0.3, 0.0))}


def spawn(name, x, y, sx, sy):
    sdf = (f"<sdf version='1.9'><model name='{name}'><static>true</static><pose>{x} {y} 0.3 0 0 0</pose>"
           f"<link name='l'><collision name='c'><geometry><box><size>{sx} {sy} 0.6</size></box></geometry></collision>"
           f"<visual name='v'><geometry><box><size>{sx} {sy} 0.6</size></box></geometry></visual></link></model></sdf>")
    req = f'sdf: "{sdf}"'
    out = subprocess.run(["gz", "service", "-s", f"/world/{WORLD}/create", "--reqtype", "gz.msgs.EntityFactory",
                          "--reptype", "gz.msgs.Boolean", "--timeout", "5000", "--req", req],
                         capture_output=True, text=True)
    print(f"spawned {name} at ({x}, {y}) size {sx}x{sy}: {out.stdout.strip() or out.stderr.strip()}")


def main():
    case = sys.argv[1]
    name, x, y, sx, sy, goal_xy = CASES[case]
    rclpy.init()
    node = Node("obstacle_test")
    buf = Buffer()
    TransformListener(buf, node)
    plans = []
    node.create_subscription(Path, "/plan", plans.append, 10)
    nav = ActionClient(node, NavigateToPose, "navigate_to_pose")
    nav.wait_for_server(timeout_sec=20)
    end = time.time() + 5
    while time.time() < end:
        rclpy.spin_once(node, timeout_sec=0.1)
    start = buf.lookup_transform("map", "base_footprint", Time()).transform.translation
    print(f"robot at ({start.x:.2f}, {start.y:.2f}); goal {goal_xy} beyond obstacle at x={x}")
    spawn(name, x, y, sx, sy)
    time.sleep(2.0)
    goal = NavigateToPose.Goal()
    goal.pose = PoseStamped()
    goal.pose.header.frame_id = "map"
    goal.pose.pose.position.x, goal.pose.pose.position.y = goal_xy
    goal.pose.pose.orientation.w = 1.0
    fut = nav.send_goal_async(goal)
    rclpy.spin_until_future_complete(node, fut, timeout_sec=10)
    res = fut.result().get_result_async()
    t0 = time.time()
    rclpy.spin_until_future_complete(node, res, timeout_sec=150)
    status = res.result().status if res.result() else "timeout"
    pos = buf.lookup_transform("map", "base_footprint", Time()).transform.translation
    lateral = [max(abs(p.pose.position.y) for p in pl.poses if abs(p.pose.position.x - x) < 0.4)
               for pl in plans if any(abs(p.pose.position.x - x) < 0.4 for p in pl.poses)]
    print(f"result status={status} (4=SUCCEEDED, 6=ABORTED) after {time.time() - t0:.0f}s; "
          f"robot at ({pos.x:.2f}, {pos.y:.2f}), {math.hypot(pos.x - goal_xy[0], pos.y - goal_xy[1]):.2f} m from goal")
    print(f"plans received: {len(plans)}; max |y| of plan near obstacle: "
          f"{max(lateral):.2f} m" if lateral else f"plans received: {len(plans)}")
    rclpy.shutdown()


if __name__ == "__main__":
    main()
