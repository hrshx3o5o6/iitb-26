#!/usr/bin/env python3
"""Spawn a static box mid-mission, to test replanning around a new obstacle. Evaluation only; run in the container.

  spawn_blockage.py --truth FILE --at SEC --out FILE

Reads only ``name`` (the world) and ``blockage`` from the truth file; no other position is used. Waits for sim time
SEC, then up to 60 s of sim time for the robot (TF map -> base_footprint) to be at least 1.2 m from the site.
Writes {"status": "no_site" | "skipped_robot_near" | "skipped_no_tf" | "spawned" | "spawn_failed", ...}.
"""
import argparse
import json
import math
import os
import subprocess
import sys

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener

NAME = "eval_blockage"


def write(path, doc):
    tmp = path + ".tmp"
    with open(tmp, "w") as fh:
        json.dump(doc, fh, indent=1)
    os.replace(tmp, path)


def sdf_for(b):
    size = f"{b['sx']} {b['sy']} {b['sz']}"
    return (f"<sdf version='1.9'><model name='{NAME}'><static>true</static><pose>{b['x']} {b['y']} {b['sz'] / 2} 0 0 "
            f"{b['yaw']}</pose><link name='l'><collision name='c'><geometry><box><size>{size}</size></box></geometry>"
            f"</collision><visual name='v'><geometry><box><size>{size}</size></box></geometry></visual></link>"
            f"</model></sdf>")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--truth", required=True)
    ap.add_argument("--at", type=float, required=True)
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    truth = json.load(open(a.truth))
    world, block = truth["name"], truth.get("blockage")
    if not block:
        write(a.out, {"status": "no_site"})
        return 0
    rclpy.init()
    node = Node("spawn_blockage", parameter_overrides=[
        rclpy.parameter.Parameter("use_sim_time", rclpy.Parameter.Type.BOOL, True)])
    buf = Buffer()
    TransformListener(buf, node)

    def sim():
        return node.get_clock().now().nanoseconds / 1e9

    while sim() < a.at:
        rclpy.spin_once(node, timeout_sec=0.1)
    deadline, dist = sim() + 60.0, None
    while sim() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
        try:
            t = buf.lookup_transform("map", "base_footprint", Time()).transform.translation
        except Exception:
            continue
        dist = math.hypot(t.x - block["x"], t.y - block["y"])
        if dist >= 1.2:
            break
    if dist is None or dist < 1.2:
        write(a.out, {"status": "skipped_no_tf" if dist is None else "skipped_robot_near", "robot_distance_m": dist,
                      "blockage": block})
        return 0
    out = subprocess.run(["gz", "service", "-s", f"/world/{world}/create", "--reqtype", "gz.msgs.EntityFactory",
                          "--reptype", "gz.msgs.Boolean", "--timeout", "5000", "--req", f'sdf: "{sdf_for(block)}"'],
                         capture_output=True, text=True)
    ok = "true" in out.stdout
    write(a.out, {"status": "spawned" if ok else "spawn_failed", "sim_sec": sim(), "robot_distance_m": dist,
                  "blockage": block, "output": (out.stdout + out.stderr).strip()})
    rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
