#!/usr/bin/env python3
"""A11/A13/A14 live check against the running stack (run inside the container).

Requests confirmation for a stored survivor while the robot is wherever it currently is:
once with the stored position, once spoofed with the robot's own position (the adapter must
use semantic memory, not the request), and once for an id memory does not hold. Prints the
adapter answers, any clue published during the check, and the survivor's status afterwards.
Usage: python3 check_rescue_gating.py <survivor_id>
"""
import math
import sys
import time

import rclpy
from geometry_msgs.msg import Point
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener

from resq_interfaces.msg import RescueClue
from resq_interfaces.srv import ConfirmRescue, GetSemanticMemory


def call(node, cli, req, timeout=10.0):
    if not cli.wait_for_service(timeout_sec=timeout):
        sys.exit(f"service {cli.srv_name} unavailable")
    fut = cli.call_async(req)
    rclpy.spin_until_future_complete(node, fut, timeout_sec=timeout)
    if fut.result() is None:
        sys.exit(f"service {cli.srv_name} timed out")
    return fut.result()


def survivor(node, cli, sid):
    req = GetSemanticMemory.Request(entity_kind="SURVIVOR", id_filter=sid)
    recs = call(node, cli, req).survivors
    if not recs:
        sys.exit(f"no survivor {sid} in memory")
    return recs[0]


def main():
    sid = sys.argv[1]
    rclpy.init()
    node = Node("rescue_gating_check")
    clues = []
    node.create_subscription(RescueClue, "/resq/clues", clues.append, 10)
    tf_buffer = Buffer()
    TransformListener(tf_buffer, node)
    mem = node.create_client(GetSemanticMemory, "/resq/memory/query")
    confirm = node.create_client(ConfirmRescue, "/resq/confirm_rescue")

    before = survivor(node, mem, sid)
    p = before.pose.pose.position
    end = time.time() + 5.0
    while time.time() < end and not tf_buffer.can_transform("map", "base_footprint", Time()):
        rclpy.spin_once(node, timeout_sec=0.1)
    t = tf_buffer.lookup_transform("map", "base_footprint", Time()).transform.translation
    print(f"survivor {sid} status={before.status} at ({p.x:.2f}, {p.y:.2f}); "
          f"robot at ({t.x:.2f}, {t.y:.2f}); distance {math.hypot(p.x - t.x, p.y - t.y):.2f} m")

    spoof = Point(x=t.x, y=t.y)
    for label, rid, pos in (("stored position", sid, p), ("spoofed robot position", sid, spoof),
                            ("unknown id", "S-9999", spoof)):
        res = call(node, confirm, ConfirmRescue.Request(survivor_id=rid, survivor_position=pos))
        print(f"adapter ({label}): confirmed={res.confirmed} id='{res.confirmation_id}' reason='{res.reason}'")
    end = time.time() + 3.0
    while time.time() < end:
        rclpy.spin_once(node, timeout_sec=0.1)
    print(f"clues published during check: {[c.clue_id for c in clues] or 'none'}")
    print(f"survivor {sid} status after: {survivor(node, mem, sid).status}")
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
