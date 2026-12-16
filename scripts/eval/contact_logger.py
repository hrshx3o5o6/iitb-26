#!/usr/bin/env python3
"""Writes contacts.json from the evaluation bumper topic (/resq_eval/contacts). Evaluation only.

  contact_logger.py --out FILE

Every 2 s of sim time and at shutdown, atomically writes
  {"schema": 1, "sensor_advertised", "messages", "last_update_sim_sec", "episodes"}.
``sensor_advertised`` turns true once ``gz topic -i -t /resq_eval/contacts`` shows a publisher (tried every 5 s until
it does). It separates "no contacts" from "sensor not working": without it a missing sensor looks like zero collisions.
No runtime node reads this file or this topic.
"""
import argparse
import json
import os
import subprocess
import sys
import threading

import rclpy
from rclpy.node import Node
from ros_gz_interfaces.msg import Contacts

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from contacts import ContactEpisodes, has_publisher  # noqa: E402

TOPIC = "/resq_eval/contacts"


class ContactLogger(Node):
    def __init__(self, out: str):
        super().__init__("contact_logger", parameter_overrides=[
            rclpy.parameter.Parameter("use_sim_time", rclpy.Parameter.Type.BOOL, True)])
        self.out = out
        self.episodes = ContactEpisodes()
        self.messages = 0
        self.last_update = None
        self.advertised = False
        self._probing = False
        self.create_subscription(Contacts, TOPIC, self.on_contacts, 100)
        self.create_timer(2.0, self.write)
        self.create_timer(5.0, self.probe)

    def now(self) -> float:
        return self.get_clock().now().nanoseconds / 1e9

    def on_contacts(self, msg: Contacts) -> None:
        t = self.now()
        self.messages += 1
        self.last_update = t
        self.episodes.add(t, [(c.collision1.name, c.collision2.name) for c in msg.contacts])

    def probe(self) -> None:
        if self.advertised or self._probing:
            return
        self._probing = True

        def run():
            try:
                res = subprocess.run(["gz", "topic", "-i", "-t", TOPIC], capture_output=True, text=True, timeout=10)
                if has_publisher(res.stdout):
                    self.advertised = True
            except (OSError, subprocess.SubprocessError):
                pass
            finally:
                self._probing = False
        threading.Thread(target=run, daemon=True).start()

    def write(self) -> None:
        doc = {"schema": 1, "sensor_advertised": self.advertised, "messages": self.messages,
               "last_update_sim_sec": self.last_update, "episodes": self.episodes.episodes()}
        tmp = self.out + ".tmp"
        with open(tmp, "w") as fh:
            json.dump(doc, fh, indent=1)
        os.replace(tmp, self.out)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    args, ros_args = ap.parse_known_args()
    rclpy.init(args=ros_args)
    node = ContactLogger(args.out)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.write()
        finally:
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()


if __name__ == "__main__":
    main()
