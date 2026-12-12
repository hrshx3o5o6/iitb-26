"""Runs the trained traversability RandomForest on live /scan and publishes per-action scores."""
import os

import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

from resq_interfaces.msg import TraversabilityScores

from .classifier import TraversabilityClassifier


class TraversabilityNode(Node):
    def __init__(self):
        super().__init__("traversability_classifier")
        share = os.path.join(get_package_share_directory("resq_ml_navigation"), "models")
        model = self.declare_parameter("model_path", os.path.join(share, "traversability_rf.joblib")).value
        schema = self.declare_parameter("schema_path", os.path.join(share, "feature_schema.json")).value
        self.period = 1.0 / self.declare_parameter("rate_hz", 2.0).value
        self.clf = TraversabilityClassifier(model, schema)
        self.last = 0.0
        self.pub = self.create_publisher(TraversabilityScores, "/resq/traversability", 5)
        self.create_subscription(LaserScan, "/scan", self.on_scan, qos_profile_sensor_data)
        self.get_logger().info(f"[ML] loaded {self.clf.version} from {model}")

    def on_scan(self, scan: LaserScan) -> None:
        now = self.get_clock().now().nanoseconds * 1e-9
        if now - self.last < self.period:
            return
        self.last = now
        scores = self.clf.predict_scan(scan.ranges, scan.angle_min, scan.angle_increment, scan.range_min, scan.range_max)
        msg = TraversabilityScores(header=scan.header, model_version=self.clf.version,
                                   candidate_actions=[s.action for s in scores],
                                   predicted_class=[s.predicted_class for s in scores],
                                   safe_probability=[s.probabilities["SAFE"] for s in scores],
                                   blocked_probability=[s.probabilities["BLOCKED"] for s in scores])
        self.pub.publish(msg)
        self.get_logger().info("[ML] " + " ".join(f"{s.action}={s.predicted_class}({s.probabilities['BLOCKED']:.2f})"
                                                  for s in scores), throttle_duration_sec=5.0)


def main():
    rclpy.init()
    node = TraversabilityNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
