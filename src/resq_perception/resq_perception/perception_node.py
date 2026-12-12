"""Camera perception: YOLO persons + HSV landmarks, depth range, TF at image stamp -> map-frame detections."""
import os

import cv2
import numpy as np
import rclpy
import tf2_geometry_msgs  # noqa: F401  registers PointStamped with tf2
from ament_index_python.packages import get_package_share_directory
from cv_bridge import CvBridge
from geometry_msgs.msg import PointStamped
from message_filters import ApproximateTimeSynchronizer, Subscriber
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import Buffer, TransformException, TransformListener

from resq_interfaces.msg import SemanticDetection

from .vision import (DEFAULT_HSV_CLASSES, OnnxPersonDetector, back_project, detect_color_landmarks,
                     hsv_classes_from_params, robust_depth)


class PerceptionNode(Node):
    def __init__(self):
        super().__init__("perception")
        p = self.declare_parameter
        share = get_package_share_directory("resq_perception")
        self.map_frame = p("map_frame", "map").value
        self.rate_period = 1.0 / p("inference_rate_hz", 3.0).value
        self.person_conf = p("confidence_threshold", 0.45).value
        self.landmark_min_conf = p("landmark_min_confidence", 0.3).value
        self.max_range = p("max_detection_range_m", 8.0).value
        self.base_uncertainty = p("base_uncertainty_m", 0.15).value
        self.tf_timeout = Duration(seconds=p("tf_timeout_sec", 0.2).value)
        model = p("person_model", os.path.join(share, "models", "yolo11n.onnx")).value
        self.hsv = self.load_hsv_params()
        self.detector = None
        if os.path.exists(model):
            self.detector = OnnxPersonDetector(model, p("person_input_size", 640).value, self.person_conf)
            self.get_logger().info(f"[PERCEPTION] person detector {model}")
        else:
            self.get_logger().error(f"[PERCEPTION] person model missing at {model}; person detection DISABLED "
                                    "(run scripts/fetch_person_model.sh). No detections will be faked.")
        self.bridge = CvBridge()
        self.K = None
        self.last = 0.0
        self.count = 0
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self, spin_thread=True)
        self.pub = self.create_publisher(SemanticDetection, "/resq/detections", 20)
        self.pub_debug = self.create_publisher(Image, "/resq/perception/debug_image", 1)
        self.create_subscription(CameraInfo, "/camera/camera_info", self.on_info, qos_profile_sensor_data)
        self.sync = ApproximateTimeSynchronizer(
            [Subscriber(self, Image, "/camera/image_raw", qos_profile=qos_profile_sensor_data),
             Subscriber(self, Image, "/camera/depth/image_raw", qos_profile=qos_profile_sensor_data)],
            queue_size=5, slop=0.05)
        self.sync.registerCallback(self.on_images)

    def load_hsv_params(self):
        """Per class: hsv_<LABEL>_ranges = flat [h,s,v,H,S,V, ...] plus shape filters."""
        params = {}
        for cls in DEFAULT_HSV_CLASSES:
            pre = f"hsv_{cls.label}_"
            flat = [v for lo, hi in cls.ranges for v in (*lo, *hi)]
            ranges = list(self.declare_parameter(pre + "ranges", flat).value)
            if len(ranges) % 6:
                raise ValueError(f"{pre}ranges must hold groups of 6 integers")
            params[cls.label] = {
                "ranges": [ranges[i:i + 6] for i in range(0, len(ranges), 6)],
                "min_area_px": self.declare_parameter(pre + "min_area_px", cls.min_area_px).value,
                "aspect_min": self.declare_parameter(pre + "aspect_min", cls.aspect_min).value,
                "aspect_max": self.declare_parameter(pre + "aspect_max", cls.aspect_max).value,
                "min_fill": self.declare_parameter(pre + "min_fill", cls.min_fill).value}
        return hsv_classes_from_params(params)

    def on_info(self, msg):
        self.K = list(msg.k)

    def on_images(self, img_msg, depth_msg):
        now = self.get_clock().now().nanoseconds * 1e-9
        if self.K is None or now - self.last < self.rate_period:
            return
        self.last = now
        bgr = self.bridge.imgmsg_to_cv2(img_msg, "bgr8")
        depth = self.bridge.imgmsg_to_cv2(depth_msg, "passthrough").astype(np.float32)
        if depth_msg.encoding == "16UC1":
            depth = depth / 1000.0
        dets = [d for d in detect_color_landmarks(bgr, self.hsv) if d.confidence >= self.landmark_min_conf]
        if self.detector is not None:
            dets += self.detector.detect(bgr)
        for det in dets:
            self.publish(det, depth, img_msg.header)
        if self.pub_debug.get_subscription_count() > 0:
            for det in dets:
                x, y, w, h = det.bbox
                cv2.rectangle(bgr, (x, y), (x + w, y + h), (0, 255, 255), 2)
                cv2.putText(bgr, f"{det.label} {det.confidence:.2f}", (x, max(12, y - 4)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 255, 255), 1)
            out = self.bridge.cv2_to_imgmsg(bgr, "bgr8")
            out.header = img_msg.header
            self.pub_debug.publish(out)

    def publish(self, det, depth, header):
        rng = robust_depth(depth, det.bbox, max_range=self.max_range)
        if rng is None:
            self.get_logger().debug(f"{det.label}: no valid depth in bbox; discarded")
            return
        z, spread = rng
        u, v = det.center
        cam = PointStamped()
        cam.header = header  # optical frame at the image timestamp
        cam.point.x, cam.point.y, cam.point.z = back_project(u, v, z, self.K)
        try:
            in_map = self.tf_buffer.transform(cam, self.map_frame, timeout=self.tf_timeout)
        except TransformException as exc:
            self.get_logger().warn(f"[PERCEPTION] TF {header.frame_id}->{self.map_frame} at image stamp failed: "
                                   f"{exc}; detection discarded", throttle_duration_sec=5.0)
            return
        self.count += 1
        msg = SemanticDetection(header=header, detection_id=f"D-{self.count:06d}", class_label=det.label,
                                confidence=float(det.confidence), position=in_map,
                                position_uncertainty_m=float(self.base_uncertainty + spread + 0.03 * z),
                                source_sensor="rgbd_camera")
        self.pub.publish(msg)
        self.get_logger().info(f"[PERCEPTION] {det.label} candidate confidence={det.confidence:.2f} "
                               f"map=({in_map.point.x:.2f}, {in_map.point.y:.2f}) range={z:.2f} m",
                               throttle_duration_sec=2.0)


def main():
    rclpy.init()
    node = PerceptionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
