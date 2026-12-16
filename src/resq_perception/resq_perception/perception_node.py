"""Camera perception: YOLO persons + HSV landmarks, depth range, TF at image stamp -> map-frame detections."""
import math
import os
from collections import deque

import cv2
import numpy as np
import rclpy
import tf2_geometry_msgs  # noqa: F401  registers PointStamped with tf2
from ament_index_python.packages import get_package_share_directory
from cv_bridge import CvBridge
from geometry_msgs.msg import PointStamped, PoseStamped
from message_filters import ApproximateTimeSynchronizer, Subscriber
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from tf2_geometry_msgs import do_transform_point
from tf2_ros import Buffer, TransformException, TransformListener

from resq_interfaces.msg import SemanticDetection

from .vision import (COLOR_HUES, DEFAULT_HSV_CLASSES, OnnxPersonDetector, back_project, detect_color_landmarks,
                     hsv_classes_from_params, near_people, optical_yaw, robust_depth, suppress_inside_people)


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
        self.landmark_min_height = p("landmark_min_height_m", 0.15).value
        self.people_map = deque(maxlen=200)  # (x, y, range) of recent PERSON detections, map frame
        self.base_uncertainty = p("base_uncertainty_m", 0.15).value
        self.tf_timeout = Duration(seconds=p("tf_timeout_sec", 0.2).value)
        self.base_frame = p("base_frame", "base_link").value
        self.max_yaw_rate = p("max_yaw_rate_radps", 0.3).value
        self.yaw_rate_window = Duration(seconds=0.3)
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
        # The listener needs its own node: a node belongs to one executor, so with `self` rclpy.spin()
        # would take it back and /tf would only be served by the thread blocked in lookup_transform(timeout)
        # below, so the wait could never succeed (measured: 25% of frames had TF vs 96% with this).
        self.tf_node = rclpy.create_node(
            "perception_tf_listener",
            parameter_overrides=[Parameter("use_sim_time", value=self.get_parameter("use_sim_time").value)])
        self.tf_listener = TransformListener(self.tf_buffer, self.tf_node, spin_thread=True)
        self.pub = self.create_publisher(SemanticDetection, "/resq/detections", 20)
        self.pub_views = self.create_publisher(PoseStamped, "/resq/perception/views", 20)
        self.pub_debug = self.create_publisher(Image, "/resq/perception/debug_image", 1)
        self.create_subscription(CameraInfo, "/camera/camera_info", self.on_info, qos_profile_sensor_data)
        self.sync = ApproximateTimeSynchronizer(
            [Subscriber(self, Image, "/camera/image_raw", qos_profile=qos_profile_sensor_data),
             Subscriber(self, Image, "/camera/depth/image_raw", qos_profile=qos_profile_sensor_data)],
            queue_size=5, slop=0.05)
        self.sync.registerCallback(self.on_images)

    def load_hsv_params(self):
        """hsv_<COLOR>_ranges = flat [h,s,v,H,S,V, ...] once per colour; shape filters per label."""
        by_color = {}
        for color in COLOR_HUES:
            flat = None
            for cls in DEFAULT_HSV_CLASSES:
                if cls.label.startswith(color + "_"):
                    flat = [v for lo, hi in cls.ranges for v in (*lo, *hi)]
                    break
            ranges = list(self.declare_parameter(f"hsv_{color}_ranges", flat).value)
            if len(ranges) % 6:
                raise ValueError(f"hsv_{color}_ranges must hold groups of 6 integers")
            by_color[color] = [ranges[i:i + 6] for i in range(0, len(ranges), 6)]
        params = {}
        for cls in DEFAULT_HSV_CLASSES:
            pre = f"hsv_{cls.label}_"
            params[cls.label] = {
                "ranges": by_color[cls.label.split("_")[0]], "shape": cls.shape,
                "min_area_px": self.declare_parameter(pre + "min_area_px", cls.min_area_px).value,
                "aspect_min": self.declare_parameter(pre + "aspect_min", cls.aspect_min).value,
                "aspect_max": self.declare_parameter(pre + "aspect_max", cls.aspect_max).value,
                "min_fill": self.declare_parameter(pre + "min_fill", cls.min_fill).value,
                "min_width_m": self.declare_parameter(pre + "min_width_m", cls.min_width_m).value}
        return hsv_classes_from_params(params)

    def on_info(self, msg):
        self.K = list(msg.k)

    def on_images(self, img_msg, depth_msg):
        now = self.get_clock().now().nanoseconds * 1e-9
        if self.K is None or now - self.last < self.rate_period:
            return
        self.last = now
        rate = self.yaw_rate(img_msg.header.stamp)
        if rate is None or rate > self.max_yaw_rate:
            self.get_logger().info(f"[PERCEPTION] frame skipped: robot yaw rate "
                                   f"{'unknown' if rate is None else f'{rate:.2f} rad/s'} at image stamp "
                                   "(image/TF timing unreliable while turning)", throttle_duration_sec=10.0)
            return
        try:
            cam_tf = self.tf_buffer.lookup_transform(self.map_frame, img_msg.header.frame_id,
                                                     rclpy.time.Time.from_msg(img_msg.header.stamp),
                                                     timeout=self.tf_timeout)
        except TransformException as exc:
            self.get_logger().warn(f"[PERCEPTION] frame dropped: no {img_msg.header.frame_id}->{self.map_frame} "
                                   f"transform at image stamp: {exc}", throttle_duration_sec=5.0)
            return
        bgr = self.bridge.imgmsg_to_cv2(img_msg, "bgr8")
        depth = self.bridge.imgmsg_to_cv2(depth_msg, "passthrough").astype(np.float32)
        if depth_msg.encoding == "16UC1":
            depth = depth / 1000.0
        landmarks = [d for d in detect_color_landmarks(bgr, self.hsv, depth_m=depth, fx=self.K[0])
                     if d.confidence >= self.landmark_min_conf]
        people = self.detector.detect(bgr) if self.detector is not None else []
        if self.detector is not None:
            self.publish_view(cam_tf, img_msg.header.stamp)  # this pose was searched for people
        # People first: their positions explain colour blobs that are really clothing or legs.
        for det in people:
            located = self.locate(det, depth, img_msg.header, cam_tf)
            if located is not None:
                self.people_map.append((located[0].point.x, located[0].point.y, located[1]))
                self.publish(det, located, cam_tf, img_msg.header)
        kept = suppress_inside_people(landmarks, people)
        if len(kept) < len(landmarks):
            self.get_logger().info(f"[PERCEPTION] {len(landmarks) - len(kept)} colour blob(s) inside a person box "
                                   "ignored (clothing)", throttle_duration_sec=10.0)
        for det in kept:
            located = self.locate(det, depth, img_msg.header, cam_tf)
            if located is None:
                continue
            pt = located[0].point
            if near_people((pt.x, pt.y), self.people_map, located[1]):
                self.get_logger().info(f"[PERCEPTION] {det.label} ignored: at a place where people were seen "
                                       "(legs, not a landmark)", throttle_duration_sec=10.0)
                continue
            if pt.z < self.landmark_min_height:
                self.get_logger().info(f"[PERCEPTION] {det.label} ignored: only {pt.z:.2f} m above the floor "
                                       "(floor marker)", throttle_duration_sec=10.0)
                continue
            self.publish(det, located, cam_tf, img_msg.header)
        dets = kept + people
        if self.pub_debug.get_subscription_count() > 0:
            for det in dets:
                x, y, w, h = det.bbox
                cv2.rectangle(bgr, (x, y), (x + w, y + h), (0, 255, 255), 2)
                cv2.putText(bgr, f"{det.label} {det.confidence:.2f}", (x, max(12, y - 4)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 255, 255), 1)
            out = self.bridge.cv2_to_imgmsg(bgr, "bgr8")
            out.header = img_msg.header
            self.pub_debug.publish(out)

    def yaw_rate(self, stamp):
        """Robot yaw rate in the map frame over the window ending at the image stamp."""
        t1 = rclpy.time.Time.from_msg(stamp)
        try:
            a = self.tf_buffer.lookup_transform(self.map_frame, self.base_frame, t1 - self.yaw_rate_window,
                                                timeout=self.tf_timeout)
            b = self.tf_buffer.lookup_transform(self.map_frame, self.base_frame, t1, timeout=self.tf_timeout)
        except TransformException:
            return None
        yaw = [math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
               for q in (a.transform.rotation, b.transform.rotation)]
        d = math.atan2(math.sin(yaw[1] - yaw[0]), math.cos(yaw[1] - yaw[0]))
        return abs(d) / (self.yaw_rate_window.nanoseconds * 1e-9)

    def publish_view(self, cam_tf, stamp):
        t, q = cam_tf.transform.translation, cam_tf.transform.rotation
        yaw = optical_yaw(q.x, q.y, q.z, q.w)
        msg = PoseStamped()
        msg.header.frame_id, msg.header.stamp = self.map_frame, stamp
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = t.x, t.y, t.z
        msg.pose.orientation.z, msg.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        self.pub_views.publish(msg)

    def locate(self, det, depth, header, cam_tf):
        """Map-frame point, range and depth spread of a detection, or None."""
        rng = robust_depth(depth, det.bbox, max_range=self.max_range)
        if rng is None:
            self.get_logger().info(f"[PERCEPTION] {det.label} discarded: box centre is mostly background or has "
                                   "no valid depth", throttle_duration_sec=5.0)
            return None
        z, spread = rng
        u, v = det.center
        cam = PointStamped()
        cam.header = header  # optical frame at the image timestamp
        cam.point.x, cam.point.y, cam.point.z = back_project(u, v, z, self.K)
        return do_transform_point(cam, cam_tf), z, spread

    def publish(self, det, located, cam_tf, header):
        in_map, z, spread = located
        self.count += 1
        msg = SemanticDetection(header=header, detection_id=f"D-{self.count:06d}", class_label=det.label,
                                confidence=float(det.confidence), position=in_map,
                                position_uncertainty_m=float(self.base_uncertainty + spread + 0.03 * z),
                                source_sensor="rgbd_camera")
        msg.observer_position.x = cam_tf.transform.translation.x
        msg.observer_position.y = cam_tf.transform.translation.y
        msg.observer_position.z = cam_tf.transform.translation.z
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
        node.tf_node.destroy_node()
        node.destroy_node()
        rclpy.try_shutdown()
