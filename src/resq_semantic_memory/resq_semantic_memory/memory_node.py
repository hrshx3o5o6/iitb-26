"""ROS wrapper around SemanticMemory: detections in, records/markers/persistence out."""
import json
import math
import os
from datetime import datetime, timezone

import numpy as np
import rclpy
from builtin_interfaces.msg import Time
from geometry_msgs.msg import Point
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from resq_interfaces.msg import (BlockedRegion, BlockedRegionArray, LandmarkRecord as LandmarkMsg, MissionEvent, RescueClue, RescueConfirmation,
                                 SemanticDetection, SurvivorRecord as SurvivorMsg)
from resq_interfaces.srv import GetSemanticMemory, UpdateRecordStatus

from .memory import RESCUED, MemoryConfig, Observation, Pose2D, SemanticMemory, StatusTransitionError, write_atomic

EVENT_SOURCE = "semantic_memory"  # MissionEvent.header.frame_id carries the publishing node name
_RGB = {"RED": (1.0, 0.1, 0.1), "BLUE": (0.1, 0.3, 1.0), "GREEN": (0.1, 0.9, 0.2), "YELLOW": (1.0, 0.9, 0.1)}
LANDMARK_COLORS = {f"{c}_{k}": rgb for c, rgb in _RGB.items() for k in ("TANK", "CONTAINER")}


def to_time(sec: float) -> Time:
    s = int(math.floor(sec))
    return Time(sec=s, nanosec=int((sec - s) * 1e9))


def stamp_sec(t) -> float:
    return t.sec + t.nanosec * 1e-9


class MemoryNode(Node):
    def __init__(self):
        super().__init__("semantic_memory")
        p = self.declare_parameter
        mission_id = p("mission_id", "").value or datetime.now(timezone.utc).strftime("run_%Y%m%d_%H%M%S")
        out_dir = p("output_directory", "runs").value
        self.map_frame = p("map_frame", "map").value
        self.base_frame = p("base_frame", "base_link").value
        cfg = MemoryConfig(
            survivor_association_distance_m=p("survivor_association_distance_m", 0.8).value,
            landmark_association_distance_m=p("landmark_association_distance_m", 1.0).value,
            ambiguity_margin_m=p("ambiguity_margin_m", 0.3).value,
            survivor_min_observations=p("survivor_min_observations", 3).value,
            landmark_min_observations=p("landmark_min_observations", 3).value,
            landmark_min_confidence=p("landmark_min_confidence", 0.65).value,
            stale_after_sec=p("stale_after_sec", 120.0).value,
            blocked_region_expiry_sec=p("blocked_region_expiry_sec", 120.0).value,
            close_range_m=p("close_range_m", 2.5).value,
            contrary_min_range_m=p("contrary_min_range_m", 1.0).value,
            contrary_radius_m=p("contrary_radius_m", 0.6).value,
            contrary_min_confidence=p("contrary_min_confidence", 0.75).value,
            contrary_cap=p("contrary_cap", 6).value)
        self.run_dir = os.path.abspath(os.path.join(out_dir, mission_id))
        if os.path.exists(os.path.join(self.run_dir, "semantic_memory.json")):
            raise RuntimeError(f"{self.run_dir} already has a mission record; refusing to reuse stale data")
        os.makedirs(self.run_dir, exist_ok=True)
        self.memory_path = os.path.join(self.run_dir, "semantic_memory.json")
        self.mem = SemanticMemory(mission_id, cfg, self.map_frame, self.base_frame)
        self.mem.artifacts = {"semantic_memory": self.memory_path, "map_pgm": os.path.join(self.run_dir, "map.pgm"),
                              "map_yaml": os.path.join(self.run_dir, "map.yaml")}
        self.mem.add_listener(self._publish_own_event)
        self.latest_map = None

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.pub_survivor = self.create_publisher(SurvivorMsg, "/resq/memory/survivors", 50)
        self.pub_landmark = self.create_publisher(LandmarkMsg, "/resq/memory/landmarks", 50)
        self.pub_event = self.create_publisher(MissionEvent, "/resq/events", 50)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        self.pub_markers = self.create_publisher(MarkerArray, "/resq/markers", latched)
        self.pub_blocked = self.create_publisher(BlockedRegionArray, "/resq/memory/blocked_regions", latched)

        self.create_subscription(SemanticDetection, "/resq/detections", self.on_detection, 50)
        self.create_subscription(RescueConfirmation, "/resq/rescue_confirmations", self.on_confirmation, 10)
        self.create_subscription(RescueClue, "/resq/clues", self.on_clue, 10)
        self.create_subscription(MissionEvent, "/resq/events", self.on_event, 100)
        map_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid, "/map", self.on_map, map_qos)
        self.create_service(GetSemanticMemory, "/resq/memory/query", self.on_query)
        self.create_service(UpdateRecordStatus, "/resq/memory/update_status", self.on_update_status)
        self.create_service(Trigger, "/resq/memory/save", self.on_save)
        self.create_timer(1.0, self.on_pose_timer)
        self.create_timer(p("save_period_sec", 5.0).value, self.save)
        self.create_timer(0.5, self.publish_markers)
        self.create_timer(2.0, self.publish_blocked)
        self.get_logger().info(f"[MEMORY] new mission record {mission_id} -> {self.memory_path}")
        self.save()

    def now_sec(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _publish_own_event(self, ev: dict) -> None:
        msg = MissionEvent(event_type=ev["event_type"], entity_id=ev["entity_id"], detail=ev["detail"])
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = EVENT_SOURCE
        self.pub_event.publish(msg)
        self.get_logger().info(f"[MEMORY] {ev['event_type']} {ev['entity_id']} {ev['detail']}")

    # ---------------- inputs ----------------
    def on_detection(self, msg: SemanticDetection) -> None:
        if msg.position.header.frame_id != self.map_frame:
            self.get_logger().warn(f"dropping detection in frame '{msg.position.header.frame_id}', need '{self.map_frame}'",
                                   throttle_duration_sec=5.0)
            return
        obs = Observation(msg.class_label, msg.position.point.x, msg.position.point.y, msg.confidence,
                          stamp_sec(msg.header.stamp), max(msg.position_uncertainty_m, 0.05),
                          (msg.observer_position.x, msg.observer_position.y))
        if msg.class_label == "PERSON":
            res = self.mem.associate_survivor(obs)
            if res.record is not None:
                self.pub_survivor.publish(self.survivor_msg(res.record))
        else:
            self.pub_landmark.publish(self.landmark_msg(self.mem.add_or_update_landmark(obs)))
            contrary = self.mem.note_contrary(obs)
            if contrary is not None:
                self.pub_survivor.publish(self.survivor_msg(contrary))

    def on_confirmation(self, msg: RescueConfirmation) -> None:
        if not msg.confirmed or not msg.confirmation_id:
            self.mem.append_event("RESCUE_NOT_CONFIRMED_RECORDED", msg.survivor_id, msg.reason, self.now_sec())
            return
        try:
            rec = self.mem.update_survivor_status(msg.survivor_id, RESCUED, self.now_sec(), msg.confirmation_id)
        except (KeyError, StatusTransitionError) as exc:
            self.get_logger().error(f"[MEMORY] cannot apply confirmation: {exc}")
            return
        self.pub_survivor.publish(self.survivor_msg(rec))
        self.save()

    def on_clue(self, msg: RescueClue) -> None:
        self.mem.add_clue({"clue_id": msg.clue_id, "source_survivor_id": msg.source_survivor_id,
                           "target_entity_type": msg.target_entity_type, "landmark_type": msg.landmark_type,
                           "spatial_relation": msg.spatial_relation, "search_radius_m": msg.search_radius_m,
                           "received_at": stamp_sec(msg.received_at), "status": msg.status or "RELEASED"})
        self.save()

    def on_event(self, msg: MissionEvent) -> None:
        if msg.header.frame_id == EVENT_SOURCE:
            return
        t = stamp_sec(msg.header.stamp)
        self.mem.mission_events.append({"event_type": msg.event_type, "entity_id": msg.entity_id,
                                        "detail": msg.detail, "stamp": t, "revision": self.mem.revision})
        try:
            detail = json.loads(msg.detail) if msg.detail.startswith("{") else {}
        except json.JSONDecodeError:
            detail = {}
        if msg.event_type == "NAV_RESULT" and detail.get("goal"):
            g, r = detail["goal"], detail.get("robot") or (math.nan, math.nan)
            self.mem.record_route_attempt(Pose2D(r[0], r[1]), Pose2D(*g), "SUCCEEDED" if detail["succeeded"] else "FAILED",
                                          t, detail.get("purpose", ""))
            if detail["succeeded"] and self.mem.clear_blocked_regions(g[0], g[1], t):
                self.publish_blocked()
        elif msg.event_type == "ROUTE_BLOCKED" and "x" in detail:
            self.mem.record_blocked_region(detail["x"], detail["y"], detail.get("radius_m", 0.5), t, detail.get("reason", ""))
            self.publish_blocked()
        elif msg.event_type == "MISSION_SUMMARY":
            with open(os.path.join(self.run_dir, "mission_summary.json"), "w") as fh:
                fh.write(json.dumps(detail, indent=2))
            self.save()

    def publish_blocked(self) -> None:
        msg = BlockedRegionArray()
        msg.header.frame_id, msg.header.stamp = self.map_frame, self.get_clock().now().to_msg()
        msg.regions = [BlockedRegion(x=float(b["x"]), y=float(b["y"]), radius_m=float(b["radius_m"]),
                                     stamp=to_time(b["stamp"]), reason=str(b["reason"]))
                       for b in self.mem.active_blocked_regions(self.now_sec())]
        self.pub_blocked.publish(msg)

    def on_map(self, msg: OccupancyGrid) -> None:
        self.latest_map = msg

    def on_pose_timer(self) -> None:
        try:
            tf = self.tf_buffer.lookup_transform(self.map_frame, self.base_frame, rclpy.time.Time())
        except TransformException:
            return
        q = tf.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.mem.record_visited_pose(Pose2D(tf.transform.translation.x, tf.transform.translation.y, yaw), self.now_sec())
        for sid in self.mem.mark_stale(self.now_sec()):
            self.pub_survivor.publish(self.survivor_msg(self.mem.get_survivor_by_id(sid)))

    # ---------------- services ----------------
    def on_query(self, req, resp):
        def keep(rec_id, rec_type, status, x, y):
            if req.id_filter and rec_id != req.id_filter:
                return False
            if req.type_filter and rec_type != req.type_filter:
                return False
            if req.status_filter and status != req.status_filter:
                return False
            return not req.use_region or math.hypot(x - req.region_x, y - req.region_y) <= req.region_radius_m
        kind = req.entity_kind or "ALL"
        if kind in ("ALL", "LANDMARK"):
            resp.landmarks = [self.landmark_msg(lm) for lm in self.mem.landmarks
                              if keep(lm.id, lm.type, lm.status, lm.pose.x, lm.pose.y)]
        if kind in ("ALL", "SURVIVOR"):
            resp.survivors = [self.survivor_msg(s) for s in self.mem.survivors
                              if keep(s.id, "PERSON", s.status, s.pose.x, s.pose.y)]
        resp.revision = self.mem.revision
        return resp

    def on_update_status(self, req, resp):
        now = self.now_sec()
        try:
            if req.record_kind == "SURVIVOR":
                if req.status == RESCUED:
                    raise StatusTransitionError("RESCUED only via adapter RescueConfirmation")
                rec = self.mem.update_survivor_status(req.record_id, req.status, now)
                self.pub_survivor.publish(self.survivor_msg(rec))
            elif req.record_kind == "CLUE":
                self.mem.update_clue_status(req.record_id, req.status, reason=req.detail, stamp=now)
                self.mem.append_event("CLUE_STATUS", req.record_id, f"{req.status}: {req.detail}", now)
            else:
                raise ValueError(f"unknown record_kind {req.record_kind}")
            resp.success, resp.message = True, "ok"
            self.save()
        except (KeyError, ValueError) as exc:
            resp.success, resp.message = False, str(exc)
            self.get_logger().warn(f"[MEMORY] status update refused: {exc}")
        return resp

    def on_save(self, req, resp):
        self.save()
        resp.success, resp.message = True, self.memory_path
        return resp

    # ---------------- outputs ----------------
    def survivor_msg(self, s) -> SurvivorMsg:
        m = SurvivorMsg(survivor_id=s.id, status=s.status, confirmation_id=s.confirmation_id or "",
                        detection_confidence=float(s.confidence), position_uncertainty_m=float(s.uncertainty_m),
                        observation_count=s.observation_count, created_revision=s.created_revision,
                        first_seen=to_time(s.first_seen), last_seen=to_time(s.last_seen),
                        last_close_seen=to_time(s.last_close_seen), contrary_count=int(s.contrary_count))
        m.pose.pose.position = Point(x=s.pose.x, y=s.pose.y, z=0.0)
        m.pose.pose.orientation.w = 1.0
        m.pose.covariance[0] = m.pose.covariance[7] = float(s.uncertainty_m ** 2)
        return m

    def landmark_msg(self, lm) -> LandmarkMsg:
        m = LandmarkMsg(landmark_id=lm.id, landmark_type=lm.type, status=lm.status, confidence=float(lm.confidence),
                        position_uncertainty_m=float(lm.uncertainty_m), observation_count=lm.observation_count,
                        created_revision=lm.created_revision, first_seen=to_time(lm.first_seen),
                        last_seen=to_time(lm.last_seen))
        m.pose.pose.position = Point(x=lm.pose.x, y=lm.pose.y, z=0.0)
        m.pose.pose.orientation.w = 1.0
        m.pose.covariance[0] = m.pose.covariance[7] = float(lm.uncertainty_m ** 2)
        if lm.observer_x is not None and lm.observer_y is not None:
            m.first_observer_valid = True
            m.first_observer = Point(x=lm.observer_x, y=lm.observer_y, z=0.0)
        return m

    def publish_markers(self) -> None:
        arr = MarkerArray(markers=[Marker(action=Marker.DELETEALL)])
        stamp = self.get_clock().now().to_msg()

        def mk(ns, mid, mtype, x, y, rgb, scale, text=""):
            m = Marker(ns=ns, id=mid, type=mtype, action=Marker.ADD, text=text)
            m.header.frame_id, m.header.stamp = self.map_frame, stamp
            m.pose.position.x, m.pose.position.y, m.pose.position.z = x, y, 0.3 if text == "" else 1.2
            m.pose.orientation.w = 1.0
            m.scale.x = m.scale.y = m.scale.z = scale
            m.color.r, m.color.g, m.color.b, m.color.a = (*rgb, 0.9)
            return m
        i = 0
        for lm in self.mem.landmarks:
            rgb = LANDMARK_COLORS.get(lm.type, (0.0, 1.0, 1.0)) if lm.status == "CONFIRMED" else (0.5, 0.5, 0.5)
            arr.markers.append(mk("landmarks", i, Marker.CYLINDER, lm.pose.x, lm.pose.y, rgb, 0.4))
            arr.markers.append(mk("labels", i, Marker.TEXT_VIEW_FACING, lm.pose.x, lm.pose.y, (1.0, 1.0, 1.0), 0.25,
                                  f"{lm.id} {lm.type} ({lm.status})"))
            i += 1
        for s in self.mem.survivors:
            rgb = (0.0, 1.0, 0.0) if s.status == RESCUED else (1.0, 1.0, 0.0)
            arr.markers.append(mk("survivors", i, Marker.SPHERE, s.pose.x, s.pose.y, rgb, 0.45))
            arr.markers.append(mk("labels", i, Marker.TEXT_VIEW_FACING, s.pose.x, s.pose.y, (1.0, 1.0, 1.0), 0.25,
                                  f"{s.id} {s.status}"))
            i += 1
        for b in self.mem.blocked_regions:
            arr.markers.append(mk("blocked", i, Marker.CYLINDER, b["x"], b["y"], (1.0, 0.0, 0.0), 2 * b["radius_m"]))
            i += 1
        if len(self.mem.visited_poses) > 1:
            line = mk("route", i, Marker.LINE_STRIP, 0.0, 0.0, (0.6, 0.6, 1.0), 0.05)
            line.pose.position.z = 0.05
            line.points = [Point(x=v["x"], y=v["y"], z=0.0) for v in self.mem.visited_poses]
            arr.markers.append(line)
        self.pub_markers.publish(arr)

    def save(self) -> None:
        self.mem.save_atomic(self.memory_path)
        if self.latest_map is not None:
            save_map(self.latest_map, self.mem.artifacts["map_pgm"], self.mem.artifacts["map_yaml"])


def save_map(msg: OccupancyGrid, pgm_path: str, yaml_path: str) -> None:
    """map_server-compatible trinary PGM + YAML, written atomically."""
    info = msg.info
    grid = np.array(msg.data, dtype=np.int16).reshape(info.height, info.width)
    img = np.full(grid.shape, 205, dtype=np.uint8)
    img[(grid >= 0) & (grid <= 25)] = 254
    img[grid >= 65] = 0
    img = np.flipud(img)
    write_atomic(pgm_path, f"P5\n{info.width} {info.height}\n255\n".encode() + img.tobytes())
    o = info.origin.position
    write_atomic(yaml_path, (f"image: {os.path.basename(pgm_path)}\nmode: trinary\nresolution: {info.resolution}\n"
                             f"origin: [{o.x}, {o.y}, 0.0]\nnegate: 0\noccupied_thresh: 0.65\n"
                             f"free_thresh: 0.25\n").encode())


def main():
    rclpy.init()
    node = MemoryNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.mem.append_event("MEMORY_SHUTDOWN", "", "final save", node.now_sec())
        node.save()
        node.destroy_node()
        rclpy.try_shutdown()
