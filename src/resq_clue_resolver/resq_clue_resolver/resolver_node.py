"""ResolveClue service: fetches landmark records from semantic memory, checks viewpoints on the live costmap."""
import math

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from tf2_ros import Buffer, TransformException, TransformListener

from resq_interfaces.msg import BlockedRegionArray, MissionEvent
from resq_interfaces.srv import GetSemanticMemory, ResolveClue

from .resolver import (LANDMARK_TYPES, LandmarkView, ResolverConfig, enclosing_circle, rasterize_region, resolve,
                       search_viewpoints)
from .rooms import RoomConfig, find_room


def yaw_quat(yaw):
    return 0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2)


class ClueResolverNode(Node):
    def __init__(self):
        super().__init__("clue_resolver")
        p = self.declare_parameter
        self.map_frame = p("map_frame", "map").value
        self.base_frame = p("base_frame", "base_link").value
        self.cfg = ResolverConfig(
            landmark_types=tuple(p("landmark_types", list(LANDMARK_TYPES)).value),
            default_near_radius_m=p("default_near_radius_m", 2.5).value,
            default_beside_radius_m=p("default_beside_radius_m", 1.5).value,
            default_direction_radius_m=p("default_direction_radius_m", 3.0).value,
            direction_half_angle_deg=p("direction_half_angle_deg", 60.0).value,
            north_offset_deg=p("north_offset_deg", 0.0).value,
            viewpoint_min_separation_m=p("viewpoint_min_separation_m", 1.5).value,
            max_search_viewpoints=p("max_search_viewpoints", 3).value,
            min_landmark_confidence=p("min_landmark_confidence", 0.75).value,
            duplicate_merge_distance_m=p("ambiguity_distance_margin_m", 0.5).value,
            stale_after_sec=p("landmark_stale_after_sec", 600.0).value,
            viewpoint_count=p("viewpoint_count", 8).value,
            viewpoint_standoff_m=p("viewpoint_standoff_m", 1.2).value)
        self.free_cost_max = p("viewpoint_max_cost", 50).value
        self.seg_cfg = RoomConfig(doorway_max_width_m=p("doorway_max_width_m", 1.35).value)
        self.costmap = None
        self.map = None
        self.blocked = []
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        # The service callback holds the default group until it returns, so the memory reply and the
        # timeout timer it awaits must live in another group or they never run (deadlock).
        self.io_group = MutuallyExclusiveCallbackGroup()
        self.memory = self.create_client(GetSemanticMemory, "/resq/memory/query", callback_group=self.io_group)
        self.pub_event = self.create_publisher(MissionEvent, "/resq/events", 20)
        self.create_subscription(OccupancyGrid, "/global_costmap/costmap", self.on_costmap, 1)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid, "/map", self.on_map, latched)
        self.create_subscription(BlockedRegionArray, "/resq/memory/blocked_regions", self.on_blocked, latched)
        # Async callback on a single-threaded executor: awaiting the memory query yields to the
        # executor instead of blocking a thread (a MultiThreadedExecutor here idled at ~55% CPU).
        self.create_service(ResolveClue, "/resq/resolve_clue", self.on_resolve)

    def on_map(self, msg):
        self.map = msg

    def on_blocked(self, msg):
        self.blocked = list(msg.regions)

    def room_finder(self, x, y):
        m = self.map
        if m is None:
            return None, "no map yet"
        if abs(m.info.origin.orientation.z) > 1e-3:
            return None, "rotated map origin"
        grid = np.asarray(m.data, dtype=np.int8).reshape(m.info.height, m.info.width)
        return find_room(grid, m.info.resolution, m.info.origin.position.x, m.info.origin.position.y, (x, y),
                         self.seg_cfg)

    def on_costmap(self, msg):
        self.costmap = msg

    def is_free(self, x, y):
        cm = self.costmap
        if cm is None:
            return True  # no costmap yet: let Nav2 decide
        col = int((x - cm.info.origin.position.x) / cm.info.resolution)
        row = int((y - cm.info.origin.position.y) / cm.info.resolution)
        if not (0 <= col < cm.info.width and 0 <= row < cm.info.height):
            return False
        v = cm.data[row * cm.info.width + col]
        return 0 <= v < self.free_cost_max

    async def fetch_landmarks(self, landmark_type, timeout=3.0):
        if not self.memory.service_is_ready():
            raise RuntimeError("semantic memory query service unavailable")
        req = GetSemanticMemory.Request(entity_kind="LANDMARK", type_filter=landmark_type)
        future = self.memory.call_async(req)
        timer = self.create_timer(timeout, future.cancel, callback_group=self.io_group)
        try:
            res = await future
        finally:
            self.destroy_timer(timer)
        if res is None:
            raise RuntimeError("semantic memory query timed out")
        views = [LandmarkView(lm.landmark_id, lm.landmark_type, lm.pose.pose.position.x, lm.pose.pose.position.y,
                              lm.confidence, lm.status, lm.first_seen.sec + lm.first_seen.nanosec * 1e-9,
                              lm.last_seen.sec + lm.last_seen.nanosec * 1e-9, lm.created_revision,
                              (lm.first_observer.x, lm.first_observer.y) if lm.first_observer_valid else None)
                 for lm in res.landmarks]
        return views, res.revision

    async def on_resolve(self, req, resp):
        c = req.clue
        clue = {"clue_id": c.clue_id, "source_survivor_id": c.source_survivor_id,
                "target_entity_type": c.target_entity_type, "landmark_type": c.landmark_type,
                "spatial_relation": c.spatial_relation, "search_radius_m": float(c.search_radius_m)}
        now = self.get_clock().now().nanoseconds * 1e-9
        try:
            landmarks, revision = await self.fetch_landmarks(c.landmark_type)
        except RuntimeError as exc:
            resp.resolution_status, resp.reason = "PENDING_LANDMARK", str(exc)
            return resp
        res = resolve(clue, landmarks, now, self.cfg, self.room_finder)
        resp.resolution_status, resp.reason = res.status, res.reason
        resp.candidate_landmark_ids = res.candidate_ids
        resp.confidence = float(res.confidence)
        resp.search_radius_m = float(res.radius_m)
        resp.memory_reference_revision = int(res.memory_reference_revision)
        resp.landmark_first_seen_sec = float(res.landmark_first_seen)
        if res.target is not None:
            resp.target_pose = self._pose(res.target[0], res.target[1], 0.0)
            robot = self._robot_xy() or res.target
            if res.status == "REGION_READY":
                cells, ox, oy = rasterize_region(clue, res, self.cfg)
                fx, fy, fr = enclosing_circle(cells, ox, oy, 0.1, res)
                resp.region = self._region_grid(cells, ox, oy)
                resp.region_basis = res.basis
                resp.focus_center.x, resp.focus_center.y = float(fx), float(fy)
                resp.focus_radius_m = float(fr)
                in_region = lambda x, y: self._in_cells(cells, ox, oy, x, y)  # noqa: E731
            else:
                in_region = None
            vps = search_viewpoints(res.target, robot, self.cfg, self.is_free, in_region, self.is_blocked)
            resp.search_goals = [self._pose(x, y, yaw) for x, y, yaw in vps]
            res.reason += (f"; region: {res.basis}; {len(vps)}/{self.cfg.viewpoint_count} viewpoints "
                           "free on current costmap")
            resp.reason = res.reason
        ev = MissionEvent(event_type="CLUE_RESOLUTION", entity_id=c.clue_id,
                          detail=f"{res.status}: {res.reason} (memory revision now {revision})")
        ev.header.stamp = self.get_clock().now().to_msg()
        ev.header.frame_id = "clue_resolver"
        self.pub_event.publish(ev)
        self.get_logger().info(f"[CLUE] {c.clue_id} {res.status}: {res.reason}")
        return resp

    def is_blocked(self, x, y):
        return any(math.hypot(x - b.x, y - b.y) <= b.radius_m + 0.35 for b in self.blocked)

    @staticmethod
    def _in_cells(cells, ox, oy, x, y, res=0.1):
        c, r = int(math.floor((x - ox) / res)), int(math.floor((y - oy) / res))
        return 0 <= r < cells.shape[0] and 0 <= c < cells.shape[1] and bool(cells[r, c])

    def _region_grid(self, cells, ox, oy, res=0.1):
        g = OccupancyGrid()
        g.header.frame_id, g.header.stamp = self.map_frame, self.get_clock().now().to_msg()
        g.info.resolution, g.info.width, g.info.height = res, int(cells.shape[1]), int(cells.shape[0])
        g.info.origin.position.x, g.info.origin.position.y = float(ox), float(oy)
        g.info.origin.orientation.w = 1.0
        g.data = (cells.astype(np.int8) * 100).ravel().tolist()
        return g

    def _robot_xy(self):
        try:
            tf = self.tf_buffer.lookup_transform(self.map_frame, self.base_frame, rclpy.time.Time())
            return tf.transform.translation.x, tf.transform.translation.y
        except TransformException:
            return None

    def _pose(self, x, y, yaw):
        ps = PoseStamped()
        ps.header.frame_id = self.map_frame
        ps.header.stamp = self.get_clock().now().to_msg()
        ps.pose.position.x, ps.pose.position.y = float(x), float(y)
        (ps.pose.orientation.x, ps.pose.orientation.y,
         ps.pose.orientation.z, ps.pose.orientation.w) = yaw_quat(yaw)
        return ps


def main():
    rclpy.init()
    node = ClueResolverNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
