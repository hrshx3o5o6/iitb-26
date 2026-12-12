"""ResolveClue service: fetches landmark records from semantic memory, checks viewpoints on the live costmap."""
import math
import threading

import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from tf2_ros import Buffer, TransformException, TransformListener

from resq_interfaces.msg import MissionEvent
from resq_interfaces.srv import GetSemanticMemory, ResolveClue

from .resolver import LandmarkView, ResolverConfig, Room, resolve, search_viewpoints


def yaw_quat(yaw):
    return 0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2)


class ClueResolverNode(Node):
    def __init__(self):
        super().__init__("clue_resolver")
        p = self.declare_parameter
        self.map_frame = p("map_frame", "map").value
        self.base_frame = p("base_frame", "base_link").value
        self.cfg = ResolverConfig(
            landmark_types=tuple(p("landmark_types", ["RED_TANK", "BLUE_CONTAINER"]).value),
            default_near_radius_m=p("default_near_radius_m", 2.5).value,
            default_beside_radius_m=p("default_beside_radius_m", 1.5).value,
            min_landmark_confidence=p("min_landmark_confidence", 0.75).value,
            duplicate_merge_distance_m=p("ambiguity_distance_margin_m", 0.5).value,
            stale_after_sec=p("landmark_stale_after_sec", 600.0).value,
            viewpoint_count=p("viewpoint_count", 8).value,
            viewpoint_standoff_m=p("viewpoint_standoff_m", 1.2).value)
        self.free_cost_max = p("viewpoint_max_cost", 50).value
        self.rooms = [self._room(r) for r in p("rooms", [""]).value if r]
        self.costmap = None
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.client_group = MutuallyExclusiveCallbackGroup()
        self.memory = self.create_client(GetSemanticMemory, "/resq/memory/query", callback_group=self.client_group)
        self.pub_event = self.create_publisher(MissionEvent, "/resq/events", 20)
        self.create_subscription(OccupancyGrid, "/global_costmap/costmap", self.on_costmap, 1)
        self.create_service(ResolveClue, "/resq/resolve_clue", self.on_resolve, callback_group=ReentrantCallbackGroup())

    @staticmethod
    def _room(spec):
        name, *vals = [x.strip() for x in spec.split(",")]
        return Room(name, *map(float, vals))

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

    def fetch_landmarks(self, landmark_type, timeout=3.0):
        if not self.memory.wait_for_service(timeout_sec=timeout):
            raise RuntimeError("semantic memory query service unavailable")
        req = GetSemanticMemory.Request(entity_kind="LANDMARK", type_filter=landmark_type)
        done = threading.Event()
        future = self.memory.call_async(req)
        future.add_done_callback(lambda _: done.set())
        if not done.wait(timeout):
            raise RuntimeError("semantic memory query timed out")
        res = future.result()
        views = [LandmarkView(lm.landmark_id, lm.landmark_type, lm.pose.pose.position.x, lm.pose.pose.position.y,
                              lm.confidence, lm.status, lm.first_seen.sec + lm.first_seen.nanosec * 1e-9,
                              lm.last_seen.sec + lm.last_seen.nanosec * 1e-9, lm.created_revision)
                 for lm in res.landmarks]
        return views, res.revision

    def on_resolve(self, req, resp):
        c = req.clue
        clue = {"clue_id": c.clue_id, "source_survivor_id": c.source_survivor_id,
                "target_entity_type": c.target_entity_type, "landmark_type": c.landmark_type,
                "spatial_relation": c.spatial_relation, "search_radius_m": float(c.search_radius_m)}
        now = self.get_clock().now().nanoseconds * 1e-9
        try:
            landmarks, revision = self.fetch_landmarks(c.landmark_type)
        except RuntimeError as exc:
            resp.resolution_status, resp.reason = "PENDING_LANDMARK", str(exc)
            return resp
        res = resolve(clue, landmarks, now, self.cfg, self.rooms)
        resp.resolution_status, resp.reason = res.status, res.reason
        resp.candidate_landmark_ids = res.candidate_ids
        resp.confidence = float(res.confidence)
        resp.search_radius_m = float(res.radius_m)
        resp.memory_reference_revision = int(res.memory_reference_revision)
        resp.landmark_first_seen_sec = float(res.landmark_first_seen)
        if res.target is not None:
            resp.target_pose = self._pose(res.target[0], res.target[1], 0.0)
            robot = self._robot_xy() or res.target
            vps = search_viewpoints(res.target, robot, self.cfg, self.is_free)
            resp.search_goals = [self._pose(x, y, yaw) for x, y, yaw in vps]
            res.reason += f"; {len(vps)}/{self.cfg.viewpoint_count} viewpoints free on current costmap"
            resp.reason = res.reason
        ev = MissionEvent(event_type="CLUE_RESOLUTION", entity_id=c.clue_id,
                          detail=f"{res.status}: {res.reason} (memory revision now {revision})")
        ev.header.stamp = self.get_clock().now().to_msg()
        ev.header.frame_id = "clue_resolver"
        self.pub_event.publish(ev)
        self.get_logger().info(f"[CLUE] {c.clue_id} {res.status}: {res.reason}")
        return resp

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
    executor = MultiThreadedExecutor(num_threads=3)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
