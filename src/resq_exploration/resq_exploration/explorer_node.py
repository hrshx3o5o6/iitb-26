"""Frontier explorer: picks frontiers from the live SLAM map and sends them to Nav2."""
import math

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Float64MultiArray
from std_srvs.srv import SetBool
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from resq_interfaces.msg import MissionEvent, TraversabilityScores

from .frontier import Blacklist, FrontierConfig, GridInfo, find_frontiers, frontier_mask, world_to_cell

SOURCE = "explorer"


class ExplorerNode(Node):
    def __init__(self):
        super().__init__("frontier_explorer")
        p = self.declare_parameter
        self.map_frame = p("map_frame", "map").value
        self.base_frame = p("base_frame", "base_link").value
        self.cfg = FrontierConfig(
            min_frontier_size=p("min_frontier_size", 5).value,
            clearance_m=p("clearance_m", 0.35).value,
            min_goal_distance_m=p("min_goal_distance_m", 0.5).value,
            information_gain_weight=p("information_gain_weight", 1.0).value,
            distance_weight=p("distance_weight", 0.5).value,
            min_goal_separation_m=p("min_goal_separation_m", 0.8).value,
            goal_blacklist_sec=p("goal_blacklist_sec", 30.0).value)
        self.goal_timeout = p("goal_timeout_sec", 60.0).value
        self.empty_checks_to_finish = p("empty_checks_to_finish", 5).value
        self.ml_weight = p("ml_penalty_weight", 3.0).value
        self.ml_max_age = p("ml_max_age_sec", 2.0).value
        self.enabled = p("start_enabled", False).value
        self.blacklist = Blacklist(self.cfg.min_goal_separation_m, self.cfg.goal_blacklist_sec)
        self.map = None
        self.scores = None
        self.goal_handle = None
        self.goal_xy = None
        self.goal_sent_at = 0.0
        self.pending = False
        self.empty_checks = 0
        self.complete_reported = False
        self.focus = None
        self.focus_reported = False

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.nav = ActionClient(self, NavigateToPose, "navigate_to_pose")
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid, "/map", self.on_map, qos)
        self.create_subscription(TraversabilityScores, "/resq/traversability", self.on_scores, 5)
        self.create_subscription(Float64MultiArray, "/resq/exploration/focus", self.on_focus, qos)
        self.create_service(SetBool, "/resq/exploration/enable", self.on_enable)
        self.pub_event = self.create_publisher(MissionEvent, "/resq/events", 20)
        self.pub_markers = self.create_publisher(MarkerArray, "/resq/frontiers", 1)
        self.create_timer(1.0, self.step)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_map(self, msg):
        self.map = msg

    def on_scores(self, msg):
        self.scores = msg

    def on_focus(self, msg):
        """[x, y, radius] restricts frontier choice to that circle; an empty array clears it."""
        self.focus = tuple(msg.data) if len(msg.data) == 3 else None
        self.focus_reported = False
        self.empty_checks = 0
        self.get_logger().info("[EXPLORE] focus " + ("cleared" if self.focus is None else
                               "({:.2f}, {:.2f}) r={:.1f} m".format(*self.focus)))

    def on_enable(self, req, resp):
        if req.data != self.enabled:
            self.get_logger().info(f"[EXPLORE] {'enabled' if req.data else 'paused by mission manager'}")
        self.enabled = req.data
        if not req.data:
            # Do not cancel: the mission's own goal preempts ours in Nav2, and a cancel
            # racing that preemption would abort the mission goal instead.
            self.goal_handle, self.goal_xy, self.pending = None, None, False
        else:
            self.complete_reported = False
            self.empty_checks = 0
        resp.success, resp.message = True, "ok"
        return resp

    def cancel(self):
        if self.goal_handle is not None:
            self.goal_handle.cancel_goal_async()
        self.goal_handle, self.goal_xy, self.pending = None, None, False

    def robot_pose(self):
        try:
            tf = self.tf_buffer.lookup_transform(self.map_frame, self.base_frame, rclpy.time.Time())
        except TransformException:
            return None
        q = tf.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        return tf.transform.translation.x, tf.transform.translation.y, yaw

    def ml_penalty(self, robot):
        """Turn the classifier's per-action prediction into a soft penalty for goals in that direction."""
        s = self.scores
        if s is None or self.now() - (s.header.stamp.sec + s.header.stamp.nanosec * 1e-9) > self.ml_max_age:
            return None
        blocked = dict(zip(s.candidate_actions, s.blocked_probability))
        classes = dict(zip(s.candidate_actions, s.predicted_class))

        def penalty(gx, gy):
            bearing = math.atan2(gy - robot[1], gx - robot[0]) - robot[2]
            bearing = math.degrees(math.atan2(math.sin(bearing), math.cos(bearing)))
            if abs(bearing) > 60:
                return 0.0, ""
            action = "FORWARD" if abs(bearing) <= 20 else ("TURN_LEFT" if bearing > 0 else "TURN_RIGHT")
            pb = blocked.get(action, 0.0)
            return self.ml_weight * pb, f"ML {action}={classes.get(action)} p_blocked={pb:.2f}"
        return penalty

    def step(self):
        if not self.enabled or self.map is None or not self.nav.server_is_ready():
            return
        robot = self.robot_pose()
        if robot is None:
            return
        if self.goal_handle is not None or self.pending:
            self.check_active_goal()
            return
        info = self.map.info
        if abs(info.origin.orientation.z) > 1e-3:
            self.get_logger().error("rotated map origin not supported", throttle_duration_sec=30.0)
            return
        grid = np.array(self.map.data, dtype=np.int16).reshape(info.height, info.width)
        ginfo = GridInfo(info.resolution, info.origin.position.x, info.origin.position.y, info.width, info.height)
        frontiers = find_frontiers(grid, ginfo, robot[:2], self.cfg, self.blacklist, self.now(),
                                   self.ml_penalty(robot), self.focus)
        self.publish_markers(frontiers)
        if not frontiers:
            if find_frontiers(grid, ginfo, robot[:2], self.cfg, focus=self.focus):
                self.empty_checks = 0
                self.get_logger().info("[EXPLORE] all frontiers on failed-goal cooldown; waiting",
                                       throttle_duration_sec=10.0)
                return
            self.empty_checks += 1
            if self.focus is not None:
                if self.empty_checks >= self.empty_checks_to_finish and not self.focus_reported:
                    self.focus_reported = True
                    self.event("EXPLORATION_FOCUS_EXHAUSTED", "", "no reachable frontiers in focus region")
                return
            if self.empty_checks >= self.empty_checks_to_finish and not self.complete_reported:
                self.complete_reported = True
                self.event("EXPLORATION_COMPLETE", "", "no reachable frontiers remain")
            return
        self.empty_checks = 0
        best = frontiers[0]
        self.get_logger().info(f"[EXPLORE] {len(frontiers)} frontiers; chose ({best.goal_xy[0]:.2f}, "
                               f"{best.goal_xy[1]:.2f}) utility={best.utility:.2f} [{'; '.join(best.notes)}]")
        if any(n.startswith("ML") for f in frontiers for n in f.notes):
            ml_notes = [f"({f.goal_xy[0]:.1f},{f.goal_xy[1]:.1f}) {n}" for f in frontiers[:4] for n in f.notes
                        if n.startswith("ML")]
            self.event("EXPLORATION_DECISION", "", "chosen=({:.2f},{:.2f}); {}".format(*best.goal_xy, " | ".join(ml_notes)))
        self.send(best.goal_xy, robot)

    def send(self, xy, robot):
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = self.map_frame
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x, goal.pose.pose.position.y = xy
        yaw = math.atan2(xy[1] - robot[1], xy[0] - robot[0])
        goal.pose.pose.orientation.z, goal.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        self.goal_xy, self.goal_sent_at, self.pending = xy, self.now(), True
        self.nav.send_goal_async(goal).add_done_callback(lambda f: self.on_goal_response(f, xy))

    def on_goal_response(self, fut, xy):
        handle = fut.result()
        if self.goal_xy != xy:
            return
        self.pending = False
        if not handle.accepted:
            self.blacklist.add(*xy, self.now())
            self.goal_xy = None
            return
        self.goal_handle = handle
        handle.get_result_async().add_done_callback(lambda f: self.on_result(f, xy))

    def on_result(self, fut, xy):
        if self.goal_xy != xy:
            return
        status = fut.result().status
        if status != GoalStatus.STATUS_SUCCEEDED and self.enabled:
            self.blacklist.add(*xy, self.now())
            self.get_logger().warn(f"[EXPLORE] frontier ({xy[0]:.2f}, {xy[1]:.2f}) failed (status {status}); blacklisted")
        self.goal_handle, self.goal_xy = None, None

    def check_active_goal(self):
        if self.goal_xy is None:
            return
        if self.now() - self.goal_sent_at > self.goal_timeout:
            self.get_logger().warn("[EXPLORE] frontier goal timed out; blacklisting")
            self.blacklist.add(*self.goal_xy, self.now())
            self.cancel()
            return
        info = self.map.info
        ginfo = GridInfo(info.resolution, info.origin.position.x, info.origin.position.y, info.width, info.height)
        cell = world_to_cell(ginfo, *self.goal_xy)
        if cell is None:
            return
        grid = np.array(self.map.data, dtype=np.int16).reshape(info.height, info.width)
        r, c = cell
        win = frontier_mask(grid[max(0, r - 3):r + 4, max(0, c - 3):c + 4], self.cfg)
        if not win.any() and grid[r, c] >= 0:
            self.get_logger().info("[EXPLORE] goal area now mapped; selecting next frontier")
            self.cancel()

    def event(self, etype, entity, detail):
        msg = MissionEvent(event_type=etype, entity_id=entity, detail=detail)
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = SOURCE
        self.pub_event.publish(msg)
        self.get_logger().info(f"[EXPLORE] {etype} {detail}")

    def publish_markers(self, frontiers):
        arr = MarkerArray(markers=[Marker(action=Marker.DELETEALL)])
        for i, f in enumerate(frontiers[:20]):
            m = Marker(ns="frontiers", id=i, type=Marker.SPHERE, action=Marker.ADD)
            m.header.frame_id = self.map_frame
            m.pose.position.x, m.pose.position.y = f.goal_xy
            m.pose.orientation.w = 1.0
            m.scale.x = m.scale.y = m.scale.z = 0.25 if i else 0.4
            m.color.r, m.color.g, m.color.b, m.color.a = (1.0, 0.5, 0.0, 0.9) if i == 0 else (0.8, 0.8, 0.2, 0.6)
            arr.markers.append(m)
        self.pub_markers.publish(arr)


def main():
    rclpy.init()
    node = ExplorerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
