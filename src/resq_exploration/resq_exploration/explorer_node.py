"""Frontier explorer: picks frontiers from the live SLAM map and sends them to Nav2."""
import dataclasses
import json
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

from resq_interfaces.msg import BlockedRegionArray, MissionEvent, TraversabilityScores

from .coverage import CameraCoverage, CoverageConfig
from .frontier import (Blacklist, FrontierConfig, GridInfo, find_frontiers, frontier_mask, has_clearance,
                       world_to_cell)

SOURCE = "explorer"


class ExplorerNode(Node):
    # Class-level defaults: tests and the closed-loop simulator build the node with __new__ and skip __init__.
    stall_timeout_sec = 40.0     # a goal ends as failed if the robot moved less than stall_min_move_m in this time
    stall_min_move_m = 0.5
    _prog_key = None             # (goal_xy, goal_sent_at) the progress anchor belongs to
    _prog_xy = None
    _prog_t = 0.0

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
        self.stall_timeout_sec = p("stall_timeout_sec", 40.0).value
        self.stall_min_move_m = p("stall_min_move_m", 0.5).value
        self.empty_checks_to_finish = p("empty_checks_to_finish", 5).value
        self.ml_weight = p("ml_penalty_weight", 3.0).value
        self.ml_max_age = p("ml_max_age_sec", 2.0).value
        self.enabled = p("start_enabled", False).value
        self.max_frontier_failures = p("max_frontier_failures", 3).value
        self.view_wait_sec = p("view_wait_sec", 3.0).value
        # Rounds of forgiving given-up frontiers before reporting completion (each is a fresh set of failures).
        self.max_retry_rounds = p("given_up_retry_rounds", 1).value
        self.retry_delay_sec = p("given_up_retry_delay_sec", 45.0).value
        self.retry_rounds_done = 0
        self.retry_due = None
        self.coverage = CameraCoverage(CoverageConfig(
            hfov_rad=p("camera_hfov_rad", 1.2).value, person_range_m=p("person_range_m", 5.0).value,
            min_unseen_area_m2=p("min_unseen_area_m2", 0.5).value, min_view_gain_m2=p("min_view_gain_m2", 0.3).value,
            max_view_attempts=p("max_view_attempts", 3).value))
        # Frontier goals and camera-view goals fail for different reasons: a view goal that failed must not count
        # towards giving up a frontier next to it.
        self.blacklist = Blacklist(self.cfg.min_goal_separation_m, self.cfg.goal_blacklist_sec)
        self.view_blacklist = Blacklist(self.cfg.min_goal_separation_m, self.cfg.goal_blacklist_sec)
        self.map = None
        self.grid = None
        self.ginfo = None
        self.goal_kind = None        # FRONTIER | VIEW
        self.view_goal = None
        self.view_arrived = None
        self.coverage_dirty = False
        self.scores = None
        self.goal_handle = None
        self.goal_xy = None
        self.goal_sent_at = 0.0
        self.pending = False
        self.empty_checks = 0
        self.complete_reported = False
        self.focus = None
        self.view_focus = None
        self.blocked = []
        self.skipped = {}
        self.given_up = []
        self.focus_reported = False

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.nav = ActionClient(self, NavigateToPose, "navigate_to_pose")
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid, "/map", self.on_map, qos)
        self.create_subscription(TraversabilityScores, "/resq/traversability", self.on_scores, 5)
        self.create_subscription(Float64MultiArray, "/resq/exploration/focus", self.on_focus, qos)
        self.create_subscription(PoseStamped, "/resq/perception/views", self.on_view, 20)
        self.create_subscription(BlockedRegionArray, "/resq/memory/blocked_regions", self.on_blocked, qos)
        self.create_service(SetBool, "/resq/exploration/enable", self.on_enable)
        self.pub_event = self.create_publisher(MissionEvent, "/resq/events", 20)
        self.pub_markers = self.create_publisher(MarkerArray, "/resq/frontiers", 1)
        self.pub_coverage = self.create_publisher(OccupancyGrid, "/resq/exploration/coverage", qos)
        self.create_timer(1.0, self.step)
        self.create_timer(2.0, self.publish_coverage)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_map(self, msg):
        self.map = msg
        info = msg.info
        if abs(info.origin.orientation.z) > 1e-3:
            self.grid = None
            self.get_logger().error("rotated map origin not supported", throttle_duration_sec=30.0)
            return
        self.grid = np.asarray(msg.data, dtype=np.int8).reshape(info.height, info.width)
        self.ginfo = GridInfo(info.resolution, info.origin.position.x, info.origin.position.y, info.width, info.height)
        self.coverage.on_map(self.grid, self.ginfo, self.now())
        self.coverage_dirty = True

    def on_blocked(self, msg):
        self.blocked = [(r.x, r.y, r.radius_m) for r in msg.regions]

    def on_view(self, msg):
        """Perception searched a frame for people from this camera pose."""
        q = msg.pose.orientation
        yaw = 2 * math.atan2(q.z, q.w)
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.coverage.add_view(msg.pose.position.x, msg.pose.position.y, yaw, stamp, self.grid, self.ginfo)
        self.coverage_dirty = True

    def on_scores(self, msg):
        self.scores = msg

    def on_focus(self, msg):
        """[x, y, frontier_radius(, view_radius)] restricts the search to those circles; an empty array clears it."""
        d = tuple(msg.data)
        self.focus = d[:3] if len(d) in (3, 4) else None
        self.view_focus = (d[0], d[1], d[3] if len(d) == 4 else d[2]) if self.focus else None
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
            self.goal_kind, self.view_goal, self.view_arrived = None, None, None
        else:
            self.complete_reported = False
            self.empty_checks = 0
        resp.success, resp.message = True, "ok"
        return resp

    def cancel(self):
        if self.goal_handle is not None:
            self.goal_handle.cancel_goal_async()
        self.goal_handle, self.goal_xy, self.pending = None, None, False
        self.goal_kind, self.view_goal, self.view_arrived = None, None, None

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

    def usable_frontiers(self, robot, honour_cooldown, focus="current"):
        """Frontiers worth a goal: not given up after repeated failures, reachable from the robot (unmapped cells
        count as passable, see CameraCoverage.frontier_reach) and, inside find_frontiers, opening into unknown area
        a person or the robot could occupy. With ``honour_cooldown`` also records what was skipped and why."""
        skipped = {}
        focus = self.focus if focus == "current" else focus
        ctx = self.coverage.frontier_reach(self.grid, self.ginfo, robot[:2])
        far = None if ctx is None else ctx[1]
        if honour_cooldown:
            fs = find_frontiers(self.grid, self.ginfo, robot[:2], self.cfg, self.blacklist, self.now(),
                                self.ml_penalty(robot), focus, self.blocked, skipped, far, self.blacklist)
        else:
            fs = find_frontiers(self.grid, self.ginfo, robot[:2], self.cfg, focus=focus, skipped=skipped, far_free=far,
                                avoid=self.blacklist)
        fs, unreachable = self.coverage.reachable_goals(self.grid, self.ginfo, robot[:2], fs, ctx)
        given = [f for f in fs if self.blacklist.failures(*f.goal_xy) >= self.max_frontier_failures]
        fs = [f for f in fs if f not in given]
        self.given_up = given
        if honour_cooldown:
            self.skipped = {**skipped, "unreachable": len(unreachable), "given up": len(given)}
        return fs

    def open_frontiers(self, robot):
        """Every reachable frontier that opens onto a worthwhile unknown area, whether or not it is a usable goal
        right now (robot standing at it, failed before, on cooldown): the published coverage marks these so that a
        region with a place left to explore is never reported viewed."""
        cfg = dataclasses.replace(self.cfg, min_goal_distance_m=0.0)
        ctx = self.coverage.frontier_reach(self.grid, self.ginfo, robot[:2])
        fs = find_frontiers(self.grid, self.ginfo, robot[:2], cfg, far_free=None if ctx is None else ctx[1])
        return self.coverage.reachable_goals(self.grid, self.ginfo, robot[:2], fs, ctx)[0]

    def step(self):
        if not self.enabled or self.grid is None or not self.nav.server_is_ready():
            return
        robot = self.robot_pose()
        if robot is None:
            return
        if self.view_arrived is not None:
            self.finish_view_wait()
            return
        if self.goal_handle is not None or self.pending:
            self.check_active_goal()
            return
        frontiers = self.usable_frontiers(robot, True)
        self.publish_markers(frontiers)
        if not frontiers:
            if self.coverage.views > 0:
                goal = self.coverage.plan_view(self.grid, self.ginfo, robot[:2], self.view_focus, self.view_blacklist,
                                               self.now())
                if goal is not None:
                    self.empty_checks = 0
                    self.send_view(goal, robot)
                    return
            waiting = self.usable_frontiers(robot, False)
            self.skipped["given up"] = len(self.given_up)   # this call also sees the ones still on cooldown
            if waiting:
                self.empty_checks = 0
                self.get_logger().info("[EXPLORE] all frontiers on failed-goal cooldown; waiting",
                                       throttle_duration_sec=10.0)
                return
            text, known = self.coverage.summarize(self.grid, self.ginfo, robot[:2], self.view_focus)
            if self.coverage.views > 0 and not known:
                # No coverage statistics (for example the robot is momentarily off navigable space): not a reason
                # to declare exploration finished.
                self.empty_checks = 0
                self.get_logger().info(f"[EXPLORE] nothing to explore but {text}; waiting", throttle_duration_sec=10.0)
                return
            self.empty_checks += 1
            if self.empty_checks < self.empty_checks_to_finish:
                return
            if self.focus is None and self.given_up and self.retry_rounds_done < self.max_retry_rounds:
                # Failures also come from load and TF delays: after a pause give every given-up place a fresh set
                # of tries before calling the exploration finished. Bounded, so it still terminates.
                if self.retry_due is None:
                    self.retry_due = self.now() + self.retry_delay_sec
                if self.now() < self.retry_due:
                    return
                self.retry_due = None
                self.retry_rounds_done += 1
                for f in self.given_up:
                    self.blacklist.forgive(*f.goal_xy)
                self.empty_checks = 0
                self.get_logger().info(f"[EXPLORE] retrying {len(self.given_up)} given-up frontiers "
                                       f"(round {self.retry_rounds_done}/{self.max_retry_rounds})")
                return
            skipped = ", ".join(f"{n} {why}" for why, n in self.skipped.items() if n)
            detail = "no usable frontier" + (f" (skipped: {skipped})" if skipped else "") + "; " + text
            if self.focus is not None:
                if not self.focus_reported:
                    self.focus_reported = True
                    self.event("EXPLORATION_FOCUS_EXHAUSTED", "", detail)
            elif not self.complete_reported:
                self.complete_reported = True
                self.event("EXPLORATION_COMPLETE", "", detail)
            return
        self.empty_checks = 0
        best = frontiers[0]
        self.get_logger().info(f"[EXPLORE] {len(frontiers)} frontiers; chose ({best.goal_xy[0]:.2f}, "
                               f"{best.goal_xy[1]:.2f}) utility={best.utility:.2f} [{'; '.join(best.notes)}]")
        if any(n.startswith("ML") for f in frontiers for n in f.notes):
            ml_notes = [f"({f.goal_xy[0]:.1f},{f.goal_xy[1]:.1f}) {n}" for f in frontiers[:4] for n in f.notes
                        if n.startswith("ML")]
            self.event("EXPLORATION_DECISION", "", "chosen=({:.2f},{:.2f}); {}".format(*best.goal_xy, " | ".join(ml_notes)))
        self.goal_kind = "FRONTIER"
        self.send(best.goal_xy, robot)

    def send_view(self, goal, robot):
        self.goal_kind, self.view_goal = "VIEW", goal
        self.event("VIEW_GOAL", "", json.dumps({"x": round(goal.x, 2), "y": round(goal.y, 2),
                                                "yaw": round(goal.yaw, 2), "gain_m2": round(goal.gain_m2, 2)}))
        self.send((goal.x, goal.y), robot, goal.yaw)

    def finish_view_wait(self):
        """At a view goal: let a frame be processed from here before driving off."""
        if self.coverage.last_view_stamp > self.view_arrived or self.now() - self.view_arrived > self.view_wait_sec:
            goal = self.view_goal
            self.goal_kind, self.view_goal, self.view_arrived = None, None, None
            self.coverage.record_attempt(goal)

    def failed_here(self, xy, reason, blacklist=None):
        """Second failure at one place: tell memory, which publishes the active blocked regions."""
        if (blacklist or self.blacklist).failures(*xy) == 2:
            self.event("ROUTE_BLOCKED", "", json.dumps({"x": round(xy[0], 2), "y": round(xy[1], 2),
                                                        "radius_m": 0.5, "reason": reason}))

    def view_done(self, failed):
        goal = self.view_goal
        if failed:
            self.view_blacklist.add(goal.x, goal.y, self.now())
            self.failed_here((goal.x, goal.y), "view goal failed twice", self.view_blacklist)
            self.coverage.record_attempt(goal)
        self.goal_kind, self.view_goal = None, None

    def send(self, xy, robot, yaw=None):
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = self.map_frame
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x, goal.pose.pose.position.y = xy
        if yaw is None:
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
            self.goal_xy = None
            if self.goal_kind == "VIEW":
                self.view_done(failed=True)
            else:
                self.blacklist.add(*xy, self.now())
                self.failed_here(xy, "frontier goal rejected twice")
            return
        self.goal_handle = handle
        handle.get_result_async().add_done_callback(lambda f: self.on_result(f, xy))

    def on_result(self, fut, xy):
        if self.goal_xy != xy:
            return
        status = fut.result().status
        ok = status == GoalStatus.STATUS_SUCCEEDED
        kind = self.goal_kind
        self.goal_handle, self.goal_xy = None, None
        if not self.enabled:
            return
        if kind == "VIEW":
            if ok:
                self.view_arrived = self.now()
            else:
                self.get_logger().warn(f"[EXPLORE] view goal ({xy[0]:.2f}, {xy[1]:.2f}) failed (status {status})")
                self.view_done(failed=True)
        elif ok:
            self.blacklist.reached(*xy, self.now())
        else:
            self.blacklist.add(*xy, self.now())
            self.failed_here(xy, f"Nav2 failed twice (status {status})")
            self.get_logger().warn(f"[EXPLORE] frontier ({xy[0]:.2f}, {xy[1]:.2f}) failed (status {status}); blacklisted")

    def fail_goal(self, why):
        """Give up the active goal as a failure (timeout or no progress): cooldown, blocked-region report, cancel."""
        self.get_logger().warn(f"[EXPLORE] {self.goal_kind or 'frontier'} goal timed out: {why}; blacklisting")
        was_view = self.goal_kind == "VIEW"
        bl = self.view_blacklist if was_view else self.blacklist
        bl.add(*self.goal_xy, self.now())
        self.failed_here(self.goal_xy, "goal timed out twice", bl)
        if was_view:
            self.coverage.record_attempt(self.view_goal)
        self.cancel()

    def stalled(self):
        """True if the robot has moved less than stall_min_move_m for stall_timeout_sec on this goal.

        The anchor is per goal (goal_xy, goal_sent_at) and moves on whenever the robot has covered the distance."""
        robot = self.robot_pose()
        if robot is None:
            return False
        key, now = (self.goal_xy, self.goal_sent_at), self.now()
        if key != self._prog_key or self._prog_xy is None:
            self._prog_key, self._prog_xy, self._prog_t = key, robot[:2], now
            return False
        if math.hypot(robot[0] - self._prog_xy[0], robot[1] - self._prog_xy[1]) >= self.stall_min_move_m:
            self._prog_xy, self._prog_t = robot[:2], now
            return False
        return now - self._prog_t > self.stall_timeout_sec

    def check_active_goal(self):
        if self.goal_xy is None:
            return
        if self.now() - self.goal_sent_at > self.goal_timeout:
            self.fail_goal(f"{self.goal_timeout:g} s")
            return
        if self.stalled():
            self.fail_goal(f"no progress, under {self.stall_min_move_m:g} m moved in {self.stall_timeout_sec:g} s")
            return
        if self.goal_kind == "VIEW":
            r, c = self.view_goal.cells
            if self.coverage.seen[r, c].mean() >= 0.8:
                self.get_logger().info("[EXPLORE] view goal cells now seen; selecting next goal")
                self.cancel()
            return
        cell = world_to_cell(self.ginfo, *self.goal_xy)
        if cell is None:
            return
        grid = self.grid
        r, c = cell
        radius_cells = max(1, int(math.ceil(self.cfg.clearance_m / self.ginfo.resolution)))
        if not has_clearance(grid, r, c, radius_cells, self.cfg.occupied_threshold):
            # The newest map shows an obstacle where the goal was thought to be clear (an unmapped edge appeared).
            # An arrival record, not a failure: a repeat at the same place counts as one, so this is bounded.
            self.get_logger().info(f"[EXPLORE] frontier goal ({self.goal_xy[0]:.2f}, {self.goal_xy[1]:.2f}) no longer has "
                                   f"{self.cfg.clearance_m:g} m clearance on the map; selecting next frontier")
            self.blacklist.reached(*self.goal_xy, self.now())
            self.cancel()
            return
        win = frontier_mask(grid[max(0, r - 3):r + 4, max(0, c - 3):c + 4], self.cfg)
        if not win.any() and grid[r, c] >= 0:
            self.get_logger().info("[EXPLORE] goal area now mapped; selecting next frontier")
            self.cancel()

    def publish_coverage(self):
        """Classify the map against the camera and publish it, whether or not exploration is enabled."""
        robot = self.robot_pose()
        if self.grid is None or robot is None or not self.coverage_dirty:
            return
        self.coverage_dirty = False
        out, _ = self.coverage.classify(self.grid, self.ginfo, robot[:2], self.open_frontiers(robot))
        msg = OccupancyGrid()
        msg.header.frame_id, msg.header.stamp = self.map_frame, self.get_clock().now().to_msg()
        msg.info = self.map.info
        msg.data = out.ravel().tolist()
        self.pub_coverage.publish(msg)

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
