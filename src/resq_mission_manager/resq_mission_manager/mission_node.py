"""Executes MissionLogic actions against Nav2, memory, resolver and rescue adapter. Never blocks."""
import json
import math

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose, Spin
from nav2_msgs.srv import ClearEntireCostmap
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from nav_msgs.msg import OccupancyGrid
from std_msgs.msg import Float64MultiArray, String
from std_srvs.srv import SetBool, Trigger
from tf2_ros import Buffer, TransformException, TransformListener

from resq_interfaces.msg import LandmarkRecord, MissionEvent, RescueClue, SurvivorRecord
from resq_interfaces.srv import ConfirmRescue, ResolveClue, UpdateRecordStatus

from .fsm import MissionConfig, MissionLogic, State
from .region import CoverageView, RegionMask

SOURCE = "mission_manager"


def sec(t) -> float:
    return t.sec + t.nanosec * 1e-9


class MissionNode(Node):
    sent_token = 0  # token of the newest goal sent to Nav2

    def __init__(self):
        super().__init__("mission_manager")
        p = self.declare_parameter
        self.map_frame = p("map_frame", "map").value
        self.base_frame = p("base_frame", "base_link").value
        self.cfg = MissionConfig(
            mission_timeout_sec=p("mission_timeout_sec", 600.0).value,
            return_buffer_sec=p("return_buffer_sec", 90.0).value,
            return_speed_mps=p("return_speed_mps", 0.14).value,
            base_x=p("base_x", 0.0).value, base_y=p("base_y", 0.0).value, base_yaw=p("base_yaw", 0.0).value,
            target_rescues=p("target_rescues", 2).value,
            approach_standoff_m=p("approach_standoff_m", 0.7).value,
            assistance_radius_m=p("assistance_radius_m", 1.0).value,
            max_nav_retries=p("max_nav_retries", 2).value,
            max_confirmation_attempts=p("max_confirmation_attempts", 2).value,
            verify_timeout_sec=p("verify_timeout_sec", 6.0).value,
            max_local_searches=p("max_local_searches", 1).value,
            max_approach_cycles=p("max_approach_cycles", 2).value,
            clue_focus_margin_m=p("clue_focus_margin_m", 1.5).value,
            clue_focus_timeout_sec=p("clue_focus_timeout_sec", 180.0).value,
            clue_spin_viewpoints=p("clue_spin_viewpoints", 8).value,
            viewed_max_open_m2=p("viewed_max_open_m2", 0.5).value,
            viewed_min_seen_share=p("viewed_min_seen_share", 0.6).value,
            landmark_reresolve_sec=p("landmark_retry_period_sec", 5.0).value,
            service_reply_timeout_sec=p("service_reply_timeout_sec", 15.0).value,
            person_evidence_max_age_sec=p("person_evidence_max_age_sec", 10.0).value,
            max_contrary_count=p("max_contrary_count", 3).value)
        self.logic = MissionLogic(self.cfg)
        self.started = False
        self.goal_handle = None
        self.active_client = None
        self.cancelled_upto = 0  # goals with token <= this were cancelled by the mission (e.g. abort)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.nav = ActionClient(self, NavigateToPose, "navigate_to_pose")
        self.spin_client = ActionClient(self, Spin, "spin")
        self.cli_explore = self.create_client(SetBool, "/resq/exploration/enable")
        self.cli_confirm = self.create_client(ConfirmRescue, "/resq/confirm_rescue")
        self.cli_resolve = self.create_client(ResolveClue, "/resq/resolve_clue")
        self.cli_status = self.create_client(UpdateRecordStatus, "/resq/memory/update_status")
        self.cli_save = self.create_client(Trigger, "/resq/memory/save")
        self.cli_nav_active = self.create_client(Trigger, "/lifecycle_manager_navigation/is_active")
        self.nav_active = False
        self.nav_active_pending = False
        self.nav_active_sent = 0.0
        self.cli_clear = [self.create_client(ClearEntireCostmap, n) for n in (
            "/global_costmap/clear_entirely_global_costmap", "/local_costmap/clear_entirely_local_costmap")]
        self.pub_event = self.create_publisher(MissionEvent, "/resq/events", 50)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        self.pub_focus = self.create_publisher(Float64MultiArray, "/resq/exploration/focus", latched)
        self.pub_state = self.create_publisher(String, "/resq/mission_state", 10)
        self.create_subscription(OccupancyGrid, "/resq/exploration/coverage", self.on_coverage, latched)
        self.create_subscription(SurvivorRecord, "/resq/memory/survivors", self.on_survivor, 50)
        self.create_subscription(LandmarkRecord, "/resq/memory/landmarks", self.on_landmark, 50)
        self.create_subscription(RescueClue, "/resq/clues", self.on_clue, 10)
        self.create_subscription(MissionEvent, "/resq/events", self.on_event, 100)
        self.create_timer(1.0, self.on_tick)

    # ---------------- helpers ----------------
    def now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def robot_xy(self):
        try:
            tf = self.tf_buffer.lookup_transform(self.map_frame, self.base_frame, rclpy.time.Time())
            return tf.transform.translation.x, tf.transform.translation.y
        except TransformException:
            return None

    def xy(self):
        return self.robot_xy() or (math.nan, math.nan)

    def run(self, actions) -> None:
        for a in actions:
            getattr(self, f"do_{a.kind.lower()}")(a.data)

    # ---------------- inputs ----------------
    def on_tick(self) -> None:
        if not self.started:
            self.poll_nav_active()
            missing = [name for name, ok in (("nav2_active", self.nav_active),
                                             ("navigate_to_pose", self.nav.server_is_ready()),
                                             ("map->base TF", self.robot_xy() is not None),
                                             ("explorer", self.cli_explore.service_is_ready())) if not ok]
            if not missing:
                self.started = True
                self.get_logger().info("[MISSION] Exploration started (no prior map)")
                self.run(self.logic.start(self.now()))
            else:
                self.get_logger().info(f"[MISSION] waiting for: {', '.join(missing)}", throttle_duration_sec=10.0)
            return
        self.run(self.logic.tick(self.now(), self.xy()))
        self.pub_state.publish(String(data=self.logic.state.value))

    def poll_nav_active(self) -> None:
        # The action server is advertised before Nav2's lifecycle nodes are active;
        # goals sent in that window are rejected.
        if self.nav_active or not self.cli_nav_active.service_is_ready():
            return
        if self.nav_active_pending and self.now() - self.nav_active_sent < 3.0:
            return
        # A request sent right after discovery can lose its reply (demo_008 waited 5 h on one); re-ask.
        self.nav_active_pending = True
        self.nav_active_sent = self.now()

        def done(fut):
            self.nav_active_pending = False
            self.nav_active = self.nav_active or bool(fut.result() and fut.result().success)
        self.cli_nav_active.call_async(Trigger.Request()).add_done_callback(done)

    def on_survivor(self, msg: SurvivorRecord) -> None:
        if not self.started:
            return
        rec = {"id": msg.survivor_id, "x": msg.pose.pose.position.x, "y": msg.pose.pose.position.y,
               "status": msg.status, "last_seen": sec(msg.last_seen),
               "last_close_seen": sec(msg.last_close_seen), "contrary_count": int(msg.contrary_count)}
        self.run(self.logic.on_survivor(rec, self.now(), self.xy()))

    def on_coverage(self, msg: OccupancyGrid) -> None:
        i = msg.info
        self.logic.coverage = CoverageView(np.asarray(msg.data, dtype=np.int8).reshape(i.height, i.width),
                                           i.resolution, i.origin.position.x, i.origin.position.y)

    def on_landmark(self, msg: LandmarkRecord) -> None:
        if self.started and msg.status == LandmarkRecord.CONFIRMED:
            self.run(self.logic.on_landmark_update(self.now(), msg.landmark_type, msg.landmark_id))

    def on_clue(self, msg: RescueClue) -> None:
        clue = {"clue_id": msg.clue_id, "source_survivor_id": msg.source_survivor_id,
                "target_entity_type": msg.target_entity_type, "landmark_type": msg.landmark_type,
                "spatial_relation": msg.spatial_relation, "search_radius_m": msg.search_radius_m,
                "received_at": sec(msg.received_at)}
        self.get_logger().info(f"[CLUE] Received: {msg.spatial_relation} {msg.landmark_type}")
        self.run(self.logic.on_clue(clue, self.now()))

    def on_event(self, msg: MissionEvent) -> None:
        if msg.event_type == "EXPLORATION_COMPLETE" and self.started:
            self.run(self.logic.on_exploration_complete(self.now(), self.xy()))
        elif msg.event_type == "EXPLORATION_FOCUS_EXHAUSTED" and self.started:
            self.run(self.logic.on_focus_exhausted(self.now(), self.xy()))

    # ---------------- actions ----------------
    def do_event(self, d) -> None:
        msg = MissionEvent(event_type=d["type"], entity_id=d["entity"], detail=d["detail"])
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = SOURCE
        self.pub_event.publish(msg)
        self.get_logger().info(f"[MISSION] {d['type']} {d['entity']} {d['detail']}")

    def do_start_exploration(self, _) -> None:
        self.cli_explore.call_async(SetBool.Request(data=True))

    def do_set_exploration_focus(self, d) -> None:
        self.pub_focus.publish(Float64MultiArray(
            data=[d["x"], d["y"], d["radius"], d.get("view_radius", d["radius"])] if d else []))

    def do_stop_exploration(self, _) -> None:
        self.cli_explore.call_async(SetBool.Request(data=False))

    def do_cancel_navigation(self, _) -> None:
        # Also covers a goal whose acceptance is still in flight: it is cancelled when it arrives.
        self.cancelled_upto = self.logic.nav_token
        self._cancel_handle()

    def _cancel_handle(self) -> None:
        if self.goal_handle is not None:
            self.goal_handle.cancel_goal_async()
            self.goal_handle = None

    def do_clear_costmaps(self, _) -> None:
        for c in self.cli_clear:
            if c.service_is_ready():
                c.call_async(ClearEntireCostmap.Request())

    def do_navigate(self, d) -> None:
        if not all(math.isfinite(v) for v in (d["x"], d["y"], d["yaw"])):
            self.get_logger().error(f"[NAV] {d['purpose']} goal not finite ({d['x']}, {d['y']}): robot pose "
                                    "unavailable; reporting failure instead of sending it")
            self.run(self.logic.on_nav_result(d["token"], False, self.now(), self.xy()))
            return
        self._cancel_handle()
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = self.map_frame
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x, goal.pose.pose.position.y = float(d["x"]), float(d["y"])
        goal.pose.pose.orientation.z, goal.pose.pose.orientation.w = math.sin(d["yaw"] / 2), math.cos(d["yaw"] / 2)
        self.get_logger().info(f"[NAV] {d['purpose']} goal ({d['x']:.2f}, {d['y']:.2f}) ref={d['ref']}")
        self._send(self.nav, goal, d["token"])

    def do_spin(self, d) -> None:
        self._cancel_handle()
        goal = Spin.Goal(target_yaw=float(d["angle"]), time_allowance=Duration(sec=60))
        self.get_logger().info(f"[NAV] {d['purpose']}: rotating in place to look for survivors")
        self._send(self.spin_client, goal, d["token"])

    def _send(self, client, goal, token) -> None:
        if not client.server_is_ready():
            self.get_logger().error("[NAV] action server not ready")
            self.run(self.logic.on_nav_result(token, False, self.now(), self.xy()))
            return
        self.active_client = client
        self.sent_token = token
        fut = client.send_goal_async(goal)
        fut.add_done_callback(lambda f: self._on_goal_response(f, token, client))

    def _on_goal_response(self, fut, token, client) -> None:
        handle = fut.result()
        if not handle.accepted:
            self.get_logger().warn("[NAV] goal rejected")
            self.run(self.logic.on_nav_result(token, False, self.now(), self.xy()))
            return
        dead = token <= self.cancelled_upto
        if token != self.logic.nav_token or dead:
            # Superseded while in flight. A newer goal on the same server preempts it (cancelling there
            # races Nav2's preemption and can abort the new goal); a stale goal on the other server
            # (Spin vs NavigateToPose), or the current goal after the mission cancelled navigation,
            # would keep driving the base, so cancel those.
            # A goal the mission cancelled and replaced with nothing (token is still the newest one sent, e.g. a
            # return goal interrupted by a clue) must be cancelled here too: no newer goal will preempt it.
            if client is not self.active_client or (dead and token >= self.sent_token):
                handle.cancel_goal_async()
            return
        self.goal_handle = handle
        handle.get_result_async().add_done_callback(lambda f: self._on_result(f, token))

    def _on_result(self, fut, token) -> None:
        if token == self.logic.nav_token:
            self.goal_handle = None
        ok = fut.result().status == GoalStatus.STATUS_SUCCEEDED
        self.run(self.logic.on_nav_result(token, ok, self.now(), self.xy()))

    def do_request_confirmation(self, d) -> None:
        req = ConfirmRescue.Request(survivor_id=d["id"])
        req.survivor_position.x, req.survivor_position.y = float(d["x"]), float(d["y"])
        self.get_logger().info(f"[RESCUE] Confirmation requested for {d['id']}")
        self.cli_confirm.call_async(req).add_done_callback(lambda f: self._on_confirm(f, d["id"], d.get("token")))

    def _on_confirm(self, fut, sid, token=None) -> None:
        r = fut.result()
        self.run(self.logic.on_confirmation(sid, r.confirmed, r.confirmation_id, r.reason, self.now(), self.xy(),
                                            token))

    def do_resolve_clue(self, d) -> None:
        c = d["clue"]
        req = ResolveClue.Request()
        req.clue = RescueClue(clue_id=c["clue_id"], source_survivor_id=c["source_survivor_id"],
                              target_entity_type=c["target_entity_type"], landmark_type=c["landmark_type"],
                              spatial_relation=c["spatial_relation"], search_radius_m=float(c["search_radius_m"]))
        token = d.get("token")
        self.cli_resolve.call_async(req).add_done_callback(lambda f: self._on_resolution(f, token))

    def _on_resolution(self, fut, token=None) -> None:
        r = fut.result()
        q = lambda p: 2 * math.atan2(p.pose.orientation.z, p.pose.orientation.w)  # noqa: E731
        res = {"status": r.resolution_status, "reason": r.reason, "candidate_ids": list(r.candidate_landmark_ids),
               "target": (r.target_pose.pose.position.x, r.target_pose.pose.position.y),
               "radius": r.search_radius_m,
               "search_goals": [(g.pose.position.x, g.pose.position.y, q(g)) for g in r.search_goals],
               "memory_reference_revision": r.memory_reference_revision,
               "landmark_first_seen": r.landmark_first_seen_sec, "token": token,
               "basis": r.region_basis, "focus": (r.focus_center.x, r.focus_center.y, float(r.focus_radius_m))}
        if r.resolution_status == "REGION_READY":
            g = r.region
            res["region"] = RegionMask(g.info.resolution, g.info.origin.position.x, g.info.origin.position.y,
                                       np.asarray(g.data, dtype=np.int8).reshape(g.info.height, g.info.width) > 50)
        if r.resolution_status == "REGION_READY":
            self.get_logger().info(f"[MEMORY] Landmark {res['candidate_ids'][0]} retrieved; first seen "
                                   f"t={r.landmark_first_seen_sec:.1f}s (revision {r.memory_reference_revision})")
        self.run(self.logic.on_clue_resolution(res, self.now(), self.xy()))

    def do_set_survivor_status(self, d) -> None:
        self.cli_status.call_async(UpdateRecordStatus.Request(record_kind="SURVIVOR", record_id=d["id"], status=d["status"]))

    def do_set_clue_status(self, d) -> None:
        self.cli_status.call_async(UpdateRecordStatus.Request(record_kind="CLUE", record_id=d["id"],
                                                              status=d["status"], detail=d.get("reason", "")))

    def do_save(self, _) -> None:
        self.cli_save.call_async(Trigger.Request())

    def coverage_summary(self):
        return self.logic.coverage_summary()

    def do_summary(self, _) -> None:
        lg = self.logic
        robot = self.robot_xy()
        summary = {
            "final_state": lg.state.value,
            "target_rescues": self.cfg.target_rescues,
            "camera_coverage": self.coverage_summary(),
            "elapsed_sec": round(self.now() - (lg.start_time or self.now()), 1),
            "confirmed_rescues": lg.rescued,
            "survivors_handled": sorted(lg.handled),
            "navigation": lg.nav_stats,
            "return_reason": lg.return_reason,
            "returned_to_base": lg.state == State.MISSION_COMPLETE,
            "final_distance_to_base_m": (math.hypot(robot[0] - self.cfg.base_x, robot[1] - self.cfg.base_y)
                                         if robot else None),
            "revisit_evidence": lg.revisit_evidence,
            "revisit_requirement_satisfied": any(e["landmark_predates_clue"] and e["revisit_reached"]
                                                 for e in lg.revisit_evidence.values()),
            "state_history": lg.history,
        }
        self.do_event({"type": "MISSION_SUMMARY", "entity": "", "detail": json.dumps(summary)})
        self.get_logger().info("[MISSION] Complete\n" + json.dumps({k: v for k, v in summary.items()
                                                                    if k != "state_history"}, indent=2))
        self.do_save(None)


def main():
    rclpy.init()
    node = MissionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.run(node.logic.abort("operator interrupt", node.now()))
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
