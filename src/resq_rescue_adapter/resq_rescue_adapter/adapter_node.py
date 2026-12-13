"""ConfirmRescue service. Robot pose comes from TF, survivor pose from semantic memory (perception-derived).

The request's survivor_position is not trusted: a caller could otherwise pass the robot's own pose.
"""
import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.node import Node
from tf2_ros import Buffer, TransformException, TransformListener

from resq_interfaces.msg import RescueClue, RescueConfirmation
from resq_interfaces.srv import ConfirmRescue, GetSemanticMemory

from .adapter import ClueGate, confirm_against_memory, make_adapter


def parse_clues(entries):
    """Each entry: 'TARGET_TYPE,LANDMARK_TYPE,RELATION,RADIUS_M' (rescue order)."""
    clues = []
    for e in entries:
        parts = [x.strip() for x in e.split(",")]
        if len(parts) != 4:
            raise ValueError(f"bad clue entry {e!r}")
        clues.append({"target_entity_type": parts[0], "landmark_type": parts[1],
                      "spatial_relation": parts[2], "search_radius_m": float(parts[3])})
    return clues


class RescueAdapterNode(Node):
    def __init__(self):
        super().__init__("rescue_adapter")
        p = self.declare_parameter
        self.map_frame = p("map_frame", "map").value
        self.base_frame = p("base_frame", "base_link").value
        radius = p("assistance_radius_m", 1.0).value
        self.adapter = make_adapter(p("adapter", "local_simulation").value, radius)
        self.gate = ClueGate(parse_clues(p("clues", ["SURVIVOR,RED_TANK,BESIDE,2.0"]).value))
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.pub_conf = self.create_publisher(RescueConfirmation, "/resq/rescue_confirmations", 10)
        self.pub_clue = self.create_publisher(RescueClue, "/resq/clues", 10)
        # The service callback holds the default group until it returns, so the memory reply and the
        # timeout timer it awaits must live in another group or they never run (deadlock).
        self.io_group = MutuallyExclusiveCallbackGroup()
        self.memory = self.create_client(GetSemanticMemory, "/resq/memory/query", callback_group=self.io_group)
        self.memory_timeout_sec = p("memory_timeout_sec", 3.0).value
        self.create_service(ConfirmRescue, "/resq/confirm_rescue", self.on_confirm)
        self.get_logger().warn(f"[RESCUE] adapter={self.adapter.name} (SIMULATED stand-in for the organizer "
                               f"interface), assistance radius {radius} m")

    async def stored_survivor_xy(self, survivor_id):
        """(x, y) from semantic memory, or (None, reason)."""
        if not survivor_id:
            return None, "empty survivor_id"  # an empty id_filter would match every record
        if not self.memory.service_is_ready():
            return None, "semantic memory query service unavailable"
        future = self.memory.call_async(GetSemanticMemory.Request(entity_kind="SURVIVOR", id_filter=survivor_id))
        timer = self.create_timer(self.memory_timeout_sec, future.cancel, callback_group=self.io_group)
        try:
            res = await future
        finally:
            self.destroy_timer(timer)
        if res is None:
            return None, f"semantic memory query timed out after {self.memory_timeout_sec:.0f}s"
        if not res.survivors:
            return None, "survivor not in semantic memory"
        pos = res.survivors[0].pose.pose.position
        return (pos.x, pos.y), ""

    async def on_confirm(self, req, resp):
        self.get_logger().info(f"[RESCUE] Confirmation requested for {req.survivor_id}")
        stored, why = await self.stored_survivor_xy(req.survivor_id)
        try:  # after the memory query, so the distance uses the robot's pose at decision time
            tf = self.tf_buffer.lookup_transform(self.map_frame, self.base_frame, rclpy.time.Time())
            robot = (tf.transform.translation.x, tf.transform.translation.y)
        except TransformException as exc:
            resp.confirmed, resp.reason, resp.confirmation_id = False, f"robot pose unavailable: {exc}", ""
            return resp
        result = confirm_against_memory(self.adapter, req.survivor_id, robot, stored, why)
        msg = RescueConfirmation(adapter_name=result.adapter_name, survivor_id=result.survivor_id,
                                 confirmed=result.confirmed, confirmation_id=result.confirmation_id,
                                 reason=result.reason, robot_to_survivor_m=float(result.distance_m))
        msg.stamp = self.get_clock().now().to_msg()
        self.pub_conf.publish(msg)
        if result.confirmed:
            self.get_logger().info(f"[RESCUE] Confirmed: {result.confirmation_id} ({result.reason})")
            clue = self.gate.on_confirmation(result)
            if clue is not None:
                c = RescueClue(clue_id=clue["clue_id"], source_survivor_id=clue["source_survivor_id"],
                               target_entity_type=clue["target_entity_type"], landmark_type=clue["landmark_type"],
                               spatial_relation=clue["spatial_relation"],
                               search_radius_m=float(clue["search_radius_m"]), status=clue["status"])
                c.received_at = self.get_clock().now().to_msg()
                self.pub_clue.publish(c)
                self.get_logger().info(f"[CLUE] Released {c.clue_id}: {c.spatial_relation} {c.landmark_type} "
                                       f"(radius {c.search_radius_m} m) after {result.confirmation_id}")
        else:
            self.get_logger().warn(f"[RESCUE] Rejected {req.survivor_id}: {result.reason}")
        resp.confirmed, resp.reason, resp.confirmation_id = result.confirmed, result.reason, result.confirmation_id
        return resp


def main():
    rclpy.init()
    node = RescueAdapterNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
