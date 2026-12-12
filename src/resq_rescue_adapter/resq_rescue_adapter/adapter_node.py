"""ConfirmRescue service. Robot pose comes from TF, survivor pose from perception (via the caller)."""
import rclpy
from rclpy.node import Node
from tf2_ros import Buffer, TransformException, TransformListener

from resq_interfaces.msg import RescueClue, RescueConfirmation
from resq_interfaces.srv import ConfirmRescue

from .adapter import ClueGate, make_adapter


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
        self.adapter = make_adapter(p("adapter", "local_simulation").value, p("assistance_radius_m", 1.0).value)
        self.gate = ClueGate(parse_clues(p("clues", ["SURVIVOR,RED_TANK,BESIDE,2.0"]).value))
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.pub_conf = self.create_publisher(RescueConfirmation, "/resq/rescue_confirmations", 10)
        self.pub_clue = self.create_publisher(RescueClue, "/resq/clues", 10)
        self.create_service(ConfirmRescue, "/resq/confirm_rescue", self.on_confirm)
        self.get_logger().warn(f"[RESCUE] adapter={self.adapter.name} (SIMULATED stand-in for the organizer "
                               f"interface), assistance radius {p('assistance_radius_m', 1.0).value} m")

    def on_confirm(self, req, resp):
        self.get_logger().info(f"[RESCUE] Confirmation requested for {req.survivor_id}")
        try:
            tf = self.tf_buffer.lookup_transform(self.map_frame, self.base_frame, rclpy.time.Time())
            robot = (tf.transform.translation.x, tf.transform.translation.y)
        except TransformException as exc:
            resp.confirmed, resp.reason, resp.confirmation_id = False, f"robot pose unavailable: {exc}", ""
            return resp
        result = self.adapter.request_confirmation(req.survivor_id, robot,
                                                   (req.survivor_position.x, req.survivor_position.y))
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
