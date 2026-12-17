"""TEAM FILE 2 of 4 - memory.py                                       (team solution)

Semantic memory: fuses repeated detections into one object each (survivors, numbered markers, fires), keeps
rescue status, publishes /team/semantic_map and a keep-out cloud around fire hazards for the planner.

resolve(): turns a clue into a search area in the map frame (used by mission.py through this module):
    a = pi/2 - bearing - start_heading;  point = marker + distance * (cos a, sin a);  radius <= 8 m.
    Radius 4 m: the 1 m rounding of the distance, the 5-degree rounding of the bearing, and the drift of the map
    frame are covered with margin. Clue centres are published once and not moved (RULES section 2).

Inputs : /perception/detections (Detection3DArray, map), /team/memory/update (String JSON from mission.py)
Outputs: /team/semantic_map (SemanticMap, map), /team/keepout (PointCloud2, map, fire keep-out rings)
"""
import json
import math

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header, String
from vision_msgs.msg import Detection3DArray

from sparkx_interfaces.msg import SemanticMap, SemanticObject

SEARCH_RADIUS_M = 4.0
FIRE_KEEPOUT_M = 3.4          # RULES: stay >= 3.4 m from every fire centre
MAX_OBJECTS = 400


def resolve(bearing_deg, distance_m, marker_xy, start_heading_rad):
    """Search circle (x, y, r) for a clue, in the map frame, or None if the marker is unknown."""
    if marker_xy is None:
        return None
    a = math.pi / 2 - math.radians(bearing_deg) - start_heading_rad
    return (marker_xy[0] + distance_m * math.cos(a),
            marker_xy[1] + distance_m * math.sin(a),
            SEARCH_RADIUS_M)


class Memory(Node):
    def __init__(self):
        super().__init__('sparkx_semantic_memory')
        self.publish_rate = float(self.declare_parameter('publish_rate_hz', 1.0).value)
        self.fuse_survivor_m = float(self.declare_parameter('fuse_survivor_m', 2.0).value)
        self.fuse_marker_m = float(self.declare_parameter('fuse_marker_m', 1.5).value)
        self.confirm_obs = int(self.declare_parameter('confirm_obs', 2).value)
        self.objects = []                # SemanticObject list
        self.next_id = 1
        self.create_subscription(Detection3DArray, '/perception/detections', self.on_detections, 20)
        self.create_subscription(String, '/team/memory/update', self.on_update, 20)
        self.pub = self.create_publisher(SemanticMap, '/team/semantic_map', 10)
        self.pub_keepout = self.create_publisher(PointCloud2, '/team/keepout', 2)
        self.create_timer(1.0 / self.publish_rate, self.publish)
        self.get_logger().info('memory ready: fusing detections, publishing /team/semantic_map')

    # ------------------------------------------------------------ fusion
    def on_detections(self, msg):
        for det in msg.detections:
            if not det.results:
                continue
            h = det.results[0]
            cls, _, rest = h.hypothesis.class_id.partition(':')
            p = h.pose.pose.position
            score = float(h.hypothesis.score)
            if cls == 'survivor':
                self.fuse(kind='survivor', p=p, score=score, rest='', radius=self.fuse_survivor_m)
            elif cls == 'marker':
                self.fuse(kind='marker', p=p, score=score, rest=rest, radius=self.fuse_marker_m)
            elif cls == 'fire':
                self.fuse(kind='fire', p=p, score=score, rest='', radius=3.0)

    def fuse(self, kind, p, score, rest, radius):
        best, best_d = None, radius
        for o in self.objects:
            if o.object_class != kind:
                continue
            if kind == 'marker' and o.label != rest:
                continue
            if o.status == 'RESCUED' and kind == 'survivor':
                continue
            d = math.hypot(o.position.x - p.x, o.position.y - p.y)
            if d <= best_d:
                best, best_d = o, d
        if best is None:
            if len(self.objects) >= MAX_OBJECTS:
                return
            best = SemanticObject()
            best.id = f'{kind}_{self.next_id}' if kind != 'marker' else f'marker_{rest}'
            self.next_id += 1
            best.object_class = kind
            best.label = rest if kind == 'marker' else ''
            best.status = SemanticObject.STATUS_TENTATIVE
            best.position.x, best.position.y, best.position.z = p.x, p.y, 0.0
            best.num_observations = 0
            best.confidence = 0.0
            self.objects.append(best)
            self.get_logger().info(f'new {kind} {best.id} at ({p.x:.1f}, {p.y:.1f})')
        n = best.num_observations
        best.position.x = (best.position.x * n + p.x) / (n + 1)     # running mean of the sightings
        best.position.y = (best.position.y * n + p.y) / (n + 1)
        best.num_observations = n + 1
        best.confidence = max(best.confidence, score)
        if kind == 'survivor' and best.num_observations >= self.confirm_obs and best.status == SemanticObject.STATUS_TENTATIVE:
            best.status = SemanticObject.STATUS_CONFIRMED
        if kind in ('marker', 'fire') and best.num_observations >= 2:
            best.status = SemanticObject.STATUS_CONFIRMED

    def on_update(self, msg):
        """mission.py reports what became of a survivor: {"id": ..., "status": ..., "survivor_id": ...}."""
        try:
            u = json.loads(msg.data)
        except ValueError:
            return
        for o in self.objects:
            if o.id == u.get('id'):
                if 'status' in u:
                    o.status = u['status']
                if 'survivor_id' in u:
                    o.survivor_id = u['survivor_id']

    # ------------------------------------------------------------ publishing
    def publish(self):
        now = self.get_clock().now().to_msg()
        m = SemanticMap()
        m.header = Header(stamp=now, frame_id='map')
        m.objects = self.objects
        self.pub.publish(m)
        fires = [o for o in self.objects if o.object_class == 'fire']
        pts = []
        for f in fires:
            for k in range(48):
                a = 2 * math.pi * k / 48
                pts.append((f.position.x + FIRE_KEEPOUT_M * math.cos(a), f.position.y + FIRE_KEEPOUT_M * math.sin(a), 0.5))
        cloud = point_cloud2.create_cloud_xyz32(Header(stamp=now, frame_id='map'), pts)
        self.pub_keepout.publish(cloud)


def main():
    rclpy.init()
    node = Memory()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
