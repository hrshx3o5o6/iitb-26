"""TEAM FILE 3 of 4 - mission.py                                      (team solution)

Decisions for the whole run. Motion goes through Nav2 (navigate_to_pose); the look-spin and the stop-and-report
use /cmd_vel directly (the platform gates both while the mission is RUNNING).

States (one at a time, a timer runs the step twice a second):
  EXPLORE      frontier exploration on the SLAM map (/map): cluster frontier cells, score size - distance,
               drive to the best, blacklist goals Nav2 cannot reach. Inside a clue's search circle when one is active.
  LOOK         one full turn in place (camera sweep) after reaching a frontier or a search centre.
  INVESTIGATE  a survivor is confirmed in the memory: drive to a standoff point 1.5 m from it.
  DWELL        stop, stay still for 2.5 s, check the survivor was seen again in the last 1.5 s, then report.
  RETURN       drive to the base (start pose), submit the record, end the mission inside the base zone.
  DONE         mission ended.

Rules this follows (docs/RULES.md section 2): stationary for 2 s before a report, within 2 m with a clear view,
position within 1 m, one report per 3 s, the report window (10 s inside the zone) and the idle limit.
Clues: a rescue releases a clue; its search circle is published once, before the rover drives to it, and the
rover searches inside it.
"""
import json
import math
import time

import cv2
import numpy as np
import rclpy
import tf2_ros
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Point, PointStamped, PoseStamped, Twist
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from vision_msgs.msg import Detection3DArray

from sparkx_interfaces.msg import (BehaviorState, ClueArray, ClueStatus, Hint, MissionEvent, MissionStatus,
                                   SemanticMap)
from sparkx_interfaces.srv import EndMission, GetMissionInfo, ReportSurvivor, SubmitMissionRecord

from sparkx_team.memory import resolve

RUNNING = MissionStatus.RUNNING
LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
HINTS_QOS = QoSProfile(depth=50, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


class Mission(Node):
    def __init__(self):
        super().__init__('sparkx_mission')
        p = lambda name, v: self.declare_parameter(name, v).value
        self.demo = bool(p('demo', False))
        self.explore_min_cluster = int(p('explore_min_cluster', 6))
        self.free_threshold = int(p('free_threshold', 25))
        self.occupied_threshold = int(p('occupied_threshold', 65))
        self.clearance_m = float(p('clearance_m', 0.4))
        self.blacklist_s = float(p('blacklist_s', 60.0))
        self.standoff_m = float(p('standoff_m', 1.5))
        self.dwell_s = float(p('dwell_s', 2.5))
        self.look_s = float(p('look_s', 6.5))
        self.clue_timeout_s = float(p('clue_timeout_s', 300.0))
        self.investigate_timeout_s = float(p('investigate_timeout_s', 90.0))
        self.return_margin_s = float(p('return_margin_s', 60.0))
        self.cruise_mps = float(p('cruise_mps', 0.5))
        self.search_radius_m = float(p('search_radius_m', 4.0))

        self.status = None
        self.info = None
        self.grid = None
        self.objects = []
        self.hints = {}
        self.clue_status = {}           # hint_id -> ClueStatus
        self.clue = None                # active search: dict(hid, centre, radius, t0)
        self.detections = []            # (t, x, y) recent survivor sightings
        self.attempts = {}              # survivor object id -> reports tried
        self.blacklist = []             # (x, y, until)
        self.visited = []               # (x, y, t)
        self.busy = False
        self.nav_handle = None
        self.nav_result = None
        self.goal = None
        self.target = (0.0, 0.0)
        self.state = 'EXPLORE'
        self.detail = ''
        self.state_t = time.time()
        self.look_until = 0.0
        self.dwell_t = 0.0
        self.cand = None
        self.inv_t = 0.0
        self.return_t = None
        self.rescue_order = []
        self.done = False

        self.create_subscription(MissionStatus, '/sparkx/mission/status', self.on_status, 5)
        self.create_subscription(MissionEvent, '/sparkx/mission/events', self.on_event, 20)
        self.create_subscription(Hint, '/sparkx/mission/hints', self.on_hint, HINTS_QOS)
        self.create_subscription(OccupancyGrid, '/map', lambda m: setattr(self, 'grid', m), LATCHED)
        self.create_subscription(SemanticMap, '/team/semantic_map', self.on_semantic, 5)
        self.create_subscription(Detection3DArray, '/perception/detections', self.on_detections, 20)
        self.cli_info = self.create_client(GetMissionInfo, '/sparkx/mission/get_info')
        self.cli_report = self.create_client(ReportSurvivor, '/sparkx/mission/report_survivor')
        self.cli_submit = self.create_client(SubmitMissionRecord, '/sparkx/mission/submit_record')
        self.cli_end = self.create_client(EndMission, '/sparkx/mission/end')
        self.pub_state = self.create_publisher(BehaviorState, '/team/behavior_state', 5)
        self.pub_clues = self.create_publisher(ClueArray, '/team/clues', 5)
        self.pub_cmd = self.create_publisher(Twist, '/cmd_vel', 5)
        self.pub_mem = self.create_publisher(String, '/team/memory/update', 10)
        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.tf = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf, self)
        self.create_timer(0.5, self.step)
        self.create_timer(1.0, self.publish_clues)
        self.get_logger().info('mission ready (team solution)')

    # ------------------------------------------------------------ inputs
    def on_status(self, m):
        self.status = m

    def on_event(self, m):
        self.get_logger().info(f'referee: {m.type} {m.description} ({m.score_delta:+d})')

    def on_hint(self, h):
        if h.hint_id in self.hints:
            return
        self.hints[h.hint_id] = h
        self.clue_status[h.hint_id] = ClueStatus.PENDING
        self.get_logger().info(f'clue {h.hint_id}: {h.text}')

    def on_semantic(self, m):
        self.objects = list(m.objects)

    def on_detections(self, m):
        now = time.time()
        for d in m.detections:
            if not d.results or d.results[0].hypothesis.class_id != 'survivor':
                continue
            p = d.results[0].pose.pose.position
            self.detections.append((now, p.x, p.y))
        self.detections = [x for x in self.detections if now - x[0] < 10.0]

    # ------------------------------------------------------------ robot pose
    def pose(self):
        try:
            t = self.tf.lookup_transform('map', 'base_link', rclpy.time.Time()).transform
        except Exception:
            return None
        q = t.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        return t.translation.x, t.translation.y, yaw

    def start_heading(self):
        return self.info.start_heading_enu_rad if self.info else 0.0

    # ------------------------------------------------------------ services
    def ask_info(self):
        if not self.cli_info.service_is_ready():
            return
        self.busy = True
        self.cli_info.call_async(GetMissionInfo.Request()).add_done_callback(self._on_info)

    def _on_info(self, f):
        self.busy = False
        try:
            self.info = f.result()
            self.get_logger().info(f'mission info: {self.info.world_name}, limit {self.info.time_limit_s:.0f} s, '
                                   f'{self.info.markers_total} markers')
        except Exception as e:
            self.get_logger().warn(f'get_info failed: {e}')

    def report(self, x, y, conf):
        req = ReportSurvivor.Request()
        req.estimated_position = PointStamped()
        req.estimated_position.header.frame_id = 'map'
        req.estimated_position.header.stamp = self.get_clock().now().to_msg()
        req.estimated_position.point.x, req.estimated_position.point.y = float(x), float(y)
        req.detection_source, req.confidence = 'thermal+rgb model', float(conf)
        self.busy = True
        self.cli_report.call_async(req).add_done_callback(self._on_report)

    def _on_report(self, f):
        self.busy = False
        try:
            res = f.result()
        except Exception as e:
            self.get_logger().warn(f'report failed: {e}')
            return
        self.last_report = res
        self.get_logger().info(f'report answered: code {res.result_code} {res.message} ({res.score_delta:+d})')

    def submit_record(self):
        req = SubmitMissionRecord.Request()
        if self.grid is not None:
            req.map = self.grid
        req.objects = self.objects
        req.clues = [self.clue_status[h] for h in self.clue_status]
        req.rescue_order = self.rescue_order
        req.record_json = json.dumps({'team': 'sparkx team', 'clues': list(self.clue_status)})
        self.busy = True
        self.cli_submit.call_async(req).add_done_callback(self._simple)

    def end_mission(self):
        self.busy = True
        self.cli_end.call_async(EndMission.Request(reason='COMPLETED')).add_done_callback(self._simple)

    def _simple(self, f):
        self.busy = False
        try:
            self.get_logger().info(f'referee answered: {f.result().message}')
        except Exception as e:
            self.get_logger().warn(f'service failed: {e}')

    # ------------------------------------------------------------ motion
    def go_to(self, x, y, yaw=0.0):
        if not self.nav.server_is_ready():
            self.nav_result = False
            return
        g = NavigateToPose.Goal()
        g.pose = PoseStamped()
        g.pose.header.frame_id = 'map'
        g.pose.header.stamp = self.get_clock().now().to_msg()
        g.pose.pose.position.x, g.pose.pose.position.y = float(x), float(y)
        g.pose.pose.orientation.z, g.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        self.nav_result, self.nav_handle, self.target = None, None, (float(x), float(y))
        self.nav.send_goal_async(g).add_done_callback(self._goal_answer)

    def _goal_answer(self, f):
        h = f.result()
        if not h.accepted:
            self.nav_result = False
            return
        self.nav_handle = h
        h.get_result_async().add_done_callback(
            lambda r: setattr(self, 'nav_result', r.result().status == GoalStatus.STATUS_SUCCEEDED))

    def cancel_nav(self):
        if self.nav_handle is not None:
            self.nav_handle.cancel_goal_async()
        self.nav_handle = None

    def drive(self, v, w):
        c = Twist()
        c.linear.x, c.angular.z = float(v), float(w)
        self.pub_cmd.publish(c)

    # ------------------------------------------------------------ frontier exploration on /map
    def frontiers(self):
        if self.grid is None:
            return []
        info = self.grid.info
        res, ox, oy = info.resolution, info.origin.position.x, info.origin.position.y
        h, w = info.height, info.width
        g = np.asarray(self.grid.data, dtype=np.int16).reshape(h, w)
        free = (g >= 0) & (g <= self.free_threshold)
        unknown = g == -1
        occ = (g >= self.occupied_threshold).astype(np.uint8)
        r = max(1, int(math.ceil(self.clearance_m / res)))
        kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * r + 1, 2 * r + 1))
        safe = cv2.dilate(occ, kernel) == 0
        near = np.zeros_like(unknown)
        near[1:, :] |= unknown[:-1, :]
        near[:-1, :] |= unknown[1:, :]
        near[:, 1:] |= unknown[:, :-1]
        near[:, :-1] |= unknown[:, 1:]
        fr = (free & near & safe).astype(np.uint8)
        n, lab, stats, _ = cv2.connectedComponentsWithStats(fr, connectivity=8)
        out = []
        for k in range(1, n):
            size = int(stats[k, cv2.CC_STAT_AREA])
            if size < self.explore_min_cluster:
                continue
            cells = np.argwhere(lab == k)
            c = cells.mean(axis=0)
            i, j = cells[np.argmin(((cells - c) ** 2).sum(axis=1))]
            out.append((ox + (j + 0.5) * res, oy + (i + 0.5) * res, size * res * res))
        return out

    def pick_frontier(self, pose, restrict=None):
        now = time.time()
        self.blacklist = [b for b in self.blacklist if b[2] > now]
        best = None
        for x, y, area in self.frontiers():
            if any(math.hypot(x - bx, y - by) < 2.0 for bx, by, _ in self.blacklist):
                continue
            if restrict and math.hypot(x - restrict[0][0], y - restrict[0][1]) > restrict[1]:
                continue
            if any(math.hypot(x - vx, y - vy) < 2.0 and now - vt < 90.0 for vx, vy, vt in self.visited):
                continue
            score = math.hypot(x - pose[0], y - pose[1]) - 0.5 * min(area, 40.0)
            if best is None or score < best[0]:
                best = (score, x, y)
        return None if best is None else (best[1], best[2])

    # ------------------------------------------------------------ clues
    def activate_clue(self, now):
        if self.clue is not None:
            return
        for hid in sorted(self.hints):
            if self.clue_status.get(hid) is None or self.clue_status[hid].status != ClueStatus.PENDING:
                continue
            h = self.hints[hid]
            marker = next((o for o in self.objects if o.object_class == 'marker' and o.label == str(h.marker_id)), None)
            if marker is None:
                continue                              # the named marker has not been seen yet: keep exploring
            r = resolve(h.marker_bearing_deg, h.marker_distance_m, (marker.position.x, marker.position.y),
                        self.start_heading())
            if r is None:
                continue
            self.clue = {'hid': hid, 'centre': (r[0], r[1]), 'radius': r[2], 't0': now, 'centre_done': False}
            self.set_clue(hid, ClueStatus.SEARCHING, f'search circle r={r[2]:.0f} m', marker.id)
            self.publish_clues()
            self.get_logger().info(f'clue {hid}: searching around ({r[0]:.1f}, {r[1]:.1f})')
            return

    def set_clue(self, hid, status, note, matched=''):
        c = ClueStatus()
        c.hint_id, c.status, c.note, c.matched_object_id = hid, status, note, matched
        if status == ClueStatus.SEARCHING and self.clue and self.clue['hid'] == hid:
            c.search_center = Point(x=self.clue['centre'][0], y=self.clue['centre'][1], z=0.0)
            c.search_radius_m = float(self.clue['radius'])
        self.clue_status[hid] = c

    def resolve_clue(self, status, note):
        if self.clue is None:
            return
        self.set_clue(self.clue['hid'], status, note)
        self.get_logger().info(f'clue {self.clue["hid"]} {status}: {note}')
        self.clue = None
        self.publish_clues()

    def publish_clues(self):
        msg = ClueArray()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.clues = list(self.clue_status.values())
        self.pub_clues.publish(msg)

    # ------------------------------------------------------------ the step
    def step(self):
        self.publish_behavior()
        if self.demo:
            return
        if self.done:
            self.drive(0.0, 0.0)
            return
        if self.info is None:
            if not self.busy:
                self.ask_info()
            return
        if self.status is not None and self.status.state == MissionStatus.FINISHED:
            if not self.done:
                self.cancel_nav()                     # the platform stops the rover; stop sending goals
                self.drive(0.0, 0.0)
                self.done = True
                self.get_logger().info(f'mission finished: {self.status.finish_reason}')
            return
        if self.status is None or self.status.state != RUNNING or self.busy:
            return
        pose = self.pose()
        if pose is None:
            return
        now = time.time()
        self.activate_clue(now)
        remaining = self.status.remaining_s
        reserve = math.hypot(pose[0], pose[1]) / self.cruise_mps + self.return_margin_s
        if self.state not in ('RETURN', 'DONE') and remaining < reserve:
            self.set_state('RETURN', f'time budget ({remaining:.0f} s left)')
        handler = getattr(self, '_s_' + self.state.lower(), None)
        if handler is None:
            self.get_logger().error(f'no handler for state {self.state}; going to EXPLORE')
            self.set_state('EXPLORE', 'unknown state')
            return
        try:
            handler(now, pose)
        except Exception as e:                    # one bad step is logged, the node keeps running
            self.get_logger().error(f'step failed in {self.state}: {type(e).__name__}: {e}')

    def set_state(self, s, detail=''):
        if s != self.state:
            self.get_logger().info(f'{self.state} -> {s} {detail}')
        self.state, self.detail, self.state_t = s, detail, time.time()

    def publish_behavior(self):
        b = BehaviorState()
        b.header.stamp = self.get_clock().now().to_msg()
        b.state, b.detail = self.state, self.detail
        b.target = Point(x=self.target[0], y=self.target[1], z=0.0)
        self.pub_state.publish(b)

    def survivor_candidates(self):
        out = []
        for o in self.objects:
            if o.object_class != 'survivor' or o.status not in ('CONFIRMED', 'TENTATIVE'):
                continue
            if self.attempts.get(o.id, 0) >= 2:
                continue
            if o.num_observations >= 2:
                out.append(o)
        return sorted(out, key=lambda o: -o.num_observations)

    def _s_explore(self, now, pose):
        if self.survivor_candidates():
            return self.begin_investigate(now, pose)
        restrict = (self.clue['centre'], self.clue['radius']) if self.clue else None
        if self.clue and now - self.clue['t0'] > self.clue_timeout_s:
            self.resolve_clue(ClueStatus.FAILED, 'search time over')
            restrict = None
        if self.goal is None:
            if self.clue and not self.clue['centre_done']:
                self.clue['centre_done'] = True
                self.goal = self.clue['centre']
                self.go_to(*self.goal)
                return
            f = self.pick_frontier((pose[0], pose[1]), restrict)
            if f is None:
                if self.clue is not None:
                    self.resolve_clue(ClueStatus.FAILED, 'searched the area, nobody found')
                    return
                self.set_state('RETURN', 'no frontiers left')
                return
            self.goal = f
            self.go_to(*f)
            return
        if self.nav_result is None:
            return
        if self.nav_result:
            self.visited.append((self.goal[0], self.goal[1], now))
            self.goal = None
            self.look_until = now + self.look_s
            self.set_state('LOOK', 'at frontier')
        else:
            self.blacklist.append((self.goal[0], self.goal[1], now + self.blacklist_s))
            self.goal = None

    def _s_look(self, now, pose):
        if self.survivor_candidates():
            return self.begin_investigate(now, pose)
        if now >= self.look_until:
            self.drive(0.0, 0.0)
            self.set_state('EXPLORE', '')
            return
        self.drive(0.0, 1.0)

    def begin_investigate(self, now, pose):
        o = self.survivor_candidates()[0]
        self.attempts[o.id] = self.attempts.get(o.id, 0) + 1
        self.cand = o
        self.inv_t = now
        self.cancel_nav()
        self.goal = None
        self.set_state('INVESTIGATE', f'{o.id} seen {o.num_observations} times')
        self._s_investigate(now, pose)

    def _s_investigate(self, now, pose):
        o = self.cand
        if now - self.inv_t > self.investigate_timeout_s:
            return self.abandon('approach timed out')
        dist = math.hypot(o.position.x - pose[0], o.position.y - pose[1])
        if dist <= 1.9:
            self.drive(0.0, 0.0)
            self.dwell_t = now
            self.set_state('DWELL', f'{o.id} at {dist:.2f} m')
            return
        if self.goal is None:
            d = max(dist, 0.01)
            ux, uy = (pose[0] - o.position.x) / d, (pose[1] - o.position.y) / d
            self.goal = (o.position.x + self.standoff_m * ux, o.position.y + self.standoff_m * uy)
            self.go_to(*self.goal)
            return
        if self.nav_result is False:
            return self.abandon('no path to a standoff point')
        if self.nav_result:
            self.drive(0.0, 0.0)
            self.dwell_t = now
            self.set_state('DWELL', f'{o.id} (standoff)')

    def _s_dwell(self, now, pose):
        self.drive(0.0, 0.0)
        if now - self.dwell_t < self.dwell_s:
            return
        o = self.cand
        seen = any(now - t < 1.5 and math.hypot(x - o.position.x, y - o.position.y) < 2.5 for t, x, y in self.detections)
        if not seen:
            return self.abandon('not seen again on the approach')
        self.report(o.position.x, o.position.y, min(1.0, o.confidence))
        self.set_state('REPORTING', o.id)

    def _s_reporting(self, now, pose):
        if self.busy:
            return
        o = self.cand
        res = getattr(self, 'last_report', None)
        if res is None:
            return
        self.last_report = None
        if res.result_code == ReportSurvivor.Request.CONFIRMED:
            self.rescue_order.append(res.survivor_id)
            self.publish_memory(o.id, 'RESCUED', res.survivor_id)
            self.cand = None
            self.get_logger().info(f'RESCUED {o.id} as {res.survivor_id} (+{res.score_delta})')
            for hid, h in self.hints.items():
                if h.source_survivor_id == res.survivor_id and hid not in self.clue_status:
                    self.set_clue(hid, ClueStatus.PENDING, 'released by a rescue')
            if self.clue is not None:
                c = self.clue['centre']
                if math.hypot(o.position.x - c[0], o.position.y - c[1]) <= self.clue['radius'] + 1.0:
                    self.resolve_clue(ClueStatus.RESOLVED, f'rescued {res.survivor_id} inside the search circle')
            self.set_state('EXPLORE', 'report answered')
        elif res.result_code == ReportSurvivor.Request.RATE_LIMITED:
            self.set_state('DWELL', 'rate limited, waiting')
            self.dwell_t = now
        else:
            self.publish_memory(o.id, 'CANDIDATE' if self.attempts.get(o.id, 0) < 2 else 'REJECTED', '')
            self.cand = None
            self.set_state('EXPLORE', f'report rejected: code {res.result_code}')

    def abandon(self, why):
        o = self.cand
        if o is not None:
            self.publish_memory(o.id, 'CANDIDATE' if self.attempts.get(o.id, 0) < 2 else 'UNREACHABLE', '')
        self.cand = None
        self.goal = None
        self.cancel_nav()
        self.set_state('EXPLORE', f'abandoned: {why}')

    def publish_memory(self, oid, status, survivor_id):
        m = String()
        m.data = json.dumps({'id': oid, 'status': status, 'survivor_id': survivor_id})
        self.pub_mem.publish(m)

    def _s_return(self, now, pose):
        if self.return_t is None:
            self.return_t = now
        if math.hypot(pose[0], pose[1]) <= 2.5 or now - self.return_t > 240.0:
            self.cancel_nav()
            self.drive(0.0, 0.0)
            self.submit_record()
            self.end_mission()
            self.done = True
            self.set_state('DONE', 'in base' if math.hypot(pose[0], pose[1]) <= 2.5 else 'time out, ended outside base')
            return
        if self.goal is None or self.nav_result is False:
            self.goal = (0.0, 0.0)
            self.nav_result = None
            self.go_to(0.0, 0.0, 0.0)


def main():
    rclpy.init()
    node = Mission()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
