"""Acquire fixed-mode observations for the same geometric checks as supervised C."""

from math import hypot, isfinite
from types import SimpleNamespace
from nav_msgs.msg import Path
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformException, TransformListener
from g1_social_msgs.msg import PathClearanceObservation
from g1_social_common import Corridor, classify_path_scan
from g1_navigation_coordination.ros_adapters import (
    NavigationPathHistory, convert_lidar_scan, observe_path_at_scan, DetourGeometryMixin,
)


class FixedRouteObserver:
    """Retain the initially blocked route while the same goal and episode are active."""

    def __init__(self, node):
        self.node = node
        self._tf_buffer = Buffer()
        self.listener = TransformListener(self._tf_buffer, node)
        self.history = NavigationPathHistory()
        def setting(name, default):
            return node.declare_parameter(name, default).value
        self._lookahead_m = setting("path.lookahead_m", 2.0)
        self._half_width_m = setting("path.half_width_m", 0.35)
        self.max_gap = setting("lidar.max_gap_m", 0.15)
        self.max_age = int(setting("path.max_age_s", 0.5) * 1e9)
        self.max_distance = setting("path.max_robot_distance_m", 0.5)
        self.association = setting("lidar.association_distance_m", 0.35)
        self.path_sub = node.create_subscription(Path, setting("path.topic", "transformed_global_plan"),
                                                 self.history.record, 10)
        self.scan_sub = node.create_subscription(LaserScan, "/scan", self.observe, qos_profile_sensor_data)
        self.binding = self.blocked = None

    def observe(self, scan):
        node = self.node
        binding = (node.active_navigation_goal_id, node._goal_epoch, node._scope)
        if binding != self.binding:
            self.binding, self.blocked = binding, None
        if not node._scope or node._scope[0] != binding[0]:
            return
        frame = convert_lidar_scan(scan, self._tf_buffer, max_gap_m=self.max_gap, min_group_points=1)
        if frame is None:
            return
        stamp = frame.scan_stamp_ns
        if stamp <= node._goal_epoch or not 0 <= node.get_clock().now().nanoseconds - stamp <= self.max_age:
            return
        if self.blocked is None:
            decision = node.latest_social_decision
            if (decision is None or decision.navigation_goal_id != binding[0]
                    or not node._is_fresh_social_decision(decision)
                    or not decision.observation_complete or not decision.social_conflict_active
                    or (decision.tracking_session_id, decision.person_id) != node._scope[3:5]
                    or decision.decision_id.split(":")[:2] != list(node._scope[1:3])):
                return
            social_stamp = Time.from_msg(decision.header.stamp)
            if not 0 <= stamp - social_stamp.nanoseconds <= self.max_age:
                return
            path = self.history.at_scan(stamp)
            if path is None:
                return
            origin = observe_path_at_scan(path, self._tf_buffer, stamp,
                                          max_path_age_ns=self.max_age, max_path_distance_m=self.max_distance)
            if origin is None or origin.plan_stamp_ns <= node._goal_epoch:
                return
            try:
                tf = self._tf_buffer.lookup_transform("odom", decision.header.frame_id, social_stamp).transform
            except TransformException:
                return
            q, t, p = tf.rotation, tf.translation, decision.person_position
            x = t.x + (1-2*(q.y*q.y+q.z*q.z))*p.x + 2*(q.x*q.y-q.z*q.w)*p.y + 2*(q.x*q.z+q.y*q.w)*p.z
            y = t.y + 2*(q.x*q.y+q.z*q.w)*p.x + (1-2*(q.x*q.x+q.z*q.z))*p.y + 2*(q.y*q.z-q.x*q.w)*p.z
            if not isfinite(x) or not isfinite(y):
                return
            groups = [group for group in frame.groups_odom if any(
                hypot(px-x, py-y) <= self.association for px, py in group)]
            if len(groups) != 1:
                return
            from g1_social_common.route_observation import has_measured_path_obstacle
            if not has_measured_path_obstacle(origin.remaining_path_odom, groups,
                                              lookahead_m=self._lookahead_m, half_width_m=self._half_width_m):
                return
            self.blocked = SimpleNamespace(remaining_path_odom=origin.remaining_path_odom,
                                           target=SimpleNamespace(scan_stamp_ns=stamp, x_odom_m=x, y_odom_m=y))
        key = node._mode_c_resume_key()
        if key is None or stamp <= self.blocked.target.scan_stamp_ns:
            return
        target = self.blocked.target
        result = classify_path_scan(frame, path_odom=self.blocked.remaining_path_odom,
                                    target_odom=(target.x_odom_m, target.y_odom_m),
                                    lookahead_m=self._lookahead_m, half_width_m=self._half_width_m)
        msg = PathClearanceObservation()
        msg.stamp, msg.encounter_id = scan.header.stamp, key.encounter
        msg.state = {Corridor.CLEAR: msg.CLEAR, Corridor.BLOCKED: msg.BLOCKED,
                     Corridor.UNKNOWN: msg.UNKNOWN}[result]
        review = node._detour_review
        self._geometry_candidate = review.candidate if review and review.key == key else None
        if result == Corridor.BLOCKED:
            DetourGeometryMixin._assess_detour_geometry(self, msg, frame, self.blocked)
        node._on_mode_c_path_clearance(msg)
