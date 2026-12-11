"""Evaluate a Nav2 candidate against the measured obstacles of one scan."""

from math import hypot, isfinite

from g1_social_msgs.msg import CandidateTrajectory
from rclpy.time import Time
from tf2_ros import TransformException

from ..navigation import has_measured_path_obstacle


def _avoids_hits(points, hits, radius):
    """Check that the measured hits lie outside every candidate segment."""
    if len(points) < 2 or not hits:
        return False

    travelled = False
    for (ax, ay), (bx, by) in zip(points, points[1:]):
        dx, dy = bx - ax, by - ay
        length = hypot(dx, dy)
        if length == 0.0:
            continue

        travelled = True
        ux, uy = dx / length, dy / length
        xmin, xmax = min(ax, bx) - radius, max(ax, bx) + radius
        ymin, ymax = min(ay, by) - radius, max(ay, by) + radius

        for x, y in hits:
            if not (xmin <= x <= xmax and ymin <= y <= ymax):
                continue

            along = (x - ax) * ux + (y - ay) * uy
            along = max(0.0, min(length, along))
            if hypot(x - ax - along * ux, y - ay - along * uy) <= radius:
                return False

    return travelled


def _path_in_odom(path, tf_buffer, scan_stamp):
    """Express a candidate path in odom at the scan acquisition time."""
    frame_id = path.header.frame_id
    if not frame_id or len(path.poses) < 2:
        return ()

    transform = None
    if frame_id != "odom":
        try:
            transform = tf_buffer.lookup_transform(
                "odom", frame_id, Time.from_msg(scan_stamp)
            ).transform
        except TransformException:
            return ()

    if transform is not None:
        t = transform.translation
        q = transform.rotation
        xx = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        xy = 2.0 * (q.x * q.y - q.z * q.w)
        xz = 2.0 * (q.x * q.z + q.y * q.w)
        yx = 2.0 * (q.x * q.y + q.z * q.w)
        yy = 1.0 - 2.0 * (q.x * q.x + q.z * q.z)
        yz = 2.0 * (q.y * q.z - q.x * q.w)

    points = []
    for pose in path.poses:
        if pose.header.frame_id not in ("", frame_id):
            return ()

        p = pose.pose.position
        if not all(isfinite(v) for v in (p.x, p.y, p.z)):
            return ()

        if transform is None:
            x, y = p.x, p.y
        else:
            x = t.x + xx * p.x + xy * p.y + xz * p.z
            y = t.y + yx * p.x + yy * p.y + yz * p.z

        if not isfinite(x) or not isfinite(y):
            return ()
        points.append((x, y))

    return points


class DetourGeometryMixin:
    """Attach candidate-specific geometry to a blocked initial-path observation."""

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)

        topic = self.declare_parameter(
            "candidate_trajectory_topic",
            "/social_navigation/candidate_trajectory",
        ).value

        self._geometry_candidate = None
        self._geometry_candidate_sub = self.create_subscription(
            CandidateTrajectory, topic, self._on_geometry_candidate, 10
        )

    def _on_geometry_candidate(self, msg):
        """Retain the latest candidate from the coordinated detour review."""
        if (
            msg.generation_reason == "ALTERNATIVE"
            and msg.request_id.startswith("MODE_C_DETOUR_")
            and msg.path_id
            and msg.navigation_goal_id
        ):
            self._geometry_candidate = msg

    def _assess_detour_geometry(self, observation, frame, blocked):
        """Report candidate geometry only after an actual assessment."""

        observation.candidate_request_id = ""
        observation.candidate_path_id = ""
        observation.candidate_avoids_hits = False

        candidate = self._geometry_candidate

        if candidate is None:
            return

        stamp = candidate.header.stamp
        candidate_ns = (
            stamp.sec * 1_000_000_000 + stamp.nanosec
        )

        if not (
            blocked.target.scan_stamp_ns
            <= candidate_ns
            <= frame.scan_stamp_ns
        ):
            return

        if not has_measured_path_obstacle(
            blocked.remaining_path_odom,
            frame.groups_odom,
            lookahead_m=self._lookahead_m,
            half_width_m=self._half_width_m,
        ):
            return

        points = _path_in_odom(
            candidate.path,
            self._tf_buffer,
            observation.stamp,
        )

        hits = [
            point
            for group in frame.groups_odom
            for point in group
        ]

        if (
            len(points) < 2
            or not hits
            or not any(
                a != b
                for a, b in zip(points, points[1:])
            )
        ):
            return

        observation.candidate_avoids_hits = _avoids_hits(
            points,
            hits,
            self._half_width_m,
        )

        observation.candidate_request_id = candidate.request_id
        observation.candidate_path_id = candidate.path_id

        
        