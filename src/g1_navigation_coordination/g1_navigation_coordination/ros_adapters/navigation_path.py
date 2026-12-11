"""Prepare the remaining DWB path in odom for a timestamped LiDAR scan."""

from math import hypot, isfinite
from collections import deque
from typing import Deque, Optional, Sequence, Tuple
from nav_msgs.msg import Path
from rclpy.clock import ClockType
from rclpy.time import Time
from tf2_ros import Buffer, TransformException
from dataclasses import dataclass
from ..navigation.path_obstacle import Point2D

@dataclass(frozen=True)
class NavigationPathObservation:
    """Robot position and remaining DWB path expressed in odom."""

    scan_stamp_ns: int
    plan_stamp_ns: int
    robot_odom: Point2D
    remaining_path_odom: Tuple[Point2D, ...]

class NavigationPathHistory:
    """Keep recent DWB plans and select the newest one available at scan time."""

    def __init__(self, capacity: int = 64) -> None:
        if capacity < 1:
            raise ValueError("capacity must be at least one")

        self._plans: Deque[Tuple[int, Path]] = deque(maxlen=capacity)

    def record(self, path: Path) -> None:
        """Store a stamped plan, including an empty plan from the controller."""
        stamp_ns = Time.from_msg(path.header.stamp).nanoseconds
        if stamp_ns > 0:
            self._plans.append((stamp_ns, path))

    def at_scan(self, scan_stamp_ns: int) -> Optional[Path]:
        """Select by message timestamp, even if plans arrived out of order."""
        best_stamp_ns = 0
        best_path = None

        for stamp_ns, path in self._plans:
            if best_stamp_ns <= stamp_ns <= scan_stamp_ns:
                best_stamp_ns = stamp_ns
                best_path = path

        return best_path

def _trim_to_robot_progress(
    points: Sequence[Point2D],
    robot: Point2D,
    max_path_distance_m: float,
) -> Tuple[Point2D, ...]:
    """Keep the path from the robot's closest segment projection onward."""
    robot_x, robot_y = robot
    best_distance = float("inf")
    best_projection = None
    best_end_index = 0

    for end_index in range(1, len(points)):
        start_x, start_y = points[end_index - 1]
        end_x, end_y = points[end_index]
        dx = end_x - start_x
        dy = end_y - start_y
        length_squared = dx * dx + dy * dy

        if length_squared == 0.0:
            continue

        fraction = (
            (robot_x - start_x) * dx + (robot_y - start_y) * dy
        ) / length_squared
        fraction = max(0.0, min(1.0, fraction))

        projected_x = start_x + fraction * dx
        projected_y = start_y + fraction * dy
        distance = hypot(robot_x - projected_x, robot_y - projected_y)

        if distance < best_distance:
            best_distance = distance
            best_projection = (projected_x, projected_y)
            best_end_index = end_index

    if best_projection is None or best_distance > max_path_distance_m:
        return ()

    remaining = [best_projection]
    for point in points[best_end_index:]:
        if point != remaining[-1]:
            remaining.append(point)

    return tuple(remaining) if len(remaining) >= 2 else ()

def observe_path_at_scan(
    path: Path,
    tf_buffer: Buffer,
    scan_stamp_ns: int,
    *,
    max_path_age_ns: int,
    max_path_distance_m: float,
) -> Optional[NavigationPathObservation]:
    """Observe the robot and its remaining path at the scan timestamp."""
    if max_path_age_ns <= 0:
        raise ValueError("max_path_age_ns must be positive")
    if not isfinite(max_path_distance_m) or max_path_distance_m <= 0:
        raise ValueError("max_path_distance_m must be finite and positive")

    # The configured DWB local costmap uses odom.
    if path.header.frame_id != "odom" or len(path.poses) < 2:
        return None

    
    stamp = path.header.stamp
    plan_stamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec

    path_stamp_ns = Time.from_msg(path.header.stamp).nanoseconds
    if scan_stamp_ns <= 0 or path_stamp_ns <= 0:
        return None

    age_ns = scan_stamp_ns - path_stamp_ns
    if age_ns < 0 or age_ns > max_path_age_ns:
        return None

    points = []
    for pose in path.poses:
        # An empty pose frame inherits the path header for this adapter.
        if pose.header.frame_id not in ("", "odom"):
            return None

        position = pose.pose.position
        if not isfinite(position.x) or not isfinite(position.y):
            return None

        points.append((position.x, position.y))

    scan_time = Time(
        nanoseconds=scan_stamp_ns,
        clock_type=ClockType.ROS_TIME,
    )
    try:
        robot_tf = tf_buffer.lookup_transform(
            "odom", "base_footprint", scan_time
        )
    except TransformException:
        return None

    translation = robot_tf.transform.translation
    if not isfinite(translation.x) or not isfinite(translation.y):
        return None

    robot_odom = (translation.x, translation.y)
    remaining = _trim_to_robot_progress(
        points,
        robot_odom,
        max_path_distance_m,
    )
    if not remaining:
        return None

    return NavigationPathObservation(
        scan_stamp_ns=scan_stamp_ns,
        plan_stamp_ns=path_stamp_ns,
        robot_odom=robot_odom,
        remaining_path_odom=remaining,
    )

def remaining_path_at_scan(
    path: Path,
    tf_buffer: Buffer,
    scan_stamp_ns: int,
    *,
    max_path_age_ns: int,
    max_path_distance_m: float,
) -> Optional[Tuple[Point2D, ...]]:
    """Return only the remaining path for callers that need its geometry."""
    observation = observe_path_at_scan(
        path,
        tf_buffer,
        scan_stamp_ns,
        max_path_age_ns=max_path_age_ns,
        max_path_distance_m=max_path_distance_m,
    )
    if observation is None:
        return None

    return observation.remaining_path_odom