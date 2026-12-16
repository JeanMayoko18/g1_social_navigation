"""Select the first measured LiDAR obstacle along the remaining navigation path."""

from dataclasses import dataclass
from math import hypot, isfinite
from typing import Optional, Sequence, Tuple

from .obstacle_verification import LidarTarget


Point2D = Tuple[float, float]


@dataclass(frozen=True)
class LidarCluster:
    """One tracked target and its measured points from the same scan in odom."""

    target: LidarTarget
    points_odom: Sequence[Point2D]

@dataclass(frozen=True)
class BlockedPathObservation:
    """Record the robot, path and LiDAR target that opened verification."""

    attempt_id: str
    plan_stamp_ns: int
    robot_odom: Point2D
    remaining_path_odom: Tuple[Point2D, ...]
    target: LidarTarget

   
def _first_contact_on_segment(
    points_odom: Sequence[Point2D],
    start: Point2D,
    direction: Point2D,
    length_m: float,
    half_width_m: float,
) -> Optional[float]:
    """Find the earliest measured point inside this segment's path corridor."""
    start_x, start_y = start
    unit_x, unit_y = direction
    first_contact = None

    for x, y in points_odom:
        if not isfinite(x) or not isfinite(y):
            continue

        dx = x - start_x
        dy = y - start_y

        along_m = dx * unit_x + dy * unit_y
        if not 0.0 <= along_m <= length_m:
            continue

        lateral_m = abs(dx * unit_y - dy * unit_x)
        if lateral_m > half_width_m:
            continue

        if first_contact is None or along_m < first_contact:
            first_contact = along_m

    return first_contact


def select_path_obstacle(
    remaining_path_odom: Sequence[Point2D],
    clusters: Sequence[LidarCluster],
    *,
    lookahead_m: float,
    half_width_m: float,
) -> Optional[LidarTarget]:
    """Return the target whose measured points first enter the path corridor.

    The path begins at the robot's current progress and follows the remaining
    Nav2 route. All clusters belong to one scan and use the same odom frame.
    """
    if not isfinite(lookahead_m) or lookahead_m <= 0:
        raise ValueError("lookahead_m must be finite and positive")
    if not isfinite(half_width_m) or half_width_m <= 0:
        raise ValueError("half_width_m must be finite and positive")

    if len(remaining_path_odom) < 2 or not clusters:
        return None

    if any(not isfinite(x) or not isfinite(y) for x, y in remaining_path_odom):
        return None

    remaining_m = lookahead_m

    for start, end in zip(remaining_path_odom, remaining_path_odom[1:]):
        dx = end[0] - start[0]
        dy = end[1] - start[1]
        segment_length = hypot(dx, dy)
        if segment_length == 0.0:
            continue

        direction = (dx / segment_length, dy / segment_length)
        inspected_length = min(segment_length, remaining_m)
        best_key = None
        best_target = None

        for cluster in clusters:
            contact = _first_contact_on_segment(
                cluster.points_odom, start, direction, inspected_length, half_width_m
            )
            if contact is None:
                continue

            # Stable ordering when two targets have the same contact distance.
            key = (contact, cluster.target.obstacle_id)
            if best_key is None or key < best_key:
                best_key = key
                best_target = cluster.target

        if best_target is not None:
            return best_target

        remaining_m -= inspected_length
        if remaining_m <= 0.0:
            break

    return None

def has_measured_path_obstacle(
    path_odom: Sequence[Point2D],
    groups_odom: Sequence[Sequence[Point2D]],
    *,
    lookahead_m: float,
    half_width_m: float,
) -> bool:
    """Return whether a measured group intersects the inspected path corridor."""
    if not isfinite(lookahead_m) or lookahead_m <= 0:
        raise ValueError("lookahead_m must be finite and positive")
    if not isfinite(half_width_m) or half_width_m <= 0:
        raise ValueError("half_width_m must be finite and positive")

    remaining_m = lookahead_m

    for start, end in zip(path_odom, path_odom[1:]):
        dx = end[0] - start[0]
        dy = end[1] - start[1]
        length_m = hypot(dx, dy)
        if length_m == 0.0:
            continue

        direction = (dx / length_m, dy / length_m)
        inspected_m = min(length_m, remaining_m)

        for points in groups_odom:
            contact = _first_contact_on_segment(
                points, start, direction, inspected_m, half_width_m
            )
            if contact is not None:
                return True

        remaining_m -= inspected_m
        if remaining_m <= 0.0:
            break

    return False

