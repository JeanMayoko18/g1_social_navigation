"""Recheck the initially blocked path using the common LaserScan interface."""

from math import atan2, cos, floor, hypot, isfinite, pi, sin
from typing import Optional, Sequence

from ..navigation.path_obstacle import Point2D, has_measured_path_obstacle
from ..navigation.resumption import Corridor
from .lidar_scan import LidarScanFrame, ScanBeams


def _target_beam_index(
    beams: ScanBeams,
    target_odom: Point2D,
) -> Optional[int]:
    """Locate the original target direction in the current scan."""
    count = len(beams.ranges)
    if count == 0:
        return None

    dx = target_odom[0] - beams.frame_origin_odom[0]
    dy = target_odom[1] - beams.frame_origin_odom[1]

    # Invert the scan plane's XY projection into odom.
    xx, yx = beams.x_axis_odom
    xy, yy = beams.y_axis_odom
    determinant = xx * yy - xy * yx

    if not isfinite(determinant) or abs(determinant) < 1e-9:
        return None

    scan_x = (yy * dx - xy * dy) / determinant
    scan_y = (xx * dy - yx * dx) / determinant
    target_range = hypot(scan_x, scan_y)

    if (
        not isfinite(target_range)
        or target_range == 0.0
        or not beams.range_min <= target_range <= beams.range_max
    ):
        return None

    # Align the bearing with the scan interval. This also handles scans
    # crossing +/-pi and producers using a negative angle increment.
    step = beams.angle_increment
    middle = beams.angle_min + (count - 1) * step / 2.0
    delta = atan2(scan_y, scan_x) - middle
    bearing = middle + atan2(sin(delta), cos(delta))
    index = floor((bearing - beams.angle_min) / step + 0.5)

    if 0 <= index < count:
        return index

    # The first and last bins are adjacent for a full-turn scan.
    if abs(count * abs(step) - 2.0 * pi) <= abs(step) / 2.0:
        return index % count

    return None


def classify_path_scan(
    frame: LidarScanFrame,
    *,
    path_odom: Sequence[Point2D],
    target_odom: Point2D,
    lookahead_m: float,
    half_width_m: float,
) -> Corridor:
    """Report measured blockage or disappearance on the initial route."""
    if len(path_odom) < 2 or any(
        not isfinite(x) or not isfinite(y) for x, y in path_odom
    ):
        return Corridor.UNKNOWN

    # The caller retains singleton returns in frame.groups_odom.
    # An obstacle anywhere on the inspected portion takes precedence.
    if has_measured_path_obstacle(
        path_odom,
        frame.groups_odom,
        lookahead_m=lookahead_m,
        half_width_m=half_width_m,
    ):
        return Corridor.BLOCKED

    beams = frame.beams
    if beams is None:
        return Corridor.UNKNOWN

    index = _target_beam_index(beams, target_odom)
    if index is None:
        return Corridor.UNKNOWN

    distance = beams.ranges[index]

    # An explicit no-return bin is usable as absence of a measured hit.
    if distance == float("inf"):
        return Corridor.CLEAR

    if beams.empty_range_value is not None and distance == beams.empty_range_value:
        return Corridor.CLEAR

    if not isfinite(distance) or not beams.range_min <= distance <= beams.range_max:
        return Corridor.UNKNOWN

    # A nearer off-path return can mask the previous obstacle location.
    # A finite return reaching or passing that location supports reevaluation.
    dx = target_odom[0] - beams.frame_origin_odom[0]
    dy = target_odom[1] - beams.frame_origin_odom[1]
    angle = beams.angle_min + index * beams.angle_increment
    ux = beams.x_axis_odom[0] * cos(angle) + beams.y_axis_odom[0] * sin(angle)
    uy = beams.x_axis_odom[1] * cos(angle) + beams.y_axis_odom[1] * sin(angle)
    projected_hit_range = distance * hypot(ux, uy)

    if projected_hit_range < hypot(dx, dy):
        return Corridor.UNKNOWN

    return Corridor.CLEAR