"""Convert a stamped LaserScan into beam observations and obstacle groups."""

from dataclasses import dataclass
from math import cos, hypot, isclose, isfinite, pi, sin
from typing import List, Optional, Tuple

from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformException

from ..navigation.path_obstacle import Point2D


@dataclass(frozen=True)
class ScanBeams:
    """Angular samples and scan-plane geometry at acquisition time."""

    frame_id: str
    angle_min: float
    angle_increment: float
    range_min: float
    range_max: float
    ranges: Tuple[float, ...]
    empty_range_value: Optional[float]

    # Origin of the published scan frame, expressed in odom.
    frame_origin_odom: Point2D

    # XY projections of the scan frame's unit axes into odom.
    x_axis_odom: Point2D
    y_axis_odom: Point2D

    def measured_point(self, index: int) -> Optional[Point2D]:
        """Return a measured endpoint in scan coordinates, if available."""
        distance = self.ranges[index]

        if (
            not isfinite(distance)
            or not self.range_min <= distance <= self.range_max
            or distance == self.empty_range_value
        ):
            return None

        angle = self.angle_min + index * self.angle_increment
        return distance * cos(angle), distance * sin(angle)

    def to_odom(self, point: Point2D) -> Point2D:
        """Transform a point from the published scan plane into odom XY."""
        x, y = point
        return (
            self.frame_origin_odom[0]
            + self.x_axis_odom[0] * x
            + self.y_axis_odom[0] * y,
            self.frame_origin_odom[1]
            + self.x_axis_odom[1] * x
            + self.y_axis_odom[1] * y,
        )


@dataclass(frozen=True)
class LidarScanFrame:
    """Obstacle groups and original beam observations from one scan."""

    scan_stamp_ns: int
    groups_odom: Tuple[Tuple[Point2D, ...], ...]

    # Older callers may construct a frame from timestamp and groups alone.
    beams: Optional[ScanBeams] = None


def _segment_scan(
    beams: ScanBeams,
    max_gap_m: float,
) -> List[List[Point2D]]:
    """Group consecutive measured endpoints in the published scan plane."""
    groups = []
    current = []
    first_beam_valid = False
    last_beam_valid = False

    for index in range(len(beams.ranges)):
        point = beams.measured_point(index)

        if index == 0:
            first_beam_valid = point is not None
        last_beam_valid = point is not None

        if point is None:
            if current:
                groups.append(current)
                current = []
            continue

        if current:
            last_x, last_y = current[-1]
            if hypot(point[0] - last_x, point[1] - last_y) > max_gap_m:
                groups.append(current)
                current = []

        current.append(point)

    if current:
        groups.append(current)

    step = abs(beams.angle_increment)
    full_turn = isclose(
        len(beams.ranges) * step,
        2.0 * pi,
        rel_tol=0.0,
        abs_tol=step * 0.25,
    )

    if full_turn and first_beam_valid and last_beam_valid and len(groups) > 1:
        first_x, first_y = groups[0][0]
        last_x, last_y = groups[-1][-1]

        if hypot(first_x - last_x, first_y - last_y) <= max_gap_m:
            groups[0] = groups.pop() + groups[0]

    return groups


def convert_lidar_scan(
    scan: LaserScan,
    tf_buffer: Buffer,
    *,
    max_gap_m: float,
    min_group_points: int,
    empty_range_value: Optional[float] = None,
) -> Optional[LidarScanFrame]:
    """Convert one snapshot scan using the transform at acquisition time."""
    if not isfinite(max_gap_m) or max_gap_m <= 0:
        raise ValueError("max_gap_m must be finite and positive")
    if min_group_points < 1:
        raise ValueError("min_group_points must be at least one")

    stamp = scan.header.stamp
    stamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec

    if (
        stamp_ns <= 0
        or not scan.header.frame_id
        or not len(scan.ranges)
        or not isfinite(scan.angle_min)
        or not isfinite(scan.angle_increment)
        or scan.angle_increment == 0
        or not 0 <= scan.range_min < scan.range_max
        or scan.time_increment != 0.0
    ):
        return None

    try:
        stamped_tf = tf_buffer.lookup_transform(
            "odom",
            scan.header.frame_id,
            Time.from_msg(stamp),
        )
    except TransformException:
        return None

    translation = stamped_tf.transform.translation
    rotation = stamped_tf.transform.rotation

    beams = ScanBeams(
        frame_id=scan.header.frame_id,
        angle_min=scan.angle_min,
        angle_increment=scan.angle_increment,
        range_min=scan.range_min,
        range_max=scan.range_max,
        ranges=tuple(scan.ranges),
        empty_range_value=empty_range_value,
        frame_origin_odom=(translation.x, translation.y),
        x_axis_odom=(
            1.0 - 2.0 * (rotation.y**2 + rotation.z**2),
            2.0 * (rotation.x * rotation.y + rotation.z * rotation.w),
        ),
        y_axis_odom=(
            2.0 * (rotation.x * rotation.y - rotation.z * rotation.w),
            1.0 - 2.0 * (rotation.x**2 + rotation.z**2),
        ),
    )

    groups_odom = []
    for group in _segment_scan(beams, max_gap_m):
        if len(group) >= min_group_points:
            groups_odom.append(tuple(beams.to_odom(point) for point in group))

    return LidarScanFrame(
        scan_stamp_ns=stamp_ns,
        groups_odom=tuple(groups_odom),
        beams=beams,
    )