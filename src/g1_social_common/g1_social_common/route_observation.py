"""Evaluate clearance evidence for one coordinated navigation restart."""

from dataclasses import dataclass
from enum import Enum
from typing import AbstractSet, Optional, Tuple, Sequence
from math import atan2, cos, floor, hypot, isfinite, pi, sin

Point2D = Tuple[float, float]


Cell = Tuple[int, int]


class Corridor(Enum):
    BLOCKED = "BLOCKED"
    UNKNOWN = "UNKNOWN"
    CLEAR = "CLEAR"


def classify_cells(
    required: AbstractSet[Cell],
    observed_free: AbstractSet[Cell],
    occupied: AbstractSet[Cell],
) -> Corridor:
    """Assess one corridor using cells from the same observation and grid."""
    if not required:
        return Corridor.UNKNOWN

    if not required.isdisjoint(occupied):
        return Corridor.BLOCKED

    if required.issubset(observed_free):
        return Corridor.CLEAR

    return Corridor.UNKNOWN

@dataclass(frozen=True)
class ResumeKey:
    """Identify the supervisor encounter, public goal and exact Gate hold."""

    session: str
    encounter: str
    goal: str
    hold: str

class ResumeCheck:
    """Track persistent clearance and one START submission for an active hold."""

    def __init__(
        self,
        min_duration_ns: int,
        max_gap_ns: int,
        max_social_age_ns: int,
    ) -> None:
        if min(min_duration_ns, max_gap_ns, max_social_age_ns) <= 0:
            raise ValueError("Durations must be positive")

        self.min_duration_ns = min_duration_ns
        self.max_gap_ns = max_gap_ns
        self.max_social_age_ns = max_social_age_ns

        self.key: Optional[ResumeKey] = None
        self.latest_ns = 0
        self.since_ns: Optional[int] = None
        self.submitted = False

    def begin(self, key: ResumeKey) -> None:
        """Open an active hold. Repeated notifications preserve its history."""
        if key == self.key:
            return

        if not all((key.session, key.encounter, key.goal, key.hold)):
            raise ValueError("Incomplete resume key")

        self.key = key
        self.latest_ns = 0
        self.since_ns = None
        self.submitted = False

    def observe(self, key: ResumeKey, stamp_ns: int, state: Corridor) -> None:
        """Process each corridor observation once, in acquisition order."""
        if key != self.key or stamp_ns <= self.latest_ns:
            return

        gap_ns = stamp_ns - self.latest_ns
        self.latest_ns = stamp_ns

        if state is not Corridor.CLEAR:
            self.since_ns = None
        elif self.since_ns is None or gap_ns > self.max_gap_ns:
            self.since_ns = stamp_ns

    def ready(
        self,
        key: ResumeKey,
        now_ns: int,
        social_clear_ns: Optional[int],
    ) -> bool:
        """Recheck the current social and geometric evidence before START."""
        if key != self.key or self.submitted or self.since_ns is None:
            return False

        if social_clear_ns is None or not 0 < social_clear_ns <= self.latest_ns:
            return False

        return (
            self.latest_ns - self.since_ns >= self.min_duration_ns
            and 0 <= now_ns - self.latest_ns <= self.max_gap_ns
            and now_ns - social_clear_ns <= self.max_social_age_ns
        )

    def mark_submitted(self, key: ResumeKey) -> None:
        """Consume this restart after the Gate command receives a request ID."""
        if key == self.key:
            self.submitted = True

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

def avoids_hits(points, hits, radius):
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

