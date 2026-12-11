"""Track LiDAR obstacle groups in odom and retain timestamped observations."""

from collections import deque
from dataclasses import dataclass
from math import hypot, isfinite
from typing import Deque, Dict, List, Optional, Sequence, Tuple
from uuid import uuid4

from .obstacle_verification import LidarTarget
from .path_obstacle import LidarCluster, Point2D


@dataclass(frozen=True)
class LidarTrackingUpdate:
    """Measured clusters and track retirements from one accepted scan."""

    clusters: Tuple[LidarCluster, ...]
    retired_ids: Tuple[str, ...]


@dataclass(frozen=True)
class _MeasuredGroup:
    """Finite points and their center in odom for one scan."""

    points: Tuple[Point2D, ...]
    center: Point2D


class LidarTracker:
    """Associate measured groups across scans and retain recent track history."""

    def __init__(
        self,
        *,
        association_distance_m: float,
        track_timeout_ns: int,
        history_duration_ns: int,
    ) -> None:
        if not isfinite(association_distance_m) or association_distance_m <= 0:
            raise ValueError("association_distance_m must be finite and positive")
        if track_timeout_ns <= 0 or history_duration_ns <= 0:
            raise ValueError("Tracking durations must be positive")

        self._association_distance_m = association_distance_m
        self._track_timeout_ns = track_timeout_ns
        self._history_duration_ns = history_duration_ns

        self._tracks: Dict[str, Deque[LidarTarget]] = {}
        self._last_scan_ns = 0

    def update(
        self,
        scan_stamp_ns: int,
        groups_odom: Sequence[Sequence[Point2D]],
    ) -> Optional[LidarTrackingUpdate]:
        """Process one scan of segmented point groups in the odom frame.

        Return None for a duplicate or out-of-order scan. An accepted empty
        scan can retire old tracks and produces an empty cluster collection.
        """
        if scan_stamp_ns <= self._last_scan_ns:
            return None

        groups = self._measure_groups(groups_odom)
        self._last_scan_ns = scan_stamp_ns
        retired_ids = self._retire_expired(scan_stamp_ns)

        # Build all candidate associations before changing any track.
        candidates: List[List[str]] = []
        candidate_counts: Dict[str, int] = {}

        for group in groups:
            matches = self._compatible_tracks(group.center)
            candidates.append(matches)
            for obstacle_id in matches:
                candidate_counts[obstacle_id] = (
                    candidate_counts.get(obstacle_id, 0) + 1
                )

        clusters = []
        for group, matches in zip(groups, candidates):
            if not matches:
                obstacle_id = uuid4().hex
                self._tracks[obstacle_id] = deque()
            elif len(matches) == 1 and candidate_counts[matches[0]] == 1:
                obstacle_id = matches[0]
            else:
                # Ambiguous association: keep prior tracks until timeout.
                continue

            target = LidarTarget(
                obstacle_id=obstacle_id,
                scan_stamp_ns=scan_stamp_ns,
                x_odom_m=group.center[0],
                y_odom_m=group.center[1],
            )
            self._record(target)
            clusters.append(LidarCluster(target=target, points_odom=group.points))

        return LidarTrackingUpdate(
            clusters=tuple(clusters),
            retired_ids=tuple(retired_ids),
        )

    def observation_at(
        self,
        obstacle_id: str,
        image_stamp_ns: int,
        *,
        max_skew_ns: int,
    ) -> Optional[LidarTarget]:
        """Find the closest measured sample of this track to the RGB timestamp."""
        if max_skew_ns < 0:
            raise ValueError("max_skew_ns must be non-negative")

        history = self._tracks.get(obstacle_id)
        if not history or image_stamp_ns <= 0:
            return None

        closest = min(
            history,
            key=lambda sample: abs(sample.scan_stamp_ns - image_stamp_ns),
        )
        if abs(closest.scan_stamp_ns - image_stamp_ns) > max_skew_ns:
            return None

        return closest

    @staticmethod
    def _measure_groups(
        groups_odom: Sequence[Sequence[Point2D]],
    ) -> List[_MeasuredGroup]:
        """Compute a center for each nonempty group of finite scan points."""
        measured = []

        for group in groups_odom:
            points = tuple(
                (x, y) for x, y in group if isfinite(x) and isfinite(y)
            )
            if not points:
                continue

            center = (
                sum(x for x, _ in points) / len(points),
                sum(y for _, y in points) / len(points),
            )
            measured.append(_MeasuredGroup(points=points, center=center))

        return measured

    def _compatible_tracks(self, center: Point2D) -> List[str]:
        """Find prior tracks within the association radius."""
        matches = []
        for obstacle_id, history in self._tracks.items():
            last = history[-1]
            distance = hypot(
                center[0] - last.x_odom_m,
                center[1] - last.y_odom_m,
            )
            if distance <= self._association_distance_m:
                matches.append(obstacle_id)

        return matches

    def _record(self, target: LidarTarget) -> None:
        """Append a measured sample and discard old samples of this track."""
        history = self._tracks[target.obstacle_id]
        history.append(target)

        oldest_stamp_ns = target.scan_stamp_ns - self._history_duration_ns
        while history[0].scan_stamp_ns < oldest_stamp_ns:
            history.popleft()

    def _retire_expired(self, scan_stamp_ns: int) -> List[str]:
        """Retire tracks whose last observation reached the tracking timeout."""
        retired = [
            obstacle_id
            for obstacle_id, history in self._tracks.items()
            if scan_stamp_ns - history[-1].scan_stamp_ns >= self._track_timeout_ns
        ]
        for obstacle_id in retired:
            del self._tracks[obstacle_id]

        return retired