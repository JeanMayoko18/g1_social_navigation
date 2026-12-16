"""Select LiDAR obstacles eligible for visual verification in N-B.

N-A monitors the intended path. A fresh obstacle in the anticipation
zone may trigger verification when camera use is permitted.
"""

from typing import Optional, Set

from ..attempts import VerificationAttemptManager
from ..obstacle_verification import LidarTarget, ObstacleClass
from .verification import VerificationOutcome


class LidarMode:
    """Apply the N-A entry criteria for obstacle verification."""

    def __init__(self, attempts: VerificationAttemptManager) -> None:
        self._attempts = attempts
        self._ordinary_obstacle_ids: Set[str] = set()

    def select_target(
        self,
        target: Optional[LidarTarget],
        *,
        on_path_in_anticipation_zone: bool,
        camera_permitted: bool,
    ) -> Optional[LidarTarget]:
        """Return the target eligible for N-B on this observation.

        The caller supplies a fresh, tracked LiDAR observation expressed
        in odom and evaluates its overlap with the current navigation path.
        """
        if target is None or not target.obstacle_id:
            return None

        if not on_path_in_anticipation_zone or not camera_permitted:
            return None

        if target.obstacle_id in self._ordinary_obstacle_ids:
            return None

        if not self._attempts.can_start(target.obstacle_id):
            return None

        return target

    def record_verification(self, outcome: VerificationOutcome) -> None:
        """Remember an ordinary classification for the current LiDAR track."""
        if outcome.classification == ObstacleClass.ORDINARY:
            obstacle_id = outcome.attempt.initial_target.obstacle_id
            self._ordinary_obstacle_ids.add(obstacle_id)

    def retire_obstacle(self, obstacle_id: str) -> None:
        """Forget the classification when the LiDAR tracker retires the track."""
        self._ordinary_obstacle_ids.discard(obstacle_id)