"""Shared data for LiDAR targets and visual verification attempts."""

from dataclasses import dataclass
from enum import Enum


class ObstacleClass(str, Enum):
    """Classification of the LiDAR obstacle selected for verification."""

    HUMAN = "HUMAN"
    ORDINARY = "ORDINARY"

    # Inconclusive or expired verification; the obstacle may still exist.
    UNKNOWN = "UNKNOWN"


@dataclass(frozen=True)
class LidarTarget:
    """Immutable observation of a tracked LiDAR obstacle in the odom frame."""

    # Stable obstacle identity across scans, independent of YOLO.
    obstacle_id: str

    # ROS scan timestamp for temporal alignment with RGB-D observations.
    scan_stamp_ns: int

    # Obstacle position in the odom frame, updated across observations.
    x_odom_m: float
    y_odom_m: float


@dataclass(frozen=True)
class VerificationAttempt:
    """Time-bounded visual verification initiated upon entering N-B."""

    # Unique identifier assigned by the supervisor at each new N-B entry.
    attempt_id: str

    # Original LiDAR observation that triggered the verification.
    # Remains unchanged throughout the attempt.
    initial_target: LidarTarget

    # Fixed local deadline computed using time.monotonic_ns().
    # Subsequent LiDAR observations do not extend this deadline.
    # Ensures expiration even when YOLO does not respond.
    deadline_monotonic_ns: int