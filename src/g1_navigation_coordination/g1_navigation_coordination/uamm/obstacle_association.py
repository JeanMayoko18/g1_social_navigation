"""Assess whether a measured human track matches the active LiDAR target."""

from dataclasses import dataclass
from math import hypot, isfinite
from typing import Optional, Sequence, Tuple

from ..navigation.obstacle_verification import (
    LidarTarget,
    ObstacleClass,
    VerificationAttempt,
)


@dataclass(frozen=True)
class PersonObservation:
    """One confirmed identity with a measured RGB-D position in odom."""

    tracking_session_id: str
    person_id: str
    identity_generation: int
    x_odom_m: float
    y_odom_m: float
    detection_score: float


@dataclass(frozen=True)
class AssociationPolicy:
    """Thresholds supplied by the coordinator for one verification attempt."""

    max_distance_m: float
    min_detection_score: float
    max_sensor_skew_ns: int
    max_observation_age_ns: int
    max_frame_gap_ns: int
    required_observations: int

    def __post_init__(self) -> None:
        if not isfinite(self.max_distance_m) or self.max_distance_m <= 0:
            raise ValueError("max_distance_m must be finite and positive")
        if not 0.0 <= self.min_detection_score <= 1.0:
            raise ValueError("min_detection_score must be between 0 and 1")
        if self.max_sensor_skew_ns < 0:
            raise ValueError("max_sensor_skew_ns must be non-negative")
        if self.max_observation_age_ns <= 0 or self.max_frame_gap_ns <= 0:
            raise ValueError("Observation age and frame gap must be positive")
        if self.required_observations < 1:
            raise ValueError("At least one observation is required")


class ObstacleAssociation:
    """Accumulate spatially consistent evidence for one N-B attempt."""

    def __init__(
        self,
        attempt: VerificationAttempt,
        activation_stamp_ns: int,
        policy: AssociationPolicy,
    ) -> None:
        self.attempt_id = attempt.attempt_id
        self.obstacle_id = attempt.initial_target.obstacle_id
        self.activation_stamp_ns = activation_stamp_ns
        self.policy = policy

        self._last_image_stamp_ns = 0
        self._track: Optional[Tuple[str, str, int]] = None
        self._count = 0

    @property
    def confirmed_identity(self) -> Optional[Tuple[str, str, int]]:
        """Return the identity that satisfied the persistence requirement."""
        if self._count < self.policy.required_observations:
            return None

        return self._track
    
    def _reset_matches(self) -> None:
        self._track = None
        self._count = 0

    def assess(
        self,
        *,
        target: LidarTarget,
        image_stamp_ns: int,
        now_ros_ns: int,
        observation_complete: bool,
        people: Sequence[PersonObservation],
    ) -> Optional[ObstacleClass]:
        """Return HUMAN on confirmation, or None while evidence is inconclusive."""
        if target.obstacle_id != self.obstacle_id:
            return None

        # Ignore pre-activation, duplicate, and out-of-order images.
        if image_stamp_ns <= max(
            self.activation_stamp_ns, self._last_image_stamp_ns
        ):
            return None

        # A future stamp must not advance the accepted image timeline.
        if image_stamp_ns > now_ros_ns:
            self._reset_matches()
            return None

        gap_ns = image_stamp_ns - self._last_image_stamp_ns
        self._last_image_stamp_ns = image_stamp_ns
        if gap_ns > self.policy.max_frame_gap_ns:
            self._reset_matches()

        scan_age_ns = now_ros_ns - target.scan_stamp_ns
        image_age_ns = now_ros_ns - image_stamp_ns
        sensor_skew_ns = abs(target.scan_stamp_ns - image_stamp_ns)

        if (
            not observation_complete
            or not isfinite(target.x_odom_m)
            or not isfinite(target.y_odom_m)
            or not 0 <= scan_age_ns <= self.policy.max_observation_age_ns
            or image_age_ns > self.policy.max_observation_age_ns
            or sensor_skew_ns > self.policy.max_sensor_skew_ns
        ):
            self._reset_matches()
            return None

        nearby = []
        for person in people:
            if (
                not isfinite(person.x_odom_m)
                or not isfinite(person.y_odom_m)
                or not 0.0 <= person.detection_score <= 1.0
            ):
                self._reset_matches()
                return None

            distance_m = hypot(
                person.x_odom_m - target.x_odom_m,
                person.y_odom_m - target.y_odom_m,
            )
            if distance_m <= self.policy.max_distance_m:
                nearby.append(person)

        # Two plausible people leave the target identity ambiguous.
        if len(nearby) != 1:
            self._reset_matches()
            return None

        person = nearby[0]
        if (
            person.detection_score < self.policy.min_detection_score
            or not person.tracking_session_id
            or not person.person_id
            or person.identity_generation <= 0
        ):
            self._reset_matches()
            return None

        track = (
            person.tracking_session_id,
            person.person_id,
            person.identity_generation,
        )
        if track != self._track:
            self._track = track
            self._count = 0

        self._count += 1
        if self._count >= self.policy.required_observations:
            return ObstacleClass.HUMAN

        return None