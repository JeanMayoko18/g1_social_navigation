"""Manage the lifecycle of obstacle verification attempts.

Workflow:
    1. N-A detects and tracks a LiDAR obstacle.
    2. The supervisor checks verification eligibility (can_start).
    3. Entering N-B opens a new verification attempt (start).
    4. Subsequent scans preserve the attempt ID and its deadline.
    5. A valid visual response completes the attempt (complete).
    6. If the deadline is reached, the attempt expires as UNKNOWN (expire).
    7. After UNKNOWN, the supervisor returns to N-A, where evidence
       gathering continues during the per-obstacle retry delay.
       The UAMM may propose YIELD to reduce navigation speed
       while uncertainty persists, subject to execution validation.
    8. Once retry conditions are satisfied, a new N-B attempt may begin.

Example:
    N-A     -> obstacle_17
    N-B     -> obstacle_17, attempt_1
    UNKNOWN -> N-A + evidence gathering + retry delay
               YIELD when permitted by execution guards
    N-B     -> obstacle_17, attempt_2 (when retry is allowed)

Responsibilities:
    - Maintain one active verification attempt.
    - Preserve the initial observation, attempt ID and deadline.
    - Reject stale or late visual responses.
    - Enforce verification deadlines and per-obstacle retry delays.
    - Limit repeated N-A/N-B oscillations.

Integration:
    obstacle_verification.py defines the shared data structures.
    The UAMM assesses uncertainty and proposes mitigation.
    The OM Supervisor controls transitions and calls this manager.
    LiDAR tracking maintains obstacle identity across scans.

Constraints:
    - UNKNOWN does not imply obstacle absence or a clear passage.
    - Retry delays do not interrupt LiDAR monitoring.
    - Navigation configurations and mitigation actions are independent.
    - Returning to N-A does not imply nominal-speed navigation.
    - Execution validation remains independent of mode transitions.

This module is independent of ROS and does not select modes,
execute transitions or authorize robot motion.
"""

import time
from typing import Dict, Optional
from uuid import uuid4
from math import isfinite

from .obstacle_verification import (
    LidarTarget,
    ObstacleClass,
    VerificationAttempt,
)


class VerificationAttemptManager:
    """Manage the lifecycle of obstacle verification attempts."""

    def __init__(
        self,
        timeout_s: float,
        retry_delay_s: float,
    ) -> None:
        """Initialize verification and retry durations."""
        if not isfinite(timeout_s) or not isfinite(retry_delay_s):
            raise ValueError("Verification and retry durations must be finite")

        self._timeout_ns = int(timeout_s * 1e9)
        self._retry_delay_ns = int(retry_delay_s * 1_000_000_000)

        if self._timeout_ns < 1 or self._retry_delay_ns < 1:
            raise ValueError("Verification and retry durations must be positive") 

        # Only one verification attempt can be active at a time.
        self._active: Optional[VerificationAttempt] = None

        # Earliest retry time for each inconclusive obstacle.
        self._retry_after_ns: Dict[str, int] = {}

    @property
    def active(self) -> Optional[VerificationAttempt]:
        """Return the currently active attempt."""
        return self._active

    def can_start(self, obstacle_id: str) -> bool:
        """Check whether a new verification attempt is allowed."""
        if self._active is not None:
            return False

        retry_after = self._retry_after_ns.get(obstacle_id, 0)
        return time.monotonic_ns() >= retry_after

    def start(
        self,
        target: LidarTarget,
    ) -> Optional[VerificationAttempt]:
        """Open a new attempt upon entering N-B."""

        # Preserve the active attempt across scans of the same obstacle.
        if self._active is not None:
            if self.is_expired():
                # Leave the terminal outcome for the supervisor to consume.
                return None

            if self._active.initial_target.obstacle_id == target.obstacle_id:
                return self._active

            return None

        if not self.can_start(target.obstacle_id):
            return None

        self._active = VerificationAttempt(
            attempt_id=uuid4().hex,
            initial_target=target,
            deadline_monotonic_ns=(
                time.monotonic_ns() + self._timeout_ns
            ),
        )

        return self._active

    def is_expired(self) -> bool:
        """Check whether the active attempt has reached its deadline."""
        return (
            self._active is not None
            and time.monotonic_ns()
            >= self._active.deadline_monotonic_ns
        )

    def complete(
        self,
        attempt_id: str,
        result: ObstacleClass,
    ) -> Optional[ObstacleClass]:
        """Complete the active attempt and apply the retry policy."""

        # Ignore stale responses from previous attempts.
        if self._active is None:
            return None

        if self._active.attempt_id != attempt_id:
            return None

        now_ns = time.monotonic_ns()
        obstacle_id = self._active.initial_target.obstacle_id

        # Reject visual results received after the deadline.
        if now_ns >= self._active.deadline_monotonic_ns:
            result = ObstacleClass.UNKNOWN

        # Prevent immediate re-verification of an inconclusive obstacle.
        if result == ObstacleClass.UNKNOWN:
            self._retry_after_ns[obstacle_id] = (
                now_ns + self._retry_delay_ns
            )
        else:
            self._retry_after_ns.pop(obstacle_id, None)

        self._active = None

        return result

    def expire(self) -> Optional[ObstacleClass]:
        """Complete an expired attempt as UNKNOWN."""
        if self._active is None or not self.is_expired():
            return None

        return self.complete(
            self._active.attempt_id,
            ObstacleClass.UNKNOWN,
        )

    def cancel(self) -> None:
        """Cancel the active attempt without applying a retry delay."""
        self._active = None

    def reset(self) -> None:
        """Clear active verification and retry history."""
        self._active = None
        self._retry_after_ns.clear()