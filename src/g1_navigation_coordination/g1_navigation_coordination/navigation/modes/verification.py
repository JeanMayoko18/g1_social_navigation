"""Define how N-B closes an obstacle verification attempt."""

from dataclasses import dataclass
from typing import Optional

from ..attempts import VerificationAttemptManager
from ..obstacle_verification import ObstacleClass, VerificationAttempt


@dataclass(frozen=True)
class VerificationOutcome:
    """Preserve the attempt, accepted classification, and reason for supervision."""

    attempt: VerificationAttempt
    classification: ObstacleClass
    reason: str

    @property
    def proposed_mode(self) -> str:
        """Propose N-C for a confirmed human and N-A otherwise."""
        if self.classification == ObstacleClass.HUMAN:
            return "N-C"
        return "N-A"


class VerificationMode:
    """Handle terminal assessments and deadline expiry in N-B."""

    def __init__(self, attempts: VerificationAttemptManager) -> None:
        self._attempts = attempts

    def on_result(
        self,
        attempt_id: str,
        classification: ObstacleClass,
        reason: str,
    ) -> Optional[VerificationOutcome]:
        """Close the named attempt using the manager's accepted result."""
        attempt = self._attempts.active
        if attempt is None or attempt.attempt_id != attempt_id:
            return None

        accepted = self._attempts.complete(attempt_id, classification)
        if accepted is None:
            return None

        # A late HUMAN or ORDINARY result is converted to UNKNOWN.
        if accepted != classification:
            reason = "VERIFICATION_TIMEOUT"

        return VerificationOutcome(attempt, accepted, reason)

    def on_timer(self) -> Optional[VerificationOutcome]:
        """Close an expired attempt even when no camera message arrives."""
        attempt = self._attempts.active
        if attempt is None:
            return None

        accepted = self._attempts.expire()
        if accepted is None:
            return None

        return VerificationOutcome(attempt, accepted, "VERIFICATION_TIMEOUT")