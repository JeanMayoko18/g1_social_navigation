"""Evaluate clearance evidence for one coordinated navigation restart."""

from dataclasses import dataclass
from enum import Enum
from typing import AbstractSet, Optional, Tuple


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