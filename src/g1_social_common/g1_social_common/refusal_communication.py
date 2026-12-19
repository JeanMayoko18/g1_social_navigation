"""Communication restrictions for one post-refusal social encounter."""

from dataclasses import dataclass
from typing import Tuple


@dataclass(frozen=True)
class RefusalCommunication:
    """Store explicit preferences for the participant of one social scope."""

    scope: Tuple
    no_further_questions: bool = False
    silent_detour_requested: bool = False

    def __post_init__(self):
        if not isinstance(self.scope, tuple) or not self.scope or not any(self.scope):
            raise ValueError("An active social scope is required")
        if type(self.no_further_questions) is not bool:
            raise TypeError("no_further_questions must be a boolean")
        if type(self.silent_detour_requested) is not bool:
            raise TypeError("silent_detour_requested must be a boolean")

    def record(self, *, no_further_questions=False, silent_detour_requested=False):
        """Accumulate confirmed restrictions within this encounter."""
        if type(no_further_questions) is not bool:
            raise TypeError("no_further_questions must be a boolean")
        if type(silent_detour_requested) is not bool:
            raise TypeError("silent_detour_requested must be a boolean")
        return RefusalCommunication(
            scope=self.scope,
            no_further_questions=self.no_further_questions or no_further_questions,
            silent_detour_requested=self.silent_detour_requested or silent_detour_requested,
        )

    def renewal_permitted(self, current_scope, *, dialogue_permitted):
        """Evaluate the communication gate for renewing this encounter."""
        return (
            current_scope == self.scope
            and dialogue_permitted is True
            and not self.no_further_questions
        )

    def should_announce_detour(self, current_scope, *, context_requires_silence):
        """Evaluate speech for a validated detour of this encounter."""
        return (
            current_scope == self.scope
            and context_requires_silence is False
            and not self.silent_detour_requested
        )
