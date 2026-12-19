"""Describe confirmed social blockages that can justify negotiation."""

from dataclasses import dataclass
from enum import Enum


class DialogueReason(str, Enum):
    POST_REFUSAL_RENEWAL = "POST_REFUSAL_RENEWAL"
    ONLY_PASSAGE_BLOCKED = "ONLY_PASSAGE_BLOCKED"
    SECOND_DETOUR_UNAVAILABLE = "SECOND_DETOUR_UNAVAILABLE"
    SECOND_DETOUR_BLOCKED = "SECOND_DETOUR_BLOCKED"
    DETOUR_BLOCKED_BY_NEW_PERSON = "DETOUR_BLOCKED_BY_NEW_PERSON"
    PASSAGE_BLOCKED_BY_GROUP = "PASSAGE_BLOCKED_BY_GROUP"


@dataclass(frozen=True)
class DialogueRequest:
    """Report a negotiable blockage in the current navigation encounter."""

    encounter_id: str
    reason: DialogueReason
    human_blockage_confirmed: bool
    negotiation_can_free_passage: bool
    navigation_goal_id: str = ""
    start_request_id: str = ""
    blockage_evidence_id: str = ""


@dataclass(frozen=True)
class SocialModeTransition:
    """Record a mode change during an existing social encounter."""

    encounter_id: str
    previous_mode: str
    current_mode: str
    reason: str