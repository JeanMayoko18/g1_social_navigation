"""Supervise transitions across cognition and navigation.

Keep the active cognitive mode and navigation configuration separately.
Apply transition rules using the current encounter, assessment results,
and deadlines. A navigation transition may preserve the cognitive mode.
"""
from .supervisor import NavigationTransition, OMSupervisor
from .social_passage import DialogueReason, DialogueRequest, SocialModeTransition

__all__ = [
    "NavigationTransition",
    "OMSupervisor",
    "DialogueReason",
    "DialogueRequest",
    "SocialModeTransition",
]