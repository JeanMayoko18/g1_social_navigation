"""Historical C/D collaboration architecture.

Purpose:
    Preserve the original collaboration implementation
    as an independent architecture.

Integration:
    Selected by the historical C/D collaboration manager.

Constraints:
    Do not import modular policy implementations.
    Preserve the original functional behavior.
"""
from .manager_policy import LegacyManagerPolicyMixin

from .negotiated_adaptation import NegotiatedAdaptationMixin
from .goal_context import GoalContextMixin
from .social_events import SocialEventsMixin
from .interaction import InteractionMixin
from .navigation_pipeline import NavigationPipelineMixin
from .announcements import AnnouncementsMixin
from .supervision import SupervisionMixin

__all__ = [
    "LegacyManagerPolicyMixin",
    "NegotiatedAdaptationMixin",
    "GoalContextMixin",
    "SocialEventsMixin",
    "InteractionMixin",
    "NavigationPipelineMixin",
    "AnnouncementsMixin",
    "SupervisionMixin",
]
