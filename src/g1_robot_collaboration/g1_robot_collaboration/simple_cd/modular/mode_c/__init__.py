"""Autonomous social resolution policies for navigation configuration N-C.

Purpose:
    Resolve social navigation conflicts autonomously through DEVIATE,
    without requiring human dialogue or directional consent.

    Mode C defines configuration-specific decisions while relying
    on shared collaboration, communication, supervision and
    navigation execution mechanisms.

    Nav2 remains responsible for route planning and obstacle avoidance.

Components:
    autonomous_resolution.py
        AutonomousResolutionMixin
        - Handle autonomous social resolution entry.
        - Request navigation release with direction NONE.
        - Apply Mode-C-specific handoff preparation.
        - Require revocation of previous directional constraints.

    assistance.py
        ModeCAssistanceMixin
        - Define the optional passage assistance policy.
        - Avoid repeated assistance requests.
        - Define Mode-C-specific announcement content.
        - Handle terminal assistance speech outcomes.
        - Delegate retry requests to shared execution mechanisms.

    recovery.py
        ModeCRecoveryMixin
        - Handle missing assistance speech feedback.
        - Preserve autonomous assistance memory.
        - Apply the existing recovery delay.
        - Delegate navigation retry to the shared mechanism.

Flow:
    ┌──────────────────────────────────────────────────────────┐
    │                   fsm/resolution.py                      │
    │                  Central policy dispatch                 │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                         N-C                              │
    │                       DEVIATE                            │
    │                autonomous_resolution.py                 │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                 Shared navigation release                │
    │                  Mode-C preparation                      │
    │                    Direction NONE                        │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                  Execution guards                        │
    │                Guarded Nav2 handoff                      │
    └────────────────────────────┬─────────────────────────────┘
                                 │
                  ┌──────────────┴───────────────┐
                  ▼                              ▼
    ┌───────────────────────────┐ ┌────────────────────────────┐
    │    Execution confirmed    │ │    No executable route     │
    │                           │ │                            │
    │        NAVIGATING         │ │      Retain safe hold      │
    └───────────────────────────┘ └──────────────┬─────────────┘
                                                 ▼
                                  ┌────────────────────────────┐
                                  │       assistance.py        │
                                  │   Optional assistance      │
                                  └──────────────┬─────────────┘
                                                 ▼
                                  ┌────────────────────────────┐
                                  │  Shared speech transaction │
                                  │       communication/       │
                                  └──────────────┬─────────────┘
                                                 │
                                 ┌───────────────┴──────────────┐
                                 ▼                              ▼
                  ┌──────────────────────────┐ ┌─────────────────────────┐
                  │ Terminal speech outcome  │ │ Missing speech feedback │
                  │                          │ │                         │
                  │      assistance.py       │ │       recovery.py       │
                  │    Request reevaluation  │ │    Recovery decision    │
                  └────────────┬─────────────┘ └───────────┬─────────────┘
                               │                           │
                               └─────────────┬─────────────┘
                                             ▼
    ┌──────────────────────────────────────────────────────────┐
    │                  Shared retry mechanism                  │
    │                 execution/nav2_retry.py                  │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                    Recovery supervision                  │
    │                                                          │
    │               Existing execution guards                  │
    │               Same public navigation goal                │
    └──────────────────────────────────────────────────────────┘

Integration:
    fsm/
        Provides common episode context, state transitions
        and central resolution dispatch.

    execution/
        Provides shared stop confirmation, Gate transactions,
        directional constraint checks, Nav2 handoff and retries.

    communication/
        Provides shared explanation publication and
        speech transaction management.

    supervision/
        Monitors assistance deadlines, navigation feedback
        and recovery conditions.

    adaptation/
        Handles authorized transitions from N-D to N-C
        without duplicating autonomous resolution policies.

    mode_d/
        Implements negotiated resolution independently,
        while sharing the same collaboration mechanisms.

Architectural principles:
    - Implement only configuration-specific autonomous policies.
    - Centralize common C/D conditions and mechanisms.
    - Separate resolution decisions from navigation execution.
    - Delegate ROS interfaces to the collaboration manager node.
    - Preserve existing method override and delegation chains.

Constraints:
    - Native Mode C does not require human consent.
    - Do not impose a negotiated LEFT/RIGHT direction.
    - Previous directional constraints must be revoked.
    - Assistance does not constitute negotiation.
    - Missing speech feedback does not imply consent.
    - WAIT preserves the public navigation goal.
    - Recovery never bypasses execution guards.
    - Operational mode coordination remains external.
"""
from .autonomous_resolution import AutonomousResolutionMixin
from .assistance import ModeCAssistanceMixin
from .recovery import ModeCRecoveryMixin
from .detour_review import ModeCDetourReviewMixin
from .path_recheck import (
    ModeCPathRecheck,
    ModeCPathResumeMixin
)

__all__ = [
    "AutonomousResolutionMixin",
    "ModeCAssistanceMixin",
    "ModeCRecoveryMixin",
    "ModeCDetourReviewMixin",
    "ModeCPathRecheck",
    "ModeCPathResumeMixin",
]
