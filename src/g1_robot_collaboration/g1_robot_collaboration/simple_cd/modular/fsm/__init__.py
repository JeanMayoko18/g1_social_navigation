"""Common collaboration FSM for navigation configurations N-C and N-D.

Purpose:
    Coordinate the social episode lifecycle, maintain navigation
    and participant context, manage collaboration state transitions,
    and dispatch configuration-specific resolution policies.

    This package provides the common foundation for:
        N-C -> Autonomous social resolution (DEVIATE).
        N-D -> Dialogue-based social resolution (NEGOTIATE).

Components:
    collaboration.py
        CollaborationFSMMixin
        - Manage collaboration state transitions.
        - Record state entry timestamps.
        - Trace transitions and their reasons.

    social_events.py
        SocialEventsMixin
        - Validate and admit canonical social intrusion events.
        - Reject stale, duplicate or unrelated events.
        - Initialize social episodes and their effective configuration.
        - Preserve applicable consent or autonomous resolution memory.
        - Initiate social interruption through WAIT.

    goal_context.py
        GoalContextMixin
        - Maintain public navigation goal identity.
        - Manage social episode and participant scope.
        - Verify applicable human consent.
        - Process Nav2 execution feedback and terminal outcomes.

    resolution.py
        SocialResolutionMixin
        - Provide a single entry point for social resolution.
        - Apply common episode admission conditions.
        - Restore applicable retained human consent.
        - Dispatch autonomous or dialogue-based resolution.
        - Delegate communication failures to the adaptation policy.
        - Avoid duplication between configurations C and D.

Flow:
    ┌──────────────────────────────────────────────────────────┐
    │                   goal_context.py                       │
    │           Public goal and navigation feedback           │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                   social_events.py                      │
    │          Event admission and episode initialization     │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                   collaboration.py                      │
    │                  FSM state transitions                   │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │              STOPPING_FOR_SOCIAL_CONFLICT                │
    │                  Physical stop barrier                  │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                 ANNOUNCING_DETECTION                    │
    │                     communication/                      │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                     resolution.py                       │
    │                                                          │
    │              Common admission conditions                 │
    │                Retained consent check                    │
    │                Central policy dispatch                   │
    └────────────────────────────┬─────────────────────────────┘
                                 │
         ┌───────────────────────┼───────────────────────┐
         ▼                       ▼                       ▼
    ┌─────────────────┐ ┌─────────────────┐ ┌─────────────────┐
    │ Retained consent│ │       N-C       │ │       N-D       │
    │                 │ │     DEVIATE     │ │    NEGOTIATE    │
    │ Reuse confirmed │ │                 │ │                 │
    │    direction    │ │   Autonomous    │ │ Dialogue-based  │
    │                 │ │   resolution    │ │   resolution    │
    │                 │ │     mode_c/     │ │     mode_d/     │
    └────────┬────────┘ └────────┬────────┘ └────────┬────────┘
             │                   │                   │
             │                   │                   ├─────────────┐
             │                   │                   │             ▼
             │                   │                   │     ┌──────────────┐
             │                   │                   │     │ Communication│
             │                   │                   │     │   failure    │
             │                   │                   │     │              │
             │                   │                   │     │ adaptation/  │
             │                   │                   │     └──────────────┘
             │                   │                   │
             └───────────────────┼───────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                   Shared mechanisms                     │
    │                                                          │
    │        Execution · Communication · Supervision          │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                    Execution guards                      │
    └────────────────────────────┬─────────────────────────────┘
                                 │
                  ┌──────────────┴───────────────┐
                  ▼                              ▼
    ┌───────────────────────────┐ ┌────────────────────────────┐
    │    Execution not ready    │ │    Execution authorized    │
    │                           │ │                            │
    │     WAIT / Recovery       │ │        NAVIGATING          │
    └───────────────────────────┘ └────────────────────────────┘

                  Same public navigation goal

Integration:
    g1_social_common/
        Defines canonical collaboration FSM states.

    mode_c/
        Implements configuration-specific autonomous policies:
        resolution, optional assistance and recovery.

    mode_d/
        Implements configuration-specific negotiated policies:
        dialogue, directional confirmation, refusal and recovery.

    adaptation/
        Handles authorized transitions between configurations C and D.

    execution/
        Provides shared Gate transactions, stop barriers,
        navigation retries and guarded Nav2 handoff.

    communication/
        Provides shared social announcements and HRI transactions.

    supervision/
        Monitors deadlines, waiting states and recovery conditions.

Architectural principles:
    - Centralize common conditions and mechanisms.
    - Delegate only configuration-specific policies.
    - Maintain a single social resolution entry point.
    - Avoid duplicated implementations across C and D.
    - Separate policy decisions from execution mechanisms.
    - Preserve existing method override and delegation chains.

Constraints:
    - Maintain one common collaboration FSM for C and D.
    - Keep FSM states distinct from navigation configurations.
    - WAIT preserves the public navigation goal.
    - Human consent is not physical motion authorization.
    - Communication failure is distinct from human refusal.
    - State transitions never bypass execution guards.
    - Operational mode coordination remains external to this package.
"""
from .collaboration import CollaborationFSMMixin
from .social_events import SocialEventsMixin
from .goal_context import GoalContextMixin
from .resolution import SocialResolutionMixin
from .mode_coordination import CollaborationModeClient

__all__ = [
    "CollaborationFSMMixin",
    "SocialEventsMixin",
    "GoalContextMixin",
    "SocialResolutionMixin",
    "CollaborationModeClient",
]