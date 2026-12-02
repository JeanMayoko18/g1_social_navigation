"""Coordinate social navigation adaptation between configurations N-C and N-D.

Purpose:
    Manage configuration transitions when the current social
    resolution policy cannot successfully resolve an episode.

    Preserve the public navigation goal, social episode identity
    and existing execution requirements throughout adaptation.

    Separate adaptation decisions from configuration-specific
    resolution policies and shared navigation execution mechanisms.

    Adaptation changes the effective navigation configuration
    without modifying the launch-wide interaction parameter.

Components:
    negotiated_adaptation.py
        NegotiatedAdaptationMixin

        - Initialize and own negotiated adaptation transactions.
        - Request an exact navigation hold.
        - Manage the adaptation-specific human dialogue.
        - Process adaptation permission and refusal.
        - Distinguish human silence from technical failure.
        - Coordinate exact HRI transaction closure.
        - Announce the established adaptation outcome.
        - Monitor adaptation transaction phases.
        - Delegate autonomous release to the shared mechanism.

    autonomous_fallback.py
        AutonomousFallbackMixin
        ProtectedAutonomousFallbackMixin

        - Validate autonomous fallback admission.
        - Classify unresolved human interaction causes.
        - Preserve fallback goal and social episode identity.
        - Clear unconfirmed human preferences.
        - Coordinate previous HRI transaction detachment.
        - Announce the autonomous readaptation cause.
        - Monitor autonomous announcement completion.
        - Prevent silent fallback from negotiated resolution.
        - Apply the resolved autonomous adaptation context.
        - Delegate navigation release to the shared mechanism.

Main flow:
    ┌──────────────────────────────────────────────────────────┐
    │                         N-D                              │
    │                      NEGOTIATE                           │
    │                                                          │
    │                Negotiated social resolution            │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                Resolution cannot continue              │
    └────────────────────────────┬─────────────────────────────┘
                                 │
            ┌────────────────────┼─────────────────────┐
            ▼                    ▼                     ▼
    ┌──────────────────┐ ┌──────────────────┐ ┌──────────────────┐
    │ Explicit refusal │ │ Dialogue failure │ │ Directional      │
    │    of passage    │ │                  │ │ resolution failure│
    │                  │ │                  │ │                  │
    │ mode_d/refusal.py│ │ Autonomous       │ │ Negotiated       │
    │                  │ │ fallback         │ │ adaptation       │
    └─────────┬────────┘ └─────────┬────────┘ └─────────┬────────┘
              ▼                    ▼                    ▼
    ┌──────────────────┐ ┌──────────────────┐ ┌──────────────────┐
    │       WAIT       │ │ autonomous_      │ │ negotiated_      │
    │                  │ │ fallback.py      │ │ adaptation.py    │
    │ Preserve goal G  │ │                  │ │                  │
    └──────────────────┘ └─────────┬────────┘ └─────────┬────────┘
                                   │                    │
                                   └─────────┬──────────┘
                                             ▼
    ┌──────────────────────────────────────────────────────────┐
    │                  Adaptation outcome                      │
    │                                                          │
    │              Preserve public goal identity              │
    │              Preserve social episode identity           │
    │              Preserve execution requirements            │
    └────────────────────────────┬─────────────────────────────┘
                                 │
                  ┌──────────────┴───────────────┐
                  ▼                              ▼
    ┌───────────────────────────┐ ┌────────────────────────────┐
    │       N-D retained        │ │        N-C selected        │
    │                           │ │                            │
    │     Existing recovery     │ │     Autonomous context     │
    │       mode_d/             │ │      Direction NONE        │
    └─────────────┬─────────────┘ └──────────────┬─────────────┘
                  │                              │
                  │                              ▼
                  │               ┌────────────────────────────┐
                  │               │          mode_c/           │
                  │               │          DEVIATE           │
                  │               └──────────────┬─────────────┘
                  │                              │
                  └──────────────┬───────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                  Shared execution pipeline              │
    │                                                          │
    │                 Existing execution guards              │
    │                 Same public navigation goal             │
    └──────────────────────────────────────────────────────────┘

Negotiated adaptation flow:
    ┌──────────────────────────────────────────────────────────┐
    │               Directional resolution failure            │
    │                                                          │
    │            Constraint or route recovery exhausted       │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                negotiated_adaptation.py                │
    │                                                          │
    │                 _start_adaptation()                     │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                         STOP                             │
    │                                                          │
    │                Confirm exact Gate hold                  │
    │                Confirm physical stop                    │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                       QUESTION                          │
    │                                                          │
    │                Request adaptation to N-C                │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                        CLOSING                           │
    │                                                          │
    │                Exact HRI closure processing             │
    │                Bounded closure supervision              │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                 Classify adaptation outcome             │
    └────────────────────────────┬─────────────────────────────┘
                                 │
         ┌───────────────────────┼───────────────────────┐
         ▼                       ▼                       ▼
    ┌──────────────────┐ ┌──────────────────┐ ┌──────────────────┐
    │       DENY       │ │      RETRY       │ │      ALLOW       │
    │                  │ │                  │ │   NO_RESPONSE    │
    │ Refusal of N-C   │ │ Remaining HRI    │ │ TECHNICAL_FAILURE│
    │                  │ │ retry budget     │ │                  │
    └─────────┬────────┘ └─────────┬────────┘ └─────────┬────────┘
              ▼                    ▼                    ▼
    ┌──────────────────┐ ┌──────────────────┐ ┌──────────────────┐
    │      DENIED      │ │ Bounded dialogue │ │     ANNOUNCE     │
    │                  │ │ retry or existing│ │                  │
    │ Existing N-D     │ │ exhausted outcome│ │ Cause-specific   │
    │ recovery policy  │ │                  │ │ announcement     │
    └─────────┬────────┘ └──────────────────┘ └─────────┬────────┘
              ▼                                         ▼
    ┌──────────────────┐                      ┌──────────────────┐
    │ mode_d/recovery.py│                      │      RESUME      │
    │                   │                      │                  │
    │ Retain D or       │                      │ Confirm hold     │
    │ restart dialogue  │                      │ Revoke D mask    │
    └───────────────────┘                      └─────────┬────────┘
                                                         ▼
    ┌──────────────────────────────────────────────────────────┐
    │               Apply autonomous adaptation scope        │
    │                                                          │
    │                 Clear directional permission           │
    │                 Delegate shared release                 │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                         N-C                              │
    │                       DEVIATE                            │
    │                                                          │
    │                 Same navigation goal G                  │
    │                 Existing execution guards              │
    └──────────────────────────────────────────────────────────┘

Autonomous fallback flow:
    ┌──────────────────────────────────────────────────────────┐
    │                  Unresolved N-D dialogue               │
    │                                                          │
    │        Silence / Unclear response / Technical failure   │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                  autonomous_fallback.py                │
    │                                                          │
    │     _begin_autonomous_readaptation_announcement()       │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                   Fallback admission                    │
    │                                                          │
    │                 Validate active goal                    │
    │                 Validate social scope                   │
    │                 Reject confirmed refusal               │
    │                 Reject conflicting ownership           │
    └────────────────────────────┬─────────────────────────────┘
                                 │
                  ┌──────────────┴───────────────┐
                  ▼                              ▼
    ┌───────────────────────────┐ ┌────────────────────────────┐
    │       Not admitted        │ │          Admitted          │
    │                           │ │                            │
    │      Preserve hold        │ │  Classify fallback cause   │
    └───────────────────────────┘ └──────────────┬─────────────┘
                                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                 Reserve fallback context               │
    │                                                          │
    │             Clear unconfirmed preference               │
    │             Detach previous HRI transaction             │
    │             Select effective Mode C                    │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │               _try_silence_announcement()              │
    │                                                          │
    │                Cause-specific announcement              │
    │                Exact speech transaction                 │
    └────────────────────────────┬─────────────────────────────┘
                                 │
                  ┌──────────────┴───────────────┐
                  ▼                              ▼
    ┌───────────────────────────┐ ┌────────────────────────────┐
    │     Speech completed      │ │     Speech unavailable     │
    │                           │ │                            │
    │   Matching speech result  │ │  Existing audio fault policy│
    └─────────────┬─────────────┘ └──────────────┬─────────────┘
                  │                              │
                  └──────────────┬───────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │              _complete_silence_announcement()           │
    │                                                          │
    │                 Validate fallback context              │
    │                 Request shared release                  │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                mode_c/autonomous_resolution.py          │
    │                                                          │
    │                         DEVIATE                          │
    │                 Existing execution guards              │
    └──────────────────────────────────────────────────────────┘

Directional protection:
    ┌──────────────────────────────────────────────────────────┐
    │                  _use_unconstrained_nav2()              │
    │                                                          │
    │              ProtectedAutonomousFallbackMixin          │
    └────────────────────────────┬─────────────────────────────┘
                                 │
                  ┌──────────────┴───────────────┐
                  ▼                              ▼
    ┌───────────────────────────┐ ┌────────────────────────────┐
    │      Effective mode D     │ │       Other contexts       │
    │                           │ │                            │
    │ Preserve directional      │ │ Delegate through super()   │
    │ recovery policy           │ │ Existing base policy       │
    └─────────────┬─────────────┘ └──────────────┬─────────────┘
                  ▼                              ▼
    ┌───────────────────────────┐ ┌────────────────────────────┐
    │   mode_d/directional_     │ │   AutonomousFallbackMixin  │
    │         retry.py          │ │                            │
    │                           │ │ Base unconstrained routing │
    │ No silent D-to-C fallback  │ │ Existing execution guards  │
    └───────────────────────────┘ └────────────────────────────┘

Transaction ownership:
    Negotiated adaptation:

        _adaptation
            Owns the current negotiated adaptation transaction.

        _adaptation_enabled
            Preserves the existing adaptation admission policy.

        _adaptation_c_scope
            Identifies the social scope selected for autonomous
            adaptation.

        Internal phases:
            STOP
            QUESTION
            CLOSING
            ANNOUNCE
            RESUME
            DENIED

    Autonomous fallback:

        _hri_nav_fallback_active
            Indicates an owned autonomous fallback context.

        _hri_fallback_reason
            Preserves the original fallback trigger.

        _hri_fallback_cause
            Preserves the classified recovery cause.

        _hri_fallback_goal
            Identifies the original public navigation goal.

        _hri_fallback_scope
            Identifies the original social episode.

        _silence_pending
            Indicates an outstanding fallback announcement.

        _silence_announcement_id
            Identifies the exact fallback speech transaction.

        _silence_announcement_started_at
            Preserves the speech supervision start time.

        _silence_announcement_fault
            Records the existing announcement failure outcome.

    Adaptation phases and fallback transaction variables remain
    distinct from canonical collaboration FSM states.

Decision semantics:
    ALLOW
        Human permission to switch to autonomous resolution.

    DENY
        Explicit refusal of adaptation to Mode C.
        Delegate to the existing negotiated recovery policy.

    NO_RESPONSE
        No usable response received within the existing
        dialogue policy.

    TECHNICAL_FAILURE
        Communication failure that remains distinguishable
        from human silence and human refusal.

    RETRY
        Unresolved recognition requiring the existing bounded
        dialogue retry policy.

    Human silence and technical failure are not human consent.
    They may trigger the existing autonomous resolution policy,
    subject to its admission and execution requirements.

Refusal policy:
    Explicit refusal of passage must remain owned by
    mode_d/refusal.py.

    Refusal of adaptation to Mode C must not automatically
    invalidate a previously established directional permission.

    The applicable directional recovery and refusal policies
    determine whether Mode D is retained or a fresh negotiation
    is required.

    Expiration of a refusal deadline does not authorize motion.

Announcement policy:
    Preserve the reason for adaptation in the announced content.

    Human silence, recognition uncertainty and technical failure
    require distinguishable messages.

    An announcement attempt precedes the autonomous release
    request according to the existing adaptation policy.

    Preserve the original handling of failed, canceled or timed-out
    speech transactions.

    Do not represent an unsuccessful announcement as completed
    communication.

    Speech completion does not replace navigation safety checks.

Integration:
    fsm/
        Provides canonical collaboration states, public goal
        context, social event admission and policy dispatch.

    mode_c/
        Owns autonomous social resolution through DEVIATE.

    mode_d/
        Owns negotiated resolution through NEGOTIATE,
        directional confirmation, constraint management,
        explicit refusal and directional recovery.

    communication/
        Provides common explanation publication, speech
        status dispatch and HRI transaction management.

    supervision/
        Owns timer scheduling, deadline monitoring and
        transaction dispatch priority.

    execution/
        Provides shared Gate transactions, physical stop
        confirmation, navigation release, Nav2 handoff
        and same-goal retry mechanisms.

    simple_collaboration_manager.py
        SimpleCDCollaborationManager

        Owns ROS interfaces, parameter initialization and
        integration of the ordered policy mixins.

    Operational Mode Supervisor
        Remains external to this package.

        Coordinates high-level operational and navigation
        configuration selection through the future integration
        architecture.

Architectural principles:
    - Separate adaptation decisions from resolution execution.
    - Centralize shared C/D mechanisms.
    - Preserve configuration-specific policies.
    - Preserve exact adaptation transaction ownership.
    - Preserve the original method override hierarchy.
    - Keep adaptation phases separate from collaboration states.
    - Delegate communication mechanisms to communication/.
    - Delegate timer scheduling to supervision/.
    - Delegate navigation execution to execution/.
    - Do not duplicate Mode-C or Mode-D resolution policies.

Constraints:
    - Preserve the original public navigation goal.
    - Preserve exact social scope and transaction identity.
    - Do not interpret human silence as permission.
    - Do not interpret technical failure as human silence.
    - Do not interpret unclear recognition as explicit refusal.
    - Do not bypass confirmed refusal.
    - Do not silently replace negotiated directional execution
      with autonomous navigation.
    - Preserve existing adaptation admission conditions.
    - Preserve existing bounded HRI retry conditions.
    - Preserve exact HRI closure semantics.
    - Preserve existing announcement failure policies.
    - Preserve physical stop and Gate confirmation requirements.
    - Preserve directional constraint revocation requirements.
    - Do not transfer directional consent to autonomous routing.
    - Do not authorize motion from adaptation alone.
    - Preserve shared navigation execution guards.
    - Do not change the launch-wide interaction configuration.
"""
from .initialization import (
    ModularAdaptationInitializationMixin,
)

from .negotiated_adaptation import (
    NegotiatedAdaptationMixin,
)

from .autonomous_fallback import (
    AutonomousFallbackMixin,
    ProtectedAutonomousFallbackMixin,
)

__all__ = [
    "ModularAdaptationInitializationMixin",
    "NegotiatedAdaptationMixin",
    "AutonomousFallbackMixin",
    "ProtectedAutonomousFallbackMixin",
]