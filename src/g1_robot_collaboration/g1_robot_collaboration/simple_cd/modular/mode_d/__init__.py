"""Negotiated social resolution policies for navigation configuration N-D.

Purpose:
    Resolve social navigation conflicts through NEGOTIATE while
    respecting human passage preferences, directional instructions
    and explicit refusal.

    Mode D defines configuration-specific negotiation and recovery
    policies while relying on shared collaboration, communication,
    supervision and navigation execution mechanisms.

    Human permission establishes a social resolution context,
    not an independent authorization for physical motion.

    Nav2 remains responsible for route planning and obstacle avoidance.

Components:
    dialogue.py
        ModeDDialogueMixin
        - Initialize negotiated social resolution.
        - Restore applicable retained human consent.
        - Manage human initiative and passage clarification.
        - Dispatch human responses to the appropriate policy.
        - Normalize initial human intentions.
        - Manage unrecognized responses and bounded dialogue retries.

    direction_semantics.py
        PassageDirection
        DirectionSemanticsMixin
        - Preserve the requested direction and spatial reference.
        - Interpret English, French and Spanish expressions.
        - Distinguish PERSON, ROBOT and AMBIGUOUS references.
        - Resolve directions into the robot reference frame.
        - Detect contradictory or incomplete spatial instructions.

    directional_confirmation.py
        DirectionalConfirmationMixin
        - Route directional confirmation requests.
        - Clarify unresolved spatial references.
        - Process directional corrections and confirmations.
        - Preserve the configured demonstration policy.
        - Coordinate directional finalization.
        - Announce the confirmed robot-relative direction.
        - Commit confirmed consent after matching speech completion.

    directional_constraints.py
        DirectionalConstraintsMixin
        MandatoryDirectionalConstraintsMixin
        - Prepare directional constraint requests.
        - Validate participant identity and freshness.
        - Preserve exact directional transaction identity.
        - Evaluate base and mandatory constraint readiness.
        - Preserve existing costmap confirmation requirements.
        - Provide shared directional constraint revocation.

    directional_retry.py
        DirectionalRetryMixin
        - Manage bounded directional installation attempts.
        - Preserve directional recovery transaction identity.
        - Coordinate PREPARE, INSTALL and CLEAR phases.
        - Delegate exhausted directional attempts to adaptation.
        - Preserve the negotiated direction during recovery.

    refusal.py
        ModeDRefusalMixin
        RefusalTransactionMixin
        - Recognize reliable explicit human refusal.
        - Invalidate previous passage authorization.
        - Preserve the public navigation goal in WAIT.
        - Manage the refusal deadline and acknowledgement.
        - Restart dialogue after the required conditions are met.
        - Preserve existing refusal transaction ownership.

    recovery.py
        ModeDRecoveryMixin
        - Handle refusal of adaptation to Mode C.
        - Restore the applicable directional recovery context.
        - Announce exhausted directional resolution.
        - Coordinate fresh negotiation after recovery WAIT.
        - Handle missing directional assistance feedback.

Main flow:
    ┌──────────────────────────────────────────────────────────┐
    │                   fsm/resolution.py                      │
    │                  Central policy dispatch                 │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                         N-D                              │
    │                      NEGOTIATE                           │
    │                      dialogue.py                         │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │              Human initiative or clarification          │
    │                  Existing HRI transaction               │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                 Human response processing               │
    │                      dialogue.py                        │
    └────────────────────────────┬─────────────────────────────┘
                                 │
          ┌──────────────────────┼──────────────────────┐
          ▼                      ▼                      ▼
    ┌─────────────────┐ ┌─────────────────┐ ┌─────────────────┐
    │    Permission   │ │ Explicit refusal│ │   No response   │
    │                 │ │                 │ │ Technical fault │
    │ Semantic checks │ │    refusal.py   │ │   adaptation/   │
    └────────┬────────┘ └────────┬────────┘ └─────────────────┘
             │                   ▼
             │          ┌─────────────────┐
             │          │      WAIT       │
             │          │ Preserve goal G │
             │          └────────┬────────┘
             │                   ▼
             │          ┌─────────────────┐
             │          │ Restart dialogue│
             │          │  when permitted  │
             │          └─────────────────┘
             ▼
    ┌──────────────────────────────────────────────────────────┐
    │                  direction_semantics.py                 │
    │                                                          │
    │              Direction and spatial reference            │
    └────────────────────────────┬─────────────────────────────┘
                                 │
              ┌──────────────────┼──────────────────┐
              ▼                  ▼                  ▼
    ┌─────────────────┐ ┌─────────────────┐ ┌─────────────────┐
    │      NONE       │ │    AMBIGUOUS    │ │   PERSON/ROBOT  │
    │                 │ │                 │ │                 │
    │ No directional  │ │ Clarify spatial │ │  Directional    │
    │   preference    │ │    reference    │ │  confirmation   │
    └────────┬────────┘ └────────┬────────┘ └────────┬────────┘
             │                   │                   │
             │                   └─────────┬─────────┘
             │                             ▼
             │          ┌─────────────────────────────────────┐
             │          │    directional_confirmation.py     │
             │          │                                     │
             │          │   Confirm directional preference    │
             │          │   Preserve exact HRI identity       │
             │          └──────────────────┬──────────────────┘
             │                             ▼
             │          ┌─────────────────────────────────────┐
             │          │        Exact HRI closure            │
             │          │        Final announcement           │
             │          │        Consent finalization         │
             │          └──────────────────┬──────────────────┘
             ▼                             ▼
    ┌─────────────────┐ ┌─────────────────────────────────────┐
    │ Existing consent│ │      Confirmed LEFT/RIGHT           │
    │  confirmation   │ │       Directional context           │
    └────────┬────────┘ └──────────────────┬──────────────────┘
             │                             │
             └──────────────┬──────────────┘
                            ▼
    ┌──────────────────────────────────────────────────────────┐
    │                  Shared navigation release              │
    │                                                          │
    │               NONE       -> Mode C policy               │
    │               LEFT/RIGHT -> Mode D policy               │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
                      Shared execution pipeline

Directional execution flow:
    ┌──────────────────────────────────────────────────────────┐
    │               Confirmed directional context             │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │               directional_constraints.py              │
    │                                                          │
    │                 Prepare exact request                   │
    │                 Validate participant identity           │
    │                 Evaluate constraint readiness           │
    └────────────────────────────┬─────────────────────────────┘
                                 │
                  ┌──────────────┴───────────────┐
                  ▼                              ▼
    ┌───────────────────────────┐ ┌────────────────────────────┐
    │   Constraint unavailable  │ │      Constraint ready      │
    │                           │ │                            │
    │     directional_retry.py  │ │      Execution guards      │
    └─────────────┬─────────────┘ └──────────────┬─────────────┘
                  │                              ▼
                  │               ┌────────────────────────────┐
                  │               │    Guarded Nav2 handoff    │
                  │               │        execution/          │
                  │               └────────────────────────────┘
                  ▼
    ┌──────────────────────────────────────────────────────────┐
    │                Directional recovery attempts            │
    │                                                          │
    │              PREPARE -> INSTALL -> CLEAR                │
    │                     Bounded budget                      │
    └────────────────────────────┬─────────────────────────────┘
                                 │
                  ┌──────────────┴───────────────┐
                  ▼                              ▼
    ┌───────────────────────────┐ ┌────────────────────────────┐
    │      Recovery succeeds    │ │      Recovery exhausted    │
    │                           │ │                            │
    │   Reevaluate readiness    │ │      AWAIT_C_DECISION      │
    └───────────────────────────┘ └──────────────┬─────────────┘
                                                 ▼
                                  ┌────────────────────────────┐
                                  │        adaptation/         │
                                  │                            │
                                  │   Existing C/D decision    │
                                  └────────────────────────────┘

Recovery flow:
    ┌──────────────────────────────────────────────────────────┐
    │                 Directional resolution failure          │
    │                                                          │
    │             Mask failure / Nav2 route failure           │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                       adaptation/                       │
    │                Existing adaptation policy               │
    └────────────────────────────┬─────────────────────────────┘
                                 │
                  ┌──────────────┴───────────────┐
                  ▼                              ▼
    ┌───────────────────────────┐ ┌────────────────────────────┐
    │      Other outcomes       │ │     Refusal of Mode C      │
    │                           │ │                            │
    │     Adaptation policy     │ │        recovery.py         │
    └───────────────────────────┘ └──────────────┬─────────────┘
                                                 ▼
                                  ┌────────────────────────────┐
                                  │ Restore applicable original│
                                  │ directional recovery policy│
                                  └──────────────┬─────────────┘
                                                 │
                                 ┌───────────────┴──────────────┐
                                 ▼                              ▼
                  ┌──────────────────────────┐ ┌─────────────────────────┐
                  │    Recovery succeeds     │ │   Recovery exhausted    │
                  │                          │ │                         │
                  │ Shared execution guards  │ │ Final failure announcement│
                  └──────────────────────────┘ └───────────┬─────────────┘
                                                           ▼
                                            ┌──────────────────────────┐
                                            │           WAIT           │
                                            │  Preserve public goal G  │
                                            └────────────┬─────────────┘
                                                         ▼
    ┌──────────────────────────────────────────────────────────┐
    │              Recovery deadline and supervision          │
    │                                                          │
    │              Confirm physical stop                      │
    │              Confirm HRI closure                        │
    │              Confirm constraint revocation              │
    │              Validate social context                    │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                      dialogue.py                        │
    │                  Fresh N-D negotiation                  │
    └──────────────────────────────────────────────────────────┘

Refusal policy:
    An explicit refusal of passage invalidates the previous
    passage authorization and retains the public goal in WAIT.

    Expiration of the refusal deadline does not authorize
    navigation.

    A fresh negotiation requires the existing physical stop,
    HRI closure and directional revocation conditions.

    Refusal of adaptation to Mode C is distinct from refusal
    of the previously authorized directional passage.

    Refusal transactions and legacy restart mechanisms must not
    compete for ownership of the same social episode.

Communication policy:
    Human silence, recognition uncertainty, explicit refusal
    and technical audio failure remain distinct outcomes.

    Missing directional assistance feedback is handled through
    the shared assistance recovery dispatcher and the specific
    Mode-D recovery policy.

    Semantic interpretation does not constitute human consent.
    Speech publication does not prove speech completion.

State ownership:
    fsm_state
        Represents the canonical collaboration state.

    _episode_mode
        Represents the effective navigation configuration.

    _directional_finalization
        Represents the directional confirmation transaction.

    _directional_attempt_state
        Represents directional constraint recovery phases.

    _refusal_transaction
        Represents the owned refusal WAIT transaction.

    _adaptation
        Represents the configuration adaptation transaction.

    _nav_phase
        Represents the shared navigation execution phase.

    These transaction phases remain distinct from the canonical
    collaboration FSM states.

Integration:
    fsm/
        Provides shared social event admission, goal context,
        collaboration state transitions and resolution dispatch.

    mode_c/
        Provides autonomous social resolution policies.
        Reuses shared navigation and communication mechanisms.

    adaptation/
        Coordinates transitions between negotiated and autonomous
        resolution according to the existing adaptation policy.

    communication/
        Provides common explanation publication, speech status
        routing and HRI transaction lifecycle management.

    supervision/
        Monitors deadlines, transaction ownership, constraint
        availability and recovery conditions.

    execution/
        Provides shared physical stop confirmation, Gate
        transactions, Nav2 handoff and navigation retries.

    CollaborationManager
        Owns ROS interfaces, parameter initialization, callbacks
        and integration of the ordered policy mixins.

Architectural principles:
    - Implement configuration-specific negotiation policies.
    - Centralize shared C/D conditions and mechanisms.
    - Separate semantic interpretation from human confirmation.
    - Separate human confirmation from physical execution.
    - Preserve exact transaction ownership.
    - Preserve the existing method override hierarchy.
    - Avoid competing dialogue and navigation transactions.
    - Delegate shared navigation execution to execution/.
    - Delegate configuration adaptation to adaptation/.
    - Delegate timer scheduling and monitoring to supervision/.

Constraints:
    - Do not infer consent from silence or technical failure.
    - Do not infer consent from ambiguous spatial references.
    - Preserve the original human-requested direction.
    - Preserve the distinction between human-relative and
      robot-relative directional semantics.
    - Preserve the existing confirmation protocol.
    - Preserve exact participant and transaction identity.
    - Preserve mandatory directional constraint checks.
    - Preserve physical stop and HRI closure requirements.
    - Preserve directional revocation requirements.
    - Do not silently replace negotiated directional execution
      with autonomous navigation.
    - Preserve the original public navigation goal.
    - Do not authorize motion merely because a deadline expired.
    - Do not duplicate shared navigation execution mechanisms.
    - Operational mode coordination remains external.
"""
from .dialogue import ModeDDialogueMixin

from .direction_semantics import (
    PassageDirection,
    DirectionSemanticsMixin,
    interpret_passage_direction,
    resolve_robot_direction,
)

from .directional_confirmation import (
    DirectionalConfirmationMixin,
)

from .directional_constraints import (
    DirectionalConstraintsMixin,
    MandatoryDirectionalConstraintsMixin,
)

from .directional_retry import DirectionalRetryMixin

from .refusal import (
    ModeDRefusalMixin,
    RefusalTransactionMixin,
)

from .recovery import ModeDRecoveryMixin

__all__ = [
    "ModeDDialogueMixin",
    "PassageDirection",
    "DirectionSemanticsMixin",
    "interpret_passage_direction",
    "resolve_robot_direction",
    "DirectionalConfirmationMixin",
    "DirectionalConstraintsMixin",
    "MandatoryDirectionalConstraintsMixin",
    "DirectionalRetryMixin",
    "ModeDRefusalMixin",
    "RefusalTransactionMixin",
    "ModeDRecoveryMixin",
]
