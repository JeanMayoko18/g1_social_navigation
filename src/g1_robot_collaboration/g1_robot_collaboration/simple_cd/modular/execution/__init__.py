"""Shared navigation execution mechanisms for configurations N-C and N-D.

Purpose:
    Centralize the technical navigation execution mechanisms
    shared by autonomous and negotiated social resolution.

    Separate social resolution decisions from physical motion
    authorization and navigation execution.

    Preserve the original public navigation goal, applicable
    social context and existing transaction identity.

    Provide common execution mechanisms without duplicating
    configuration-specific resolution policies.

    Nav2 remains responsible for internal route planning,
    obstacle avoidance and navigation execution.

Components:
    gate_transactions.py
        GateTransactionsMixin
        ProtectedGateTransactionsMixin

        - Validate versioned Gate messages.
        - Centralize the shared Gate command contract.
        - Preserve exact command and public goal identity.
        - Preserve protected command admission.
        - Track original START transaction context.
        - Dispatch Gate results to their existing owners.
        - Reconcile ordinary Gate acknowledgements.

    stop_barrier.py
        StopBarrierMixin
        ProtectedStopBarrierMixin

        - Receive and validate robot motion observations.
        - Preserve source and receipt timestamp semantics.
        - Evaluate fresh physical stop evidence.
        - Evaluate the initial social interruption barrier.
        - Distinguish cancellation from physical stopping.
        - Preserve active adaptation transaction ownership.

    nav2_handoff.py
        Nav2HandoffMixin
        ProtectedNav2HandoffMixin

        - Centralize navigation release admission.
        - Preserve applicable confirmed human permission.
        - Resolve the effective navigation configuration.
        - Delegate configuration-specific preparation.
        - Prepare the shared direct Nav2 handoff.
        - Preserve bounded directional recovery.
        - Evaluate existing execution conditions.
        - Submit guarded navigation START requests.

    nav2_retry.py
        Nav2RetryMixin
        ProtectedNav2RetryMixin

        - Preserve existing navigation failure handling.
        - Preserve initial autonomous retry admission.
        - Preserve social same-goal retry admission.
        - Track exact retry transaction identity.
        - Supervise existing retry transactions.
        - Preserve the original per-goal retry budget.
        - Delegate directional recovery to Mode D.
        - Preserve active adaptation ownership.

    legacy_interfaces.py
        LegacyInterfacesMixin

        - Preserve intentionally disabled legacy interfaces.
        - Reject external candidate generation.
        - Ignore legacy candidate and validation results.
        - Reject external candidate execution.
        - Reject candidate-based RESUME transactions.
        - Disable inherited social replanning entry points.

Main flow:
    ┌──────────────────────────────────────────────────────────┐
    │                   Social resolution                     │
    │                    fsm/resolution.py                     │
    └────────────────────────────┬─────────────────────────────┘
                                 │
                  ┌──────────────┴───────────────┐
                  ▼                              ▼
    ┌───────────────────────────┐ ┌────────────────────────────┐
    │           N-C             │ │           N-D              │
    │         DEVIATE           │ │         NEGOTIATE          │
    │                           │ │                            │
    │ Autonomous resolution     │ │ Confirmed directional     │
    │ Direction NONE            │ │ resolution LEFT / RIGHT   │
    └─────────────┬─────────────┘ └──────────────┬─────────────┘
                  │                              │
                  └──────────────┬───────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                       adaptation/                        │
    │                                                          │
    │             Applicable adaptation protection            │
    │             Preserve configuration context              │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                    nav2_handoff.py                       │
    │                                                          │
    │                 _release_navigation()                    │
    │                 Shared admission checks                  │
    │                 Resolve effective mode                   │
    └────────────────────────────┬─────────────────────────────┘
                                 │
                  ┌──────────────┴───────────────┐
                  ▼                              ▼
    ┌───────────────────────────┐ ┌────────────────────────────┐
    │    Mode-C preparation     │ │    Mode-D preparation      │
    │                           │ │                            │
    │ Remove previous mask      │ │ Prepare exact constraint  │
    │ Direction NONE            │ │ Preserve confirmed side   │
    └─────────────┬─────────────┘ └──────────────┬─────────────┘
                  │                              │
                  └──────────────┬───────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │              _begin_direct_nav2_handoff()               │
    │                                                          │
    │                 Prepare execution context                │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │               _try_direct_nav2_handoff()                │
    │                                                          │
    │               Validate execution conditions             │
    └────────────────────────────┬─────────────────────────────┘
                                 │
         ┌───────────────────────┼───────────────────────┐
         ▼                       ▼                       ▼
    ┌──────────────────┐ ┌──────────────────┐ ┌──────────────────┐
    │ Physical stop    │ │ Gate readiness   │ │ Social context   │
    │                  │ │                  │ │                  │
    │ stop_barrier.py  │ │ Exact goal       │ │ Applicable HRI   │
    │                  │ │ identity         │ │ and constraints  │
    └─────────┬────────┘ └─────────┬────────┘ └─────────┬────────┘
              │                    │                    │
              └────────────────────┼────────────────────┘
                                   ▼
    ┌──────────────────────────────────────────────────────────┐
    │                   Execution admission                    │
    └────────────────────────────┬─────────────────────────────┘
                                 │
                  ┌──────────────┴───────────────┐
                  ▼                              ▼
    ┌───────────────────────────┐ ┌────────────────────────────┐
    │    Conditions missing     │ │    Conditions satisfied    │
    │                           │ │                            │
    │ Existing hold, deferral   │ │       Request START        │
    │ or recovery policy        │ │                            │
    └───────────────────────────┘ └──────────────┬─────────────┘
                                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                  gate_transactions.py                    │
    │                                                          │
    │                Protected command admission               │
    │                Shared command publication                │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                    NavigationGoalGate                    │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                          Nav2                            │
    │                                                          │
    │                Internal route planning                   │
    │                Obstacle avoidance                        │
    │                Navigation execution                      │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                    Execution feedback                    │
    │                                                          │
    │                Gate and navigation state                 │
    └──────────────────────────────────────────────────────────┘

Physical interruption flow:
    ┌──────────────────────────────────────────────────────────┐
    │                Confirmed social intrusion                │
    │                  fsm/social_events.py                    │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                 gate_transactions.py                     │
    │                                                          │
    │                    Request WAIT                          │
    │                    Preserve goal G                       │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                    stop_barrier.py                       │
    │                                                          │
    │              Exact cancellation confirmation             │
    │              Fresh physical stop evidence               │
    │              Observation after stop request             │
    └────────────────────────────┬─────────────────────────────┘
                                 │
                  ┌──────────────┴───────────────┐
                  ▼                              ▼
    ┌───────────────────────────┐ ┌────────────────────────────┐
    │      Stop unconfirmed     │ │      Stop confirmed        │
    │                           │ │                            │
    │ Preserve existing hold    │ │ Evaluate social context    │
    └───────────────────────────┘ └──────────────┬─────────────┘
                                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                     communication/                       │
    │                                                          │
    │              Existing announcement policy               │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                    fsm/resolution.py                     │
    │                                                          │
    │                 C/D resolution dispatch                  │
    └──────────────────────────────────────────────────────────┘

Execution feedback flow:
    ┌──────────────────────────────────────────────────────────┐
    │                    NavigationGoalGate                    │
    │                     Result feedback                      │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                 gate_transactions.py                     │
    │                                                          │
    │                  Ordered result dispatcher               │
    └────────────────────────────┬─────────────────────────────┘
                                 │
         ┌───────────────────────┼───────────────────────┐
         ▼                       ▼                       ▼
    ┌──────────────────┐ ┌──────────────────┐ ┌──────────────────┐
    │ Initial abort    │ │ Directional      │ │ Same-goal retry  │
    │                  │ │ execution failure│ │                  │
    │ nav2_retry.py    │ │ mode_d/recovery  │ │ nav2_retry.py    │
    └──────────────────┘ └──────────────────┘ └──────────────────┘
                                 │
                       If result not consumed
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                     adaptation/                          │
    │                                                          │
    │               Owned adaptation Gate result               │
    └────────────────────────────┬─────────────────────────────┘
                                 │
                       If result not consumed
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │               Ordinary Gate reconciliation               │
    │                                                          │
    │             GOAL_READY / HOLD_CONFIRMED                  │
    │             ACCEPTED / REJECTED / EXPIRED                │
    └──────────────────────────────────────────────────────────┘

Navigation recovery flow:
    ┌──────────────────────────────────────────────────────────┐
    │                    Navigation failure                    │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                      nav2_retry.py                       │
    │                                                          │
    │              Validate original START identity            │
    │              Evaluate applicable retry policy           │
    └────────────────────────────┬─────────────────────────────┘
                                 │
         ┌───────────────────────┼───────────────────────┐
         ▼                       ▼                       ▼
    ┌──────────────────┐ ┌──────────────────┐ ┌──────────────────┐
    │ INITIAL          │ │ Mode C           │ │ Mode D           │
    │                  │ │                  │ │                  │
    │ Initial retry    │ │ Same-goal retry  │ │ Directional      │
    │                  │ │                  │ │ recovery policy  │
    └─────────┬────────┘ └─────────┬────────┘ └─────────┬────────┘
              │                    │                    │
              │                    │                    ▼
              │                    │         ┌──────────────────┐
              │                    │         │ mode_d/recovery  │
              │                    │         │                  │
              │                    │         │ adaptation/      │
              │                    │         └──────────────────┘
              └──────────┬─────────┘
                         ▼
    ┌──────────────────────────────────────────────────────────┐
    │                 Existing retry transaction               │
    │                                                          │
    │                 Preserve goal identity                   │
    │                 Preserve retry budget                    │
    │                 Confirm navigation hold                  │
    │                 Validate physical stop                   │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                 Existing guarded retry path              │
    │                                                          │
    │                 Same public navigation goal              │
    └──────────────────────────────────────────────────────────┘

Legacy compatibility flow:
    ┌──────────────────────────────────────────────────────────┐
    │               Inherited trajectory interfaces           │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                  legacy_interfaces.py                    │
    └────────────────────────────┬─────────────────────────────┘
                                 │
         ┌───────────────────────┼───────────────────────┐
         ▼                       ▼                       ▼
    ┌──────────────────┐ ┌──────────────────┐ ┌──────────────────┐
    │ Candidate        │ │ Legacy validation│ │ Candidate-based  │
    │ generation       │ │ and results      │ │ execution        │
    └─────────┬────────┘ └─────────┬────────┘ └─────────┬────────┘
              ▼                    ▼                    ▼
    ┌──────────────────┐ ┌──────────────────┐ ┌──────────────────┐
    │     Disabled     │ │      Ignored     │ │     Rejected     │
    └──────────────────┘ └──────────────────┘ └──────────────────┘

Execution state ownership:
    fsm_state
        Represents the canonical collaboration state.

    _episode_mode
        Represents the effective navigation configuration.

    _nav_phase
        Represents the navigation execution sub-state.

    _control
        Represents the pending Gate command transaction.

    _nav2_last_start
        Preserves the original START transaction identity.

    _nav2_same_goal_retry
        Represents the current same-goal retry transaction.

    _nav2_retried_goals
        Preserves the existing per-goal retry budget.

    stable_stop_confirmed
        Stores the latest accepted stable-stop evidence.

    nav2_cancel_confirmed
        Stores the existing Gate cancellation confirmation.

    These variables have distinct responsibilities and must
    not be treated as interchangeable execution states.

Execution phases:
    HELD
        Represents an existing navigation hold context.

    DIRECT_NAV2_WAIT_STOP
        Represents autonomous handoff preparation.

    DIRECT_NAV2_WAIT_MASK
        Represents directional handoff preparation.

    DIRECT_NAV2_START_PENDING
        Represents a START request submitted to the Gate.

    DIRECT_NAV2_STARTING
        Represents an accepted direct navigation START.

    DIRECT_NAV2_EXECUTING
        Represents direct navigation execution feedback.

    DIRECT_NAV2_BLOCKED
        Represents the existing blocked handoff policy.

    These phases remain separate from canonical collaboration
    states and adaptation transaction phases.

Method resolution order:
    Protected execution mixins must precede their corresponding
    base execution mixins in the final class composition.

    Required relative ordering:

        ProtectedGateTransactionsMixin
            before GateTransactionsMixin

        ProtectedStopBarrierMixin
            before StopBarrierMixin

        ProtectedNav2HandoffMixin
            before Nav2HandoffMixin

        ProtectedNav2RetryMixin
            before Nav2RetryMixin

        ProtectedAutonomousFallbackMixin
            before the shared navigation release implementation

        LegacyInterfacesMixin
            before inherited legacy implementations

    These relationships describe required relative precedence,
    not the complete final Method Resolution Order.

    The final MRO must be validated after all policy mixins
    have been integrated.

Integration:
    fsm/
        Provides canonical collaboration states, social event
        admission, goal context and resolution dispatch.

    mode_c/
        Owns autonomous social resolution through DEVIATE.

    mode_d/
        Owns negotiated resolution through NEGOTIATE,
        directional confirmation, constraint management,
        explicit refusal and directional recovery.

    adaptation/
        Owns configuration adaptation and autonomous fallback.

    communication/
        Owns speech and HRI transaction mechanisms.

    supervision/
        Owns transaction scheduling, deadline monitoring and
        ordered retry supervision.

    simple_collaboration_manager.py
        SimpleCDCollaborationManager

        Owns ROS interfaces, parameter initialization and
        ordered policy mixin composition.

    collaboration_manager_node.py
        CollaborationManager

        Provides inherited ROS infrastructure and common
        collaboration interfaces.

    NavigationGoalGate
        Owns the existing external navigation command contract
        and internal Nav2 goal execution coordination.

    Nav2
        Owns internal navigation planning and execution.

    Operational Mode Supervisor
        Remains external to this package.

        Provides future high-level coordination of operational
        and navigation configuration selection.

Architectural principles:
    - Centralize shared C/D execution mechanisms.
    - Separate social decisions from physical execution.
    - Preserve configuration-specific preparation policies.
    - Preserve exact navigation transaction ownership.
    - Preserve existing execution guards.
    - Preserve original result dispatch priorities.
    - Preserve original method override relationships.
    - Delegate social adaptation to adaptation/.
    - Delegate communication mechanisms to communication/.
    - Delegate scheduling and monitoring to supervision/.
    - Prevent unintended legacy pipeline reactivation.

Constraints:
    - Preserve the original public navigation goal.
    - Preserve exact social scope and command identity.
    - Preserve applicable human permission.
    - Preserve human and robot directional references.
    - Preserve mandatory directional constraint checks.
    - Preserve physical stop verification.
    - Preserve Gate cancellation confirmation.
    - Preserve applicable HRI transaction conditions.
    - Preserve active adaptation ownership.
    - Preserve existing bounded retry policies.
    - Do not interpret START publication as physical execution.
    - Do not interpret START acceptance as physical motion.
    - Do not interpret cancellation alone as physical stop.
    - Do not infer human consent from navigation failure.
    - Do not bypass explicit human refusal.
    - Do not silently replace negotiated directional execution
      with autonomous navigation.
    - Do not reactivate external candidate-based execution.
    - Do not duplicate shared execution mechanisms.
    - Do not disable internal Nav2 obstacle avoidance.
    - Do not modify the launch-wide interaction configuration.
"""
from .gate_transactions import (
    GateTransactionsMixin,
    ProtectedGateTransactionsMixin,
)

from .stop_barrier import (
    StopBarrierMixin,
    ProtectedStopBarrierMixin,
)

from .nav2_handoff import (
    Nav2HandoffMixin,
    ProtectedNav2HandoffMixin,
)

from .nav2_retry import (
    Nav2RetryMixin,
    ProtectedNav2RetryMixin,
)

from .legacy_interfaces import LegacyInterfacesMixin

__all__ = [
    "GateTransactionsMixin",
    "ProtectedGateTransactionsMixin",
    "StopBarrierMixin",
    "ProtectedStopBarrierMixin",
    "Nav2HandoffMixin",
    "ProtectedNav2HandoffMixin",
    "Nav2RetryMixin",
    "ProtectedNav2RetryMixin",
    "LegacyInterfacesMixin",
]