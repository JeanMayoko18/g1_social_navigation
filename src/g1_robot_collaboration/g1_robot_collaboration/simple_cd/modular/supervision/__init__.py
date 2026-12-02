"""Shared supervision mechanisms for configurations N-C and N-D.

Purpose:
    Centralize existing technical transaction supervision
    and social waiting monitoring.

    Preserve the original timer dispatch order, transaction
    ownership and waiting deadline policies.

    Coordinate existing communication, navigation and
    adaptation recovery mechanisms.

    Separate transaction supervision from configuration-specific
    social resolution decisions.

    Preserve independent navigation execution conditions.

    Avoid duplicating recovery policies already implemented
    by their respective functional modules.

Components:
    watchdogs.py

        WatchdogsMixin

            _watch_directional_constraint()
                Preserve the existing directional constraint
                monitoring and renewal policy.

            _watch_unknown_candidate()
                Preserve the historical candidate revalidation
                compatibility watchdog.

                This method does not introduce a new candidate
                execution pipeline.

            _recover_missing_assistance()
                Perform common assistance transaction cleanup
                and context validation.

                Delegate configuration-specific recovery to
                the existing Mode-C or Mode-D policy.

            _watch_silence_announcement()
                Preserve autonomous fallback announcement
                timeout supervision.

                Distinguish technical speech timeout from
                human silence.

            _on_timer()
                Preserve ordinary transaction supervision
                and existing navigation monitoring priorities.

        ProtectedWatchdogsMixin

            _watch_directional_constraint()
                Preserve mandatory Mode-D directional constraint
                supervision.

                Preserve directional recovery ownership.

            _on_timer()
                Preserve social same-goal retry precedence.

                Preserve negotiated adaptation transaction
                ownership before ordinary supervision.

        InitialRetryWatchdogsMixin

            _on_timer()
                Preserve initial navigation retry precedence
                before social transaction supervision.

        SupervisionDispatchMixin

            _dispatch_supervision_timer()
                Preserve the original top-level timer
                dispatch sequence.

                Coordinate global Mode-D waiting supervision,
                explicit refusal transactions and the ordered
                mixin timer chain.

        Class constant:

            _REVALIDATABLE_OBSERVATION_REASONS

                Preserve the original immutable collection
                of historical observation-related reasons.

    social_wait.py

        SocialWaitMixin

            _watch_global_social_wait()
                Preserve ordinary global social waiting
                supervision.

                Preserve explicit refusal timing.

                Preserve unresolved social interaction
                recovery.

                Delegate recovery to the applicable existing
                policy owner.

        ModeDWaitSupervisionMixin

            _watch_mode_d_wait_180()
                Preserve global Mode-D waiting supervision.

                Maintain the original waiting clock associated
                with the public navigation goal and social scope.

                Preserve existing recovery throttling.

                Preserve refusal, directional retry and
                negotiated adaptation transaction ownership.

            _publish_wait()
                Preserve the original WAIT publication
                override.

                Delegate publication to the existing
                inherited interface.

                Maintain the original global waiting clock
                without restarting it on repeated WAIT
                publications.

Main supervision flow:
    ┌──────────────────────────────────────────────────────────┐
    │               SimpleCDCollaborationManager              │
    │                                                          │
    │               ROS timer callback                        │
    │               ROS: Robot Operating System               │
    │                                                          │
    │                    _timer_callback()                     │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                SupervisionDispatchMixin                 │
    │                                                          │
    │               _dispatch_supervision_timer()             │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                ModeDWaitSupervisionMixin                │
    │                                                          │
    │                 _watch_mode_d_wait_180()                │
    │                                                          │
    │                 Global Mode-D waiting                    │
    │                 Goal and scope ownership                 │
    └────────────────────────────┬─────────────────────────────┘
                                 │
                       If cycle not consumed
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                 RefusalTransactionMixin                 │
    │                                                          │
    │                 _watch_refusal_transaction()            │
    │                                                          │
    │                 Existing explicit refusal               │
    │                 Existing dialogue restart policy        │
    └────────────────────────────┬─────────────────────────────┘
                                 │
                       If cycle not consumed
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                 InitialRetryWatchdogsMixin              │
    │                                                          │
    │                       _on_timer()                        │
    │                                                          │
    │                 Initial navigation retry                │
    │                 execution/nav2_retry.py                 │
    └────────────────────────────┬─────────────────────────────┘
                                 │
                       If cycle not consumed
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                   ProtectedWatchdogsMixin               │
    │                                                          │
    │                       _on_timer()                        │
    │                                                          │
    │                   Social same-goal retry                │
    │                   Negotiated adaptation                 │
    └────────────────────────────┬─────────────────────────────┘
                                 │
                       If ordinary supervision
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                      WatchdogsMixin                    │
    │                                                          │
    │                       _on_timer()                        │
    │                                                          │
    │                  Ordinary supervision cycle             │
    └──────────────────────────────────────────────────────────┘

    Each supervision layer preserves its original early-return
    behavior.

    An owned transaction may consume the current timer cycle.

    No independent additional timer is introduced by this
    package.

Ordinary supervision flow:
    ┌──────────────────────────────────────────────────────────┐
    │                      WatchdogsMixin                    │
    │                                                          │
    │                       _on_timer()                        │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │               Physical stop barrier evaluation          │
    │                                                          │
    │                  _evaluate_stop_barrier()               │
    │                  execution/stop_barrier.py              │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                 Communication supervision               │
    │                                                          │
    │                     _watch_hri_close()                   │
    │                 communication/hri_transactions.py        │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                  Terminal stop supervision              │
    │                                                          │
    │                    _watch_terminal_stop()                │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                    SocialWaitMixin                      │
    │                                                          │
    │                 _watch_global_social_wait()             │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │              Existing hold and speech monitoring        │
    │                                                          │
    │              Hold acknowledgement retry                 │
    │              Announcement timeout supervision           │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                 Navigation transaction context           │
    │                                                          │
    │                 Existing goal availability               │
    │                 Terminal stop ownership                  │
    │                 Gate acknowledgement monitoring           │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                  Existing execution phase               │
    └────────────────────────────┬─────────────────────────────┘
                                 │
         ┌───────────────────────┼───────────────────────┐
         ▼                       ▼                       ▼
    ┌──────────────────┐ ┌──────────────────┐ ┌──────────────────┐
    │ Initial goal     │ │ Deferred social  │ │ Released social  │
    │ supervision      │ │ release          │ │ navigation       │
    │                  │ │                  │ │                  │
    │ Existing initial │ │ Existing guarded │ │ Existing Nav2    │
    │ start policy     │ │ release policy   │ │ supervision      │
    └──────────────────┘ └──────────────────┘ └──────────────────┘

    The original method conditions determine whether
    subsequent supervision stages are reached.

    This flow documents existing supervision responsibilities,
    not unconditional execution of every stage.

Directional supervision flow:
    ┌──────────────────────────────────────────────────────────┐
    │                Directional watchdog request             │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                   ProtectedWatchdogsMixin               │
    │                                                          │
    │                _watch_directional_constraint()          │
    └────────────────────────────┬─────────────────────────────┘
                                 │
                  ┌──────────────┴───────────────┐
                  ▼                              ▼
    ┌───────────────────────────┐ ┌────────────────────────────┐
    │           Mode C          │ │           Mode D           │
    │                           │ │                            │
    │ Existing ordinary         │ │ Mandatory directional      │
    │ supervision delegation    │ │ supervision                │
    └───────────────────────────┘ └──────────────┬─────────────┘
                                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                Existing transaction context             │
    │                                                          │
    │                Adaptation ownership                    │
    │                Directional readiness                    │
    └────────────────────────────┬─────────────────────────────┘
                                 │
         ┌───────────────────────┼───────────────────────┐
         ▼                       ▼                       ▼
    ┌──────────────────┐ ┌──────────────────┐ ┌──────────────────┐
    │ Active adaptation│ │ Direction ready  │ │ Directional      │
    │                  │ │                  │ │ constraint lost  │
    │ Preserve active  │ │ Existing ordinary│ │                  │
    │ ownership        │ │ mask supervision │ │ Existing retry   │
    │                  │ │ and renewal      │ │ policy owner     │
    └──────────────────┘ └──────────────────┘ └──────────────────┘

    The directional retry FSM (Finite State Machine) retains
    ownership of directional installation and clearance
    transactions.

    Global social waiting supervision does not independently
    duplicate directional retry supervision.

Assistance recovery flow:
    ┌──────────────────────────────────────────────────────────┐
    │               Missing assistance speech result          │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                      WatchdogsMixin                    │
    │                                                          │
    │                _recover_missing_assistance()            │
    │                                                          │
    │                Common transaction cleanup               │
    │                Common context validation                │
    └────────────────────────────┬─────────────────────────────┘
                                 │
                  ┌──────────────┴───────────────┐
                  ▼                              ▼
    ┌───────────────────────────┐ ┌────────────────────────────┐
    │           Mode C          │ │           Mode D           │
    │                           │ │                            │
    │       mode_c/recovery.py  │ │       mode_d/recovery.py   │
    │                           │ │                            │
    │ Existing autonomous        │ │ Existing directional      │
    │ assistance recovery       │ │ assistance failure policy  │
    └───────────────────────────┘ └────────────────────────────┘

    The common watchdog preserves shared transaction handling.

    Configuration-specific recovery remains owned by the
    corresponding policy module.

    Unknown configuration handling retains the original
    failure behavior.

Social waiting flow:
    ┌──────────────────────────────────────────────────────────┐
    │                  Existing social interruption           │
    │                                                          │
    │                  Public navigation goal                 │
    │                  Current social episode                 │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                ModeDWaitSupervisionMixin                │
    │                                                          │
    │                      _publish_wait()                     │
    │                                                          │
    │                Existing WAIT publication                │
    │                Existing waiting clock                   │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                   Social waiting supervision            │
    └────────────────────────────┬─────────────────────────────┘
                                 │
                  ┌──────────────┴───────────────┐
                  ▼                              ▼
    ┌───────────────────────────┐ ┌────────────────────────────┐
    │     SocialWaitMixin       │ │ ModeDWaitSupervisionMixin  │
    │                           │ │                            │
    │ Ordinary global waiting   │ │ Global Mode-D waiting      │
    │ Explicit denial timing    │ │ Goal and scope timing      │
    └─────────────┬─────────────┘ └──────────────┬─────────────┘
                  │                              │
                  └──────────────┬───────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                  Applicable waiting deadline            │
    └────────────────────────────┬─────────────────────────────┘
                                 │
         ┌───────────────────────┼───────────────────────┐
         ▼                       ▼                       ▼
    ┌──────────────────┐ ┌──────────────────┐ ┌──────────────────┐
    │ Explicit refusal │ │ Existing active  │ │ Unresolved       │
    │                  │ │ transaction      │ │ interaction      │
    │ Preserve refusal │ │                  │ │                  │
    │ and existing     │ │ Preserve existing│ │ Existing fallback│
    │ restart policy   │ │ transaction owner│ │ announcement     │
    └──────────────────┘ └──────────────────┘ └──────────────────┘

    Waiting deadline expiration does not independently
    establish human permission.

    The original recovery policy and applicable execution
    admission conditions remain responsible for the
    subsequent resolution.

Waiting state ownership:
    _social_wait_started_at
        Stores the beginning of the ordinary global social
        waiting interval.

    _social_wait_goal_id
        Identifies the public navigation goal associated
        with ordinary global social waiting.

    _social_wait_timeout_triggered
        Preserves the existing timeout processing status.

    _d_wait_started_at
        Stores the beginning of the global Mode-D waiting
        interval.

    _d_wait_goal
        Identifies the public navigation goal associated
        with global Mode-D waiting supervision.

    _d_wait_scope
        Identifies the social episode associated with
        global Mode-D waiting supervision.

    _d_wait_recovery_last_at
        Stores the last global Mode-D recovery evaluation.

    _denial_wait_started_at
        Stores the beginning of the existing explicit
        refusal waiting interval.

    _denial_wait_goal
        Identifies the public goal associated with
        explicit refusal supervision.

    _denial_wait_scope
        Identifies the social episode associated with
        explicit refusal supervision.

    _last_social_wait_at
        Stores the last WAIT publication timestamp.

    Waiting variables retain their distinct ownership,
    original initialization and original reset conditions.

Technical transaction ownership:
    _control
        Represents the existing pending Gate transaction.

    _nav_phase
        Represents the navigation execution substate.

    _directional_attempt_state
        Represents the existing directional retry transaction.

    _directional_request
        Represents the existing directional constraint request.

    _directional_status
        Represents the existing directional constraint feedback.

    _directional_last_renewal_at
        Stores the existing directional constraint renewal time.

    _assistance_id
        Identifies the existing assistance speech transaction.

    _assistance_started
        Stores the existing assistance transaction timestamp.

    _silence_announcement_id
        Identifies the autonomous fallback announcement.

    _silence_announcement_started_at
        Stores the autonomous fallback announcement timestamp.

    _silence_announcement_fault
        Preserves the existing technical speech failure status.

    _adaptation
        Represents the existing negotiated adaptation transaction.

    _unknown_revalidation
        Represents the historical candidate revalidation
        transaction.

    Technical supervision variables must not be interpreted
    as interchangeable human decision states.

Timing policy:
    Preserve the existing timing mechanisms based on
    time.monotonic().

    Preserve the original global Mode-D waiting deadline
    of 180 seconds.

    Preserve the original explicit refusal deadline
    of 180 seconds.

    Preserve the configured ordinary social resolution
    timeout.

    Preserve the original five-second global Mode-D
    recovery throttling interval.

    Preserve the original communication, Gate acknowledgement,
    directional renewal and navigation execution timeouts.

    Preserve the original timer scheduling frequency.

    Repeated WAIT publications must not automatically restart
    the existing global social waiting interval.

Communication availability policy:
    HRI means Human-Robot Interaction.

    Communication availability is distinct from navigation
    execution eligibility.

    The original architecture intentionally avoids treating
    missing audio closure confirmation as an unconditional
    and permanent navigation hold.

    This is an intentional behavioral design decision.

    Preserve the original communication recovery mechanisms.

    Preserve the distinction between human silence,
    explicit refusal and technical communication failure.

    Missing audio confirmation is not human consent.

    Unconfirmed communication termination is not confirmed
    communication termination.

    No additional unconditional audio closure requirement
    shall be introduced by this supervision package.

    Independent physical stop, directional, navigation and
    Gate conditions remain applicable.

Method resolution order:
    MRO (Method Resolution Order) determines the selection
    of inherited supervision methods and the continuation
    of super() delegation.

    Required timer precedence:

        InitialRetryWatchdogsMixin
            before ProtectedWatchdogsMixin

        ProtectedWatchdogsMixin
            before WatchdogsMixin

    Required directional supervision precedence:

        ProtectedWatchdogsMixin
            before WatchdogsMixin

    Required WAIT publication precedence:

        ModeDWaitSupervisionMixin
            before the inherited ordinary WAIT implementation

    SupervisionDispatchMixin provides the top-level
    supervision dispatcher through a distinct method name.

    Its invocation is established by the manager callback,
    rather than by a super() timer override.

    Required dispatcher call sequence:

        _timer_callback()
            -> _dispatch_supervision_timer()
            -> _on_timer()

    The dispatcher may terminate the current cycle before
    invoking _on_timer() when a higher-priority transaction
    consumes that cycle.

    Required relative method precedence must be preserved
    during final manager composition.

    These relationships do not describe the complete final
    manager inheritance order.

    Final MRO (Method Resolution Order) validation must
    verify both relative class precedence and effective
    method ownership.

Integration:
    fsm/
        Provides canonical collaboration states, social episode
        admission, navigation goal context and social
        resolution dispatch.

    mode_c/
        Owns autonomous social resolution, assistance
        and configuration-specific recovery.

    mode_d/
        Owns negotiated resolution, human intent confirmation,
        directional semantics, directional retry and explicit
        refusal policies.

    adaptation/
        Owns autonomous and negotiated configuration
        adaptation transactions.

    execution/
        Owns physical stop verification, Gate transactions,
        navigation handoff and same-goal retry policies.

    communication/
        Owns explanation construction, speech transaction
        processing and dialogue closure mechanisms.

    simple_collaboration_manager.py
        SimpleCDCollaborationManager

        Owns ROS (Robot Operating System) timer and callback
        entry points, parameter initialization and ordered
        policy mixin composition.

    collaboration_manager_node.py
        CollaborationManager

        Provides the existing inherited publication,
        communication and terminal transaction interfaces.

    Supervision must delegate to existing policy owners
    without introducing alternative implementations of
    their decisions.

Package interface:
    This file currently provides package-level documentation.

    Public mixin imports and __all__ declarations will be
    added during final integration.

    Package initialization and instance initialization
    remain separate responsibilities.

    No additional __init__() method is introduced here.

    Existing instance attributes must retain their required
    initialization and reset behavior.

    Cooperative super().__init__() delegation must be
    reviewed during final manager composition.

Validation:
    AST (Abstract Syntax Tree)

        Verify preserved methods against their original
        source implementations.

        Verify explicitly refactored dispatch mechanisms
        against their expected structural representations.

        Verify class constants and method inventories.

    MRO (Method Resolution Order)

        Verify effective method selection and relative
        class precedence.

        Verify the complete timer delegation chain.

        Verify the inherited WAIT publication override.

    Dependency validation

        Verify required helper methods, inherited interfaces,
        imports and instance attributes.

    Method ownership validation

        Verify that supervision mechanisms are implemented
        by their intended classes.

        Detect unintended method masking and duplicate
        transaction scheduling.

    Functional validation

        Verify original timer priorities and transaction
        ownership.

        Verify deadline processing and original early-return
        behavior.

        Verify communication recovery semantics.

        Verify independent navigation execution conditions
        in simulation before runtime activation.

Architectural principles:
    - Centralize shared transaction supervision.
    - Preserve configuration-specific social policies.
    - Preserve original timer dispatch priorities.
    - Preserve exact transaction ownership.
    - Preserve original waiting clock semantics.
    - Preserve existing communication recovery behavior.
    - Preserve independent navigation execution conditions.
    - Avoid duplicate watchdog scheduling.
    - Avoid duplicating configuration-specific decisions.
    - Keep ROS callbacks separate from policy mechanisms.

Constraints:
    - Do not introduce behavioral changes during extraction.
    - Do not introduce a new social decision policy.
    - Do not introduce an additional independent timer.
    - Do not modify original timeout values.
    - Do not merge distinct waiting clocks.
    - Do not reset waiting clocks on repeated WAIT messages
      outside the original reset conditions.
    - Do not infer consent from waiting deadline expiration.
    - Do not reinterpret explicit refusal as permission.
    - Do not reinterpret technical failure as human silence.
    - Do not introduce unconditional audio closure holds.
    - Do not independently authorize navigation execution.
    - Do not weaken existing physical execution conditions.
    - Do not bypass mandatory directional constraints.
    - Do not duplicate directional INSTALL and CLEAR ownership.
    - Do not duplicate communication watchdog scheduling.
    - Do not reactivate the historical candidate pipeline.
    - Preserve the original public navigation goal.
    - Preserve the original method override hierarchy.
    - Preserve active adaptation transaction ownership.
    - Validate final manager integration before activation.
"""

from .watchdogs import (
    WatchdogsMixin,
    ProtectedWatchdogsMixin,
    InitialRetryWatchdogsMixin,
    SupervisionDispatchMixin,
)

from .social_wait import (
    SocialWaitMixin,
    ModeDWaitSupervisionMixin,
)

__all__ = [
    "WatchdogsMixin",
    "ProtectedWatchdogsMixin",
    "InitialRetryWatchdogsMixin",
    "SupervisionDispatchMixin",
    "SocialWaitMixin",
    "ModeDWaitSupervisionMixin",
]
