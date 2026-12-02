"""Shared communication mechanisms for configurations N-C and N-D.

Purpose:
    Centralize verbal explanation and HRI
    (Human-Robot Interaction) transaction mechanisms.

    Separate communication mechanisms from social resolution
    decisions and physical navigation execution.

    Preserve the original dialogue, announcement and
    communication recovery policies.

    Provide common communication services without duplicating
    configuration-specific social decisions.

    Preserve the intentional distinction between communication
    availability and navigation execution eligibility.

Components:
    announcements.py

        AnnouncementsMixin

            - Construct explanation contexts.
            - Preserve speech transaction identity.
            - Coordinate passage assistance announcements.
            - Process ordinary speech status feedback.
            - Preserve existing assistance recovery policies.

        InitialAnnouncementMixin

            - Preserve the initial social announcement policy.
            - Coordinate the announcement entry conditions.
            - Preserve the existing social episode context.

        SpeechStatusDispatchMixin

            - Dispatch speech status feedback.
            - Preserve exact announcement identity.
            - Preserve directional finalization ownership.
            - Preserve autonomous fallback announcement ownership.
            - Delegate other speech results to their owners.

    hri_transactions.py

        HRITransactionsMixin

            - Manage dialogue transaction detachment.
            - Process exact dialogue closure acknowledgements.
            - Preserve interaction and request identity.
            - Preserve recorded human decisions.
            - Coordinate sequential dialogue turns.
            - Preserve bounded communication recovery.
            - Monitor existing dialogue closure deadlines.
            - Delegate resolution to the applicable policy.

Main communication flow:
    ┌──────────────────────────────────────────────────────────┐
    │                   Social resolution                     │
    │                                                          │
    │                    fsm/resolution.py                     │
    └────────────────────────────┬─────────────────────────────┘
                                 │
                  ┌──────────────┴───────────────┐
                  ▼                              ▼
    ┌───────────────────────────┐ ┌────────────────────────────┐
    │           N-C             │ │           N-D              │
    │         DEVIATE           │ │         NEGOTIATE          │
    │                           │ │                            │
    │ Autonomous resolution     │ │ Negotiated resolution      │
    │ Assistance announcements  │ │ Dialogue and confirmation  │
    └─────────────┬─────────────┘ └──────────────┬─────────────┘
                  │                              │
                  └──────────────┬───────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                     communication/                       │
    └────────────────────────────┬─────────────────────────────┘
                                 │
                  ┌──────────────┴───────────────┐
                  ▼                              ▼
    ┌───────────────────────────┐ ┌────────────────────────────┐
    │     announcements.py      │ │    hri_transactions.py     │
    │                           │ │                            │
    │ Explanation construction  │ │ Dialogue transactions      │
    │ Speech publication        │ │ Closure reconciliation     │
    │ Speech result dispatch    │ │ Communication recovery     │
    └─────────────┬─────────────┘ └──────────────┬─────────────┘
                  │                              │
                  ▼                              ▼
    ┌───────────────────────────┐ ┌────────────────────────────┐
    │      Explainability       │ │        HRI Manager         │
    │      Speech system        │ │                            │
    │                           │ │ Dialogue and audio         │
    │      External modules     │ │ External module            │
    └─────────────┬─────────────┘ └──────────────┬─────────────┘
                  │                              │
                  └──────────────┬───────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                    Result feedback                       │
    │                                                          │
    │                  Exact transaction identity               │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │               SimpleCDCollaborationManager              │
    │                                                          │
    │           ROS (Robot Operating System) callbacks         │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                 Ordered result dispatch                  │
    │                                                          │
    │                  Transaction ownership                   │
    │                  Applicable social context               │
    └────────────────────────────┬─────────────────────────────┘
                                 │
         ┌───────────────────────┼───────────────────────┐
         ▼                       ▼                       ▼
    ┌──────────────────┐ ┌──────────────────┐ ┌──────────────────┐
    │     mode_c/      │ │     mode_d/      │ │   adaptation/    │
    │                  │ │                  │ │                  │
    │ Autonomous       │ │ Negotiated       │ │ Configuration    │
    │ resolution       │ │ resolution       │ │ adaptation       │
    └──────────────────┘ └──────────────────┘ └──────────────────┘

Speech transaction flow:
    ┌──────────────────────────────────────────────────────────┐
    │                    Announcement request                  │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                    _explain()                            │
    │                                                          │
    │                  Explanation context                     │
    │                  Unique decision identifier              │
    │                  Navigation goal context                 │
    │                  Language and explanation objective      │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                Existing speech publication               │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                     SpeechStatus                         │
    │                                                          │
    │                    Exact decision_id                     │
    │                    Speech state                          │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                SpeechStatusDispatchMixin                 │
    │                                                          │
    │                  Ordered speech dispatch                 │
    └────────────────────────────┬─────────────────────────────┘
                                 │
          ┌──────────────────────┼──────────────────────┐
          ▼                      ▼                      ▼
    ┌─────────────────┐ ┌─────────────────┐ ┌─────────────────┐
    │ Directional     │ │ Autonomous      │ │ Other speech    │
    │ finalization    │ │ readaptation    │ │ transactions    │
    │                 │ │                 │ │                 │
    │ mode_d/         │ │ adaptation/     │ │ Existing owner  │
    └─────────────────┘ └─────────────────┘ └────────┬────────┘
                                                       ▼
    ┌──────────────────────────────────────────────────────────┐
    │                    _on_speech_status()                   │
    │                                                          │
    │                Applicable transaction processing        │
    └──────────────────────────────────────────────────────────┘

Dialogue closure flow:
    ┌──────────────────────────────────────────────────────────┐
    │                   Active dialogue turn                   │
    │                                                          │
    │                   Interaction identifier                 │
    │                   Dialogue request identifier            │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                    Closure request                      │
    │                                                          │
    │                    Exact close_id                        │
    │                    Exact interaction_id                  │
    │                    Exact request_id                      │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                     HRI Manager                          │
    │                                                          │
    │                Existing dialogue closure                 │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                   Closure result feedback                │
    └────────────────────────────┬─────────────────────────────┘
                                 │
                  ┌──────────────┴───────────────┐
                  ▼                              ▼
    ┌───────────────────────────┐ ┌────────────────────────────┐
    │ Negotiated adaptation     │ │ Ordinary dialogue closure  │
    │                           │ │                            │
    │ Adaptation-specific owner │ │ HRITransactionsMixin       │
    └───────────────────────────┘ └──────────────┬─────────────┘
                                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │               Transaction reconciliation                │
    │                                                          │
    │               Exact closure identity                     │
    │               Applicable interaction context             │
    │               Existing recorded outcome                  │
    └────────────────────────────┬─────────────────────────────┘
                                 │
          ┌──────────────────────┼──────────────────────┐
          ▼                      ▼                      ▼
    ┌─────────────────┐ ┌─────────────────┐ ┌─────────────────┐
    │ CLOSED          │ │ TERMINATION_    │ │ Closure         │
    │                 │ │ UNCONFIRMED     │ │ timeout         │
    │                 │ │                 │ │                 │
    │ Confirmed       │ │ Existing        │ │ Existing        │
    │ closure         │ │ recovery policy │ │ timeout policy  │
    └─────────────────┘ └─────────────────┘ └─────────────────┘

    Closure status and human decision status remain separate.

    The applicable resolution policy determines the next action,
    subject to the existing independent execution conditions.

Communication availability policy:
    Communication availability is distinct from navigation
    execution eligibility.

    The original architecture intentionally avoids treating
    missing audio closure confirmation as an unconditional
    and permanent navigation hold.

    This is an intentional behavioral design decision.

    An unconfirmed audio closure must not be interpreted as
    confirmed closure or as human consent.

    Existing communication recovery branches and their
    corresponding resolution policies must be preserved.

    No additional unconditional audio-closure requirement
    shall be introduced during structural modularization.

    Independent physical stop, navigation, directional and
    Gate conditions remain applicable.

Human decision semantics:
    ALLOW_CONFIRMED
        Represents an existing confirmed human permission.

    DENY_CONFIRMED
        Represents an existing confirmed human refusal.

    NO_RESPONSE
        Represents the absence of a usable human response.

    NOT_UNDERSTOOD
        Represents an unresolved or misunderstood response.

    HRI_TECHNICAL_FAILURE
        Represents a technical communication failure.

    Speech completion and dialogue closure do not independently
    establish any of these human decisions.

    Explicit refusal, human silence and technical failure
    remain distinct throughout communication processing.

Transaction ownership:
    pending_speech_decision_id
        Identifies the existing pending speech transaction.

    _assistance_id
        Identifies the existing passage assistance announcement.

    pending_hri_close
        Represents the current dialogue closure transaction.

    _hri_detached_close
        Represents detached dialogue closure ownership.

    active_interaction_id
        Identifies the active human-robot interaction.

    pending_dialogue_request_id
        Identifies the current dialogue request.

    pending_dialogue_scope
        Preserves the social scope of the dialogue request.

    _hri_retry_after_close
        Represents the existing deferred dialogue retry.

    _directional_finalization
        Represents directional confirmation finalization.

    _silence_announcement_id
        Identifies the existing autonomous fallback announcement.

    _adaptation
        Represents the existing negotiated adaptation transaction.

    Communication transaction variables must not be treated
    as interchangeable human decision or navigation states.

Method resolution order:
    MRO (Method Resolution Order) determines which inherited
    method is selected and how super() continues delegation.

    Required relative ordering:

        SpeechStatusDispatchMixin
            before AnnouncementsMixin

        NegotiatedAdaptationMixin
            before AnnouncementsMixin

        NegotiatedAdaptationMixin
            before HRITransactionsMixin

        InitialAnnouncementMixin
            before the inherited initial announcement policy

        HRITransactionsMixin
            before inherited ordinary dialogue closure processing

    The final manager composition must preserve the existing
    callback delegation and transaction processing priorities.

    These relationships describe required relative precedence,
    not the complete final method resolution order.

    Final MRO (Method Resolution Order) validation remains
    an integration requirement.

Integration:
    fsm/
        Provides canonical collaboration states, social episode
        admission, goal context and resolution dispatch.

    mode_c/
        Owns autonomous social resolution and assistance policies.

    mode_d/
        Owns negotiated resolution, human intent confirmation,
        directional semantics, refusal and directional recovery.

    adaptation/
        Owns autonomous and negotiated configuration adaptation.

    execution/
        Owns independent navigation execution admission,
        physical stop verification and Gate transactions.

    supervision/
        Owns timer scheduling, watchdog dispatch and transaction
        deadline monitoring.

    simple_collaboration_manager.py
        SimpleCDCollaborationManager

        Owns ROS (Robot Operating System) subscriptions,
        publishers, callback entry points, parameter
        initialization and ordered mixin composition.

    collaboration_manager_node.py
        CollaborationManager

        Provides inherited communication interfaces and
        existing dialogue transaction publication mechanisms.

    HRI Manager
        Human-Robot Interaction Manager.

        Provides the existing dialogue and audio transaction
        interfaces.

    Explainability system
        Provides existing explanation generation and
        speech delivery mechanisms.

Package interface:
    This file currently provides package-level documentation.

    Public mixin imports and __all__ declarations will be
    added during final integration.

    Instance initialization remains separate from package
    initialization.

    No additional __init__() method is introduced here.

    Existing initialization responsibilities and cooperative
    super().__init__() delegation must be reviewed during
    final manager composition.

Validation:
    AST (Abstract Syntax Tree)

        Verify the structural preservation of extracted
        methods against their original implementations.

    MRO (Method Resolution Order)

        Verify the effective method selection and relative
        precedence of communication policy mixins.

    Dependency validation

        Verify imports, inherited interfaces and required
        instance attributes.

    Functional validation

        Verify transaction ownership, callback processing,
        speech outcomes and communication recovery behavior.

Architectural principles:
    - Centralize shared communication mechanisms.
    - Preserve configuration-specific social decisions.
    - Preserve exact communication transaction identity.
    - Preserve original callback dispatch priorities.
    - Preserve existing communication availability policies.
    - Separate human decisions from communication status.
    - Separate communication from physical execution admission.
    - Preserve existing bounded recovery behavior.
    - Avoid unconditional holds caused solely by missing
      audio closure confirmation.
    - Preserve the original method override hierarchy.

Constraints:
    - Do not modify the existing communication policy.
    - Do not introduce new social decision mechanisms.
    - Do not infer consent from speech completion.
    - Do not infer consent from dialogue termination.
    - Do not interpret unconfirmed closure as confirmed closure.
    - Do not interpret technical failure as human refusal.
    - Do not interpret technical failure as human silence.
    - Do not introduce an unconditional audio-closure hold.
    - Preserve explicit refusal semantics.
    - Preserve exact directional confirmation requirements.
    - Preserve applicable human permission.
    - Preserve existing navigation execution conditions.
    - Preserve the original public navigation goal.
    - Preserve adaptation-specific transaction ownership.
    - Do not duplicate configuration-specific announcements.
    - Do not duplicate communication watchdog scheduling.
    - Do not independently authorize navigation execution.
    - Do not introduce behavioral changes during extraction.
"""
from .announcements import (
    AnnouncementsMixin,
    InitialAnnouncementMixin,
    SpeechStatusDispatchMixin,
)

from .hri_transactions import HRITransactionsMixin

__all__ = [
    "AnnouncementsMixin",
    "InitialAnnouncementMixin",
    "SpeechStatusDispatchMixin",
    "HRITransactionsMixin",
]