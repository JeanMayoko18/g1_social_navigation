#!/usr/bin/env python3

"""Class composition for the legacy and modular C/D architectures.

Purpose:
    Provide two independent collaboration implementations
    sharing the same ROS infrastructure and common interfaces.

Workflow:
    ┌───────────────────────────────────────────────┐
    │ Collaboration architecture selection           │
    └───────────────────────┬───────────────────────┘
                            ▼
    ┌───────────────────────────────────────────────┐
    │ Shared initialization and ROS interfaces       │
    └───────────────────────┬───────────────────────┘
                            ▼
              ┌─────────────┴─────────────┐
              ▼                           ▼
    ┌─────────────────────┐   ┌─────────────────────┐
    │ Legacy architecture │   │ Modular architecture│
    │ Historical policies │   │ Functional packages  │
    └──────────┬──────────┘   └──────────┬──────────┘
               │                         │
               └─────────────┬───────────┘
                             ▼
    ┌───────────────────────────────────────────────┐
    │ CollaborationManager                          │
    │ Shared parent infrastructure                   │
    └───────────────────────────────────────────────┘

Components:
    SimpleCDCollaborationManager:
        Historical C/D implementation.

    ModularCDCollaborationManager:
        Modular C/D implementation.

Integration:
    common:
        Shared initialization, callbacks and ROS interfaces.

    legacy:
        Historical collaboration policies.

    modular:
        Independent functional collaboration packages.

Constraints:
    - Do not duplicate functional methods.
    - Do not mix legacy and modular policy implementations.
    - Preserve cooperative initialization.
    - Preserve the relative policy resolution order.
    - Preserve existing safety and authorization mechanisms.
    - Keep architecture selection outside this module.
"""


# ============================================================
# PARENT MANAGER
# ============================================================

from .collaboration_manager_node import CollaborationManager


# ============================================================
# COMMON INTERFACES
# ============================================================

from .simple_cd.common import (
    CDInitializationMixin,
    CDCallbacksMixin,
    CDROSInterfacesMixin,
)


# ============================================================
# LEGACY ARCHITECTURE
# ============================================================

from .simple_cd.legacy import (
    LegacyManagerPolicyMixin,
    NegotiatedAdaptationMixin as LegacyNegotiatedAdaptationMixin,
    GoalContextMixin as LegacyGoalContextMixin,
    SocialEventsMixin as LegacySocialEventsMixin,
    InteractionMixin as LegacyInteractionMixin,
    NavigationPipelineMixin as LegacyNavigationPipelineMixin,
    AnnouncementsMixin as LegacyAnnouncementsMixin,
    SupervisionMixin as LegacySupervisionMixin,
)


# ============================================================
# MODULAR ARCHITECTURE — FSM
# ============================================================

from .simple_cd.modular.fsm import (
    CollaborationFSMMixin,
    CollaborationModeClient,
    GoalContextMixin,
    SocialEventsMixin,
    SocialResolutionMixin,
)


# ============================================================
# MODULAR ARCHITECTURE — MODE C
# ============================================================

from .simple_cd.modular.mode_c import (
    AutonomousResolutionMixin,
    ModeCAssistanceMixin,
    ModeCRecoveryMixin,
)


# ============================================================
# MODULAR ARCHITECTURE — MODE D
# ============================================================

from .simple_cd.modular.mode_d import (
    ModeDDialogueMixin,
    DirectionSemanticsMixin,
    DirectionalConfirmationMixin,
    DirectionalConstraintsMixin,
    MandatoryDirectionalConstraintsMixin,
    DirectionalRetryMixin,
    ModeDRefusalMixin,
    RefusalTransactionMixin,
    ModeDRecoveryMixin,
)


# ============================================================
# MODULAR ARCHITECTURE — ADAPTATION
# ============================================================

from .simple_cd.modular.adaptation import (
    ModularAdaptationInitializationMixin,
    NegotiatedAdaptationMixin,
    AutonomousFallbackMixin,
    ProtectedAutonomousFallbackMixin,
)


# ============================================================
# MODULAR ARCHITECTURE — EXECUTION
# ============================================================

from .simple_cd.modular.execution import (
    GateTransactionsMixin,
    ProtectedGateTransactionsMixin,
    StopBarrierMixin,
    ProtectedStopBarrierMixin,
    Nav2HandoffMixin,
    ProtectedNav2HandoffMixin,
    Nav2RetryMixin,
    ProtectedNav2RetryMixin,
    LegacyInterfacesMixin,
)


# ============================================================
# MODULAR ARCHITECTURE — COMMUNICATION
# ============================================================

from .simple_cd.modular.communication import (
    AnnouncementsMixin,
    InitialAnnouncementMixin,
    SpeechStatusDispatchMixin,
    HRITransactionsMixin,
)


# ============================================================
# MODULAR ARCHITECTURE — SUPERVISION
# ============================================================

from .simple_cd.modular.supervision import (
    WatchdogsMixin,
    ProtectedWatchdogsMixin,
    InitialRetryWatchdogsMixin,
    SupervisionDispatchMixin,
    SocialWaitMixin,
    ModeDWaitSupervisionMixin,
)


# ============================================================
# LEGACY MANAGER COMPOSITION
# ============================================================

class SimpleCDCollaborationManager(
    CDInitializationMixin,
    CDCallbacksMixin,
    CDROSInterfacesMixin,

    LegacyManagerPolicyMixin,

    LegacyNegotiatedAdaptationMixin,
    LegacyGoalContextMixin,
    LegacySocialEventsMixin,
    LegacyInteractionMixin,
    LegacyNavigationPipelineMixin,
    LegacyAnnouncementsMixin,
    LegacySupervisionMixin,

    CollaborationManager,
):
    """Compose the historical C/D collaboration architecture.

    Integration:
        Shared initialization and ROS interfaces are
        provided by the common package.

        Historical policy methods are provided exclusively
        by the legacy package.

    Constraints:
        Preserve historical policy resolution order.
        Do not inherit modular policy implementations.
    """

    pass


# ============================================================
# MODULAR MANAGER COMPOSITION
# ============================================================

class ModularCDCollaborationManager(
    CDInitializationMixin,
    ModularAdaptationInitializationMixin,
    CDCallbacksMixin,
    CDROSInterfacesMixin,

    SpeechStatusDispatchMixin,
    InitialRetryWatchdogsMixin,
    RefusalTransactionMixin,
    ModeDWaitSupervisionMixin,
    SupervisionDispatchMixin,

    NegotiatedAdaptationMixin,

    ProtectedAutonomousFallbackMixin,
    ProtectedGateTransactionsMixin,
    ProtectedNav2HandoffMixin,
    ProtectedNav2RetryMixin,
    ProtectedStopBarrierMixin,
    ProtectedWatchdogsMixin,

    MandatoryDirectionalConstraintsMixin,

    CollaborationFSMMixin,
    GoalContextMixin,
    SocialEventsMixin,
    SocialResolutionMixin,

    AutonomousResolutionMixin,
    ModeCAssistanceMixin,
    ModeCRecoveryMixin,

    ModeDDialogueMixin,
    DirectionSemanticsMixin,
    DirectionalConfirmationMixin,
    DirectionalConstraintsMixin,
    DirectionalRetryMixin,
    ModeDRefusalMixin,
    ModeDRecoveryMixin,

    AutonomousFallbackMixin,

    GateTransactionsMixin,
    StopBarrierMixin,
    Nav2HandoffMixin,
    Nav2RetryMixin,
    LegacyInterfacesMixin,

    InitialAnnouncementMixin,
    AnnouncementsMixin,
    HRITransactionsMixin,

    WatchdogsMixin,
    SocialWaitMixin,

    CollaborationManager,
):
    """Compose the modular C/D collaboration architecture.

    Integration:
        Shared interfaces are provided by the common package.

        Functional policies are provided by independent
        modular packages.

    Constraints:
        Preserve the established policy resolution order.
        Do not inherit historical policy implementations.
        Keep functional methods in their owning modules.
    """

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self._mode_coordination = CollaborationModeClient(self)


# ============================================================
# PUBLIC MANAGER INTERFACES
# ============================================================

__all__ = [
    "SimpleCDCollaborationManager",
    "ModularCDCollaborationManager",
]