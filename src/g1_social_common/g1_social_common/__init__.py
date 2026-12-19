"""
Public interface of the G1 social common package.

This package centralizes canonical semantic contracts shared
across navigation, collaboration, perception and dialogue.

The public interface provides:

    - collaboration FSM states;
    - navigation lifecycle states;
    - social-episode states;
    - social-navigation events;
    - trajectory-validation semantics;
    - observation revalidation reasons;
    - language and dialogue catalogues;
    - negotiation results;
    - HRI closure contracts;
    - dialogue report transport;
    - dialogue report delivery states.

Common defines shared vocabulary and semantic contracts.

It does not own operational transitions, collaboration policies,
navigation execution or physical motion authorization.

Each functional package remains responsible for applying
the corresponding contracts.
"""


# --------------------------------------------------
# 1. COLLABORATION FSM STATES
# --------------------------------------------------

from .collaboration_states import (
    STATE_NAVIGATING,
    STATE_STOPPING_FOR_SOCIAL_CONFLICT,
    STATE_WAITING,
    STATE_ANNOUNCING_DETECTION,
    STATE_SOCIAL_RESOLUTION,
    STATE_OBSERVING,
    STATE_ASKING,
    STATE_WAITING_FOR_HUMAN,
    STATE_CONFIRMING_HUMAN_INTENT,
    STATE_WAITING_FOR_CONFIRMATION,
    STATE_VALIDATING_TRAJECTORY,
    STATE_REPLANNING,
    STATE_PROPOSING_ALTERNATIVE,
    STATE_RESUMING,

    COLLABORATION_STATES,

    normalize_collaboration_state,
    is_collaboration_state,
    collaboration_state_is,
)


# --------------------------------------------------
# 2. NAVIGATION LIFECYCLE STATES
# --------------------------------------------------

from .navigation_states import (
    NAVIGATION_UNKNOWN,
    NAVIGATION_IDLE,
    NAVIGATION_WAITING_FOR_SPEECH,
    NAVIGATION_FORWARDING,
    NAVIGATION_NAVIGATING,
    NAVIGATION_CANCELING,
    NAVIGATION_SUCCEEDED,
    NAVIGATION_ABORTED,
    NAVIGATION_CANCELED,

    NAVIGATION_STATES,
    ACTIVE_NAVIGATION_STATES,
    INACTIVE_NAVIGATION_STATES,
    TERMINAL_NAVIGATION_STATES,

    normalize_navigation_state,
    is_navigation_state,
    is_active_navigation_state,
    is_inactive_navigation_state,
    is_terminal_navigation_state,
    is_waiting_for_speech_state,
    is_forwarding_state,
    is_navigating_state,
    is_canceling_state,
    is_canceled_state,
)


# --------------------------------------------------
# 3. SOCIAL EPISODE STATES
# --------------------------------------------------

from .social_episode_states import (
    EPISODE_IDLE,
    EPISODE_CONFLICT,
    EPISODE_OBSERVATION_LOST,
    EPISODE_CLEARED,

    SOCIAL_EPISODE_STATES,

    normalize_social_episode_state,
    is_social_episode_state,
)


# --------------------------------------------------
# 4. SOCIAL NAVIGATION EVENTS
# --------------------------------------------------

from .social_navigation_events import (
    SOCIAL_EVENT_INTRUSION_CONFIRMED,
    SOCIAL_EVENT_CONFLICT_PERSISTENT,
    SOCIAL_EVENT_CLEAR,
    SOCIAL_EVENT_OBSERVATION_LOST,
    SOCIAL_EVENT_OBSERVATION_REACQUIRED,

    SOCIAL_NAVIGATION_EVENTS,

    normalize_social_navigation_event,
    is_social_navigation_event,
)


# --------------------------------------------------
# 5. TRAJECTORY VALIDATION CONTRACT
# --------------------------------------------------

from .trajectory_validation import (
    TRAJECTORY_VALIDATION_UNKNOWN,
    TRAJECTORY_VALIDATION_VALID,
    TRAJECTORY_VALIDATION_CONFLICT,

    TRAJECTORY_VALIDATION_RESULTS,

    REVALIDATABLE_OBSERVATION_REASONS,

    normalize_trajectory_validation,
    is_trajectory_validation_result,
    is_valid_trajectory_validation,
    is_conflicting_trajectory_validation,
    is_unknown_trajectory_validation,
    is_revalidatable_observation_reason,
)


# --------------------------------------------------
# 6. LANGUAGE AND DIALOGUE CATALOGUE
# --------------------------------------------------

from .dialogue_texts import (
    DEFAULT_DIALOGUE_LANGUAGE,

    supported_languages,
    normalize_dialogue_language,
    language_settings,
    get_dialogue_text,
)


# --------------------------------------------------
# 7. NEGOTIATION RESULT CONTRACT
# --------------------------------------------------

from .negotiation_result import (
    DIALOGUE_RESULT_VERSION,

    TERMINAL_NEGOTIATION_REASONS,
    TERMINAL_OUTCOMES,
    RESOLUTION_MODES,

    get_negotiation_reason,
    valid_dialogue_completion,
)


# --------------------------------------------------
# 8. HRI CLOSURE CONTRACT
# --------------------------------------------------

from .negotiation_result import (
    HRI_CLOSURE_NOT_OPENED,
    HRI_CLOSURE_PENDING,
    HRI_CLOSURE_CLOSED,
    HRI_CLOSURE_UNCONFIRMED,

    HRI_CLOSURE_STATES,
    TERMINAL_FALLBACK_CLOSURES,

    valid_fallback_closure,
)


# --------------------------------------------------
# 9. DIALOGUE REPORT TRANSPORT CONTRACT
# --------------------------------------------------

from .negotiation_result import (
    DIALOGUE_REPORT_TOPIC,
    DIALOGUE_REPORT_ACK_TOPIC,
    DIALOGUE_REPORT_ACK_ACCEPTED,

    DIALOGUE_REPORT_RETRY_S,
    DIALOGUE_REPORT_TIMEOUT_S,
    DIALOGUE_REPORT_MAX_ATTEMPTS,
    DIALOGUE_REPORT_TIMER_S,
    DIALOGUE_REPORT_CACHE_SIZE,

    parse_dialogue_result,
)


# --------------------------------------------------
# 10. DIALOGUE REPORT DELIVERY STATES
# --------------------------------------------------

from .negotiation_result import (
    DIALOGUE_REPORT_STATUS_PENDING,
    DIALOGUE_REPORT_STATUS_ACCEPTED,
    DIALOGUE_REPORT_STATUS_UNCONFIRMED,

    DIALOGUE_REPORT_DELIVERY_STATES,
)

from .terminal_cleanup import (
    classify_terminal_cleanup_report,
    summarize_terminal_evidence,
)



# --------------------------------------------------
# 11. PUBLIC PACKAGE INTERFACE
# --------------------------------------------------

__all__ = [

    # --------------------------------------------------
    # 1. COLLABORATION FSM STATES
    # --------------------------------------------------

    "STATE_NAVIGATING",
    "STATE_STOPPING_FOR_SOCIAL_CONFLICT",
    "STATE_WAITING",
    "STATE_ANNOUNCING_DETECTION",
    "STATE_SOCIAL_RESOLUTION",
    "STATE_OBSERVING",
    "STATE_ASKING",
    "STATE_WAITING_FOR_HUMAN",
    "STATE_CONFIRMING_HUMAN_INTENT",
    "STATE_WAITING_FOR_CONFIRMATION",
    "STATE_VALIDATING_TRAJECTORY",
    "STATE_REPLANNING",
    "STATE_PROPOSING_ALTERNATIVE",
    "STATE_RESUMING",

    "COLLABORATION_STATES",

    "normalize_collaboration_state",
    "is_collaboration_state",
    "collaboration_state_is",

    # --------------------------------------------------
    # 2. NAVIGATION LIFECYCLE STATES
    # --------------------------------------------------

    "NAVIGATION_UNKNOWN",
    "NAVIGATION_IDLE",
    "NAVIGATION_WAITING_FOR_SPEECH",
    "NAVIGATION_FORWARDING",
    "NAVIGATION_NAVIGATING",
    "NAVIGATION_CANCELING",
    "NAVIGATION_SUCCEEDED",
    "NAVIGATION_ABORTED",
    "NAVIGATION_CANCELED",

    "NAVIGATION_STATES",
    "ACTIVE_NAVIGATION_STATES",
    "INACTIVE_NAVIGATION_STATES",
    "TERMINAL_NAVIGATION_STATES",

    "normalize_navigation_state",
    "is_navigation_state",
    "is_active_navigation_state",
    "is_inactive_navigation_state",
    "is_terminal_navigation_state",
    "is_waiting_for_speech_state",
    "is_forwarding_state",
    "is_navigating_state",
    "is_canceling_state",
    "is_canceled_state",

    # --------------------------------------------------
    # 3. SOCIAL EPISODE STATES
    # --------------------------------------------------

    "EPISODE_IDLE",
    "EPISODE_CONFLICT",
    "EPISODE_OBSERVATION_LOST",
    "EPISODE_CLEARED",

    "SOCIAL_EPISODE_STATES",

    "normalize_social_episode_state",
    "is_social_episode_state",

    # --------------------------------------------------
    # 4. SOCIAL NAVIGATION EVENTS
    # --------------------------------------------------

    "SOCIAL_EVENT_INTRUSION_CONFIRMED",
    "SOCIAL_EVENT_CONFLICT_PERSISTENT",
    "SOCIAL_EVENT_CLEAR",
    "SOCIAL_EVENT_OBSERVATION_LOST",
    "SOCIAL_EVENT_OBSERVATION_REACQUIRED",

    "SOCIAL_NAVIGATION_EVENTS",

    "normalize_social_navigation_event",
    "is_social_navigation_event",

    # --------------------------------------------------
    # 5. TRAJECTORY VALIDATION CONTRACT
    # --------------------------------------------------

    "TRAJECTORY_VALIDATION_UNKNOWN",
    "TRAJECTORY_VALIDATION_VALID",
    "TRAJECTORY_VALIDATION_CONFLICT",

    "TRAJECTORY_VALIDATION_RESULTS",

    "REVALIDATABLE_OBSERVATION_REASONS",

    "normalize_trajectory_validation",
    "is_trajectory_validation_result",
    "is_valid_trajectory_validation",
    "is_conflicting_trajectory_validation",
    "is_unknown_trajectory_validation",
    "is_revalidatable_observation_reason",

    # --------------------------------------------------
    # 6. LANGUAGE AND DIALOGUE CATALOGUE
    # --------------------------------------------------

    "DEFAULT_DIALOGUE_LANGUAGE",

    "supported_languages",
    "normalize_dialogue_language",
    "language_settings",
    "get_dialogue_text",

    # --------------------------------------------------
    # 7. NEGOTIATION RESULT CONTRACT
    # --------------------------------------------------

    "DIALOGUE_RESULT_VERSION",

    "TERMINAL_NEGOTIATION_REASONS",
    "TERMINAL_OUTCOMES",
    "RESOLUTION_MODES",

    "get_negotiation_reason",
    "valid_dialogue_completion",

    # --------------------------------------------------
    # 8. HRI CLOSURE CONTRACT
    # --------------------------------------------------

    "HRI_CLOSURE_NOT_OPENED",
    "HRI_CLOSURE_PENDING",
    "HRI_CLOSURE_CLOSED",
    "HRI_CLOSURE_UNCONFIRMED",

    "HRI_CLOSURE_STATES",
    "TERMINAL_FALLBACK_CLOSURES",

    "valid_fallback_closure",

    # --------------------------------------------------
    # 9. DIALOGUE REPORT TRANSPORT CONTRACT
    # --------------------------------------------------

    "DIALOGUE_REPORT_TOPIC",
    "DIALOGUE_REPORT_ACK_TOPIC",
    "DIALOGUE_REPORT_ACK_ACCEPTED",

    "DIALOGUE_REPORT_RETRY_S",
    "DIALOGUE_REPORT_TIMEOUT_S",
    "DIALOGUE_REPORT_MAX_ATTEMPTS",
    "DIALOGUE_REPORT_TIMER_S",
    "DIALOGUE_REPORT_CACHE_SIZE",

    "parse_dialogue_result",

    # --------------------------------------------------
    # 10. DIALOGUE REPORT DELIVERY STATES
    # --------------------------------------------------

    "DIALOGUE_REPORT_STATUS_PENDING",
    "DIALOGUE_REPORT_STATUS_ACCEPTED",
    "DIALOGUE_REPORT_STATUS_UNCONFIRMED",
    "DIALOGUE_REPORT_DELIVERY_STATES",

    "classify_terminal_cleanup_report",
    "summarize_terminal_evidence",
]
from .terminal_cleanup import PUBLIC_TERMINAL_EVIDENCE_TOPIC
__all__ = [*__all__, "PUBLIC_TERMINAL_EVIDENCE_TOPIC"]

from .refusal_communication import RefusalCommunication
__all__ = [*__all__, "RefusalCommunication"]

from .route_observation import Corridor, ResumeKey, ResumeCheck, classify_path_scan, avoids_hits
__all__ += ['Corridor', 'ResumeKey', 'ResumeCheck', 'classify_path_scan', 'avoids_hits']


from .negotiation_result import (
    DIRECTIONAL_RECOVERY_EVENT,
    DIRECTIONAL_RECOVERY_REASON,
    parse_coordination_report,
)

__all__ += [
    "DIRECTIONAL_RECOVERY_EVENT",
    "DIRECTIONAL_RECOVERY_REASON",
    "parse_coordination_report",
]


from .negotiation_result import (
    classify_adaptation_outcome,
)

__all__ += [
    "classify_adaptation_outcome",
]
