"""Shared negotiation result contract between Collaboration and Coordination.

Responsibilities:
    - Define the negotiation result protocol version.
    - Define supported terminal negotiation outcomes.
    - Associate outcomes with operational transition reasons.
    - Define supported resolution modes.
    - Validate terminal negotiation results.

Constraints:
    - Maintain a single source of truth.
    - Remain independent of ROS interfaces.
    - Do not implement operational transition policies.
    - Do not authorize physical navigation.
"""

from types import MappingProxyType


# --------------------------------------------------
# NEGOTIATION RESULT PROTOCOL
# --------------------------------------------------

DIALOGUE_RESULT_VERSION = 2


# --------------------------------------------------
# TERMINAL NEGOTIATION REASONS
# --------------------------------------------------

TERMINAL_NEGOTIATION_REASONS = MappingProxyType({
    "AGREEMENT":
        "NEGOTIATION_AGREEMENT",

    "REFUSAL":
        "NEGOTIATION_REFUSAL",

    "CANCELLED":
        "NEGOTIATION_CANCELLED",

    "CANCELLED_BECAUSE_OF_MISUNDERSTANDING":
        "NEGOTIATION_CANCELLED_BECAUSE_OF_MISUNDERSTANDING",

    "TIMEOUT":
        "NEGOTIATION_TIMEOUT",

    "TECHNICAL_FAILURE":
        "NEGOTIATION_TECHNICAL_FAILURE",
})


# --------------------------------------------------
# TERMINAL NEGOTIATION OUTCOMES
# --------------------------------------------------

TERMINAL_OUTCOMES = frozenset(
    TERMINAL_NEGOTIATION_REASONS
)


# --------------------------------------------------
# SUPPORTED RESOLUTION MODES
# --------------------------------------------------

RESOLUTION_MODES = frozenset({
    "C",
    "D",
})

# --------------------------------------------------
# HRI CLOSURE STATES
# --------------------------------------------------

HRI_CLOSURE_NOT_OPENED = "NOT_OPENED"
HRI_CLOSURE_PENDING = "PENDING"
HRI_CLOSURE_CLOSED = "CLOSED"
HRI_CLOSURE_UNCONFIRMED = "UNCONFIRMED"

HRI_CLOSURE_STATES = frozenset({
    HRI_CLOSURE_NOT_OPENED,
    HRI_CLOSURE_PENDING,
    HRI_CLOSURE_CLOSED,
    HRI_CLOSURE_UNCONFIRMED,
})


# --------------------------------------------------
# TERMINAL FALLBACK CLOSURE CONTRACT
# --------------------------------------------------

TERMINAL_FALLBACK_CLOSURES = MappingProxyType({

    "TIMEOUT": frozenset({
        HRI_CLOSURE_CLOSED,
    }),

    "CANCELLED_BECAUSE_OF_MISUNDERSTANDING": frozenset({
        HRI_CLOSURE_CLOSED,
    }),

    "TECHNICAL_FAILURE": frozenset({
        HRI_CLOSURE_NOT_OPENED,
        HRI_CLOSURE_CLOSED,
        HRI_CLOSURE_UNCONFIRMED,
    }),
})

# --------------------------------------------------
# DIALOGUE REPORT TRANSPORT
# --------------------------------------------------

DIALOGUE_REPORT_TOPIC = "/coordination/dialogue_finished"

DIALOGUE_REPORT_ACK_TOPIC = (
    "/coordination/dialogue_finished_ack" # ACK: Acknowledgement
)

DIALOGUE_REPORT_ACK_ACCEPTED = "ACCEPTED"


# --------------------------------------------------
# DIALOGUE REPORT SUPERVISION
# --------------------------------------------------

DIALOGUE_REPORT_RETRY_S = 1.0
DIALOGUE_REPORT_TIMEOUT_S = 5.0
DIALOGUE_REPORT_MAX_ATTEMPTS = 5
DIALOGUE_REPORT_TIMER_S = 0.25


# --------------------------------------------------
# ACCEPTED DIALOGUE REPORT HISTORY
# --------------------------------------------------

DIALOGUE_REPORT_CACHE_SIZE = 256

# --------------------------------------------------
# DIALOGUE REPORT DELIVERY STATES
# --------------------------------------------------

DIALOGUE_REPORT_STATUS_PENDING = "PENDING"

DIALOGUE_REPORT_STATUS_ACCEPTED = (
    DIALOGUE_REPORT_ACK_ACCEPTED
)

DIALOGUE_REPORT_STATUS_UNCONFIRMED = "UNCONFIRMED"

DIALOGUE_REPORT_DELIVERY_STATES = frozenset({
    DIALOGUE_REPORT_STATUS_PENDING,
    DIALOGUE_REPORT_STATUS_ACCEPTED,
    DIALOGUE_REPORT_STATUS_UNCONFIRMED,
})

# --------------------------------------------------
# DIALOGUE REPORT IDENTITY VALIDATION
# --------------------------------------------------

def parse_dialogue_result(data):
    """Validate and extract the exact terminal report identity."""

    # --------------------------------------------------
    # 1. PROTOCOL VERSION VALIDATION
    # --------------------------------------------------

    if (
        not isinstance(data, dict)
        or type(data.get("version")) is not int
        or data["version"] != DIALOGUE_RESULT_VERSION
    ):
        return None

    # --------------------------------------------------
    # 2. NEGOTIATION CONTEXT EXTRACTION
    # --------------------------------------------------

    session = data.get("supervisor_session_id")
    encounter = data.get("encounter_id")
    revision = data.get("mode_revision")
    request = data.get("dialogue_request_id")

    # --------------------------------------------------
    # 3. NEGOTIATION CONTEXT VALIDATION
    # --------------------------------------------------

    if (
        not all(
            isinstance(value, str) and value.strip()
            for value in (session, encounter, request)
        )
        or type(revision) is not int
        or revision <= 0
    ):
        return None

    # --------------------------------------------------
    # 4. TERMINAL RESULT VALIDATION
    # --------------------------------------------------

    outcome = data.get("outcome")
    mode = data.get("resolution_mode")

    if not valid_dialogue_completion(
        outcome,
        mode,
        data.get("dialogue_still_required"),
    ):
        return None

    # --------------------------------------------------
    # 5. CANONICAL REPORT IDENTITY
    # --------------------------------------------------

    context = (
        session,
        encounter,
        revision,
        request,
    )

    return context, outcome, mode

# --------------------------------------------------
# TERMINAL FALLBACK CLOSURE VALIDATION
# --------------------------------------------------

def valid_fallback_closure(
    outcome: str,
    closure: str,
) -> bool:
    """Validate closure evidence for a terminal fallback result."""

    # --------------------------------------------------
    # 1. INPUT TYPE VALIDATION
    # --------------------------------------------------

    if (
        not isinstance(outcome, str)
        or not isinstance(closure, str)
    ):
        return False

    # --------------------------------------------------
    # 2. SHARED CLOSURE CONTRACT VALIDATION
    # --------------------------------------------------

    return closure in TERMINAL_FALLBACK_CLOSURES.get(
        outcome,
        (),
    )

# --------------------------------------------------
# TERMINAL NEGOTIATION REASON ACCESS
# --------------------------------------------------

def get_negotiation_reason(outcome: str):
    """Return the operational reason associated with a terminal outcome."""

    if not isinstance(outcome, str):
        return None

    return TERMINAL_NEGOTIATION_REASONS.get(outcome)


# --------------------------------------------------
# TERMINAL NEGOTIATION RESULT VALIDATION
# --------------------------------------------------

def valid_dialogue_completion(
    outcome: str,
    resolution_mode: str,
    dialogue_still_required: bool,
) -> bool:
    """Validate a terminal negotiation result."""

    # --------------------------------------------------
    # 1. TERMINAL OUTCOME VALIDATION
    # --------------------------------------------------

    if (
        not isinstance(outcome, str)
        or outcome not in TERMINAL_OUTCOMES
    ):
        return False

    # --------------------------------------------------
    # 2. RESOLUTION MODE VALIDATION
    # --------------------------------------------------

    if (
        not isinstance(resolution_mode, str)
        or resolution_mode not in RESOLUTION_MODES
    ):
        return False

    # --------------------------------------------------
    # 3. DIALOGUE TERMINATION VALIDATION
    # --------------------------------------------------

    if dialogue_still_required is not False:
        return False

    # --------------------------------------------------
    # 4. NEGOTIATED RESOLUTION VALIDATION
    # --------------------------------------------------

    if (
        resolution_mode == "D"
        and outcome != "AGREEMENT"
    ):
        return False

    return True


# --------------------------------------------------
# PUBLIC NEGOTIATION CONTRACT
# --------------------------------------------------

__all__ = [
    "DIALOGUE_RESULT_VERSION",
    "TERMINAL_NEGOTIATION_REASONS",
    "TERMINAL_OUTCOMES",
    "RESOLUTION_MODES",
    "get_negotiation_reason",
    "valid_dialogue_completion",

    "HRI_CLOSURE_NOT_OPENED",
    "HRI_CLOSURE_PENDING",
    "HRI_CLOSURE_CLOSED",
    "HRI_CLOSURE_UNCONFIRMED",
    "HRI_CLOSURE_STATES",
    "TERMINAL_FALLBACK_CLOSURES",
    "valid_fallback_closure",
    
    "DIALOGUE_REPORT_TOPIC",
    "DIALOGUE_REPORT_ACK_TOPIC",
    "DIALOGUE_REPORT_ACK_ACCEPTED",
    "DIALOGUE_REPORT_RETRY_S",
    "DIALOGUE_REPORT_TIMEOUT_S",
    "DIALOGUE_REPORT_MAX_ATTEMPTS",
    "DIALOGUE_REPORT_TIMER_S",
    "DIALOGUE_REPORT_CACHE_SIZE",
    "parse_dialogue_result",
    "DIALOGUE_REPORT_STATUS_PENDING",
    "DIALOGUE_REPORT_STATUS_ACCEPTED",
    "DIALOGUE_REPORT_STATUS_UNCONFIRMED",
    "DIALOGUE_REPORT_DELIVERY_STATES",
]

# --------------------------------------------------
# DIRECTIONAL RECOVERY REPORT
# --------------------------------------------------

DIRECTIONAL_RECOVERY_EVENT = "DIRECTIONAL_RECOVERY"
DIRECTIONAL_RECOVERY_REASON = "INSUFFICIENT_OBSERVATION"


def parse_coordination_report(data):
    """Distinguish terminal negotiation from operational recovery."""

    # --------------------------------------------------
    # 1. REPORT TYPE
    # --------------------------------------------------

    if not isinstance(data, dict):
        return None

    if "event" not in data:
        return parse_dialogue_result(data)

    # --------------------------------------------------
    # 2. RECOVERY CONTRACT VALIDATION
    # --------------------------------------------------

    if (
        type(data.get("version")) is not int
        or data["version"] != DIALOGUE_RESULT_VERSION
        or data.get("event") != DIRECTIONAL_RECOVERY_EVENT
        or data.get("reason") != DIRECTIONAL_RECOVERY_REASON
        or any(k in data for k in (
            "outcome",
            "resolution_mode",
            "dialogue_still_required",
        ))
    ):
        return None

    # --------------------------------------------------
    # 3. ORIGINAL NEGOTIATION CONTEXT
    # --------------------------------------------------

    context = (
        data.get("supervisor_session_id"),
        data.get("encounter_id"),
        data.get("mode_revision"),
        data.get("dialogue_request_id"),
    )

    if (
        not all(
            isinstance(v, str)
            and v
            and v == v.strip()
            for v in (context[0], context[1], context[3])
        )
        or type(context[2]) is not int
        or context[2] <= 0
    ):
        return None

    # --------------------------------------------------
    # 4. INDEPENDENT RECOVERY TRANSACTION
    # --------------------------------------------------

    key = (*context, DIRECTIONAL_RECOVERY_EVENT)

    return key, DIRECTIONAL_RECOVERY_REASON, "C"


__all__ += [
    "DIRECTIONAL_RECOVERY_EVENT",
    "DIRECTIONAL_RECOVERY_REASON",
    "parse_coordination_report",
]


# --------------------------------------------------
# NEGOTIATED ADAPTATION OUTCOME
# --------------------------------------------------

def classify_adaptation_outcome(decision, previous_denials):
    """Classify a completed adaptation outcome.

    This function describes the social resolution policy.
    It does not commit an operational mode transition,
    confirm HRI closure or authorize physical navigation.

    The refusal counter belongs to one directional agreement.
    """

    # --------------------------------------------------
    # INPUT VALIDATION
    # --------------------------------------------------

    if (
        not isinstance(decision, str)
        or type(previous_denials) is not int
        or previous_denials not in (0, 1)
    ):
        return None

    decision = decision.strip().upper()

    # --------------------------------------------------
    # AUTONOMOUS RESOLUTION OUTCOMES
    # --------------------------------------------------

    autonomous = {
        "ALLOW": (
            "NEGOTIATION_AGREEMENT",
            "adaptation_allow",
        ),
        "NO_RESPONSE": (
            "NEGOTIATION_TIMEOUT",
            "adaptation_no_response",
        ),
        "TECHNICAL_FAILURE": (
            "NEGOTIATION_TECHNICAL_FAILURE",
            "adaptation_technical_failure",
        ),
    }

    if decision in autonomous:

        reason, text_key = autonomous[decision]

        return {
            "decision": decision,
            "target_mode": "C",
            "reason": reason,
            "disposition": "AUTONOMOUS_RESOLUTION",
            "refusal_count": previous_denials,
            "text_key": text_key,
            "dialogue_still_required": False,
        }

    # --------------------------------------------------
    # PRESERVATION OF DIRECTIONAL AGREEMENT
    # --------------------------------------------------

    if decision != "DENY":
        return None

    count = previous_denials + 1

    if count == 1:

        disposition = "DIRECTIONAL_REASSESSMENT"
        text_key = "adaptation_first_denial"

    else:

        disposition = "DIRECTIONAL_WAIT"
        text_key = "adaptation_second_denial"

    return {
        "decision": decision,
        "target_mode": "D",
        "reason": "NEGOTIATION_REFUSAL",
        "disposition": disposition,
        "refusal_count": count,
        "text_key": text_key,
        "dialogue_still_required": False,
    }


__all__ += [
    "classify_adaptation_outcome",
]
