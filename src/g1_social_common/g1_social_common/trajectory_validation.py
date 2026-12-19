"""
Canonical trajectory social-validation semantics.

Trajectory validation is trajectory-specific.

A VALID result for one trajectory must never authorize execution
of another trajectory.

UNKNOWN is intentionally distinct from CONFLICT:
absence of a known conflict is not positive authorization.

Important:
    These helpers classify validation results and observation
    revalidation reasons only.

    Execution authorization additionally requires:
        - an exact path identifier match;
        - a fresh validation result.

    Therefore:

        validation == VALID

    alone is never sufficient to authorize movement.

    A revalidatable observation reason indicates that new
    observation evidence may be required.

    It does not constitute a positive validation result
    or authorize trajectory execution.
"""


# --------------------------------------------------
# CANONICAL TRAJECTORY VALIDATION RESULTS
# --------------------------------------------------

TRAJECTORY_VALIDATION_UNKNOWN = "UNKNOWN"
TRAJECTORY_VALIDATION_VALID = "VALID"
TRAJECTORY_VALIDATION_CONFLICT = "CONFLICT"


TRAJECTORY_VALIDATION_RESULTS = frozenset({
    TRAJECTORY_VALIDATION_UNKNOWN,
    TRAJECTORY_VALIDATION_VALID,
    TRAJECTORY_VALIDATION_CONFLICT,
})


# --------------------------------------------------
# REVALIDATABLE SOCIAL OBSERVATION REASONS
# --------------------------------------------------

REVALIDATABLE_OBSERVATION_REASONS = frozenset({
    "INVALID_OR_STALE_SOCIAL_OBSERVATION",
    "NO_SOCIAL_OBSERVATION",
    "OBSERVATION_EXPIRED_DURING_VALIDATION",
    "INDIVIDUAL_SNAPSHOT_STALE",
    "INDIVIDUAL_SNAPSHOT_SOURCE_MISMATCH",
    "NO_INDIVIDUAL_EPISODE_SNAPSHOT",
    "INCOMPLETE_SOCIAL_COVERAGE",
    "UNRESOLVED_UNOBSERVED_PERSON",
    "UNRESOLVED_PERSON_ZONE_MISSING",
})


# --------------------------------------------------
# NORMALIZE TRAJECTORY VALIDATION
# --------------------------------------------------

def normalize_trajectory_validation(result: str) -> str:
    """Normalize a trajectory-validation result."""

    return str(result or "").strip().upper()


# --------------------------------------------------
# CHECK CANONICAL TRAJECTORY VALIDATION RESULT
# --------------------------------------------------

def is_trajectory_validation_result(result: str) -> bool:
    """Return True when result is a canonical validation result."""

    return (
        normalize_trajectory_validation(result)
        in TRAJECTORY_VALIDATION_RESULTS
    )


# --------------------------------------------------
# CHECK VALID TRAJECTORY VALIDATION
# --------------------------------------------------

def is_valid_trajectory_validation(result: str) -> bool:
    """Return True only for a positive VALID result."""

    return (
        normalize_trajectory_validation(result)
        == TRAJECTORY_VALIDATION_VALID
    )


# --------------------------------------------------
# CHECK CONFLICTING TRAJECTORY VALIDATION
# --------------------------------------------------

def is_conflicting_trajectory_validation(result: str) -> bool:
    """Return True when the trajectory has a confirmed social conflict."""

    return (
        normalize_trajectory_validation(result)
        == TRAJECTORY_VALIDATION_CONFLICT
    )


# --------------------------------------------------
# CHECK UNKNOWN TRAJECTORY VALIDATION
# --------------------------------------------------

def is_unknown_trajectory_validation(result: str) -> bool:
    """Return True when trajectory validity is not currently known."""

    return (
        normalize_trajectory_validation(result)
        == TRAJECTORY_VALIDATION_UNKNOWN
    )


# --------------------------------------------------
# CHECK REVALIDATABLE OBSERVATION REASON
# --------------------------------------------------

def is_revalidatable_observation_reason(reason: str) -> bool:
    """Return True for a canonical revalidatable observation reason."""

    return (
        isinstance(reason, str)
        and reason in REVALIDATABLE_OBSERVATION_REASONS
    )


# --------------------------------------------------
# PUBLIC TRAJECTORY VALIDATION CONTRACT
# --------------------------------------------------

__all__ = [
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
]