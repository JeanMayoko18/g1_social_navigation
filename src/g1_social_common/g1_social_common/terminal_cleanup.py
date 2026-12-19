"""Classify terminal cleanup reports without authorizing navigation."""

__all__ = ["classify_terminal_cleanup_report"]

_IDENTITY_FIELDS = (
    "gate_session",
    "goal_id",
    "query_id",
)

_RECONCILED_STATES = (
    "CONFIRMED",
    "NOT_REQUIRED",
)


# --------------------------------------------------
# TRANSACTION IDENTITY
# --------------------------------------------------

def _valid_identity(data):
    """Require exact, non-empty protocol identifiers."""
    return isinstance(data, dict) and all(
        isinstance(data.get(field), str)
        and bool(data[field])
        and data[field] == data[field].strip()
        for field in _IDENTITY_FIELDS
    )


# --------------------------------------------------
# TERMINAL CLEANUP REPORT CLASSIFICATION
# --------------------------------------------------

def classify_terminal_cleanup_report(query, report):
    """Classify a report against its query; do not mutate either input."""

    if not _valid_identity(query):
        return "INCOMPLETE"

    if report is None:
        return "MISSING"

    if not _valid_identity(report):
        return "INCOMPLETE"

    # Require exact transaction correlation.
    if any(
        report[field] != query[field]
        for field in _IDENTITY_FIELDS
    ):
        return "FOREIGN"

    # Require a valid manager context epoch.
    epoch = report.get("manager_epoch")

    if type(epoch) is not int or epoch <= 0:
        return "INCOMPLETE"

    # Public termination must be explicitly reported.
    if report.get("public") != "CONFIRMED":
        return "INCOMPLETE"

    # Require explicit cleanup status for both domains.
    if any(
        report.get(field) not in _RECONCILED_STATES
        for field in ("hri", "directional")
    ):
        return "INCOMPLETE"

    return "EVIDENCE_REPORTED"

# --------------------------------------------------
# HISTORICAL TERMINAL EVIDENCE SUMMARY
# --------------------------------------------------

def summarize_terminal_evidence(
    session,
    events,
    *,
    watermark=None,
):
    """
    Summarize historical terminal evidence without
    changing live navigation state.
    """

    # --------------------------------------------------
    # 1. INPUT VALIDATION
    # --------------------------------------------------

    def valid_id(value):
        return (
            isinstance(value, str)
            and bool(value)
            and value == value.strip()
        )

    if not valid_id(session):
        raise ValueError("Invalid gate session")

    if watermark is not None and (
        type(watermark) is not int
        or watermark < 0
    ):
        raise ValueError("Invalid producer boundary")

    terminal = (
        "SUCCEEDED",
        "ABORTED",
        "CANCELED",
    )

    # --------------------------------------------------
    # 2. HISTORICAL EVIDENCE COLLECTION
    # --------------------------------------------------

    by_sequence = {}
    by_goal = {}
    conflicts = set()

    duplicates = 0
    foreign = 0
    invalid = 0

    for event in events:

        if (
            not isinstance(event, dict)
            or not valid_id(event.get("session"))
        ):
            invalid += 1
            continue

        if event["session"] != session:
            foreign += 1
            continue

        sequence = event.get("sequence")
        goal = event.get("goal")
        state = event.get("state")

        if (
            type(sequence) is not int
            or sequence <= 0
            or not valid_id(goal)
            or state not in terminal
        ):
            invalid += 1
            continue

        identity = (
            sequence,
            goal,
            state,
        )

        variants = by_sequence.setdefault(
            sequence,
            set(),
        )

        if identity in variants:
            duplicates += 1
            continue

        variants.add(identity)

        by_goal.setdefault(
            goal,
            set(),
        ).add(identity)

    # --------------------------------------------------
    # 3. CONTRADICTORY EVIDENCE DETECTION
    # --------------------------------------------------

    for variants in by_sequence.values():

        if len(variants) > 1:
            conflicts.update(
                item[1] for item in variants
            )

    for goal, variants in by_goal.items():

        if len(variants) > 1:
            conflicts.add(goal)

    # --------------------------------------------------
    # 4. SEQUENCE CONTINUITY
    # --------------------------------------------------

    observed = max(
        by_sequence,
        default=0,
    )

    boundary = max(
        observed,
        watermark or 0,
    )

    missing = boundary - len(by_sequence)

    boundary_conflict = (
        watermark is not None
        and observed > watermark
    )

    if conflicts or boundary_conflict:
        continuity = "CONFLICT"

    elif invalid or missing:
        continuity = "INCOMPLETE"

    elif watermark is None:
        continuity = "UNKNOWN"

    else:
        continuity = "COMPLETE_TO_BOUNDARY"

    # --------------------------------------------------
    # 5. READ-ONLY DIAGNOSTIC REPORT
    # --------------------------------------------------

    return {
        "session": session,
        "watermark": watermark,
        "observed_max": observed,
        "missing_count": missing,
        "continuity": continuity,
        "boundary_conflict": boundary_conflict,
        "duplicates": duplicates,
        "foreign": foreign,
        "invalid": invalid,

        "goals": {
            goal: {
                "status": "CONFLICT",
                "state": None,
            }
            if goal in conflicts
            else {
                "status": "EVIDENCE_RECORDED",
                "state": next(iter(variants))[2],
            }
            for goal, variants
            in sorted(by_goal.items())
        },
    }

PUBLIC_TERMINAL_EVIDENCE_TOPIC = "/social_navigation/public_terminal_evidence"
