"""Define autonomous recovery policies for navigation configuration N-C.

Workflow:
    Mode C handles unavailable assistance speech without inferring
    human consent or geometric clearance.

    Recovery decisions remain specific to Mode C, while supervision
    and navigation retry mechanisms are shared with Mode D.

Flow:
    ┌──────────────────────────────────────────────────────────┐
    │                  Assistance watchdog                    │
    │                 supervision/watchdogs.py                │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │              Missing assistance speech result           │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │              _recover_missing_assistance()               │
    │                                                          │
    │              Common transaction cleanup                  │
    │              Common admission conditions                 │
    │              Configuration dispatch                     │
    └────────────────────────────┬─────────────────────────────┘
                                 │
                  ┌──────────────┴───────────────┐
                  ▼                              ▼
    ┌───────────────────────────┐ ┌────────────────────────────┐
    │           N-C             │ │            N-D             │
    │  Autonomous recovery      │ │    Negotiated recovery     │
    │      This module          │ │     mode_d/recovery.py     │
    └─────────────┬─────────────┘ └────────────────────────────┘
                  ▼
    ┌──────────────────────────────────────────────────────────┐
    │           _recover_mode_c_missing_assistance()          │
    │                                                          │
    │              Retain assistance memory                    │
    │              Reset attempt counter                       │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                     Shared _retry()                      │
    │                  execution/nav2_retry.py                 │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │              Update next attempt deadline                │
    │                 Minimum delay: 10 s                      │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                  Recovery supervision                    │
    │                                                          │
    │              Existing execution guards                   │
    │              Same public navigation goal                │
    └──────────────────────────────────────────────────────────┘

Integration:
    assistance.py
        Handles optional assistance and terminal speech outcomes.

    supervision/watchdogs.py
        Detects missing assistance speech results.

    supervision/social_wait.py
        Manages shared social waiting conditions.

    execution/nav2_retry.py
        Provides the shared navigation retry mechanism.

    execution/nav2_handoff.py
        Retains ownership of guarded navigation execution.

Constraints:
    - Missing speech feedback does not imply human consent.
    - Recovery does not establish geometric clearance.
    - Retry requests do not authorize immediate motion.
    - Preserve existing recovery timing.
    - Preserve the original public navigation goal.
    - Do not duplicate supervision or execution mechanisms.
"""


class ModeCRecoveryMixin:
    """Provide configuration-specific autonomous recovery policies."""

    # --------------------------------------------------
    # MISSING ASSISTANCE SPEECH RECOVERY
    # --------------------------------------------------

    def _recover_mode_c_missing_assistance(self, now, reason):
        """Apply Mode-C recovery after missing assistance feedback."""

        # Retain assistance memory to avoid repeating the request.
        self._assisted = True
        self._attempts = 0

        # Delegate recovery to the shared navigation mechanism.
        self._retry(reason)

        # Preserve the existing autonomous recovery delay.
        self._next_attempt = max(
            self._next_attempt,
            now + 10.0,
        )

        self.get_logger().warning(
            "[MODE C] Assistance speech unavailable | "
            f"reason={reason} | "
            "next=FRESH_ROUTE_SEARCH | "
            "human_permission_inferred=False"
        )