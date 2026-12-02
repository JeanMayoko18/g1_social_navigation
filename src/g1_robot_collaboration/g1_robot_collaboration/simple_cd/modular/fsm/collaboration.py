"""Core state transitions of the collaboration FSM.

Workflow:
    A social intrusion interrupts navigation.
    The robot confirms its physical stop before social resolution.
    The active configuration determines the resolution policy:

        N-C -> Autonomous social resolution (DEVIATE).
        N-D -> Dialogue-based resolution (NEGOTIATE).

    Both configurations may use WAIT during social resolution.
    Navigation resumes through the existing execution guards.

Flow:
    ┌──────────────────────────────────────────────────────────┐
    │                   Transition request                     │
    │                   new_state, reason                      │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │              Compare with current FSM state              │
    └────────────────────────────┬─────────────────────────────┘
                                 │
                  ┌──────────────┴───────────────┐
                  ▼                              ▼
    ┌───────────────────────────┐ ┌────────────────────────────┐
    │        Same state         │ │      Different state       │
    │                           │ │                            │
    │     Ignore transition     │ │      Update FSM state      │
    └───────────────────────────┘ └──────────────┬─────────────┘
                                                 ▼
                                  ┌────────────────────────────┐
                                  │   Update entry timestamp   │
                                  └──────────────┬─────────────┘
                                                 ▼
                                  ┌────────────────────────────┐
                                  │       Log transition       │
                                  │ Previous -> New + Reason   │
                                  └────────────────────────────┘

Integration:
    social_events.py admits new social conflicts.
    goal_context.py maintains navigation and episode identity.
    mode_c/ implements autonomous social resolution.
    mode_d/ implements dialogue-based social resolution.
    execution/ handles navigation and physical execution guards.

Constraints:
    - FSM states are distinct from navigation configurations.
    - Transition conditions belong to the calling policies.
    - State transitions do not authorize physical motion.
    - Canonical states are defined in g1_social_common.
"""

import time


class CollaborationFSMMixin:
    """Manage and trace collaboration state transitions."""

    def _transition_to(self, new_state, *, reason):
        if new_state == self.fsm_state:
            return

        previous = self.fsm_state
        self.fsm_state = new_state
        self.state_entered_at = time.monotonic()

        self.get_logger().info(
            f"[COLLABORATION FSM] {previous} -> {new_state} | "
            f"reason={reason}"
        )