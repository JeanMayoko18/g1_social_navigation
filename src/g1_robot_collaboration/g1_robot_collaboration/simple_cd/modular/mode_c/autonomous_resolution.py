"""Handle autonomous social resolution in navigation configuration N-C.

Workflow:
    The central resolution dispatcher selects the Mode-C policy.
    Mode C requests autonomous route selection without imposing
    a negotiated direction.

    The shared navigation release mechanism applies common guards
    and delegates Mode-C-specific preparation to this module.

    Nav2 remains responsible for route planning and obstacle avoidance.

Flow:
    ┌──────────────────────────────────────────────────────────┐
    │                   fsm/resolution.py                      │
    │                  Central policy dispatch                 │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │              _enter_mode_c_resolution()                  │
    │                 DEVIATE · Direction NONE                 │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                  _release_navigation()                   │
    │             Shared C/D release mechanism                 │
    │                  Common release guards                   │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │             _prepare_mode_c_resolution()                 │
    │                                                          │
    │              Require direction NONE                      │
    │              Revoke previous directional mask            │
    └────────────────────────────┬─────────────────────────────┘
                                 │
                  ┌──────────────┴───────────────┐
                  ▼                              ▼
    ┌───────────────────────────┐ ┌────────────────────────────┐
    │    Preparation failed     │ │   Preparation successful   │
    │                           │ │                            │
    │       Return False        │ │       Retain Mode C        │
    │       Defer handoff       │ │        Return True         │
    └───────────────────────────┘ └──────────────┬─────────────┘
                                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │             Shared release mechanism continues           │
    │                                                          │
    │              Guarded Nav2 handoff preparation            │
    │                       REPLANNING                         │
    └──────────────────────────────────────────────────────────┘

                  Same public navigation goal

Integration:
    fsm/resolution.py
        Dispatches the autonomous resolution policy.

    execution/nav2_handoff.py
        Owns the shared navigation release and handoff mechanisms.

    mode_d/directional_constraints.py
        Manages directional constraints used during negotiation.

    adaptation/
        Handles authorized transitions from N-D to N-C.

    assistance.py
        Defines the optional autonomous assistance policy.

    recovery.py
        Defines the autonomous recovery policy.

Constraints:
    - Implement only Mode-C-specific resolution decisions.
    - Do not duplicate shared navigation release conditions.
    - Do not require human consent in native N-C.
    - Do not impose a negotiated LEFT/RIGHT direction.
    - Preserve existing directional constraint revocation checks.
    - Preserve the original public navigation goal.
    - Autonomous resolution does not authorize physical motion.
"""


class AutonomousResolutionMixin:
    """Provide configuration-specific autonomous resolution policies."""

    # --------------------------------------------------
    # AUTONOMOUS RESOLUTION ENTRY
    # --------------------------------------------------

    def _enter_mode_c_resolution(self):
        """Delegate autonomous resolution to the shared release policy."""
        self._release_navigation("NONE")

    # --------------------------------------------------
    # MODE-C-SPECIFIC RELEASE PREPARATION
    # --------------------------------------------------

    def _prepare_mode_c_resolution(self, direction):
        """Apply Mode-C preparation within the shared release mechanism."""

        if direction != "NONE":
            return False

        # Previous directional constraints must be revoked
        # before autonomous handoff preparation can continue.
        if not self._revoke_optional_directional_mask(
            "MODE_C_NAVIGATION_HANDOFF"
        ):
            return False

        self._episode_mode = "C"

        return True