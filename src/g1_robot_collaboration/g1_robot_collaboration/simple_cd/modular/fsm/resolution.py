"""Central dispatch of collaboration resolution policies.

Workflow:
    Validate the current social episode before entering resolution.
    Restore applicable same-person consent and preserve its priority.
    Dispatch the resolution policy according to the effective
    navigation configuration and communication availability.

Flow:
    ┌──────────────────────────────────────────────────────────┐
    │                 Social resolution entry                  │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │              Common episode admission guards             │
    └────────────────────────────┬─────────────────────────────┘
                                 │
                  ┌──────────────┴───────────────┐
                  ▼                              ▼
    ┌───────────────────────────┐ ┌────────────────────────────┐
    │      Invalid context      │ │       Valid context        │
    │            Return         │ │    Reset announcement      │
    └───────────────────────────┘ └──────────────┬─────────────┘
                                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │             Restore applicable retained consent          │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                  Valid human consent?                    │
    └────────────────────────────┬─────────────────────────────┘
                                 │
                  ┌──────────────┴───────────────┐
                  ▼                              ▼
    ┌───────────────────────────┐ ┌────────────────────────────┐
    │            YES            │ │             NO             │
    │ Reuse confirmed direction │ │   Effective configuration  │
    └─────────────┬─────────────┘ └──────────────┬─────────────┘
                  │                              │
                  │               ┌──────────────┴───────────┐
                  │               ▼                          ▼
                  │      ┌─────────────────┐      ┌─────────────────┐
                  │      │       N-C       │      │       N-D       │
                  │      │     DEVIATE     │      │    NEGOTIATE    │
                  │      └────────┬────────┘      └────────┬────────┘
                  │               │                        ▼
                  │               │              ┌───────────────────┐
                  │               │              │ Speech completed? │
                  │               │              └─────────┬─────────┘
                  │               │                        │
                  │               │             ┌──────────┴─────────┐
                  │               │             ▼                    ▼
                  │               │            YES                   NO
                  │               │             │                    │
                  │               │             ▼                    ▼
                  │               │        mode_d/              adaptation/
                  │               │        Dialogue          Audio unavailable
                  │               │
                  ▼               ▼
    ┌────────────────────────────────────────┐
    │       Shared navigation release        │
    │        Existing execution guards       │
    └────────────────────────────────────────┘

Integration:
    social_events.py establishes the social episode.
    goal_context.py verifies applicable human consent.
    collaboration.py manages FSM state transitions.

    mode_c/autonomous_resolution.py
        Implements autonomous resolution.

    mode_d/dialogue.py
        Initializes dialogue-based resolution.

    adaptation/autonomous_fallback.py
        Handles autonomous readaptation when communication fails.

    execution/nav2_handoff.py
        Handles shared navigation release and execution preparation.

Constraints:
    - Maintain a single social resolution entry point.
    - Preserve the priority of applicable confirmed consent.
    - Do not duplicate configuration-specific policies.
    - Communication failure is distinct from human refusal.
    - Preserve the public navigation goal.
    - Resolution dispatch does not authorize physical motion.
    - Operational mode selection remains external.
"""


class SocialResolutionMixin:
    """Dispatch social resolution through common admission conditions."""

    def _enter_social_resolution(
        self,
        *,
        speech_completed=False,
    ):
        """Dispatch the appropriate social resolution policy."""

        # --------------------------------------------------
        # COMMON EPISODE ADMISSION
        # --------------------------------------------------

        if (
            not self._scope
            or self._released
            or self._denied_scope
            or self.pending_terminal_stop is not None
        ):
            return

        # --------------------------------------------------
        # COMMON ANNOUNCEMENT CONTEXT
        # --------------------------------------------------

        self.announcement_context_key = None
        self.current_announcement_action = ""

        # --------------------------------------------------
        # RETAINED HUMAN CONSENT
        # --------------------------------------------------

        self._restore_retained_same_person_consent()

        if self._permission_applies_to_current_episode():
            self._release_navigation(
                self.confirmed_human_direction
            )
            return

        # --------------------------------------------------
        # MODE C: AUTONOMOUS RESOLUTION
        # --------------------------------------------------

        if self._episode_mode == "C":
            self._enter_mode_c_resolution()
            return

        # --------------------------------------------------
        # COMMUNICATION FAILURE: AUTONOMOUS READAPTATION
        # --------------------------------------------------

        if not speech_completed:
            self._begin_autonomous_readaptation_announcement(
                "INITIAL_SPEECH_UNAVAILABLE"
            )
            return

        # --------------------------------------------------
        # MODE D: DIALOGUE-BASED RESOLUTION
        # --------------------------------------------------

        self._enter_mode_d_resolution()