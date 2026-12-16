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

    def _enter_social_resolution(self, *, speech_completed=False):
        """Route a ready social episode to its configured mode authority."""

        # ==================================================
        # COMMON — EPISODE ADMISSION
        # ==================================================

        if (
            not self._scope
            or self._released
            or self._denied_scope
            or self.pending_terminal_stop is not None
        ):
            return

        self.announcement_context_key = None
        self.current_announcement_action = ""

        # ==================================================
        # COORDINATED NAVIGATION — SUPERVISOR DISPATCH
        # ==================================================

        if self._coordination_enabled:
            self._pending_coordinated_resolution = (
                self.active_navigation_goal_id,
                self._goal_epoch,
                self._scope,
                bool(speech_completed),
            )
            self._dispatch_pending_coordinated_resolution()
            return

        # ==================================================
        # FIXED CONFIGURATION — RETAINED HUMAN CONSENT
        # ==================================================

        self._restore_retained_same_person_consent()

        if self._permission_applies_to_current_episode():
            self._release_navigation(self.confirmed_human_direction)
            return

        # ==================================================
        # FIXED MODE C — AUTONOMOUS RESOLUTION
        # ==================================================

        if self._episode_mode == "C":
            self._enter_mode_c_resolution()
            return

        # ==================================================
        # FIXED MODE D — COMMUNICATION AND DIALOGUE
        # ==================================================

        if not speech_completed:
            self._begin_autonomous_readaptation_announcement(
                "INITIAL_SPEECH_UNAVAILABLE"
            )
            return

        self._enter_mode_d_resolution()

    def _enter_coordinated_social_resolution(self, *, speech_completed):
        """Dispatch a bound encounter using the supervisor's navigation mode."""

        # --------------------------------------------------
        # COMMON — ACTIVE ENCOUNTER
        # --------------------------------------------------

        if (
            not self._scope
            or self._released
            or self._denied_scope
            or self.pending_terminal_stop is not None
        ):
            return

        state = self._mode_coordination.state
        encounter_id = self._current_coordinated_encounter_id()

        if (
            state is None
            or not encounter_id
            or state.encounter_id != encounter_id
        ):
            return

        # --------------------------------------------------
        # MODE C — AUTONOMOUS ROUTE REVIEW
        # --------------------------------------------------

        if state.mode == "N-C":
            self._episode_mode = "C"

            # The existing review timer evaluates the initial route and
            # alternatives once the physical hold is confirmed.
            return

        # --------------------------------------------------
        # MODE D — EXACT SUPERVISOR CONFIRMATION
        # --------------------------------------------------

        if state.mode != "N-D" or self.interaction != "dialogue":
            return

        if not self._mode_coordination.take_dialogue_confirmation(encounter_id):
            return

        self._episode_mode = "D"
        self.announcement_context_key = None
        self.current_announcement_action = ""

        # --------------------------------------------------
        # MODE D — RETAINED CONSENT AND COMMUNICATION
        # --------------------------------------------------

        self._restore_retained_same_person_consent()

        if self._permission_applies_to_current_episode():
            self._release_navigation(self.confirmed_human_direction)
            return

        if not speech_completed:
            self._begin_autonomous_readaptation_announcement(
                "INITIAL_SPEECH_UNAVAILABLE"
            )
            return

        self._enter_mode_d_resolution()

    def _on_coordination_state_updated(self):
        """Bind the latest supervisor state and revisit a pending resolution."""

        # ==================================================
        # SUPERVISOR UPDATE — BIND THE CURRENT ENCOUNTER
        # ==================================================

        self._sync_coordinated_encounter()

        if self._coordination_enabled:
            self._dispatch_pending_coordinated_resolution()

    def _dispatch_pending_coordinated_resolution(self):
        """Dispatch a ready resolution for its original goal and social episode."""

        # ==================================================
        # FSM — CHECK THE RECORDED RESOLUTION ENTRY
        # ==================================================

        pending = self._pending_coordinated_resolution
        if pending is None:
            return

        goal_id, goal_epoch, scope, speech_completed = pending

        if (
            goal_id != self.active_navigation_goal_id
            or goal_epoch != self._goal_epoch
            or scope != self._scope
            or self._denied_scope
            or self.pending_terminal_stop is not None
        ):
            self._pending_coordinated_resolution = None
            return

        if self._released:
            return

        # ==================================================
        # SUPERVISOR — CHECK THE BOUND ENCOUNTER
        # ==================================================

        state = self._mode_coordination.state
        encounter_id = self._current_coordinated_encounter_id()

        if (
            state is None
            or not encounter_id
            or state.encounter_id != encounter_id
            or state.mode not in {"N-C", "N-D"}
        ):
            return

        # ==================================================
        # RESOLUTION — REUSE THE ACTUAL ANNOUNCEMENT OUTCOME
        # ==================================================

        self._enter_coordinated_social_resolution(
            speech_completed=speech_completed,
        )

        