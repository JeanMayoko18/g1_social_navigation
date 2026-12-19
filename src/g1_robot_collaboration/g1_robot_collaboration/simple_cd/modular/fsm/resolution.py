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

        # --------------------------------------------------
        # INITIAL SPEECH FAILURE BEFORE HRI OPENING
        # --------------------------------------------------

        if not speech_completed:

            self._begin_autonomous_readaptation_announcement(
                "INITIAL_SPEECH_UNAVAILABLE",
                not_opened_entry=(
                    self._coordinated_dialogue_entry
                ),
            )

            return
        # ==================================================
        # FIXED MODE D — COMMUNICATION AND DIALOGUE
        # ==================================================

        self._enter_mode_d_resolution()

    # --------------------------------------------------
    # PRESERVE FINALIZED DIRECTIONAL AGREEMENT
    # --------------------------------------------------

    def _has_finalized_directional_agreement(self):
        """
        Identify a finalized directional agreement belonging
        to the current social episode.

        This check protects the effective directional policy
        during supervisor mode reconciliation.

        It does not establish execution readiness.
        """
        finalization = getattr(
            self,
            "_directional_finalization",
            None,
        )

        if (
            not self._scope
            or self._episode_mode != "D"
            or self._denied_scope
            or self.dialogue_outcome != "ALLOW_CONFIRMED"
            or self.confirmed_human_intent != "ALLOW_PASSAGE"
            or self.confirmed_human_direction not in {
                "LEFT",
                "RIGHT",
            }
            or not isinstance(finalization, dict)
            or finalization.get("scope") != self._scope
            or finalization.get("phase") != "ANNOUNCED"
        ):
            return False

        candidate = finalization.get("candidate")

        return bool(
            isinstance(candidate, dict)
            and candidate.get("scope") == self._scope
            and candidate.get("final_confirmation_received")
                is True
            and candidate.get("direction")
                == self.confirmed_human_direction
            and candidate.get("interaction_id")
                == finalization.get("interaction_id")
            and candidate.get("final_confirmation_request_id")
                == finalization.get("request_id")
        )
    
    def _enter_coordinated_social_resolution(
        self,
        *,
        speech_completed,
    ):
        """
        Activate the confirmed mode when the current
        social episode is ready.

        Retain the exact OMS-08 completion context
        when the FSM consumes an N-D admission.
        """
        if (
            not self._scope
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

        # ==================================================
        # N-C — SUPERVISOR AUTONOMOUS MODE
        # ==================================================

        if state.mode == "N-C":

            # OMS-08 closes the negotiation but does not
            # invalidate the finalized directional agreement.
            if self._has_finalized_directional_agreement():
                return

            if not self._released:
                self._episode_mode = "C"

            return

        # ==================================================
        # N-D — NEGOTIATED RESOLUTION ADMISSION
        # ==================================================

        if (
            state.mode != "N-D"
            or self.interaction != "dialogue"
        ):
            return

        if self._released:

            # Preserve the existing transition conditions
            # from a prepared autonomous restart to N-D.
            if (
                self._episode_mode != "C"
                or self._nav_phase != "DIRECT_NAV2_WAIT_STOP"
                or self._control is not None
                or not self.nav2_cancel_confirmed
                or not self.stable_stop_confirmed
                or not self._stopped()
            ):
                return

        if not self._mode_coordination.take_dialogue_confirmation(
            encounter_id
        ):
            return

        # ==================================================
        # OMS-08 — BIND THE CONSUMED DIALOGUE ADMISSION
        # ==================================================

        self._coordinated_dialogue_entry = (
            self.active_navigation_goal_id,
            self._goal_epoch,
            self._scope,
            self._mode_coordination.dialogue_completion_context(),
        )

        # ==================================================
        # EXISTING HANDOFF RECONCILIATION
        # ==================================================

        if self._released:
            self._initial_resume_key = None
            self._released = False
            self._nav_phase = "SOCIAL"

        self._episode_mode = "D"
        self.announcement_context_key = None
        self.current_announcement_action = ""

        # ==================================================
        # EXISTING RETAINED CONSENT POLICY
        # ==================================================

        self._restore_retained_same_person_consent()

        if self._permission_applies_to_current_episode():
            self._release_navigation(
                self.confirmed_human_direction
            )
            return

        # ==================================================
        # EXISTING COMMUNICATION POLICY
        # ==================================================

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

        #if self._released:
        #    return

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

        