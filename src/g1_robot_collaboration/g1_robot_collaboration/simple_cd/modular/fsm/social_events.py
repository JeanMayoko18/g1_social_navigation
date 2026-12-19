"""Admit canonical social intrusion events into the collaboration FSM.

Workflow:
    1. Validate the incoming social decision.
    2. Reject outdated, duplicate or unrelated events.
    3. Establish the social episode and participant identity.
    4. Preserve applicable consent or autonomous resolution memory.
    5. Initialize the episode in configuration C or D.
    6. Request a navigation hold and enter the stopping state.

Integration:
    collaboration.py manages FSM state transitions.
    goal_context.py maintains public goal and participant identity.
    execution/stop_barrier.py handles physical stop confirmation.
    mode_c/ and mode_d/ handle subsequent social resolution.

Constraints:
    - Preserve applicable same-person consent.
    - Autonomous resolution does not constitute human consent.
    - A new interruption requires fresh physical stop evidence.
    - Event admission does not authorize physical motion.
"""

from g1_social_common import (
    STATE_STOPPING_FOR_SOCIAL_CONFLICT,
    SOCIAL_EVENT_CLEAR,
    SOCIAL_EVENT_INTRUSION_CONFIRMED,
    SOCIAL_EVENT_OBSERVATION_LOST,
    normalize_social_navigation_event,
)


class SocialEventsMixin:
    """Manage social event admission and episode initialization."""

    def _sync_coordinated_encounter(self):
        """Bind an admitted social episode to its supervisor encounter."""
        state = self._mode_coordination.state
        if state is None:
            return

        if state.mode not in ("N-C", "N-D") or not state.encounter_id:
            self._coordinated_encounter = None
            return

        encounter_key = (state.supervisor_session_id, state.encounter_id)
        goal_id = str(self.active_navigation_goal_id or "").strip()
        goal_key = (goal_id, self._goal_epoch)

        bound = self._coordinated_encounter
        if bound is not None:
            if bound[:2] == encounter_key:
                # The initial person may have been replaced on the detour.
                # A different goal must wait for its own encounter.
                return
            self._coordinated_encounter = None

        if not goal_id or not self._scope or self._scope[0] != goal_id:
            return

        # Establish the first binding when the supervisor confirms N-C.
        if state.mode != "N-C":
            return

        decision = self.latest_social_decision
        if decision is None or not self._is_fresh_social_decision(decision):
            return

        state_stamp_ns = (
            state.stamp.sec * 1_000_000_000 + state.stamp.nanosec
        )
        if state_stamp_ns <= self._goal_epoch:
            return

        #generation = getattr(decision, "identity_generation", 0)
        generation = decision.identity_generation
        if generation <= 0 or state.initial_identity_generation <= 0:
            return

        observed_identity = (
            decision.tracking_session_id,
            decision.person_id,
            generation,
        )
        confirmed_identity = (
            state.initial_tracking_session_id,
            state.initial_person_id,
            state.initial_identity_generation,
        )
        if observed_identity != confirmed_identity:
            return

        self._coordinated_encounter = encounter_key + goal_key

        self.get_logger().info(
            "[COORDINATION] Social encounter bound | "
            f"goal={goal_id} | encounter={state.encounter_id} | "
            f"person={decision.person_id} | generation={generation}"
        )

    def _current_coordinated_encounter_id(self):
        """Return the encounter bound to the current supervisor and goal."""
        bound = self._coordinated_encounter
        state = self._mode_coordination.state

        if bound is None or state is None:
            return None

        goal_id = str(self.active_navigation_goal_id or "").strip()
        current = (
            state.supervisor_session_id,
            state.encounter_id,
            goal_id,
            self._goal_epoch,
        )
        if bound != current or state.mode not in ("N-C", "N-D"):
            return None

        return state.encounter_id

    def _request_coordinated_dialogue(
        self,
        *,
        encounter_id: str,
        reason: str,
        executed_block=None,
        human_blockage_confirmed: bool,
        negotiation_can_free_passage: bool,
    ) -> bool:
        """Request N-D for a blockage assessed during the current encounter."""
        if self.interaction != "dialogue":
            return False

        if not encounter_id or encounter_id != self._current_coordinated_encounter_id():
            return False

        return self._mode_coordination.request_dialogue(
            encounter_id=encounter_id,
            reason=reason,
            executed_block=executed_block,
            human_blockage_confirmed=human_blockage_confirmed,
            negotiation_can_free_passage=negotiation_can_free_passage,
        )
    
    def _on_mode_c_clear(self, msg):
        """Record complete social clearance for the active N-C encounter."""
        key = self._mode_c_resume_key()
        if self._coordination_enabled:
            state = self._mode_coordination.state
            encounter_id = self._current_coordinated_encounter_id()
            if state is None or state.mode != "N-C" or not encounter_id:
                return
        elif key is not None:
            encounter_id = key.encounter
        else:
            return
        if self.pending_terminal_stop is not None or not self._scope:
            return

        if not self._is_fresh_social_decision(msg):
            return
        if not self._validate_participant_context(msg, SOCIAL_EVENT_CLEAR):
            return

        try:
            producer, episode, sequence = msg.decision_id.split(":")
            sequence = int(sequence)
        except (AttributeError, TypeError, ValueError):
            return

        goal_id = str(self.active_navigation_goal_id or "").strip()
        if (
            not goal_id
            or msg.navigation_goal_id != goal_id
            or self._scope[:3] != (goal_id, producer, episode)
            or sequence <= self._watermarks.get(producer, 0)
        ):
            return

        stamp = msg.header.stamp
        stamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
        if stamp_ns <= self._goal_epoch:
            return

        # The primary person can change during a multi-person encounter.
        # The participant array must still include the admitted actor.
        actor = self._scope[3:5]
        if not any(
            (person.tracking_session_id, person.person_id) == actor
            for person in msg.participants
        ):
            return

        self._watermarks[producer] = sequence
        self._mode_c_clear_decision = msg

        self.get_logger().info(
            "[MODE C] Social clearance observed | "
            f"goal={goal_id} | encounter={encounter_id} | "
            f"decision={msg.decision_id}"
        )

    def _on_social_decision(self, msg):
        """Route social evidence and bind accepted clearance to its encounter."""
        event = normalize_social_navigation_event(msg.event)

        if event == SOCIAL_EVENT_CLEAR:
            previous = self._mode_c_clear_decision
            self._on_mode_c_clear(msg)

            if self._mode_c_clear_decision is msg and previous is not msg:
                self.latest_social_decision = msg
                state = self._mode_coordination.state
                key = self._mode_c_resume_key()
                if not self._coordination_enabled and key is None:
                    return
                self._social_clear_binding = (
                    state.supervisor_session_id if self._coordination_enabled else key.session,
                    state.encounter_id if self._coordination_enabled else key.encounter,
                    self.active_navigation_goal_id,
                    self._goal_epoch,
                    self._scope,
                )
            return

        if event == SOCIAL_EVENT_OBSERVATION_LOST:
            self._on_mode_c_observation_lost(msg)
            return

        if event == SOCIAL_EVENT_INTRUSION_CONFIRMED:
            sequence = self._current_mode_c_event_sequence(msg)
            if (
                sequence is not None
                and self._validate_participant_context(msg, event)
            ):
                self.latest_social_decision = msg
                self._invalidate_mode_c_clearance()

            # Intrusion admission owns its own sequence watermark.
            self._on_intrusion_confirmed(msg)

    def _current_mode_c_event_sequence(self, msg):
        """Return the sequence of a fresh event for the active social episode."""
        scope = self._scope
        if not scope or not self._is_fresh_social_decision(msg):
            return None

        if msg.navigation_goal_id != self.active_navigation_goal_id:
            return None

        try:
            producer, episode, number = msg.decision_id.split(":")
            number = int(number)
        except (AttributeError, TypeError, ValueError):
            return None

        if scope[:3] != (self.active_navigation_goal_id, producer, episode):
            return None

        stamp = msg.header.stamp
        stamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
        if (
            stamp_ns <= self._goal_epoch
            or number <= self._watermarks.get(producer, 0)
        ):
            return None

        return number

    def _invalidate_mode_c_clearance(self):
        """Require fresh social and path evidence for the current hold."""
        self._mode_c_clear_decision = None
        self._social_clear_binding = None
        self._path_recheck.reset()

    def _on_mode_c_observation_lost(self, msg):
        """Revoke restart evidence when observation of the episode is lost."""
        sequence = self._current_mode_c_event_sequence(msg)
        if sequence is None:
            return

        producer = self._scope[1]
        self.latest_social_decision = msg
        self._watermarks[producer] = sequence
        self._invalidate_mode_c_clearance()
        
    def _on_intrusion_confirmed(self, msg):
        """Admit an intrusion while preserving same-person consent."""
        if not self._is_fresh_social_decision(msg):
            return
        
        try:
            producer, episode, number = str(msg.decision_id).split(":")
            number = int(number)

            tracking = str(msg.tracking_session_id or "").strip()
            person = str(msg.person_id or "").strip()

            stamp = msg.header.stamp
            stamp_ns = (
                int(stamp.sec) * 1_000_000_000
                + int(stamp.nanosec)
            )

            if (
                not all((producer, episode, tracking, person))
                or number <= 0
                or not self._validate_participant_context(
                    msg,
                    SOCIAL_EVENT_INTRUSION_CONFIRMED,
                )
            ):
                return

        except (ValueError, TypeError, AttributeError):
            return

        # --------------------------------------------------
        # 2. EVENT ORDERING AND EPISODE IDENTITY
        # --------------------------------------------------

        goal_id = str(self.active_navigation_goal_id or "").strip()
        if not goal_id or stamp_ns <= self._goal_epoch:
            return

        # Preserve admission of an intrusion with no explicit goal.
        # Reject an event explicitly attributed to another goal.
        event_goal_id = str(msg.navigation_goal_id or "").strip()
        if event_goal_id and event_goal_id != goal_id:
            return

        if number <= self._watermarks.get(producer, 0):
            return

        self._watermarks[producer] = number
        scope = (goal_id, producer, episode, tracking, person)

        # A fresh conflict in the active episode invalidates its social CLEAR.
        # The primary person can change during a multi-person encounter.
        if self._scope and self._scope[:3] == (goal_id, producer, episode):
            self._mode_c_clear_decision = None

        if scope in self._handled or scope == self._scope:
            return

        if self._scope is not None:
            execution_confirmed = bool(
                self._released
                and self.navigation_active
                and str(self.navigation_state).strip().upper() == "NAVIGATING"
                and self._nav_phase in {
                    "EXECUTING",
                    "NAVIGATING",
                    "DIRECT_NAV2_EXECUTING",
                }
            )

            if not execution_confirmed:
                return

        if self._assistance_id or self.pending_terminal_stop:
            return

        # --------------------------------------------------
        # 3. MODE D: PRESERVE CONFIRMED HUMAN CONSENT
        # --------------------------------------------------

        # Capture consent before resetting episode-local fields.
        authorized = self.authorized_episode_key

        keep_permission = bool(
            authorized
            and len(authorized) == 5
            and (authorized[0], authorized[3], authorized[4])
                == (goal_id, tracking, person)
            and self.confirmed_human_intent == "ALLOW_PASSAGE"
            and self.dialogue_outcome == "ALLOW_CONFIRMED"
            #and self.interraction == "dialogue"
        )

        retained_direction = (
            self._normalize_direction(self.confirmed_human_direction)
            if keep_permission
            else "NONE"
        )

        retained_interaction = (
            str(
                getattr(
                    self,
                    "_directional_confirmed_interaction_id",
                    "",
                ) or ""
            ).strip()
            if keep_permission
            else ""
        )

        # --------------------------------------------------
        # 4. MODE C: PRESERVE AUTONOMOUS RESOLUTION MEMORY
        # --------------------------------------------------

        previous_scope = self._scope

        # Carry the explicit agreement into the next episode only
        # while executing the previously agreed Mode-C adaptation.
        reuse_adaptation = bool(
            self.interaction == "dialogue"
            and self._released
            and previous_scope
            and getattr(self, "_adaptation_c_scope", None) == previous_scope
            and getattr(self, "_explicit_adaptation_key", None)
                == (goal_id, tracking, person)
            and not self._denied_scope
            and not keep_permission
        )

        if reuse_adaptation:
            self._adaptation_c_scope = scope
        else:
            self._explicit_adaptation_key = None

        # Autonomous Mode C resolution is reusable, but is not consent.
        reuse_autonomous_resolution = reuse_adaptation or bool(
            self.interaction == "none"
            and self._released
            and previous_scope
            and len(previous_scope) == 5
            and (
                previous_scope[0],
                previous_scope[3],
                previous_scope[4],
            ) == (goal_id, tracking, person)
        )

        # --------------------------------------------------
        # 5. EPISODE AND CONFIGURATION INITIALIZATION
        # --------------------------------------------------

        self._scope = scope
        self._released = False

        if self._coordination_enabled:
            # Start with autonomous resolution. The supervisor authorizes N-D.
            self._episode_mode = "C"
        else:
            # Preserve the fixed configuration selected for the experiment.
            self._episode_mode = (
                "C" if self.interaction == "none" or reuse_adaptation else "D"
            )
        # A new encounter starts with autonomous resolution.
        # Keep mode D when a confirmed agreement still applies.
        #self._episode_mode = "D" if keep_permission else "C"

        self._denied_scope = None
        self._silence_pending = False
        self._silence_announcement_id = ""
        self._silence_announcement_started_at = None
        self._silence_announcement_fault = False
        self._hri_nav_fallback_active = False
        self._directional_retry_pending = False
        self._retained_same_person_consent = None

        self._reuse_autonomous_scope = (
            scope if reuse_autonomous_resolution else None
        )

        self._nav_phase = "SOCIAL"
        self._candidate = None
        self._validation = None
        self._control = None

        # --------------------------------------------------
        # 6. SOCIAL OBSERVATION CONTEXT
        # --------------------------------------------------

        self.social_state_session = producer
        self.social_state_episode = episode
        self.social_state_sequence = number
        self.latest_social_decision = msg

        self.active_person_id = person
        self.active_decision_id = msg.decision_id
        self._active_actor_scope = scope
        self.social_episode_origin_goal_id = goal_id

        self.human_proximity_active = True
        self.social_observation_available = True
        self.social_observation_complete = bool(msg.observation_complete)
        self.social_loss_expired = False
        self.social_episode_retired = False
        self.waiting_for_observation_reacquisition = False

        # --------------------------------------------------
        # 7. ANNOUNCEMENT CONTEXT
        # --------------------------------------------------

        self.announcement_social_decision = msg
        self.announcement_decision_id = msg.decision_id
        self.finished_announcement_attempts.clear()
        self.announcement_context_key = None
        self.current_announcement_action = ""

        # --------------------------------------------------
        # 8. HRI CONTEXT AND RETAINED PERMISSION
        # --------------------------------------------------

        self.active_interaction_id = ""
        self.pending_dialogue_request_id = ""
        self.pending_dialogue_scope = None
        self.mode_d_hri_owner = None
        self.pending_human_intent = "UNKNOWN"
        self.pending_human_direction = "NONE"

        self.dialogue_outcome = (
            "ALLOW_CONFIRMED" if keep_permission else "NONE"
        )
        self.confirmed_human_intent = (
            "ALLOW_PASSAGE" if keep_permission else "UNKNOWN"
        )
        self.confirmed_human_direction = retained_direction
        self.authorized_episode_key = scope if keep_permission else None
        self.dialogue_resolution_complete = keep_permission

        self._directional_confirmed_scope = (
            scope if keep_permission else None
        )
        self._directional_confirmed_interaction_id = retained_interaction

        # --------------------------------------------------
        # 9. PHYSICAL STOP TRANSACTION INITIALIZATION
        # --------------------------------------------------

        # A new interruption still requires a real Gate hold
        # and fresh physical-stop evidence.
        # A new interruption requires its own Gate hold and social clearance.
        self.nav2_cancel_requested = True
        self.nav2_cancel_confirmed = False
        self.pending_stop_hold_request_id = ""
        self._confirmed_social_hold = None
        self._mode_c_clear_decision = None

        self.stable_stop_confirmed = False
        self.motion_state_received_at = None
        self.motion_state_stamp_sec = None
        self._physical_wait = None

        self.stop_request_stamp_sec = (
            self.get_clock().now().nanoseconds / 1e9
        )

        if keep_permission or reuse_autonomous_resolution:
            self.get_logger().info(
                "[SOCIAL MEMORY] Resolution retained | "
                f"goal={goal_id} | person={person} | "
                f"tracking_session={tracking} | episode={episode} | "
                f"human_permission={keep_permission} | "
                f"adaptation_permission={reuse_adaptation} | "
                f"direction={retained_direction} | "
                "dialogue_restart_required=False"
            )

        # --------------------------------------------------
        # 10. COLLABORATION FSM TRANSITION
        # --------------------------------------------------

        self._transition_to(
            STATE_STOPPING_FOR_SOCIAL_CONFLICT,
            reason="NEW_SOCIAL_INTRUSION",
        )

        self._sync_coordinated_encounter()

        self._publish_wait("NEW_SOCIAL_INTRUSION")
