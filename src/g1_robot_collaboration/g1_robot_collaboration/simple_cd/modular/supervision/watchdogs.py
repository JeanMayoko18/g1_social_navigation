"""Shared transaction watchdogs for configurations N-C and N-D.

Purpose:
    Centralize common transaction supervision mechanisms.

    Preserve the original timer dispatch order and existing
    transaction ownership rules.

    Separate technical supervision from configuration-specific
    social resolution and adaptation decisions.

    Reuse existing retry, communication and adaptation policies
    without duplicating their implementations.

Workflow:
    Receive a timer cycle from the collaboration manager.

    Evaluate higher-priority social waiting transactions.

    Delegate explicit refusal supervision to its existing owner.

    Delegate initial and social navigation retry supervision.

    Preserve active negotiated adaptation ownership.

    Process ordinary communication and navigation watchdogs
    when no higher-priority transaction consumes the cycle.

Flow:
    ┌──────────────────────────────────────────────────────────┐
    │               SimpleCDCollaborationManager              │
    │                                                          │
    │               ROS timer callback                        │
    │               ROS: Robot Operating System               │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                SupervisionDispatchMixin                 │
    │                                                          │
    │               _dispatch_supervision_timer()             │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                 Global Mode-D WAIT                       │
    │                                                          │
    │                 supervision/social_wait.py              │
    └────────────────────────────┬─────────────────────────────┘
                                 │
                        If cycle not consumed
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                 Explicit refusal transaction             │
    │                                                          │
    │                       mode_d/refusal.py                  │
    └────────────────────────────┬─────────────────────────────┘
                                 │
                        If cycle not consumed
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                 InitialRetryWatchdogsMixin              │
    │                                                          │
    │                 Initial navigation retry                │
    │                 execution/nav2_retry.py                 │
    └────────────────────────────┬─────────────────────────────┘
                                 │
                        If cycle not consumed
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                   ProtectedWatchdogsMixin               │
    │                                                          │
    │                   Social same-goal retry                │
    │                   execution/nav2_retry.py               │
    └────────────────────────────┬─────────────────────────────┘
                                 │
                        If cycle not consumed
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                   Negotiated adaptation                 │
    │                                                          │
    │              adaptation/negotiated_adaptation.py        │
    └────────────────────────────┬─────────────────────────────┘
                                 │
                       If no active transaction
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                      WatchdogsMixin                    │
    │                                                          │
    │                    Ordinary supervision                 │
    └────────────────────────────┬─────────────────────────────┘
                                 │
         ┌───────────────────────┼───────────────────────┐
         ▼                       ▼                       ▼
    ┌──────────────────┐ ┌──────────────────┐ ┌──────────────────┐
    │ Physical stop    │ │ Communication    │ │ Navigation       │
    │ supervision      │ │ supervision      │ │ supervision      │
    │                  │ │                  │ │                  │
    │ stop_barrier.py  │ │ HRI and speech   │ │ Gate and Nav2    │
    └──────────────────┘ └──────────────────┘ └──────────────────┘

Assistance recovery flow:
    ┌──────────────────────────────────────────────────────────┐
    │                  Missing assistance result               │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                _recover_missing_assistance()            │
    │                                                          │
    │                Common transaction cleanup               │
    │                Common context validation                │
    └────────────────────────────┬─────────────────────────────┘
                                 │
                  ┌──────────────┴───────────────┐
                  ▼                              ▼
    ┌───────────────────────────┐ ┌────────────────────────────┐
    │          Mode C           │ │          Mode D            │
    │                           │ │                            │
    │ mode_c/recovery.py         │ │ mode_d/recovery.py         │
    │                           │ │                            │
    │ Existing autonomous        │ │ Existing directional      │
    │ recovery policy           │ │ assistance failure policy  │
    └───────────────────────────┘ └────────────────────────────┘

Components:
    WatchdogsMixin

        _watch_directional_constraint()
            Preserve the original directional constraint
            monitoring and renewal policy.

        _watch_unknown_candidate()
            Preserve the inherited legacy compatibility
            watchdog without scheduling new candidate execution.

        _recover_missing_assistance()
            Perform common transaction cleanup and delegate
            recovery to the applicable configuration policy.

        _watch_silence_announcement()
            Preserve the original announcement timeout policy.

        _on_timer()
            Preserve ordinary transaction supervision.

    ProtectedWatchdogsMixin

        _watch_directional_constraint()
            Preserve the existing mandatory Mode-D directional
            monitoring override.

        _on_timer()
            Preserve social same-goal retry and negotiated
            adaptation precedence.

    InitialRetryWatchdogsMixin

        _on_timer()
            Preserve initial autonomous navigation retry
            precedence before ordinary social supervision.

    SupervisionDispatchMixin

        _dispatch_supervision_timer()
            Preserve global social waiting and explicit refusal
            precedence before the ordered mixin timer chain.

Communication availability policy:
    Missing audio closure confirmation is not an unconditional
    and permanent navigation hold.

    Preserve the existing intentional communication recovery
    policy.

    Communication failure remains distinct from explicit
    human refusal and human silence.

    No additional unconditional audio closure requirement
    is introduced by this module.

    Independent navigation execution conditions remain applicable.

Integration:
    fsm/
        Provides canonical collaboration states and
        social episode context.

    mode_c/recovery.py
        Owns autonomous assistance recovery.

    mode_d/recovery.py
        Owns directional assistance recovery.

    mode_d/refusal.py
        Owns explicit refusal transactions.

    adaptation/negotiated_adaptation.py
        Owns negotiated adaptation transactions.

    execution/nav2_retry.py
        Owns initial and social same-goal retry policies.

    execution/stop_barrier.py
        Owns physical stop verification.

    execution/nav2_handoff.py
        Owns guarded navigation handoff.

    communication/
        Owns speech and HRI (Human-Robot Interaction)
        transaction processing.

    supervision/social_wait.py
        Owns global social waiting policies.

    simple_collaboration_manager.py
        Owns ROS (Robot Operating System) timer entry points
        and ordered policy mixin composition.

Method resolution order:
    MRO (Method Resolution Order) must preserve the relative
    precedence of the timer and directional watchdog overrides.

    InitialRetryWatchdogsMixin must precede
    ProtectedWatchdogsMixin.

    ProtectedWatchdogsMixin must precede WatchdogsMixin.

    The final manager must schedule the supervision dispatcher
    through its existing timer callback.

Constraints:
    - Preserve existing timer dispatch priorities.
    - Preserve original transaction ownership.
    - Preserve original timeout values.
    - Preserve original early-return behavior.
    - Preserve explicit refusal semantics.
    - Preserve existing communication recovery policies.
    - Do not introduce unconditional audio closure holds.
    - Do not introduce new navigation authorization.
    - Do not weaken existing physical execution conditions.
    - Do not reactivate the legacy candidate pipeline.
    - Do not duplicate configuration-specific recovery methods.
    - Do not schedule the same watchdog independently twice.
    - Validate final manager integration before activation.
"""

import copy
import time

# --------------------------------------------------
# SHARED SOCIAL CONTRACTS
# --------------------------------------------------

from g1_social_common import (
    STATE_NAVIGATING,
    STATE_STOPPING_FOR_SOCIAL_CONFLICT,
    REVALIDATABLE_OBSERVATION_REASONS,

    is_active_navigation_state,
    is_terminal_navigation_state,

    is_valid_trajectory_validation,

    get_dialogue_text,
)


class WatchdogsMixin:
    """Provide shared technical transaction supervision."""

    # --------------------------------------------------
    # WATCH DIRECTIONAL CONSTRAINT
    # --------------------------------------------------

    def _watch_directional_constraint(self, now):
        """Supervise optional mask production without delaying Nav2 START."""
        direction = str(
            self._direction or "NONE"
        ).strip().upper()

        request = getattr(self, "_directional_request", None)

        if direction not in {"LEFT", "RIGHT"}:
            if request is not None:
                last_retry = getattr(
                    self,
                    "_optional_revoke_retry_at",
                    0.0,
                )

                if now - last_retry >= 1.0:
                    self._optional_revoke_retry_at = now
                    self._revoke_optional_directional_mask(
                        "UNCONSTRAINED_NAVIGATION"
                    )
            return True

        if request is None:
            return self._use_unconstrained_nav2(
                "OPTIONAL_MASK_REQUEST_MISSING"
            )

        scope = self._social_scope_key()

        if (
            not scope
            or len(scope) != 5
            or request.navigation_goal_id != scope[0]
            or request.tracking_session_id != scope[3]
            or request.person_id != scope[4]
            or str(request.action).strip().upper() != "INSTALL"
            or str(request.directional_constraint).strip().upper()
                != direction
            or not self._permission_applies_to_current_episode()
        ):
            return self._use_unconstrained_nav2(
                "OPTIONAL_MASK_SCOPE_MISMATCH"
            )

        request_id = str(request.request_id)

        if getattr(
            self,
            "_optional_mask_watch_id",
            "",
        ) != request_id:
            self._optional_mask_watch_id = request_id
            self._optional_mask_started_at = now

        status = getattr(self, "_directional_status", None)

        state = (
            str(status.state or "").strip().upper()
            if status is not None
            else ""
        )

        if state in {"FAILED", "REVOKED", "INACTIVE"}:
            return self._use_unconstrained_nav2(
                "OPTIONAL_MASK_" + state
            )

        ready = self._direct_directional_ready()

        if not ready:
            started_at = self._optional_mask_started_at

            if state in {"", "INSTALLING"} and now - started_at < 1.0:
                # Allow asynchronous mask construction.
                # Returning True does not claim that the mask is ready.
                # START remains unconstrained through the Gate contract.
                return True

            return self._use_unconstrained_nav2(
                "OPTIONAL_MASK_NOT_AVAILABLE"
            )

        lease = (
            int(request.validity_duration.sec)
            + int(request.validity_duration.nanosec) / 1e9
        )

        if lease <= 0.0:
            return self._use_unconstrained_nav2(
                "OPTIONAL_MASK_LEASE_INVALID"
            )

        last_renewal = getattr(
            self,
            "_directional_last_renewal_at",
            None,
        )

        if last_renewal is None:
            self._directional_last_renewal_at = now
            last_renewal = now

        if now - last_renewal < min(10.0, lease / 3.0):
            return True

        publisher = getattr(
            self,
            "directional_constraint_pub",
            None,
        )

        if publisher is None:
            return self._use_unconstrained_nav2(
                "OPTIONAL_MASK_PUBLISHER_MISSING"
            )

        try:
            renewal = copy.deepcopy(request)
            renewal.header.stamp = self.get_clock().now().to_msg()
            publisher.publish(renewal)

        except Exception as exc:
            self.get_logger().warning(
                "[DIRECTIONAL MASK] Renewal failed | "
                f"error={exc}"
            )
            return self._use_unconstrained_nav2(
                "OPTIONAL_MASK_RENEWAL_FAILED"
            )

        self._directional_last_renewal_at = now
        return True

    # --------------------------------------------------
    # WATCH UNKNOWN CANDIDATE
    # --------------------------------------------------

    def _watch_unknown_candidate(self, now):
        """Revalidate one immutable candidate using newer social observations."""
        candidate = self._candidate

        if (
            candidate is None
            or self._nav_phase != "VALIDATING"
            or candidate.navigation_goal_id
                != self.active_navigation_goal_id
            or not str(candidate.path_id or "").strip()
            or not str(candidate.request_id or "").strip()
            or not candidate.path.header.frame_id
            or not candidate.path.poses
            or self.pending_terminal_stop is not None
        ):
            self._unknown_revalidation = None
            self._retry(
                "REVALIDATION_CANDIDATE_INVALID"
            )
            return

        state = getattr(
            self,
            "_unknown_revalidation",
            None,
        )

        if (
            state is None
            or state["path"] != candidate.path_id
            or state["goal"] != candidate.navigation_goal_id
            or state["scope"] != self._scope
        ):
            state = {
                "path": candidate.path_id,
                "goal": candidate.navigation_goal_id,
                "scope": self._scope,
                "deadline": now + 8.0,
                "last_source_ns": 0,
                "last_sent_at": 0.0,
                "requests": 0,
            }

            self._unknown_revalidation = state

            self.get_logger().info(
                "[PATH REVALIDATION] Retaining candidate | "
                f"path={candidate.path_id} | "
                "budget=8.0s"
            )

        if now >= state["deadline"]:
            self._unknown_revalidation = None
            self._retry(
                "FRESH_SOCIAL_REVALIDATION_EXPIRED"
            )
            return

        if (
            not self._stopped()
            or not self._fresh_observation_health_available()
            or not self._individual_scene_current()
            or not self.individual_source_complete
        ):
            return

        stamp_ns = self.health_stamp_ns

        if (
            stamp_ns is None
            or stamp_ns <= state["last_source_ns"]
            or self.individual_source_stamp_ns != stamp_ns
            or now - state["last_sent_at"] < 0.75
        ):
            return

        state["last_source_ns"] = stamp_ns
        state["last_sent_at"] = now
        state["requests"] += 1

        # Clear only validation evidence.
        self._validation = None

        self.mode_c_revalidation_pub.publish(
            copy.deepcopy(candidate)
        )

        self.get_logger().info(
            "[PATH REVALIDATION] Exact candidate requested | "
            f"path={candidate.path_id} | "
            f"source_ns={stamp_ns} | "
            f"request={state['requests']}"
        )

    # --------------------------------------------------
    # WATCH SILENCE ANNOUNCEMENT
    # --------------------------------------------------

    def _watch_silence_announcement(self, now):
        """
        Recover from an autonomous-resume speech timeout.

        Keep the exact announcement transaction until the
        recovery handler has processed it.

        This is a technical speech timeout, not human silence.
        """
        announcement_id = str(
            getattr(self, "_silence_announcement_id", "") or ""
        ).strip()

        started_at = getattr(
            self,
            "_silence_announcement_started_at",
            None,
        )

        if not announcement_id or started_at is None:
            return

        if (
            now - started_at
            < float(self.speech_completion_timeout_sec)
        ):
            return

        self.get_logger().warning(
            "[HRI ANNOUNCEMENT] Completion timeout | "
            f"decision={announcement_id} | "
            "cause=TECHNICAL_SPEECH_TIMEOUT"
        )

        self._silence_announcement_fault = True

        try:
            self._ros_cancel_speech(announcement_id)
        except Exception as exc:
            self.get_logger().error(
                "[HRI ANNOUNCEMENT] Cancel failed | "
                f"decision={announcement_id} | error={exc}"
            )

        # The completion method owns transaction cleanup
        # and the existing autonomous-recovery handoff.
        self._complete_silence_announcement()

    # --------------------------------------------------
    # ON TIMER
    # --------------------------------------------------

    def _on_timer(self):
        """Supervise direct navigation and optional directional guidance."""
        now = time.monotonic()

        self._evaluate_stop_barrier()
        self._watch_hri_close(now)
        self._watch_terminal_stop(now)
        self._watch_global_social_wait(now)

        if (
            self.fsm_state == STATE_STOPPING_FOR_SOCIAL_CONFLICT
            and not self.nav2_cancel_confirmed
            and now - getattr(self, "_last_social_wait_at", 0.0) >= 3.0
        ):
            # Preserve the current stop transaction identity.
            self._publish_wait("SOCIAL_HOLD_ACK_RETRY")

        if self._silence_announcement_id:
            self._watch_silence_announcement(now)

        elif (
            not self._released
            and not self._denied_scope
            and not self._silence_pending
            and not self._silence_announcement_fault
        ):
            self._evaluate_initial_announcement_timeout(now)

        if (
            not self.active_navigation_goal_id
            or self.pending_terminal_stop is not None
        ):
            return

        control = self._control

        if control and now - control["sent"] >= 10.0:
            action = str(control["action"]).upper()

            if action == "WAIT":
                self.get_logger().error(
                    "[DIRECT NAV2] WAIT acknowledgment missing | "
                    "physical hold unconfirmed",
                    throttle_duration_sec=5.0,
                )
                return

            if (
                action == "START"
                or self._nav_phase.startswith("DIRECT_NAV2_")
            ):
                self._block_direct_handoff(
                    "DIRECT_NAV2_GATE_ACK_TIMEOUT"
                )
                return

            self.get_logger().error(
                "[NAV SUPERVISION] Gate acknowledgment missing | "
                f"action={action}",
                throttle_duration_sec=5.0,
            )
            return

        if not self._scope and not self._released:
            if (
                self.gate_ready_goal_id == self.active_navigation_goal_id
                and self._nav_phase == "IDLE"
                and self._control is None
            ):
                self._command(
                    "START",
                    "INITIAL_NAVIGATION_NO_SOCIAL_CONFLICT",
                )
            return

        if not self._released:
            reuse_permission = self._permission_applies_to_current_episode()
            reuse_autonomous = self._can_reuse_autonomous_resolution()

            # Retry a deferred release without reopening speech or HRI.
            if (
                (reuse_permission or reuse_autonomous)
                and not self._denied_scope
                and self.fsm_state != STATE_STOPPING_FOR_SOCIAL_CONFLICT
                and not self.pending_speech_decision_id
                and self._control is None
                and self.nav2_cancel_confirmed
                and self._stopped()
            ):
                direction = (
                    self.confirmed_human_direction
                    if reuse_permission
                    else "NONE"
                )
                self._release_navigation(direction)
            return

        phase = str(self._nav_phase or "")
        
        if (
            self._coordination_enabled
            and self._episode_mode == "C"
            and phase == "DIRECT_NAV2_WAIT_STOP"
        ):
            state = self._mode_coordination.state
            if state is not None and state.mode == "N-D":
                self._dispatch_pending_coordinated_resolution()
                return
            
        if phase in {
            "DIRECT_NAV2_WAIT_STOP",
            "DIRECT_NAV2_WAIT_MASK",
        }:
            # Check mask availability only when START can be considered.
            # There is no separate mask-wait deadline.
            self._try_direct_nav2_handoff()
            return

        if phase in {
            "DIRECT_NAV2_START_PENDING",
            "DIRECT_NAV2_STARTING",
        }:
            self._watch_directional_constraint(now)

            if phase == "DIRECT_NAV2_STARTING":
                nav = self.latest_navigation_state

                start = self._accepted_mode_c_start
                if start is not None and nav is not None:
                    goal_id, encounter_id, _, accepted_ns = start
                    if (
                        nav.navigation_goal_id == goal_id
                        and encounter_id == self._current_coordinated_encounter_id()
                    ):
                        stamp = nav.header.stamp
                        nav_stamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
                        if nav_stamp_ns <= accepted_ns:
                            nav = None

                if (
                    nav is not None
                    and nav.navigation_goal_id == self.active_navigation_goal_id
                    and self._message_is_recent(nav, 1.0)
                    and self.navigation_active
                    and str(self.navigation_state).strip().upper() == "NAVIGATING"
                ):

                    if start is not None:
                        goal_id, encounter_id, request_id, _ = start
                        if (
                            goal_id == nav.navigation_goal_id
                            and encounter_id == self._current_coordinated_encounter_id()
                        ):

                            self._mode_coordination.publish_navigation_resumed(
                                encounter_id=encounter_id,
                                goal_id=goal_id,
                                request_id=request_id,
                                navigation_stamp=nav.header.stamp,
                            )
                                                        
                            self.get_logger().info(
                                "[COORDINATION] Mode-C navigation resumed | "
                                f"goal={goal_id} | encounter={encounter_id} | "
                                f"request={request_id}"
                            )
                        self._accepted_mode_c_start = None

                    self._nav_phase = "DIRECT_NAV2_EXECUTING"
                    self._transition_to(
                        STATE_NAVIGATING,
                        reason="DIRECT_NAV2_EXECUTION_CONFIRMED",
                    )
                    return

                if (
                    now - getattr(self, "_execution_sent_at", now) >= 10.0
                    and self._control is None
                ):
                    self._block_direct_handoff(
                        "DIRECT_NAV2_EXECUTION_UNCONFIRMED"
                    )
            return

        if phase in {
            "DIRECT_NAV2_EXECUTING",
            "NAVIGATING",
            "EXECUTING",
        }:
            self._watch_directional_constraint(now)
            return

        if phase == "DIRECT_NAV2_BLOCKED":
            return

        self.get_logger().warning(
            "[NAV SUPERVISION] Unexpected released phase | "
            f"mode={self._episode_mode} | phase={phase}",
            throttle_duration_sec=5.0,
        )

    # --------------------------------------------------
    # RECOVER MISSING ASSISTANCE
    # --------------------------------------------------

    def _recover_missing_assistance(self, now, reason):
        """Recover from missing speech results without granting movement."""
        mode = str(
            getattr(self, "_episode_mode", "") or ""
        ).strip().upper()

        self._assistance_id = ""
        self._assistance_started = now

        if (
            not self._scope
            or not self._released
            or not self.active_navigation_goal_id
            or self.pending_terminal_stop is not None
        ):
            return

        if mode == "C":
            self._recover_mode_c_missing_assistance(
                now,
                reason,
            )
            return

        if mode == "D":
            self._recover_mode_d_missing_assistance(
                now,
                reason,
            )
            return

        self._nav_phase = "FAILED"

        self.get_logger().error(
            "[ASSISTANCE] Unknown recovery mode | "
            f"mode={mode} | reason={reason}"
        )


class ProtectedWatchdogsMixin:
    """Preserve adaptation and mandatory directional supervision."""


    # --------------------------------------------------
    # WATCH DIRECTIONAL CONSTRAINT
    # --------------------------------------------------

    def _watch_directional_constraint(self, now):
        """Treat D as mandatory and C as unconstrained."""
        if self._episode_mode != "D":
            return super()._watch_directional_constraint(now)

        if self._adaptation is not None:
            return False

        if self._direct_directional_ready():
            return super()._watch_directional_constraint(now)

        return self._drive_directional_attempts(
            "DIRECTIONAL_CONSTRAINT_LOST"
        )

    # --------------------------------------------------
    # ON TIMER
    # --------------------------------------------------

    def _on_timer(self):
        """Preserve social retry and adaptation supervision priority."""
        now = time.monotonic()

        if self._watch_social_nav2_retry(now):
            return

        if not self._adaptation_enabled:
            return super()._on_timer()

        recovery = self._adaptation

        if recovery is None:
            result = super()._on_timer()

            if self._adaptation is not None:
                self._nav_phase = (
                    "ADAPTATION_"
                    + self._adaptation["phase"]
                )

            return result

        return self._watch_negotiated_adaptation(
            now,
            recovery,
        )



class InitialRetryWatchdogsMixin:
    """Preserve initial navigation retry precedence."""


    # --------------------------------------------------
    # ON TIMER
    # --------------------------------------------------

    def _on_timer(self):
        """Supervise initial navigation retry before social supervision."""
        if self._watch_initial_nav2_retry():
            return

        return super()._on_timer()



class SupervisionDispatchMixin:
    """Provide the ordered top-level supervision dispatcher."""

    # --------------------------------------------------
    # ROS TIMER ENTRY POINT
    # --------------------------------------------------

    def _timer_callback(self):
        """Route the ROS timer to the modular supervision dispatcher.

        Integration:
            Provide the ROS timer entry point for the
            modular collaboration architecture.

        Constraints:
            Do not duplicate supervision policies.
            Preserve the existing supervision dispatcher.
        """
        return self._dispatch_supervision_timer()

    # --------------------------------------------------
    # MODE-C COORDINATION WAIT CONTEXT
    # --------------------------------------------------

    def _awaiting_mode_c_coordination(self, state, goal_id):
        """Identify an exact pending N-D to N-C synchronization."""

        # --------------------------------------------------
        # 1. OPERATIONAL CONTEXT VALIDATION
        # --------------------------------------------------

        if (
            not self._coordination_enabled
            or state is None
            or state.mode != "N-D"
            or self._episode_mode != "C"
            or self._denied_scope
            or self.dialogue_outcome == "DENY_CONFIRMED"
            or self.confirmed_human_intent == "DENY_PASSAGE"
            or getattr(
                self,
                "_refusal_transaction",
                None,
            ) is not None
            or self._adaptation is not None
            or not state.dialogue_request_id
        ):
            return False

        # --------------------------------------------------
        # 2. SUPERVISOR NEGOTIATION CONTEXT
        # --------------------------------------------------

        context = (
            state.supervisor_session_id,
            state.encounter_id,
            state.revision,
            state.dialogue_request_id,
        )

        # --------------------------------------------------
        # 3. EXACT LOCAL NEGOTIATION OWNERSHIP
        # --------------------------------------------------

        return getattr(
            self,
            "_coordinated_dialogue_entry",
            None,
        ) == (
            goal_id,
            self._goal_epoch,
            self._scope,
            context,
        )
    
    # --------------------------------------------------
    # WATCH MODE-C RESOLUTION DEADLINE
    # --------------------------------------------------

    def _watch_mode_c_resolution_deadline(self, now):
        """
        Bound autonomous resolution and pending mode synchronization.

        Preserve one resolution deadline for the same
        supervisor session, encounter and navigation goal.

        Communication acknowledgement does not authorize
        navigation execution.
        """

        # --------------------------------------------------
        # 1. OPERATIONAL CONTEXT
        # --------------------------------------------------

        state = self._mode_coordination.state

        goal_id = str(
            self.active_navigation_goal_id or ""
        ).strip()

        awaiting_mode_c = (
            self._awaiting_mode_c_coordination(
                state,
                goal_id,
            )
        )

        # --------------------------------------------------
        # 2. RESOLUTION CONTEXT VALIDATION
        # --------------------------------------------------

        if (
            state is None
            or (
                state.mode != "N-C"
                and not awaiting_mode_c
            )
            or not state.encounter_id
            or not goal_id
            or not self._scope
            or self._scope[0] != goal_id
        ):
            self._mode_c_wait_key = None
            self._mode_c_wait_deadline = None

            return False

        # --------------------------------------------------
        # 3. RESOLUTION TRANSACTION IDENTITY
        # --------------------------------------------------

        key = (
            state.supervisor_session_id,
            state.encounter_id,
            goal_id,
        )

        # --------------------------------------------------
        # 4. EXISTING EXECUTION COMPLETION
        # --------------------------------------------------

        if (
            self._nav_phase == "DIRECT_NAV2_EXECUTING"
            and self._released
            and self.navigation_active
            and str(
                self.navigation_state
            ).strip().upper() == "NAVIGATING"
        ):
            self._mode_c_wait_key = None
            self._mode_c_wait_deadline = None

            return False

        # --------------------------------------------------
        # 5. TERMINAL STOP OWNERSHIP
        # --------------------------------------------------

        if self.pending_terminal_stop is not None:
            return False

        # --------------------------------------------------
        # 6. RESOLUTION DEADLINE INITIALIZATION
        # --------------------------------------------------

        if self._mode_c_wait_key != key:

            # --------------------------------------------------
            # HRI AND ANNOUNCEMENT COMPLETION
            # --------------------------------------------------

            if awaiting_mode_c and (
                self._silence_pending
                or self._silence_announcement_id
                or self.pending_speech_decision_id
                or self.pending_hri_close is not None
                or getattr(
                    self,
                    "_hri_detached_close",
                    None,
                ) is not None
                or self.pending_dialogue_request_id
                or self.active_interaction_id
                or self.dialogue_audio_recovery_pending
            ):
                return False

            # --------------------------------------------------
            # COORDINATED ENCOUNTER VALIDATION
            # --------------------------------------------------

            if (
                self._current_coordinated_encounter_id()
                != state.encounter_id
            ):
                return False

            # --------------------------------------------------
            # SHARED RESOLUTION TIME BUDGET
            # --------------------------------------------------

            self._mode_c_wait_key = key

            self._mode_c_wait_deadline = (
                now + self.social_resolution_timeout_sec
            )

            self.get_logger().info(
                "[MODE C] Resolution deadline armed | "
                f"goal={goal_id} | "
                f"encounter={state.encounter_id} | "
                f"timeout_s={self.social_resolution_timeout_sec}"
            )

        # --------------------------------------------------
        # 7. RESOLUTION DEADLINE SUPERVISION
        # --------------------------------------------------

        if now < self._mode_c_wait_deadline:
            return False

        self.get_logger().warning(
            "[MODE C] Resolution deadline reached | "
            f"goal={goal_id} | "
            f"encounter={state.encounter_id} | "
            f"phase={self._nav_phase}"
        )

        # --------------------------------------------------
        # 8. OMS-08 SYNCHRONIZATION FAILURE
        # --------------------------------------------------

        if awaiting_mode_c:

            context = self._coordinated_dialogue_entry[3]

            status = (
                self._mode_coordination.dialogue_report_status(
                    context
                )
            )

            self.get_logger().error(
                "[OMS-08] Mode synchronization timeout | "
                f"context={context} | "
                f"delivery={status} | "
                "local=C | supervisor=N-D"
            )

        # --------------------------------------------------
        # 9. EXISTING TERMINAL STOP REQUEST
        # --------------------------------------------------

        self._request_terminal_stop(
            reason="MODE_C_RESOLUTION_TIMEOUT"
        )

        return True

        # --------------------------------------------------
    # TERMINAL CLEANUP STATUS
    # --------------------------------------------------

    def _terminal_cleanup_status(self):
        """Summarize captured evidence without changing transaction ownership."""

        cleanup = self._terminal_cleanup

        if cleanup is None:
            return None

        # --------------------------------------------------
        # 1. HRI CLOSURE EVIDENCE
        # --------------------------------------------------

        known = {
            key
            for key in (
                cleanup.get("hri_pending_key"),
                cleanup.get("hri_detached_key"),
            )
            if key is not None
        }

        closed = cleanup.get("hri_closed_keys", set())

        interaction_id, request_id = cleanup["hri_turn_key"]

        if request_id and not interaction_id:
            hri = "IDENTITY_UNCONFIRMED"

        elif request_id and not any(
            key[1:] == (interaction_id, request_id)
            for key in known
        ):
            hri = "CLOSE_NOT_TRACKED"

        elif known - closed:
            hri = "PENDING"

        elif known:
            hri = "CONFIRMED"

        else:
            hri = "NOT_CAPTURED"

        # --------------------------------------------------
        # 2. DIRECTIONAL REVOCATION EVIDENCE
        # --------------------------------------------------

        direction = cleanup.get("directional_key")

        if direction is None:
            directional = "NOT_CAPTURED"

        elif cleanup.get("directional_revoked_key") == direction:
            directional = "CONFIRMED"

        else:
            directional = "PENDING"

        # --------------------------------------------------
        # 3. TERMINAL CLEANUP SUMMARY
        # --------------------------------------------------

        return {
            "goal_key": cleanup["goal_key"],
            "public": (
                "CONFIRMED"
                if cleanup.get("public_terminal_seen") is True
                else "PENDING"
            ),
            "hri": hri,
            "directional": directional,
        }

      # --------------------------------------------------
    # TERMINAL CLEANUP REPORT
    # --------------------------------------------------

    def _build_terminal_cleanup_report(self, query):
        """Build a diagnostic report for the exact captured terminal goal."""

        fields = (
            "gate_session",
            "goal_id",
            "query_id",
        )

        # --------------------------------------------------
        # 1. QUERY IDENTITY VALIDATION
        # --------------------------------------------------

        if not isinstance(query, dict) or not all(
            isinstance(query.get(field), str)
            and bool(query[field])
            and query[field] == query[field].strip()
            for field in fields
        ):
            return None

        # --------------------------------------------------
        # 2. TERMINAL CONTEXT OWNERSHIP
        # --------------------------------------------------

        status = self._terminal_cleanup_status()

        if status is None:
            return None

        goal_id, epoch = status["goal_key"]

        if (
            goal_id != query["goal_id"]
            or type(epoch) is not int
            or epoch <= 0
        ):
            return None

        # --------------------------------------------------
        # 3. DIAGNOSTIC REPORT CONSTRUCTION
        # --------------------------------------------------

        return {
            "gate_session": query["gate_session"],
            "goal_id": goal_id,
            "query_id": query["query_id"],
            "manager_epoch": epoch,
            "public": status["public"],
            "hri": status["hri"],
            "directional": status["directional"],
        }
      
    # --------------------------------------------------
    # DISPATCH SUPERVISION TIMER
    # --------------------------------------------------
    def _dispatch_supervision_timer(self):
        """Dispatch existing supervision policies by priority."""

        now = time.monotonic()

        # --------------------------------------------------
        # 1. TERMINAL STOP SUPERVISION
        # --------------------------------------------------

        pending = self.pending_terminal_stop

        if pending is not None:
            self._watch_terminal_stop(now)
            self._evaluate_stop_barrier()
            self._watch_terminal_hri_cleanup(now)
            return

        # --------------------------------------------------
        # 2. POST-TERMINAL HRI CLEANUP
        # --------------------------------------------------

        if (
            self._terminal_cleanup is not None
            and not self.active_navigation_goal_id
        ):
            status = self._terminal_cleanup_status()

            if status["hri"] in {
                "PENDING",
                "CLOSE_NOT_TRACKED",
                "IDENTITY_UNCONFIRMED",
            }:
                self._watch_terminal_hri_cleanup(now)
                return

        # --------------------------------------------------
        # 3. MODE-D WAIT SUPERVISION
        # --------------------------------------------------

        if self._watch_mode_d_wait_180(now):
            return

        # --------------------------------------------------
        # 4. REFUSAL TRANSACTION SUPERVISION
        # --------------------------------------------------

        if self._watch_refusal_transaction(now):
            return

        # --------------------------------------------------
        # 5. MODE-C RESOLUTION AND COORDINATION
        # --------------------------------------------------

        if self._watch_mode_c_resolution_deadline(now):
            return

        # --------------------------------------------------
        # 6. INITIAL ROUTE RECONSIDERATION
        # --------------------------------------------------

        self._consider_initial_path_resume()

        # --------------------------------------------------
        # 7. EXISTING NAVIGATION SUPERVISION
        # --------------------------------------------------

        return self._on_timer()
    
