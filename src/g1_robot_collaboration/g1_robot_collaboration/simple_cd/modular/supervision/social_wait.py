"""Shared social waiting supervision for configurations N-C and N-D.

Purpose:
    Centralize existing social waiting supervision mechanisms.

    Preserve the original public navigation goal during
    social waiting.

    Preserve the existing waiting deadlines and transaction
    ownership rules.

    Distinguish explicit human refusal, unresolved social
    interaction and technical communication failure.

    Reuse existing social recovery and adaptation policies
    without duplicating their implementations.

Workflow:
    Observe the current navigation goal and social episode.

    Preserve the original global social waiting interval.

    Monitor the existing Mode-D waiting context.

    Evaluate applicable waiting deadlines.

    Delegate recovery to the existing transaction owner.

    Preserve existing refusal, directional recovery and
    adaptation policies.

    Keep navigation execution admission independent from
    waiting deadline supervision.

Main flow:
    ┌──────────────────────────────────────────────────────────┐
    │                    Social interruption                  │
    │                                                          │
    │                   Existing public goal G                │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                      _publish_wait()                     │
    │                                                          │
    │                 Preserve existing WAIT contract         │
    │                 Preserve global waiting start           │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                    Social waiting context                │
    │                                                          │
    │                    Public goal identity                  │
    │                    Social episode scope                  │
    │                    Effective navigation mode             │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                  Supervision timer cycle                 │
    │                                                          │
    │                  supervision/watchdogs.py               │
    └────────────────────────────┬─────────────────────────────┘
                                 │
                  ┌──────────────┴───────────────┐
                  ▼                              ▼
    ┌───────────────────────────┐ ┌────────────────────────────┐
    │   Mode-D global watchdog  │ │ Ordinary social watchdog   │
    │                           │ │                            │
    │ _watch_mode_d_wait_180()   │ │ _watch_global_social_wait()│
    │                           │ │                            │
    │ Goal and scope ownership  │ │ Existing social deadline   │
    └─────────────┬─────────────┘ └──────────────┬─────────────┘
                  │                              │
                  └──────────────┬───────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                   Applicable deadline                   │
    └────────────────────────────┬─────────────────────────────┘
                                 │
                  ┌──────────────┴───────────────┐
                  ▼                              ▼
    ┌───────────────────────────┐ ┌────────────────────────────┐
    │    Deadline not reached   │ │      Deadline reached      │
    │                           │ │                            │
    │ Preserve waiting context  │ │ Evaluate existing recovery │
    └───────────────────────────┘ └──────────────┬─────────────┘
                                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                   Existing policy owner                  │
    │                                                          │
    │                 Preserve recorded outcome                │
    │                 Preserve transaction ownership           │
    └────────────────────────────┬─────────────────────────────┘
                                 │
         ┌───────────────────────┼───────────────────────┐
         ▼                       ▼                       ▼
    ┌──────────────────┐ ┌──────────────────┐ ┌──────────────────┐
    │ Explicit refusal │ │ Directional      │ │ Unresolved       │
    │                  │ │ recovery         │ │ interaction      │
    │ Existing dialogue│ │ Existing retry   │ │ Existing fallback│
    │ restart policy   │ │ or adaptation    │ │ announcement     │
    └──────────────────┘ └──────────────────┘ └──────────────────┘

Mode-D waiting ownership:
    ┌──────────────────────────────────────────────────────────┐
    │                 _watch_mode_d_wait_180()                │
    │                                                          │
    │                  Current goal and scope                 │
    │                  Actual waiting context                 │
    │                  Existing 180-second clock             │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                  Deadline and recovery checks           │
    │                                                          │
    │                  Preserve active refusal                │
    │                  Preserve existing stop evidence        │
    │                  Preserve pending Gate ownership        │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                  Existing transaction owner             │
    └────────────────────────────┬─────────────────────────────┘
                                 │
          ┌──────────────────────┼──────────────────────┐
          ▼                      ▼                      ▼
    ┌─────────────────┐ ┌─────────────────┐ ┌─────────────────┐
    │ Refusal         │ │ Adaptation      │ │ Directional     │
    │ transaction     │ │ transaction     │ │ transaction     │
    │                 │ │                 │ │                 │
    │ mode_d/refusal  │ │ adaptation/     │ │ mode_d/         │
    └─────────────────┘ └─────────────────┘ └─────────────────┘

    Existing directional INSTALL and CLEAR ownership remains
    assigned to the directional retry FSM
    (Finite State Machine).

    The global waiting watchdog does not independently
    duplicate directional retry supervision.

Components:
    SocialWaitMixin

        _watch_global_social_wait()
            Preserve ordinary global social waiting supervision.

            Preserve explicit refusal timing.

            Preserve existing unresolved-interaction recovery.

            Preserve the original distinction between human
            silence and technical communication failure.

    ModeDWaitSupervisionMixin

        _watch_mode_d_wait_180()
            Preserve the existing Mode-D global waiting
            watchdog and its per-goal, per-scope clock.

            Preserve the original transaction ownership
            and bounded recovery dispatch.

        _publish_wait()
            Preserve the original WAIT publication override.

            Maintain the existing global social waiting
            interval without resetting its clock on repeated
            WAIT messages.

Waiting state ownership:
    _social_wait_started_at
        Stores the beginning of the global social waiting
        interval.

    _social_wait_goal_id
        Identifies the public navigation goal associated with
        the global waiting interval.

    _social_wait_timeout_triggered
        Stores whether the existing unresolved waiting timeout
        has already been processed.

    _d_wait_started_at
        Stores the beginning of the Mode-D waiting interval.

    _d_wait_goal
        Identifies the public goal associated with Mode-D
        waiting supervision.

    _d_wait_scope
        Identifies the social episode associated with the
        Mode-D waiting interval.

    _d_wait_recovery_last_at
        Stores the last global Mode-D recovery evaluation.

    _denial_wait_started_at
        Stores the existing explicit refusal waiting start.

    _denial_wait_goal
        Identifies the public goal associated with refusal.

    _denial_wait_scope
        Identifies the social episode associated with refusal.

    _last_social_wait_at
        Stores the last WAIT publication timestamp.

    These variables have distinct responsibilities and must
    not be merged during structural modularization.

Timing policy:
    Preserve the original 180-second Mode-D waiting deadline.

    Preserve the original explicit refusal deadline.

    Preserve the configured ordinary social resolution timeout.

    Preserve the original five-second Mode-D recovery
    throttling interval.

    Preserve the original clock reset conditions.

    Repeated WAIT messages do not automatically restart the
    global social waiting interval.

Communication availability policy:
    Missing audio closure confirmation must not become an
    unconditional and permanent navigation hold.

    Preserve the original intentional communication recovery
    behavior.

    Keep communication failure distinct from explicit human
    refusal and human silence.

    No additional unconditional audio closure requirement
    shall be introduced by this module.

    Independent navigation execution conditions remain applicable.

Integration:
    fsm/goal_context.py
        Provides the existing public goal and social episode
        context.

    fsm/resolution.py
        Provides social resolution dispatch.

    mode_d/refusal.py
        Owns explicit human refusal and dialogue restart
        transactions.

    mode_d/recovery.py
        Owns directional recovery and adaptation dialogue
        restart policies.

    mode_d/directional_retry.py
        Owns the directional retry FSM
        (Finite State Machine).

    adaptation/negotiated_adaptation.py
        Owns negotiated configuration adaptation.

    adaptation/autonomous_fallback.py
        Owns the existing autonomous readaptation policy.

    execution/stop_barrier.py
        Provides physical stop evidence.

    execution/nav2_handoff.py
        Provides independent navigation handoff admission.

    supervision/watchdogs.py
        Owns ordered timer dispatch and invokes social
        waiting supervision at the original priorities.

    simple_collaboration_manager.py
        SimpleCDCollaborationManager

        Owns ROS (Robot Operating System) initialization,
        callback entry points and ordered mixin composition.

    collaboration_manager_node.py
        CollaborationManager

        Provides the inherited WAIT publication interface.

Method resolution order:
    MRO (Method Resolution Order) must preserve the existing
    WAIT publication override.

    ModeDWaitSupervisionMixin must precede the inherited
    ordinary WAIT publication implementation.

    Its super()._publish_wait() call must resolve to the
    intended original publication mechanism.

    The manager must not retain an additional independent
    implementation that changes the existing waiting clock.

Constraints:
    - Preserve all extracted method implementations.
    - Preserve the original public navigation goal.
    - Preserve existing social episode identity.
    - Preserve existing waiting clock semantics.
    - Preserve original timeout values.
    - Preserve existing early-return behavior.
    - Preserve existing refusal transaction ownership.
    - Preserve existing adaptation transaction ownership.
    - Preserve directional INSTALL and CLEAR ownership.
    - Do not duplicate directional retry supervision.
    - Do not infer consent from an expired waiting interval.
    - Do not reinterpret explicit refusal as permission.
    - Do not introduce unconditional audio closure holds.
    - Do not weaken existing navigation execution conditions.
    - Preserve the original method override hierarchy.
    - Validate final manager integration before activation.
"""

import time


class SocialWaitMixin:
    """Provide shared global social waiting supervision."""

    # --------------------------------------------------
    # WATCH GLOBAL SOCIAL WAIT
    # --------------------------------------------------

    def _watch_global_social_wait(self, now):
        """
        Watch social waiting.

        Confirmed NO:
            after 180 seconds, start a fresh HRI dialogue.

        Unresolved interaction without NO:
            preserve the existing autonomous announcement
            policy.

        Audio failure:
            never reinterpret it as human silence.
        """
        goal_id = str(
            self.active_navigation_goal_id or ""
        ).strip()

        if self._released:
            self._social_wait_started_at = None
            self._social_wait_goal_id = ""
            self._social_wait_timeout_triggered = False

            self._denial_wait_started_at = None
            self._denial_wait_goal = ""
            self._denial_wait_scope = None
            return

        if (
            not goal_id
            or not self._scope
            or self.pending_terminal_stop is not None
        ):
            return

        denied = bool(
            self._denied_scope == self._scope
            or self.dialogue_outcome == "DENY_CONFIRMED"
            or self.confirmed_human_intent == "DENY_PASSAGE"
        )

        # ----------------------------------------------
        # 1. EXPLICIT NO: NEW DIALOGUE AFTER 180 SECONDS
        # ----------------------------------------------

        if denied:
            started = getattr(
                self,
                "_denial_wait_started_at",
                None,
            )

            watched_goal = getattr(
                self,
                "_denial_wait_goal",
                "",
            )

            watched_scope = getattr(
                self,
                "_denial_wait_scope",
                None,
            )

            if (
                started is None
                or watched_goal != goal_id
                or watched_scope != self._scope
            ):
                self._denial_wait_started_at = now
                self._denial_wait_goal = goal_id
                self._denial_wait_scope = self._scope

                self.get_logger().info(
                    "[SOCIAL DENIAL] Timer initialized | "
                    f"goal={goal_id} | deadline_sec=180.0"
                )
                return

            elapsed = now - started

            if elapsed < 180.0:
                return

            if self._restart_denied_dialogue():
                self.get_logger().info(
                    "[SOCIAL DENIAL] Dialogue restart submitted | "
                    f"goal={goal_id} | "
                    f"elapsed={elapsed:.1f}s"
                )

            else:
                self.get_logger().warning(
                    "[SOCIAL DENIAL] Deadline reached; "
                    "restart pending | "
                    f"goal={goal_id} | "
                    f"elapsed={elapsed:.1f}s",
                    throttle_duration_sec=10.0,
                )

            return

        # ----------------------------------------------
        # 2. ORDINARY UNRESOLVED SOCIAL WAIT
        # ----------------------------------------------

        started = getattr(
            self,
            "_social_wait_started_at",
            None,
        )

        watched_goal = str(
            getattr(
                self,
                "_social_wait_goal_id",
                "",
            ) or ""
        ).strip()

        if (
            started is None
            or watched_goal != goal_id
        ):
            return

        if self.dialogue_outcome == "ALLOW_CONFIRMED":
            return

        if (
            getattr(
                self,
                "_social_wait_timeout_triggered",
                False,
            )
            or getattr(
                self,
                "_hri_nav_fallback_active",
                False,
            )
            or getattr(
                self,
                "_silence_pending",
                False,
            )
            or getattr(
                self,
                "_silence_announcement_id",
                "",
            )
        ):
            return

        elapsed = now - started

        if elapsed < float(
            self.social_resolution_timeout_sec
        ):
            return

        self._social_wait_timeout_triggered = True

        self.get_logger().warning(
            "[SOCIAL WAIT] Unresolved deadline reached | "
            f"goal={goal_id} | "
            f"elapsed={elapsed:.1f}s | "
            "next=ANNOUNCE_AUTONOMOUS_RESUME"
        )

        self._begin_autonomous_readaptation_announcement(
            "AUTONOMOUS_RESUME_AFTER_WAIT_TIMEOUT"
        )


class ModeDWaitSupervisionMixin:
    """Preserve existing Mode-D waiting supervision."""


    # --------------------------------------------------
    # WATCH MODE D WAIT 180
    # --------------------------------------------------

    def _watch_mode_d_wait_180(self, now):
        """
        Observe all actual Mode-D waiting situations.

        The clock belongs to (public goal, social scope).
        Repeated WAIT, INSTALL and REVOKE messages never
        reset it.

        At 180 seconds, request recovery without inventing
        human consent or bypassing physical stop checks.

        The directional retry FSM remains the only owner
        of INSTALL and CLEAR transactions.
        """
        goal = str(
            self.active_navigation_goal_id or ""
        ).strip()

        scope = self._scope

        def reset_clock():
            self._d_wait_started_at = None
            self._d_wait_goal = ""
            self._d_wait_scope = None
            self._d_wait_recovery_last_at = 0.0

        # --------------------------------------------------
        # 1. CHECK CURRENT GOAL AND MODE
        # --------------------------------------------------

        if (
            not goal
            or not scope
            or self.pending_terminal_stop is not None
            or str(self._episode_mode).upper() != "D"
        ):
            reset_clock()
            return False

        navigation_running = bool(
            self.navigation_active
            and str(self.navigation_state).upper()
                == "NAVIGATING"
        )

        if navigation_running:
            reset_clock()
            return False

        # --------------------------------------------------
        # 2. IDENTIFY ACTUAL WAIT
        # --------------------------------------------------

        phase = str(
            self._nav_phase or ""
        ).strip().upper()

        control = self._control

        pending_wait = bool(
            isinstance(control, dict)
            and str(control.get("action") or "").upper()
                == "WAIT"
        )

        existing_social_wait = bool(
            self._social_wait_started_at is not None
            and self._social_wait_goal_id == goal
        )

        refusal = self._refusal_transaction

        active_refusal = bool(
            isinstance(refusal, dict)
            and refusal.get("goal") == goal
            and refusal.get("scope") == scope
        )

        recovery_phase = bool(
            phase in {
                "HELD",
                "DIRECT_NAV2_BLOCKED",
                "DIRECT_NAV2_WAIT_STOP",
                "DIRECT_NAV2_WAIT_MASK",
                "D_FINAL_WAIT",
                "SOCIAL_DENIED",
            }
            or phase.startswith("ADAPTATION_")
        )

        gate_waiting = (
            str(self.navigation_state or "").upper()
            in {"WAITING", "SOCIAL_HOLD"}
        )

        waiting = bool(
            existing_social_wait
            or active_refusal
            or pending_wait
            or recovery_phase
            or gate_waiting
        )

        if not waiting:
            reset_clock()
            return False

        # --------------------------------------------------
        # 3. START OR PRESERVE THE GLOBAL WAIT CLOCK
        # --------------------------------------------------

        if (
            self._d_wait_started_at is None
            or self._d_wait_goal != goal
            or self._d_wait_scope != scope
        ):
            started = now

            if existing_social_wait:
                started = min(
                    started,
                    self._social_wait_started_at,
                )

            if active_refusal:
                started = min(
                    started,
                    refusal["started_at"],
                )

            self._d_wait_started_at = started
            self._d_wait_goal = goal
            self._d_wait_scope = scope
            self._d_wait_recovery_last_at = 0.0

        elapsed = now - self._d_wait_started_at

        if elapsed < 180.0:
            return False

        # Avoid repeatedly triggering recovery every timer tick.
        if now - self._d_wait_recovery_last_at < 5.0:
            return False

        self._d_wait_recovery_last_at = now

        self.get_logger().warning(
            "[MODE D WAIT 180] Deadline reached | "
            f"goal={goal} | "
            f"elapsed={elapsed:.1f}s | "
            f"phase={phase} | "
            f"refusal={active_refusal}"
        )

        # --------------------------------------------------
        # 4. EXPLICIT REFUSAL
        # --------------------------------------------------

        # An existing refusal transaction owns its dialogue.
        # Never create another dialogue in parallel.
        if active_refusal:
            return self._watch_refusal_transaction(now)

        # --------------------------------------------------
        # 5. PHYSICAL STOP AND GATE BARRIER
        # --------------------------------------------------

        # Never authorize motion when the robot has not
        # been confirmed stopped or a Gate command is pending.
        if (
            not self.nav2_cancel_confirmed
            or not self._stopped()
            or self._control is not None
        ):
            self.get_logger().error(
                "[MODE D WAIT 180] Recovery blocked | "
                "physical_stop_or_gate_ack_unconfirmed=True"
            )
            return False

        # --------------------------------------------------
        # 6. ACTIVE C/D NEGOTIATED ADAPTATION
        # --------------------------------------------------

        recovery = self._adaptation

        if recovery is not None:
            adaptation_phase = str(
                recovery.get("phase") or ""
            ).upper()

            if adaptation_phase == "DENIED":
                if self._restart_adaptation_dialogue():
                    reset_clock()
                    return True

            elif adaptation_phase == "QUESTION":
                self._close_adaptation(
                    "TECHNICAL_FAILURE"
                )
                return True

            elif adaptation_phase == "STOP":
                if not recovery.get("held", False):
                    self._adaptation_wait()
                return True

            # Preserve the currently owned negotiation.
            # Do not turn confirmed NO into YES.
            # Do not override a C announcement or HRI closure.
            return False

        # --------------------------------------------------
        # 7. FINAL D FAILURE
        # --------------------------------------------------

        # A final failure cannot automatically start
        # another directional navigation attempt.
        if phase == "D_FINAL_WAIT":
            if self._restart_denied_dialogue():
                reset_clock()
                return True

            return False

        # --------------------------------------------------
        # 8. DIRECTIONAL INSTALL / CLEAR TRANSACTION
        # --------------------------------------------------

        tx = self._directional_attempt_state

        if isinstance(tx, dict):
            tx_phase = str(
                tx.get("phase") or ""
            ).upper()

            if tx_phase in {"INSTALL", "CLEAR"}:
                self.get_logger().warning(
                    "[MODE D WAIT 180] "
                    "Directional transaction still pending | "
                    f"phase={tx_phase} | "
                    f"attempt={tx.get('count')} | "
                    f"goal={goal} | "
                    "owner=DIRECTIONAL_RETRY_FSM | "
                    "goal_preserved=True"
                )

                # IMPORTANT CORRECTION:
                #
                # Do not invoke _drive_directional_attempts()
                # from the global watchdog.
                #
                # _on_timer() already owns the ordinary
                # directional retry supervision.
                #
                # Returning False allows _timer_callback()
                # to continue to _on_timer().
                #
                # Preserve:
                #   - the current INSTALL attempt;
                #   - the exact REVOKE transaction;
                #   - the existing attempt counter;
                #   - the same public navigation goal G.
                return False

            if tx_phase == "AWAIT_C_DECISION":
                if self._adaptation is None:
                    self._start_adaptation(
                        "TWO_DIRECTIONAL_INSTALLATIONS_FAILED"
                    )
                return True

            if tx_phase == "FINAL_WAIT":
                self._nav_phase = "D_FINAL_WAIT"
                return True

        # --------------------------------------------------
        # 9. EXISTING VALID D MASK
        # --------------------------------------------------

        # If D is still authorized and the exact mask is
        # ready, retry the normal handoff for the same G.
        if (
            self._direction in {"LEFT", "RIGHT"}
            and self._direct_directional_ready()
            and self._permission_applies_to_current_episode()
        ):
            self._released = True
            self._nav_phase = "DIRECT_NAV2_WAIT_MASK"

            self._try_direct_nav2_handoff()
            return True

        # --------------------------------------------------
        # 10. AUTHORIZED D BUT MASK NOT READY
        # --------------------------------------------------

        if self._direction in {"LEFT", "RIGHT"}:
            self._start_adaptation(
                "D_WAIT_EXCEEDED_180_SECONDS"
            )
            return True

        # --------------------------------------------------
        # 11. NO CONFIRMED DIRECTION
        # --------------------------------------------------

        # Preserve existing unresolved-HRI policy.
        # This is not an implicit human permission.
        if not getattr(
            self,
            "_social_wait_timeout_triggered",
            False,
        ):
            self._social_wait_timeout_triggered = True

            self._begin_autonomous_readaptation_announcement(
                "AUTONOMOUS_RESUME_AFTER_WAIT_TIMEOUT"
            )

            return True

        return False

    # --------------------------------------------------
    # PUBLISH WAIT
    # --------------------------------------------------

    def _publish_wait(self, reason):
        """
        Publish WAIT and retain the start of the global waiting interval.

        Repeated WAIT messages and HRI question retries do not
        restart the 180-second clock.
        """
        if self._released:
            return ""

        result = super()._publish_wait(reason)
        now = time.monotonic()

        self._last_social_wait_at = now

        goal_id = str(
            self.active_navigation_goal_id or ""
        ).strip()

        if (
            result
            and goal_id
            and self._scope
            and self.pending_terminal_stop is None
        ):
            if (
                self._social_wait_started_at is None
                or self._social_wait_goal_id != goal_id
            ):
                self._social_wait_started_at = now
                self._social_wait_goal_id = goal_id
                self._social_wait_timeout_triggered = False

                self.get_logger().info(
                    "[SOCIAL WAIT] Global timer started | "
                    f"goal={goal_id} | "
                    f"timeout={self.social_resolution_timeout_sec:.1f}s"
                )

        return result
