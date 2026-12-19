"""Manage public navigation goals and social episode context.

Workflow:
    Maintain the public navigation goal across social interruptions.
    Associate social episodes and human permission with the correct
    goal, tracking session and person.
    Process Nav2 feedback independently of collaboration FSM states.

Flow:
    ┌──────────────────────────────────────────────────────────┐
    │                   Navigation context                     │
    └────────────────────────────┬─────────────────────────────┘
                                 │
                  ┌──────────────┴───────────────┐
                  ▼                              ▼
    ┌───────────────────────────┐ ┌────────────────────────────┐
    │    Public goal context    │ │    Navigation feedback     │
    └─────────────┬─────────────┘ └──────────────┬─────────────┘
                  ▼                              ▼
    ┌───────────────────────────┐ ┌────────────────────────────┐
    │      Validate goal        │ │ Validate goal, freshness   │
    │       and frame           │ │    and message order       │
    └─────────────┬─────────────┘ └──────────────┬─────────────┘
                  │                              │
                  ├─ Existing goal               ├─ Terminal state
                  │  Update goal pose            │  Clear goal context
                  │                              │
                  ├─ Previous goal active        ├─ Execution confirmed
                  │  Reject new goal             │  Update nav phase
                  │                              │
                  └─ New goal                    └─ Execution interrupted
                     Reset episode                  Failure / retry
                     Register goal                       │
                     Set NAVIGATING                      ▼
                                  ┌────────────────────────────┐
                                  │ Non-terminal feedback:     │
                                  │ Evaluate stop barrier      │
                                  └────────────────────────────┘

    ┌──────────────────────────────────────────────────────────┐
    │                  Social episode identity                 │
    │                                                          │
    │    Goal · Producer · Episode · Tracking · Person         │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                  Resolution context                      │
    └────────────────────────────┬─────────────────────────────┘
                                 │
                  ┌──────────────┴───────────────┐
                  ▼                              ▼
    ┌───────────────────────────┐ ┌────────────────────────────┐
    │          Mode C           │ │           Mode D           │
    │  Shared episode context   │ │  Person-scoped permission  │
    │                           │ │      verification          │
    └───────────────────────────┘ └────────────────────────────┘

Integration:
    collaboration.py manages FSM state transitions.
    social_events.py uses goal and episode identity.
    mode_d/ uses the social scope to check human consent.
    execution/ handles navigation transactions and stop barriers.

Constraints:
    - WAIT preserves the public navigation goal.
    - Public terminal outcomes clear the goal identity.
    - Consent remains bound to the goal, tracking session and person.
    - Navigation feedback and collaboration FSM states are distinct.
    - Human permission does not authorize physical motion.
"""

import json

from g1_social_common import (
    summarize_terminal_evidence,
    STATE_NAVIGATING,
)


class GoalContextMixin:
    """Manage public goals, social identity and navigation feedback."""

    # --------------------------------------------------
    # SOCIAL EPISODE IDENTITY
    # --------------------------------------------------

    def _social_scope_key(self, person_id=None):
        """Return the current canonical social scope."""
        return self._scope or ("", "", "", "", "")

    def _mode_d_person_scope(self, person_id):
        """Associate dialogue with the current episode participant."""
        if self._scope and person_id == self._scope[4]:
            return self._scope

        return None

    # --------------------------------------------------
    # MODE D: HUMAN PERMISSION CONTEXT
    # --------------------------------------------------

    def _permission_applies_to_current_episode(self, person_id=None):
        """Match confirmed consent by goal and tracked-person identity.

        Producer sessions and episode IDs are transaction metadata.
        They do not revoke consent for the same public goal,
        tracking session and person.
        """
        current = self._social_scope_key()
        authorized = self.authorized_episode_key

        if (
            not current
            or len(current) != 5
            or not authorized
            or len(authorized) != 5
        ):
            return False

        current_key = (
            str(current[0] or "").strip(),
            str(current[3] or "").strip(),
            str(current[4] or "").strip(),
        )

        authorized_key = (
            str(authorized[0] or "").strip(),
            str(authorized[3] or "").strip(),
            str(authorized[4] or "").strip(),
        )

        if person_id is not None:
            if str(person_id or "").strip() != current_key[2]:
                return False

        return bool(
            all(current_key)
            and current_key == authorized_key
            and current_key[0] == self.active_navigation_goal_id
            and self.confirmed_human_intent == "ALLOW_PASSAGE"
            and self.dialogue_outcome == "ALLOW_CONFIRMED"
            and self.pending_terminal_stop is None
            and not self.social_resolution_aborted
        )

    # --------------------------------------------------
    # PUBLIC NAVIGATION GOAL
    # --------------------------------------------------

    def _on_navigation_goal_context(self, msg):
        """Register or update the public navigation goal."""
        goal = str(msg.navigation_goal_id or "").strip()

        if not goal or not msg.goal.header.frame_id:
            return

        tracking = hasattr(self, "_terminal_facts")
        if tracking:
            key = self._context_identity(msg)
            if key in self._terminal_facts or key in self._closed_contexts:
                return
            if goal != self.active_navigation_goal_id and (
                self.active_navigation_goal_id or self._generation
            ):
                old = self._deferred_goal
                if old is None or key[1] > self._context_identity(old)[1]:
                    self._deferred_goal = msg
                return

        # Update the existing goal without resetting its context.
        if goal == self.active_navigation_goal_id:
            self.active_navigation_goal_pose = msg.goal
            return

        # Preserve unfinished navigation and planning transactions.
        if self.active_navigation_goal_id or self._generation:
            self.get_logger().error(
                "[SIMPLE] Previous goal is not terminal."
            )
            return

        self._goal_epoch = self.get_clock().now().nanoseconds

        super()._reset_episode()

        # Reset goal-scoped social resolution.
        self._scope = None
        self._handled.clear()
        self._released = False
        self._denied_scope = None
        self._silence_pending = False
        self._silence_announcement_id = ""
        self._silence_announcement_started_at = None
        self._silence_announcement_fault = False

        # Reset navigation transaction context.
        self._control = None
        self._candidate = None
        self._validation = None
        self._nav_phase = "IDLE"

        if tracking:
            self._active_context_key = key
        self.active_navigation_goal_id = goal
        self.active_navigation_goal_pose = msg.goal

        self.gate_ready_goal_id = (
            goal if goal in self._ready_goals else ""
        )

        self.initial_start_authorized_goal_id = ""
        self.latest_navigation_state = None
        self._last_nav_ns = 0

        self.navigation_active = False
        self.navigation_state = "UNKNOWN"

        self._transition_to(
            STATE_NAVIGATING,
            reason="NEW_PUBLIC_GOAL",
        )

        self.get_logger().info(
            "[SIMPLE GOAL] "
            f"goal={goal} | epoch={self._goal_epoch}"
        )


    # --------------------------------------------------
    # TERMINAL CLEANUP CONTEXT
    # --------------------------------------------------
    def _capture_terminal_cleanup(self, goal_id, stamp_ns):
        """Record outstanding identities before public goal reset."""

        terminal = self.pending_terminal_stop

        if (
            not goal_id
            or goal_id != self.active_navigation_goal_id
            or self.navigation_state not in {
                "SUCCEEDED",
                "ABORTED",
                "CANCELED",
            }
            or (
                terminal is not None
                and terminal["goal_id"] != goal_id
            )
        ):
            return

        if self._terminal_cleanup is not None:
            return

        def close_key(transaction):
            if transaction is None:
                return None

            key = tuple(
                transaction.get(field)
                for field in (
                    "close_id",
                    "interaction_id",
                    "request_id",
                )
            )

            return key if all(key) else None

        request = self._directional_request
        directional_key = None

        if (
            request is not None
            and request.navigation_goal_id == goal_id
        ):
            directional_key = tuple(
                getattr(request, field)
                for field in (
                    "request_id",
                    "navigation_goal_id",
                    "interaction_id",
                    "person_id",
                    "tracking_session_id",
                    "identity_generation",
                    "directional_constraint",
                )
            )

        self._terminal_cleanup = {
            "goal_key": (
                goal_id,
                self._goal_epoch,
            ),
            "public_terminal_seen": True,
            "terminal_stop_requested": terminal is not None,
            "public_terminal_stamp_ns": stamp_ns,
            "public_terminal_state": self.navigation_state,
            "hri_turn_key": (
                self.audio_recovery_interaction_id
                or self.active_interaction_id,
                self.audio_recovery_request_id
                or self.pending_dialogue_request_id,
            ),
            "hri_pending_key": close_key(
                self.pending_hri_close
            ),
            "hri_detached_key": close_key(
                getattr(self, "_hri_detached_close", None)
            ),
            "directional_key": directional_key,
        }

    # --------------------------------------------------
    # TERMINAL NAVIGATION OBSERVATION
    # --------------------------------------------------

    def _record_terminal_navigation_observation(self, msg):
        """Record navigation telemetry for terminal diagnostics only."""

        cleanup = self._terminal_cleanup

        if (
            cleanup is None
            or not self._message_is_recent(msg, 1.0)
        ):
            return

        stamp = msg.header.stamp

        stamp_ns = (
            int(stamp.sec) * 1_000_000_000
            + int(stamp.nanosec)
        )

        previous = cleanup.get("navigation_observation")

        if stamp_ns < cleanup["public_terminal_stamp_ns"]:
            return

        if (
            previous is not None
            and stamp_ns <= previous["stamp_ns"]
        ):
            return

        cleanup["navigation_observation"] = {
            "goal_id": str(
                msg.navigation_goal_id or ""
            ).strip(),
            "state": str(
                msg.navigation_state or ""
            ).strip().upper(),
            "active": bool(msg.navigation_active),
            "stamp_ns": stamp_ns,
        }

    # --------------------------------------------------
    # NAV2 EXECUTION FEEDBACK
    # --------------------------------------------------
    def _on_navigation_state(self, msg):
        """Track the public goal and actual Nav2 execution state."""

        if (hasattr(self, "_terminal_facts") and msg.navigation_state == "WAITING"
                and msg.navigation_goal_id != self.active_navigation_goal_id
                and self._message_is_recent(msg, 1.0)):
            self._deferred_wait = msg
        self._record_terminal_navigation_observation(msg)

        self._admit_deferred_goal()
        # Validate goal ownership and feedback freshness.
        goal_id = str(msg.navigation_goal_id or "").strip()

        if (
            not goal_id
            or goal_id != self.active_navigation_goal_id
            or not self._message_is_recent(msg, 1.0)
        ):
            return

        stamp = msg.header.stamp
        stamp_ns = (
            int(stamp.sec) * 1_000_000_000
            + int(stamp.nanosec)
        )

        # Reject duplicate or out-of-order navigation feedback.
        if stamp_ns <= getattr(self, "_last_nav_ns", 0):
            return

        self._last_nav_ns = stamp_ns
        self.latest_navigation_state = msg
        self.navigation_state = str(
            msg.navigation_state or ""
        ).strip().upper()
        self.navigation_active = bool(msg.navigation_active)

        # --------------------------------------------------
        # PUBLIC GOAL TERMINATION
        # --------------------------------------------------

        if self.navigation_state in {
            "SUCCEEDED",
            "ABORTED",
            "CANCELED",
        }:
            self._complete_public_goal(goal_id, stamp_ns, msg)
            self._admit_deferred_goal()
            return
        
        # Non-terminal feedback remains observable but must
        # not restart execution or recovery during termination.
        if self.pending_terminal_stop is not None:
            return
        
        # --------------------------------------------------
        # NAVIGATION EXECUTION CONFIRMATION
        # --------------------------------------------------

        if self.navigation_active and self.navigation_state == "NAVIGATING":

            tx = getattr(self, "_refusal_transaction", None)
            if tx is not None and tx.get("submitted"):
                if not tx.get("accepted_ns") or stamp_ns < tx["accepted_ns"]:
                    return
                if tx["scope"] != self._scope or tx["goal"] != goal_id:
                    return
                self._released = True
                self._denied_scope = None
                self._refusal_transaction = None
                self._denial_wait_started_at = None
                self.dialogue_outcome = "AUTONOMOUS_ADAPTATION"
                self.confirmed_human_intent = "UNKNOWN"
                self.authorized_episode_key = None
                if self._adaptation is not None and self._adaptation.get("phase") == "DENIED":
                    self._adaptation = None
            if self._nav_phase == "DIRECT_NAV2_STARTING":
                self._control = None
                self._nav_phase = "DIRECT_NAV2_EXECUTING"

                self._transition_to(
                    STATE_NAVIGATING,
                    reason="NAV2_EXECUTION_CONFIRMED",
                )

                self.get_logger().info(
                    "[NAV2 HANDOFF] Internal Nav2 goal is executing | "
                    f"goal={goal_id}"
                )

            elif self._nav_phase in {"RESUMING", "STARTING"}:
                self._control = None
                self._nav_phase = "EXECUTING"

        # --------------------------------------------------
        # NAVIGATION INTERRUPTION AND RECOVERY
        # --------------------------------------------------

        elif (
            self._released
            and self._nav_phase == "DIRECT_NAV2_EXECUTING"
            and self.navigation_state in {
                "WAITING",
                "SOCIAL_HOLD",
                "REPLANNING",
            }
        ):
            # A new hold must not be reported as active navigation.
            self._fail_direct_nav2_handoff(
                "NAV2_RETURNED_TO_HOLD"
            )

        elif (
            self._released
            and self._nav_phase == "EXECUTING"
            and self.navigation_state in {
                "WAITING",
                "SOCIAL_HOLD",
                "REPLANNING",
            }
        ):
            self._retry("NAVIGATION_EXECUTION_INTERRUPTED")

        # Reevaluate the physical stop barrier with current feedback.
        self._evaluate_stop_barrier()


    def _complete_public_goal(self, goal_id, stamp_ns, msg):
        """Close the currently owned goal using its original terminal stamp."""
        if hasattr(self, "_closed_contexts"):
            self._closed_contexts.add(self._active_context_key)
        self._capture_terminal_cleanup(goal_id, stamp_ns)
        if msg is not None:
            self._record_terminal_navigation_observation(msg)
        # Only the public goal's terminal state clears its identity.
        self.active_navigation_goal_id = ""
        self.active_navigation_goal_pose = None
        self.pending_terminal_stop = None
        self.terminal_stop_fault_reported = False
        self._control = None
        self._released = False
        self._scope = None
        self._nav_phase = "IDLE"
        self._denied_scope = None
        self._silence_pending = False
        self._silence_announcement_id = ""
        self._silence_announcement_started_at = None
        self._silence_announcement_fault = False

        # Preserve the parent FSM's existing terminal convention.
        self._transition_to(
            STATE_NAVIGATING,
            reason="PUBLIC_GOAL_TERMINAL",
        )


    def _init_public_terminal_tracking(self):
        self._terminal_facts = {}
        self._closed_contexts = set()
        self._deferred_wait = None
        self._terminal_ledgers = {}
        self._active_context_key = None
        self._deferred_goal = None

    @staticmethod
    def _context_identity(msg):
        stamp = msg.header.stamp
        return (msg.navigation_goal_id, stamp.sec * 1_000_000_000 + stamp.nanosec)

    def _admit_deferred_goal(self):
        msg = getattr(self, "_deferred_goal", None)
        if msg is not None and not self.active_navigation_goal_id and not self._generation:
            self._deferred_goal = None
            self._on_navigation_goal_context(msg)
        wait = getattr(self, "_deferred_wait", None)
        if wait is not None and wait.navigation_goal_id == self.active_navigation_goal_id:
            self._deferred_wait = None
            self._on_navigation_state(wait)

    def _receive_public_terminal_evidence(self, msg):
        """Accept only a complete, append-only ledger for the producer session."""
        try:
            data = json.loads(msg.data)
        except (ValueError, TypeError):
            return
        if not isinstance(data, dict) or type(data.get("version")) is not int or data["version"] != 1:
            return

        session, boundary, events = (data.get(k) for k in ("session", "watermark", "events"))
        if (not isinstance(session, str) or not session or session != session.strip()
                or type(boundary) is not int or not isinstance(events, list)
                or len(events) != boundary or boundary < 1):
            return

        for seq, event in enumerate(events, 1):
            if (not isinstance(event, dict) or event.get("session") != session
                    or event.get("sequence") != seq
                    or any(type(event.get(k)) is not int or event[k] < 0
                           for k in ("context_ns", "terminal_ns"))):
                return

        report = summarize_terminal_evidence(session, events, watermark=boundary)
        if report["continuity"] != "COMPLETE_TO_BOUNDARY":
            return

        old = self._terminal_ledgers.get(session, [])
        if len(events) < len(old) or events[:len(old)] != old:
            return

        self._terminal_ledgers[session] = events
        for event in events[len(old):]:
            key = (event["goal"], event["context_ns"])
            self._terminal_facts[key] = event

        key = self._active_context_key
        fact = self._terminal_facts.get(key)
        if fact and self.active_navigation_goal_id == fact["goal"]:
            self.navigation_state = fact["state"]
            self.navigation_active = False
            self.latest_navigation_state = None
            self._complete_public_goal(fact["goal"], fact["terminal_ns"], None)
        self._admit_deferred_goal()
