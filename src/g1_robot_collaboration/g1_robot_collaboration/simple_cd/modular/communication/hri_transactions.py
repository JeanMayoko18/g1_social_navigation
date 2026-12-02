"""Shared HRI (Human-Robot Interaction) transaction mechanisms.

Purpose:
    Centralize dialogue transaction closure, detachment,
    result reconciliation and existing timeout supervision.

    Preserve exact dialogue transaction identity.

    Separate communication transaction processing from
    configuration-specific social resolution decisions.

    Preserve the existing distinction between human refusal,
    human silence and technical communication failure.

Workflow:
    Receive dialogue closure requests from the existing
    social resolution and adaptation policies.

    Preserve the interaction, dialogue request and closure
    identifiers associated with the current transaction.

    Process closure acknowledgements according to their
    exact transaction ownership.

    Delegate the resulting social decision to its existing
    policy owner.

    Preserve the original bounded communication recovery
    and timeout mechanisms.

Flow:
    ┌──────────────────────────────────────────────────────────┐
    │                  Social interaction                     │
    │                                                          │
    │                Dialogue or adaptation                   │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                  Dialogue transaction                    │
    │                                                          │
    │                  Interaction identity                   │
    │                  Dialogue request identity              │
    │                  Social episode scope                   │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                   HRI closure request                   │
    │                                                          │
    │               Existing inherited interface             │
    │                  _request_hri_close()                  │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                       HRI Manager                        │
    │                                                          │
    │                 Dialogue and audio closure              │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                  Closure result feedback                │
    │                                                          │
    │                        close_id                          │
    │                        interaction_id                    │
    │                        request_id                        │
    │                        status                            │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │               SimpleCDCollaborationManager              │
    │                                                          │
    │                  ROS callback entry point               │
    │              ROS: Robot Operating System                │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │               NegotiatedAdaptationMixin                 │
    │                                                          │
    │                Adaptation closure ownership             │
    └────────────────────────────┬─────────────────────────────┘
                                 │
                       If ordinary transaction
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                  HRITransactionsMixin                   │
    │                                                          │
    │         _hri_dialogue_control_result_callback()         │
    │                                                          │
    │              Validate exact transaction identity        │
    │              Identify the transaction owner             │
    └────────────────────────────┬─────────────────────────────┘
                                 │
          ┌──────────────────────┼──────────────────────┐
          ▼                      ▼                      ▼
    ┌─────────────────┐ ┌─────────────────┐ ┌─────────────────┐
    │ Directional     │ │ Sequential      │ │ Detached        │
    │ finalization    │ │ dialogue turn   │ │ dialogue        │
    │                 │ │                 │ │                 │
    │ Preserve scope  │ │ Preserve        │ │ Preserve        │
    │ and identity    │ │ interaction ID  │ │ closure owner   │
    └─────────────────┘ └─────────────────┘ └─────────────────┘
                                 │
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                 Ordinary dialogue closure               │
    │                                                          │
    │                 Preserve recorded outcome               │
    │                 Preserve applicable permission          │
    └────────────────────────────┬─────────────────────────────┘
                                 │
          ┌──────────────────────┼──────────────────────┐
          ▼                      ▼                      ▼
    ┌─────────────────┐ ┌─────────────────┐ ┌─────────────────┐
    │ Confirmed       │ │ Applicable      │ │ Unresolved      │
    │ refusal         │ │ permission      │ │ interaction     │
    │                 │ │                 │ │                 │
    │ Existing refusal│ │ Existing guarded│ │ Existing        │
    │ policy          │ │ release policy  │ │ fallback policy │
    └─────────────────┘ └─────────────────┘ └─────────────────┘

    The communication layer does not independently establish
    physical navigation authorization.

Components:
    HRITransactionsMixin

        _detach_hri_turn()
            Preserve the recorded social decision while
            detaching the existing dialogue transaction.

        _hri_dialogue_control_result_callback()
            Process exact dialogue closure acknowledgements
            and delegate the result to the existing owner.

        _on_hri_dialogue_control_result()
            Preserve the alternative modular callback interface.

        _watch_hri_close()
            Preserve the original communication transaction
            timeout and bounded recovery mechanisms.

Transaction ownership:
    pending_hri_close
        Represents the current dialogue closure transaction.

    _hri_detached_close
        Represents detached dialogue closure ownership.

    pending_dialogue_request_id
        Identifies the current dialogue request.

    pending_dialogue_scope
        Preserves the social scope of the dialogue request.

    active_interaction_id
        Identifies the current human-robot interaction.

    _hri_retry_after_close
        Represents the existing deferred dialogue retry.

    mode_d_hri_turns
        Preserves directional dialogue turn ownership.

    mode_d_hri_closures
        Preserves the existing dialogue closure records.

Integration:
    communication/announcements.py
        Provides existing explanation and speech mechanisms.

    mode_d/dialogue.py
        Provides directional dialogue and human intent policies.

    mode_d/directional_confirmation.py
        Provides directional confirmation and finalization.

    mode_d/refusal.py
        Provides explicit refusal handling.

    adaptation/negotiated_adaptation.py
        Preserves adaptation-specific dialogue closure ownership.

    adaptation/autonomous_fallback.py
        Provides the existing autonomous readaptation policy.

    execution/nav2_handoff.py
        Provides independent navigation release and handoff
        admission conditions.

    supervision/watchdogs.py
        Owns timer scheduling and transaction supervision.

    collaboration_manager_node.py
        CollaborationManager

        Provides the inherited dialogue closure request
        and publication interfaces.

    simple_collaboration_manager.py
        SimpleCDCollaborationManager

        Owns ROS (Robot Operating System) callback entry points
        and ordered policy mixin composition.

Method resolution order:
    NegotiatedAdaptationMixin must precede HRITransactionsMixin
    for the existing dialogue control result callback.

    MRO (Method Resolution Order) validation is required
    during final manager integration.

Constraints:
    - Preserve the original transaction processing conditions.
    - Preserve exact closure and interaction identity.
    - Preserve original human and robot directional references.
    - Preserve the original recorded human decision.
    - Preserve the distinction between refusal and silence.
    - Preserve the distinction between silence and audio failure.
    - Do not infer consent from communication termination.
    - Do not independently authorize navigation execution.
    - Do not weaken existing physical execution conditions.
    - Preserve adaptation-specific transaction ownership.
    - Preserve the original method override hierarchy.
    - Validate integration before activating this module.
"""

import json

from std_msgs.msg import String


class HRITransactionsMixin:
    """Provide shared dialogue transaction management."""

    # --------------------------------------------------
    # DETACH HRI TURN
    # --------------------------------------------------

    def _detach_hri_turn(self, *, confirmed_closed=False):
        """Detach optional HRI without altering the recorded decision."""
        pending = self.pending_hri_close

        if (
            pending is None
            and not confirmed_closed
            and self.pending_dialogue_request_id
        ):
            if self._request_hri_close(
                "AUTONOMOUS_NAVIGATION_HANDOFF"
            ):
                pending = self.pending_hri_close

        if pending is not None:
            turn_key = (
                pending["interaction_id"],
                pending["request_id"],
            )

            owner = self.mode_d_hri_turns.get(turn_key)

            if confirmed_closed and owner is not None:
                case = self.mode_d_cases.get(owner)

                if case is not None:
                    case["hri_closed"] = True

                self.mode_d_hri_closures[turn_key] = {
                    "close_id": pending["close_id"],
                    "scope": owner,
                }

                while len(self.mode_d_hri_closures) > 256:
                    oldest = next(iter(self.mode_d_hri_closures))
                    self.mode_d_hri_closures.pop(oldest, None)

            elif not confirmed_closed:
                self._hri_detached_close = dict(pending)

        old_interaction = str(
            self.active_interaction_id or ""
        )

        for key in list(self.mode_d_hri_turns):
            if key[0] == old_interaction:
                self.mode_d_hri_turns.pop(key, None)

        self.mode_d_hri_owner = None
        self.pending_hri_close = None
        self.hri_close_fault_reported = False
        self._hri_retry_after_close = None

        self.pending_dialogue_request_id = ""
        self.pending_dialogue_scope = None
        self.active_interaction_id = ""
        self.active_dialogue_request_type = ""

        self.dialogue_started_at = None
        self.waiting_for_human_initiative = False

        self.dialogue_audio_recovery_pending = False
        self.audio_recovery_interaction_id = ""
        self.audio_recovery_request_id = ""

    # --------------------------------------------------
    # HRI DIALOGUE CONTROL RESULT CALLBACK
    # --------------------------------------------------

    def _hri_dialogue_control_result_callback(self, msg):
        """Process exact HRI closure and preserve the chosen policy."""
        data = self._json(msg, "hri_manager")

        if not data:
            return

        finalization = getattr(
            self,
            "_directional_finalization",
            None,
        )

        if (
            finalization is not None
            and finalization.get("phase") == "CLOSING_HRI"
        ):
            data = self._json(msg, "hri_manager")

            pending = self.pending_hri_close

            if not data or pending is None:
                return

            if any(
                data.get(field) != pending.get(field)
                for field in (
                    "close_id",
                    "interaction_id",
                    "request_id",
                )
            ):
                return

            if (
                pending["interaction_id"]
                != finalization["interaction_id"]
                or pending["request_id"]
                != finalization["request_id"]
            ):
                return

            status = str(
                data.get("status") or ""
            ).strip().upper()

            if status != "CLOSED":
                self._publish_wait(
                    "DIRECTIONAL_HRI_CLOSURE_UNCONFIRMED"
                )

                finalization["phase"] = "FAILED"
                return

            if (
                self._social_scope_key()
                != finalization["scope"]
            ):
                finalization["phase"] = "FAILED"
                self._publish_wait(
                    "DIRECTIONAL_SOCIAL_SCOPE_CHANGED"
                )
                return

            self._detach_hri_turn(
                confirmed_closed=True
            )

            finalization["phase"] = "READY_TO_ANNOUNCE"

            self._publish_directional_final_announcement()
            return

        status = str(
            data.get("status") or ""
        ).strip().upper()

        next_stage = getattr(
            self,
            "_directional_next_stage",
            None,
        )

        if next_stage is not None:
            pending = self.pending_hri_close

            if pending is None:
                return

            if any(
                data.get(field) != pending.get(field)
                for field in (
                    "close_id",
                    "interaction_id",
                    "request_id",
                )
            ):
                return

            if str(data.get("status", "")).upper() != "CLOSED":
                self._directional_next_stage = None
                self._begin_autonomous_readaptation_announcement(
                    "HRI_CLOSE_UNCONFIRMED"
                )
                return

            candidate = self._direction_semantic_candidate
            interaction_id = pending["interaction_id"]
            scope = self._social_scope_key()

            if (
                candidate is None
                or candidate.get("scope") != scope
                or candidate.get("interaction_id") != interaction_id
            ):
                self._directional_next_stage = None
                self._begin_autonomous_readaptation_announcement(
                    "HRI_TURN_UNAVAILABLE"
                )
                return

            self._detach_hri_turn(confirmed_closed=True)

            # Preserve the interaction across its sequential HRI turns.
            self.active_interaction_id = interaction_id
            self._directional_next_stage = None

            if not self._request_directional_dialogue_turn(
                next_stage
            ):
                self._begin_autonomous_readaptation_announcement(
                    "HRI_TURN_UNAVAILABLE"
                )

            return

        detached = getattr(
            self,
            "_hri_detached_close",
            None,
        )

        if detached is not None and all(
            data.get(key) == detached[key]
            for key in (
                "close_id",
                "interaction_id",
                "request_id",
            )
        ):
            if status == "CLOSED":
                self._hri_detached_close = None
                self._try_silence_announcement()

            return

        pending = self.pending_hri_close

        if pending is None or any(
            data.get(key) != pending[key]
            for key in (
                "close_id",
                "interaction_id",
                "request_id",
            )
        ):
            return

        recovery = getattr(
            self,
            "_hri_retry_after_close",
            None,
        )

        retry_matches = bool(
            recovery is not None
            and recovery["interaction_id"]
                == pending["interaction_id"]
            and recovery["request_id"]
                == pending["request_id"]
        )

        outcome = self.dialogue_outcome
        direction = self.confirmed_human_direction

        permission = bool(
            outcome == "ALLOW_CONFIRMED"
            and self._permission_applies_to_current_episode()
        )

        # Preserve the interaction before clearing HRI ownership.
        # Both closure outcomes retain their original semantics.
        if permission and status in {
            "CLOSED",
            "TERMINATION_UNCONFIRMED",
        }:
            self._directional_confirmed_interaction_id = str(
                pending["interaction_id"]
            ).strip()
            self._directional_confirmed_scope = (
                self._social_scope_key()
            )

        if status == "TERMINATION_UNCONFIRMED":
            self._detach_hri_turn()

            if outcome == "DENY_CONFIRMED":
                self._hold_after_denial()

            elif permission:
                # Preserve intentional release after confirmed consent.
                self._release_navigation(direction)

            else:
                self._begin_autonomous_readaptation_announcement(
                    "HRI_CLOSE_UNCONFIRMED"
                )

            return

        if status != "CLOSED":
            return

        self._detach_hri_turn(confirmed_closed=True)

        if retry_matches:
            if (
                recovery["goal"] != self.active_navigation_goal_id
                or recovery["scope"] != self._scope
                or self._released
                or self.pending_terminal_stop is not None
            ):
                return

            self.active_dialogue_request_type = (
                recovery["request_type"]
            )
            self.dialogue_outcome = "PENDING"

            if recovery["initiative"]:
                self._request_passage_clarification()
            else:
                self._retry_active_dialogue_request(
                    retry_reason=recovery.get("retry_reason"),
                )

            return

        if outcome == "DENY_CONFIRMED":
            self._hold_after_denial()

        elif permission:
            self._release_navigation(direction)

        elif self._scope and not self._released:
            self._begin_autonomous_readaptation_announcement(
                "HRI_CLOSED_WITHOUT_RESOLUTION"
            )

    # --------------------------------------------------
    # ON HRI DIALOGUE CONTROL RESULT
    # --------------------------------------------------

    def _on_hri_dialogue_control_result(self, msg):
        """Support the modular alternative callback name."""
        return self._hri_dialogue_control_result_callback(msg)

    # --------------------------------------------------
    # WATCH HRI CLOSE
    # --------------------------------------------------

    def _watch_hri_close(self, now):
        """Bound HRI recovery while preserving the current policy."""
        pending = self.pending_hri_close
        announcement_id = getattr(
            self,
            "_silence_announcement_id",
            "",
        )

        announcement_started = getattr(
            self,
            "_silence_announcement_started_at",
            None,
        )

        if (
            announcement_id
            and announcement_started is not None
            and now - announcement_started
                >= float(self.speech_completion_timeout_sec)
        ):
            self.get_logger().warning(
                "[HRI FALLBACK] Mode-C announcement timeout | "
                "continuing technical recovery"
            )

            self._silence_announcement_fault = True
            self._complete_silence_announcement()

        if pending is not None:
            last_sent = pending.get(
                "last_sent_at",
                pending["requested_at"],
            )

            if (
                pending.get("send_count", 1) < 3
                and now - last_sent >= 2.0
            ):
                self._send_pending_hri_close()

                pending["last_sent_at"] = now
                pending["send_count"] = (
                    pending.get("send_count", 1) + 1
                )

            if now - pending["requested_at"] >= 10.0:
                outcome = self.dialogue_outcome
                direction = self.confirmed_human_direction

                permission = bool(
                    outcome == "ALLOW_CONFIRMED"
                    and self._permission_applies_to_current_episode()
                )

                if permission:
                    self._directional_confirmed_interaction_id = str(
                        pending["interaction_id"]
                    ).strip()
                    self._directional_confirmed_scope = (
                        self._social_scope_key()
                    )

                self._detach_hri_turn()

                if outcome == "DENY_CONFIRMED":
                    self._hold_after_denial()

                elif permission:
                    # Keep the original timeout release policy.
                    self._release_navigation(direction)

                else:
                    self._begin_autonomous_readaptation_announcement(
                        "HRI_CLOSE_TIMEOUT"
                    )

            return

        detached = getattr(
            self,
            "_hri_detached_close",
            None,
        )

        if detached is not None:
            last_sent = detached.get(
                "last_sent_at",
                detached["requested_at"],
            )

            if (
                detached.get("send_count", 1) < 3
                and now - last_sent >= 2.0
            ):
                payload = {
                    key: detached[key]
                    for key in (
                        "close_id",
                        "interaction_id",
                        "request_id",
                        "reason",
                    )
                }

                payload.update(
                    version=1,
                    command="CLOSE",
                )

                self.hri_dialogue_control_pub.publish(
                    String(data=json.dumps(payload))
                )

                detached["last_sent_at"] = now
                detached["send_count"] = (
                    detached.get("send_count", 1) + 1
                )

            if now - detached["requested_at"] >= 10.0:
                self.get_logger().warning(
                    "[HRI CLOSE] Unconfirmed detached audio; "
                    "route planning remains independent."
                )

                self._hri_detached_close = None
                self._try_silence_announcement()

        if (
            not self._scope
            or self._released
            or self._denied_scope
            or self.pending_terminal_stop is not None
            or getattr(self, "_hri_nav_fallback_active", False)
            or self.pending_hri_close is not None
            or self.dialogue_started_at is None
            or not self.pending_dialogue_request_id
        ):
            return

        listening = (
            self.human_initiative_timeout_sec
            if self.waiting_for_human_initiative
            else self.dialogue_response_timeout_sec
        )

        speech_allowance = (
            0.0
            if self.waiting_for_human_initiative
            else (
                self.initial_speech_start_timeout_sec
                + self.speech_completion_timeout_sec
            )
        )

        deadline = min(
            60.0,
            listening + speech_allowance + 2.0,
        )

        if now - self.dialogue_started_at >= deadline:
            self._begin_autonomous_readaptation_announcement(
                "HRI_RESULT_MISSING"
            )
