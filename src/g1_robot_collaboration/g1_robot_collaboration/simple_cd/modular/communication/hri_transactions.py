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
        """Detach HRI while preserving decision and negotiation ownership."""

        # --------------------------------------------------
        # 1. OMS-08 NEGOTIATION OWNERSHIP
        # --------------------------------------------------

        entry = getattr(
            self,
            "_coordinated_dialogue_entry",
            None,
        )

        turn = (
            self.active_interaction_id,
            self.pending_dialogue_request_id,
        )

        owns_turn = (
            getattr(self, "_coordination_enabled", False)
            and entry is not None
            and entry[:3] == (
                self.active_navigation_goal_id,
                self._goal_epoch,
                self._scope,
            )
            and entry[3] is not None
            and entry[3] == (
                self._mode_coordination.dialogue_completion_context()
            )
            and all(turn)
            and self.pending_dialogue_scope == self._scope
        )

        # --------------------------------------------------
        # 2. PENDING HRI CLOSURE
        # --------------------------------------------------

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

        # --------------------------------------------------
        # 3. HRI CLOSURE OWNERSHIP
        # --------------------------------------------------

        if pending is not None:

            turn_key = (
                pending["interaction_id"],
                pending["request_id"],
            )

            owner = self.mode_d_hri_turns.get(turn_key)

            # --------------------------------------------------
            # CONFIRMED HRI CLOSURE
            # --------------------------------------------------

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

            # --------------------------------------------------
            # DETACHED HRI CLOSURE
            # --------------------------------------------------

            elif not confirmed_closed:

                detached = dict(pending)

                # Do not inherit unverified OMS-08 ownership.
                detached.pop(
                    "_oms08_dialogue_entry",
                    None,
                )

                # Preserve exact ownership before clearing HRI IDs.
                if (
                    owns_turn
                    and turn_key == turn
                    and pending.get("close_id")
                ):
                    detached["_oms08_dialogue_entry"] = entry

                self._hri_detached_close = detached

        # --------------------------------------------------
        # 4. DIRECTIONAL TURN OWNERSHIP RELEASE
        # --------------------------------------------------

        old_interaction = str(
            self.active_interaction_id or ""
        )

        for key in list(self.mode_d_hri_turns):
            if key[0] == old_interaction:
                self.mode_d_hri_turns.pop(key, None)

        # --------------------------------------------------
        # 5. HRI CLOSURE CONTEXT RELEASE
        # --------------------------------------------------

        self.mode_d_hri_owner = None
        self.pending_hri_close = None
        self.hri_close_fault_reported = False
        self._hri_retry_after_close = None

        # --------------------------------------------------
        # 6. ACTIVE DIALOGUE CONTEXT RELEASE
        # --------------------------------------------------

        self.pending_dialogue_request_id = ""
        self.pending_dialogue_scope = None
        self.active_interaction_id = ""
        self.active_dialogue_request_type = ""

        # --------------------------------------------------
        # 7. DIALOGUE SUPERVISION RELEASE
        # --------------------------------------------------

        self.dialogue_started_at = None
        self.waiting_for_human_initiative = False

        # --------------------------------------------------
        # 8. AUDIO RECOVERY CONTEXT RELEASE
        # --------------------------------------------------

        self.dialogue_audio_recovery_pending = False
        self.audio_recovery_interaction_id = ""
        self.audio_recovery_request_id = ""

    # --------------------------------------------------
    # HRI DIALOGUE CONTROL RESULT CALLBACK
    # --------------------------------------------------

    def _hri_dialogue_control_result_callback(self, msg):
        """Process HRI closure and report terminal negotiation outcomes."""

        # --------------------------------------------------
        # 1. TERMINAL REPORT CONTEXT
        # --------------------------------------------------

        refusal_entry = self._closed_refusal_report_context(msg)

        agreement_entry = (
            self._closed_simple_agreement_report_context(msg)
        )

        # --------------------------------------------------
        # 2. HRI CLOSURE PROCESSING
        # --------------------------------------------------

        result = self._process_hri_dialogue_control_result(msg)

        # --------------------------------------------------
        # 3. OMS-08 TERMINAL REPORTING
        # --------------------------------------------------

        if refusal_entry is not None:
            self._report_closed_refusal(refusal_entry)

        elif agreement_entry is not None:
            self._report_closed_simple_agreement(agreement_entry)

        return result

    # --------------------------------------------------
    # TERMINAL HRI CONFIRMATION EVIDENCE
    # --------------------------------------------------

    def _record_terminal_hri_confirmation(self, data, status):
        """Record exact CLOSED evidence without changing HRI policy."""

        cleanup = self._terminal_cleanup

        if cleanup is None or status != "CLOSED":
            return

        key = tuple(
            data.get(field)
            for field in (
                "close_id",
                "interaction_id",
                "request_id",
            )
        )

        if not all(key):
            return

        fields = (
            "hri_pending_key",
            "hri_detached_key",
        )

        known = tuple(
            cleanup.get(field)
            for field in fields
        )

        if key not in known:

            # Bind a late CLOSE only to the original captured turn.
            if key[1:] != cleanup.get("hri_turn_key"):
                return

            if any(
                k is not None and k[1:] == key[1:]
                for k in known
            ):
                return

            for field, transaction in (
                (
                    "hri_pending_key",
                    self.pending_hri_close,
                ),
                (
                    "hri_detached_key",
                    getattr(self, "_hri_detached_close", None),
                ),
            ):
                if (
                    cleanup.get(field) is None
                    and self._matches_hri_close_result(
                        data,
                        transaction,
                    )
                ):
                    cleanup[field] = key
                    break
            else:
                return

        # Keep the original identities; record evidence separately.
        cleanup.setdefault(
            "hri_closed_keys",
            set(),
        ).add(key)

    # --------------------------------------------------
    # HRI DIALOGUE CONTROL RESULT DISPATCH
    # --------------------------------------------------

    def _process_hri_dialogue_control_result(self, msg):
        """Dispatch an HRI closure result to its current transaction owner."""

        # --------------------------------------------------
        # 1. MESSAGE VALIDATION
        # --------------------------------------------------

        data = self._json(msg, "hri_manager")

        if not data:
            return

        raw_status = str(data.get("status") or "").upper()
        status = raw_status.strip()

        pending = self.pending_hri_close

        # Preserve terminal HRI confirmation evidence.
        self._record_terminal_hri_confirmation(data, status)

        # Reconcile terminal HRI ownership without restarting social policy.
        if self._terminal_hri_cleanup_active():
            detached = getattr(self, "_hri_detached_close", None)

            if self._matches_hri_close_result(data, pending):
                if status == "CLOSED":
                    self._detach_hri_turn(confirmed_closed=True)
                elif status == "TERMINATION_UNCONFIRMED":
                    self.hri_close_fault_reported = True

            elif self._matches_hri_close_result(data, detached):
                if status == "CLOSED":
                    self._confirm_fallback_hri_closed(detached)
                    self._hri_detached_close = None

            return

        # --------------------------------------------------
        # 2. DIRECTIONAL FINALIZATION
        # --------------------------------------------------

        finalization = getattr(
            self,
            "_directional_finalization",
            None,
        )

        if (
            finalization is not None
            and finalization.get("phase") == "CLOSING_HRI"
        ):
            self._process_directional_finalization_close(
                data,
                status,
                pending,
                finalization,
            )
            return

        # --------------------------------------------------
        # 3. NEXT DIRECTIONAL STAGE
        # --------------------------------------------------

        next_stage = getattr(
            self,
            "_directional_next_stage",
            None,
        )

        if next_stage is not None:
            self._process_directional_next_stage_close(
                data,
                raw_status,
                pending,
                next_stage,
            )
            return

        # --------------------------------------------------
        # 4. DETACHED HRI TRANSACTION
        # --------------------------------------------------

        detached = getattr(
            self,
            "_hri_detached_close",
            None,
        )

        if self._matches_hri_close_result(data, detached):
            self._process_detached_hri_close(
                status,
                detached,
            )
            return

        # --------------------------------------------------
        # 5. REGULAR HRI TRANSACTION
        # --------------------------------------------------

        if self._matches_hri_close_result(data, pending):
            self._process_regular_hri_close(
                status,
                pending,
            )

    # --------------------------------------------------
    # HRI CLOSURE TRANSACTION VALIDATION
    # --------------------------------------------------

    @staticmethod
    def _matches_hri_close_result(data, transaction):
        """Validate the exact nonempty HRI closure identifiers."""

        if transaction is None:
            return False

        return all(
            transaction.get(key)
            and data.get(key) == transaction.get(key)
            for key in (
                "close_id",
                "interaction_id",
                "request_id",
            )
        )

    # --------------------------------------------------
    # DIRECTIONAL FINALIZATION CLOSURE
    # --------------------------------------------------

    def _process_directional_finalization_close(
        self,
        data,
        status,
        pending,
        finalization,
    ):
        """Process closure of the final directional confirmation turn."""

        # --------------------------------------------------
        # 1. TRANSACTION VALIDATION
        # --------------------------------------------------

        if not self._matches_hri_close_result(data, pending):
            return

        if (
            pending["interaction_id"]
                != finalization["interaction_id"]
            or pending["request_id"]
                != finalization["request_id"]
        ):
            return

        # --------------------------------------------------
        # 2. HRI CLOSURE CONFIRMATION
        # --------------------------------------------------

        if status != "CLOSED":
            self._publish_wait(
                "DIRECTIONAL_HRI_CLOSURE_UNCONFIRMED"
            )

            finalization["phase"] = "FAILED"
            return

        # --------------------------------------------------
        # 3. SOCIAL SCOPE VALIDATION
        # --------------------------------------------------

        if self._social_scope_key() != finalization["scope"]:
            finalization["phase"] = "FAILED"

            self._publish_wait(
                "DIRECTIONAL_SOCIAL_SCOPE_CHANGED"
            )
            return

        # --------------------------------------------------
        # 4. FINAL HRI TRANSACTION CLOSURE
        # --------------------------------------------------

        self._detach_hri_turn(
            confirmed_closed=True
        )

        finalization["phase"] = "READY_TO_ANNOUNCE"

        # --------------------------------------------------
        # 5. DIRECTIONAL FINAL ANNOUNCEMENT
        # --------------------------------------------------

        self._publish_directional_final_announcement()

    # --------------------------------------------------
    # NEXT DIRECTIONAL STAGE CLOSURE
    # --------------------------------------------------

    def _process_directional_next_stage_close(
        self,
        data,
        status,
        pending,
        next_stage,
    ):
        """Close the current HRI turn before opening the next one."""

        # --------------------------------------------------
        # 1. TRANSACTION VALIDATION
        # --------------------------------------------------

        if not self._matches_hri_close_result(data, pending):
            return

        # --------------------------------------------------
        # 2. HRI CLOSURE CONFIRMATION
        # --------------------------------------------------

        if status != "CLOSED":
            self._directional_next_stage = None

            self._begin_autonomous_readaptation_announcement(
                "HRI_CLOSE_UNCONFIRMED"
            )
            return

        # --------------------------------------------------
        # 3. DIRECTIONAL CONTEXT VALIDATION
        # --------------------------------------------------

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

        # --------------------------------------------------
        # 4. PREVIOUS HRI TURN CLOSURE
        # --------------------------------------------------

        self._detach_hri_turn(
            confirmed_closed=True
        )

        # Preserve the interaction across sequential turns.
        self.active_interaction_id = interaction_id

        self._directional_next_stage = None

        # --------------------------------------------------
        # 5. NEXT DIRECTIONAL DIALOGUE TURN
        # --------------------------------------------------

        if not self._request_directional_dialogue_turn(
            next_stage
        ):
            self._begin_autonomous_readaptation_announcement(
                "HRI_TURN_UNAVAILABLE"
            )

    # --------------------------------------------------
    # DETACHED HRI TRANSACTION CLOSURE
    # --------------------------------------------------

    def _process_detached_hri_close(
        self,
        status,
        detached,
    ):
        """Process confirmed closure of a detached HRI transaction."""

        # --------------------------------------------------
        # 1. HRI CLOSURE CONFIRMATION
        # --------------------------------------------------

        if status != "CLOSED":
            return

        # --------------------------------------------------
        # 2. DETACHED TRANSACTION RELEASE
        # --------------------------------------------------

        self._hri_detached_close = None

        # --------------------------------------------------
        # 3. OMS-08 FALLBACK CLOSURE EVIDENCE
        # --------------------------------------------------

        self._confirm_fallback_hri_closed(detached)

        # --------------------------------------------------
        # 4. AUTONOMOUS READAPTATION ANNOUNCEMENT
        # --------------------------------------------------

        self._try_silence_announcement()

    # --------------------------------------------------
    # REGULAR HRI TRANSACTION CLOSURE
    # --------------------------------------------------

    def _process_regular_hri_close(
        self,
        status,
        pending,
    ):
        """Process ordinary HRI closure, recovery and social resolution."""

        # --------------------------------------------------
        # 1. RECOVERY CONTEXT
        # --------------------------------------------------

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

        # --------------------------------------------------
        # 2. HUMAN DECISION CONTEXT
        # --------------------------------------------------

        outcome = self.dialogue_outcome
        direction = self.confirmed_human_direction

        permission = bool(
            outcome == "ALLOW_CONFIRMED"
            and self._permission_applies_to_current_episode()
        )

        # --------------------------------------------------
        # 3. CONFIRMED PERMISSION PRESERVATION
        # --------------------------------------------------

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

        # --------------------------------------------------
        # 4. UNCONFIRMED HRI TERMINATION
        # --------------------------------------------------

        if status == "TERMINATION_UNCONFIRMED":

            self._process_unconfirmed_hri_termination(
                outcome,
                direction,
                permission,
            )
            return

        # --------------------------------------------------
        # 5. CONFIRMED HRI CLOSURE
        # --------------------------------------------------

        if status != "CLOSED":
            return

        self._detach_hri_turn(
            confirmed_closed=True
        )

        # --------------------------------------------------
        # 6. PENDING DIALOGUE RETRY
        # --------------------------------------------------

        if retry_matches:
            self._process_hri_retry_after_close(
                recovery
            )
            return

        # --------------------------------------------------
        # 7. CONFIRMED SOCIAL RESOLUTION
        # --------------------------------------------------

        self._process_confirmed_hri_resolution(
            outcome,
            direction,
            permission,
        )

    # --------------------------------------------------
    # UNCONFIRMED HRI TERMINATION
    # --------------------------------------------------

    def _process_unconfirmed_hri_termination(
        self,
        outcome,
        direction,
        permission,
    ):
        """Preserve the existing policy after unconfirmed termination."""

        # --------------------------------------------------
        # 1. HRI TRANSACTION DETACHMENT
        # --------------------------------------------------

        self._detach_hri_turn()

        # --------------------------------------------------
        # 2. EXISTING RESOLUTION POLICY
        # --------------------------------------------------

        if outcome == "DENY_CONFIRMED":
            self._hold_after_denial()

        elif permission:
            self._release_navigation(direction)

        else:
            self._begin_autonomous_readaptation_announcement(
                "HRI_CLOSE_UNCONFIRMED"
            )

    # --------------------------------------------------
    # CONFIRMED HRI SOCIAL RESOLUTION
    # --------------------------------------------------

    def _process_confirmed_hri_resolution(
        self,
        outcome,
        direction,
        permission,
    ):
        """Dispatch the existing resolution after confirmed HRI closure."""

        # --------------------------------------------------
        # 1. CONFIRMED HUMAN REFUSAL
        # --------------------------------------------------

        if outcome == "DENY_CONFIRMED":
            self._hold_after_denial()

        # --------------------------------------------------
        # 2. CONFIRMED HUMAN PERMISSION
        # --------------------------------------------------

        elif permission:
            self._release_navigation(direction)

        # --------------------------------------------------
        # 3. UNRESOLVED SOCIAL EPISODE
        # --------------------------------------------------

        elif self._scope and not self._released:
            self._begin_autonomous_readaptation_announcement(
                "HRI_CLOSED_WITHOUT_RESOLUTION"
            )

    # --------------------------------------------------
    # HRI DIALOGUE RETRY AFTER CLOSURE
    # --------------------------------------------------

    def _process_hri_retry_after_close(self, recovery):
        """Resume a pending retry within its original social context."""

        # --------------------------------------------------
        # 1. RECOVERY CONTEXT VALIDATION
        # --------------------------------------------------

        if (
            recovery["goal"] != self.active_navigation_goal_id
            or recovery["scope"] != self._scope
            or self._released
            or self.pending_terminal_stop is not None
        ):
            return

        # --------------------------------------------------
        # 2. DIALOGUE CONTEXT RESTORATION
        # --------------------------------------------------

        self.active_dialogue_request_type = (
            recovery["request_type"]
        )

        self.dialogue_outcome = "PENDING"

        # --------------------------------------------------
        # 3. DIALOGUE RETRY DISPATCH
        # --------------------------------------------------

        if recovery["initiative"]:
            self._request_passage_clarification()

        else:
            self._retry_active_dialogue_request(
                retry_reason=recovery.get("retry_reason"),
            )

    # --------------------------------------------------
    # HRI DIALOGUE CONTROL RESULT COMPATIBILITY
    # --------------------------------------------------

    def _on_hri_dialogue_control_result(self, msg):
        """Support the existing alternative callback interface."""

        return self._hri_dialogue_control_result_callback(msg)
    
    def _closed_refusal_report_context(self, msg):
        """
        Identify an exact terminal refusal closure for OMS-08.

        Capture the completion context before the existing
        HRI processing clears its transaction identifiers.

        Intermediate dialogue closures are not terminal
        negotiation outcomes.

        This method does not modify the social decision,
        refusal transaction or navigation state.
        """
        if not self._coordination_enabled:
            return None

        entry = self._coordinated_dialogue_entry
        tx = self._refusal_transaction
        pending = self.pending_hri_close

        # ==================================================
        # REFUSAL — CURRENT TRANSACTION OWNERSHIP
        # ==================================================

        if (
            entry is None
            or tx is None
            or pending is None
            or not self._scope
            or self._denied_scope != self._scope
            or self.dialogue_outcome != "DENY_CONFIRMED"
            or self.confirmed_human_intent != "DENY_PASSAGE"
            or self.pending_terminal_stop is not None
            or self._released
            or self._hri_retry_after_close is not None
            or getattr(
                self,
                "_directional_next_stage",
                None,
            ) is not None
            or getattr(
                self,
                "_hri_detached_close",
                None,
            ) is not None
        ):
            return None

        finalization = getattr(
            self,
            "_directional_finalization",
            None,
        )

        if (
            isinstance(finalization, dict)
            and finalization.get("phase") == "CLOSING_HRI"
        ):
            return None

        # ==================================================
        # OMS-08 — EXACT NEGOTIATION IDENTITY
        # ==================================================

        goal, epoch, scope, context = entry

        if (
            goal != self.active_navigation_goal_id
            or epoch != self._goal_epoch
            or scope != self._scope
            or tx.get("goal") != goal
            or tx.get("scope") != scope
            or context is None
            or context
                != self._mode_coordination.dialogue_completion_context()
            or self.pending_dialogue_scope != scope
            or not self.active_interaction_id
            or not self.pending_dialogue_request_id
            or pending.get("interaction_id")
                != self.active_interaction_id
            or pending.get("request_id")
                != self.pending_dialogue_request_id
            or not pending.get("close_id")
        ):
            return None

        # ==================================================
        # HRI — EXACT CONFIRMED CLOSURE
        # ==================================================

        data = self._json(msg, "hri_manager")

        if (
            not data
            or str(
                data.get("status") or ""
            ).strip().upper() != "CLOSED"
            or any(
                data.get(field) != pending.get(field)
                for field in (
                    "close_id",
                    "interaction_id",
                    "request_id",
                )
            )
        ):
            return None

        return entry

    def _closed_refusal_report_context(self, msg):
        """
        Identify an exact terminal refusal closure for OMS-08.

        Capture the completion context before the existing
        HRI processing clears its transaction identifiers.

        Intermediate dialogue closures are not terminal
        negotiation outcomes.

        This method does not modify the social decision,
        refusal transaction or navigation state.
        """
        if not self._coordination_enabled:
            return None

        entry = self._coordinated_dialogue_entry
        tx = self._refusal_transaction
        pending = self.pending_hri_close

        # ==================================================
        # REFUSAL — CURRENT TRANSACTION OWNERSHIP
        # ==================================================

        if (
            entry is None
            or tx is None
            or pending is None
            or not self._scope
            or self._denied_scope != self._scope
            or self.dialogue_outcome != "DENY_CONFIRMED"
            or self.confirmed_human_intent != "DENY_PASSAGE"
            or self.pending_terminal_stop is not None
            or self._released
            or self._hri_retry_after_close is not None
            or getattr(
                self,
                "_directional_next_stage",
                None,
            ) is not None
            or getattr(
                self,
                "_hri_detached_close",
                None,
            ) is not None
        ):
            return None

        finalization = getattr(
            self,
            "_directional_finalization",
            None,
        )

        if (
            isinstance(finalization, dict)
            and finalization.get("phase") == "CLOSING_HRI"
        ):
            return None

        # ==================================================
        # OMS-08 — EXACT NEGOTIATION IDENTITY
        # ==================================================

        goal, epoch, scope, context = entry

        if (
            goal != self.active_navigation_goal_id
            or epoch != self._goal_epoch
            or scope != self._scope
            or tx.get("goal") != goal
            or tx.get("scope") != scope
            or context is None
            or context
                != self._mode_coordination.dialogue_completion_context()
            or self.pending_dialogue_scope != scope
            or not self.active_interaction_id
            or not self.pending_dialogue_request_id
            or pending.get("interaction_id")
                != self.active_interaction_id
            or pending.get("request_id")
                != self.pending_dialogue_request_id
            or not pending.get("close_id")
        ):
            return None

        # ==================================================
        # HRI — EXACT CONFIRMED CLOSURE
        # ==================================================

        data = self._json(msg, "hri_manager")

        if (
            not data
            or str(
                data.get("status") or ""
            ).strip().upper() != "CLOSED"
            or any(
                data.get(field) != pending.get(field)
                for field in (
                    "close_id",
                    "interaction_id",
                    "request_id",
                )
            )
        ):
            return None

        return entry

    def _report_closed_refusal(self, entry):
        """
        Report a confirmed refusal after ordinary HRI
        closure processing has completed.

        Preserve the refusal transaction and its deadline.
        Preserve the public navigation goal and WAIT state.

        OMS-08 publication does not authorize movement.
        """
        goal, epoch, scope, context = entry

        tx = self._refusal_transaction

        # ==================================================
        # COMMON — REVALIDATE THE ORIGINAL SOCIAL CONTEXT
        # ==================================================

        if (
            not self._coordination_enabled
            or entry != self._coordinated_dialogue_entry
            or (goal, epoch, scope) != (
                self.active_navigation_goal_id,
                self._goal_epoch,
                self._scope,
            )
            or tx is None
            or tx.get("goal") != goal
            or tx.get("scope") != scope
            or self._denied_scope != scope
            or self.dialogue_outcome != "DENY_CONFIRMED"
            or self.confirmed_human_intent != "DENY_PASSAGE"
            or self.pending_terminal_stop is not None
            or self._released
        ):
            return False

        # ==================================================
        # HRI — VERIFY COMPLETED TRANSACTION CLEANUP
        # ==================================================

        if (
            self.pending_hri_close is not None
            or self.pending_dialogue_request_id
            or self.active_interaction_id
            or self.dialogue_audio_recovery_pending
            or getattr(
                self,
                "_hri_detached_close",
                None,
            ) is not None
        ):
            return False

        # ==================================================
        # OMS-08 — REPORT TERMINAL REFUSAL
        # ==================================================

        session_id, encounter_id, revision, request_id = context


        return self._mode_coordination.publish_dialogue_finished(
            context=context,
            outcome="REFUSAL",
            dialogue_still_required=False,
            resolution_mode="C",
        )
    
    # --------------------------------------------------
    # HRI DIALOGUE CONTROL RESULT — OMS-08 DISPATCH
    # --------------------------------------------------

    def _hri_dialogue_control_result_callback(self, msg):
        
        """
        Process the existing HRI closure policy and report
        applicable terminal negotiation outcomes.

        Supported OMS-08 outcomes:
            - confirmed refusal;
            - confirmed non-directional agreement.

        Preserve intermediate dialogue turns, directional
        finalization and existing adaptation ownership.

        Do not independently authorize navigation.
        """

        # ==================================================
        # OMS-08 — CAPTURE BEFORE HRI CLEANUP
        # ==================================================

        refusal_entry = self._closed_refusal_report_context(
            msg
        )

        agreement_entry = (
            self._closed_simple_agreement_report_context(
                msg
            )
        )

        # ==================================================
        # HRI — EXISTING TRANSACTION PROCESSING
        # ==================================================

        result = self._process_hri_dialogue_control_result(
            msg
        )

        # ==================================================
        # OMS-08 — TERMINAL OUTCOME DISPATCH
        # ==================================================

        if refusal_entry is not None:
            self._report_closed_refusal(
                refusal_entry
            )

        elif agreement_entry is not None:
            self._report_closed_simple_agreement(
                agreement_entry
            )

        return result
            
    # --------------------------------------------------
    # ON HRI DIALOGUE CONTROL RESULT
    # --------------------------------------------------

    def _on_hri_dialogue_control_result(self, msg):
        """Support the modular alternative callback name."""
        return self._hri_dialogue_control_result_callback(msg)

    # --------------------------------------------------
    # TERMINAL HRI OWNERSHIP
    # --------------------------------------------------

    def _terminal_hri_cleanup_active(self):
        """Recognize terminal HRI ownership independently of stop cause."""

        if self.pending_terminal_stop is not None:
            return True

        if self.active_navigation_goal_id:
            return False

        cleanup = self._terminal_cleanup

        return bool(
            self.social_resolution_aborted
            or (
                cleanup is not None
                and cleanup.get("public_terminal_seen") is True
                and cleanup["goal_key"][1] == self._goal_epoch
            )
        )
    
    # --------------------------------------------------
    # TERMINAL HRI CLEANUP SUPERVISION
    # --------------------------------------------------

    def _watch_terminal_hri_cleanup(self, now):
        """Supervise only HRI closure owned by the terminal context."""

        terminal = self.pending_terminal_stop
        cleanup = self._terminal_cleanup
        goal_id = self.active_navigation_goal_id

        # --------------------------------------------------
        # 1. TERMINAL CONTEXT
        # --------------------------------------------------

        if terminal is not None:
            if not goal_id or terminal["goal_id"] != goal_id:
                return

            after_public = False

        elif (
            cleanup is not None
            and not goal_id
            and cleanup.get("public_terminal_seen") is True
            and cleanup["goal_key"][1] == self._goal_epoch
        ):
            after_public = True

        else:
            return

        # --------------------------------------------------
        # 2. CURRENT HRI OWNERSHIP
        # --------------------------------------------------

        pending = self.pending_hri_close

        detached = getattr(
            self,
            "_hri_detached_close",
            None,
        )

        turn = (
            str(
                self.audio_recovery_interaction_id
                or self.active_interaction_id
                or ""
            ).strip(),
            str(
                self.audio_recovery_request_id
                or self.pending_dialogue_request_id
                or ""
            ).strip(),
        )

        def close_key(transaction):
            if transaction is None:
                return None

            return tuple(
                transaction.get(field)
                for field in (
                    "close_id",
                    "interaction_id",
                    "request_id",
                )
            )

        # --------------------------------------------------
        # 3. CAPTURED TERMINAL OWNERSHIP
        # --------------------------------------------------

        known = set()

        if after_public:
            known = {
                key
                for key in (
                    cleanup.get("hri_pending_key"),
                    cleanup.get("hri_detached_key"),
                )
                if key is not None
            }

            captured_turn = cleanup["hri_turn_key"]

            for transaction in (pending, detached):
                if transaction is None:
                    continue

                key = close_key(transaction)

                late = (
                    key[1:] == captured_turn
                    and not any(
                        k[1:] == captured_turn
                        for k in known
                    )
                )

                if not all(key) or (
                    key not in known and not late
                ):
                    return

            if turn != captured_turn:
                turn = ("", "")

        # --------------------------------------------------
        # 4. MISSING CLOSURE TRANSACTION
        # --------------------------------------------------

        represented = known | {
            key
            for key in (
                close_key(pending),
                close_key(detached),
            )
            if key is not None
        }

        if (
            pending is None
            and all(turn)
            and not any(
                key[1:] == turn
                for key in represented
            )
        ):
            self._request_hri_close("TERMINAL_STOP")

        # --------------------------------------------------
        # 5. EXISTING HRI SUPERVISION
        # --------------------------------------------------

        self._watch_hri_close(now)
        
    # --------------------------------------------------
    # WATCH HRI CLOSE
    # --------------------------------------------------

    def _watch_hri_close(self, now):
        """Bound HRI recovery while preserving the current policy."""
        pending = self.pending_hri_close
        terminal_cleanup = self._terminal_hri_cleanup_active()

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
            not terminal_cleanup
            and announcement_id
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

                if terminal_cleanup:
                    # Preserve unconfirmed terminal ownership.
                    if not self.hri_close_fault_reported:
                        self.hri_close_fault_reported = True

                        self.get_logger().error(
                            "[HRI CLOSE] Unconfirmed during "
                            "terminal cleanup."
                        )

                else:
                    # Preserve the existing non-terminal policy.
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
                        self._release_navigation(direction)

                    else:
                        self._begin_autonomous_readaptation_announcement(
                            "HRI_CLOSE_TIMEOUT"
                        )

            # Preserve ordinary transaction priority.
            # During terminal cleanup, also supervise detached closure.
            if not terminal_cleanup:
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

            # --------------------------------------------------
            # DETACHED HRI CLOSURE TIMEOUT
            # --------------------------------------------------

            if now - detached["requested_at"] >= 10.0:
                if terminal_cleanup:
                    self._record_fallback_hri_close_failure(detached)
                    self.get_logger().warning(
                        "[HRI CLOSE] Detached closure unconfirmed "
                        "during terminal cleanup.",
                        throttle_duration_sec=5.0,
                    )
                    return

                self.get_logger().warning(
                    "[HRI CLOSE] Unconfirmed detached audio; "
                    "route planning remains independent."
                )

                # Preserve the terminal technical failure.
                self._record_fallback_hri_close_failure(
                    detached
                )

                # Preserve the existing recovery policy.
                self._hri_detached_close = None

                self._try_silence_announcement()

        if (
            not self._scope
            or self._released
            or self._denied_scope
            or terminal_cleanup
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
            
    # --------------------------------------------------
    # OMS-08 — SIMPLE AGREEMENT CONTEXT
    # --------------------------------------------------

    def _closed_simple_agreement_report_context(self, msg):
        """
        Identify the exact HRI closure of a confirmed
        agreement without a directional constraint.

        Capture the OMS-08 context before HRI cleanup.

        Exclude intermediate dialogue turns, directional
        finalization, explicit refusal and adaptation.

        This method does not authorize navigation.
        """
        if not self._coordination_enabled:
            return None

        entry = self._coordinated_dialogue_entry
        pending = self.pending_hri_close

        # ==================================================
        # COMMON — SOCIAL AGREEMENT ADMISSION
        # ==================================================

        if (
            entry is None
            or pending is None
            or not self._scope
            or self._released
            or self._denied_scope
            or self._refusal_transaction is not None
            or self._adaptation is not None
            or self.pending_terminal_stop is not None
        ):
            return None

        # ==================================================
        # AGREEMENT — CONFIRMED NON-DIRECTIONAL PERMISSION
        # ==================================================

        if (
            self.dialogue_outcome != "ALLOW_CONFIRMED"
            or self.confirmed_human_intent != "ALLOW_PASSAGE"
            or self.confirmed_human_direction != "NONE"
            or not self._permission_applies_to_current_episode()
        ):
            return None

        # ==================================================
        # HRI — EXCLUDE INTERMEDIATE TRANSACTIONS
        # ==================================================

        if (
            self._hri_retry_after_close is not None
            or getattr(
                self,
                "_directional_next_stage",
                None,
            ) is not None
            or getattr(
                self,
                "_directional_finalization",
                None,
            ) is not None
            or getattr(
                self,
                "_hri_detached_close",
                None,
            ) is not None
        ):
            return None

        # ==================================================
        # OMS-08 — EXACT NEGOTIATION IDENTITY
        # ==================================================

        goal, epoch, scope, context = entry

        if (
            goal != self.active_navigation_goal_id
            or epoch != self._goal_epoch
            or scope != self._scope
            or context is None
            or context
                != self._mode_coordination.dialogue_completion_context()
        ):
            return None

        # ==================================================
        # HRI — EXACT CURRENT TURN IDENTITY
        # ==================================================

        if (
            self.pending_dialogue_scope != scope
            or not self.active_interaction_id
            or not self.pending_dialogue_request_id
            or not pending.get("close_id")
            or pending.get("interaction_id")
                != self.active_interaction_id
            or pending.get("request_id")
                != self.pending_dialogue_request_id
        ):
            return None

        # ==================================================
        # HRI — CONFIRMED CLOSURE RESULT
        # ==================================================

        data = self._json(msg, "hri_manager")

        if (
            not data
            or str(
                data.get("status") or ""
            ).strip().upper() != "CLOSED"
            or any(
                data.get(field) != pending.get(field)
                for field in (
                    "close_id",
                    "interaction_id",
                    "request_id",
                )
            )
        ):
            return None

        return entry

    
    # --------------------------------------------------
    # OMS-08 — REPORT SIMPLE AGREEMENT
    # --------------------------------------------------

    def _report_closed_simple_agreement(self, entry):
        """
        Report a confirmed non-directional agreement
        after ordinary HRI closure processing.

        Preserve the recorded human permission and the
        existing autonomous navigation handoff.

        Negotiation completion is independent of
        navigation execution confirmation.
        """
        if entry is None:
            return False

        goal, epoch, scope, context = entry

        # ==================================================
        # COMMON — REVALIDATE THE ORIGINAL SOCIAL CONTEXT
        # ==================================================

        if (
            not self._coordination_enabled
            or entry != self._coordinated_dialogue_entry
            or (goal, epoch, scope) != (
                self.active_navigation_goal_id,
                self._goal_epoch,
                self._scope,
            )
            or context
                != self._mode_coordination.dialogue_completion_context()
            or self._denied_scope
            or self._refusal_transaction is not None
            or self._adaptation is not None
            or self.pending_terminal_stop is not None
        ):
            return False

        # ==================================================
        # AGREEMENT — PRESERVE CONFIRMED HUMAN PERMISSION
        # ==================================================

        if (
            self.dialogue_outcome != "ALLOW_CONFIRMED"
            or self.confirmed_human_intent != "ALLOW_PASSAGE"
            or self.confirmed_human_direction != "NONE"
            or not self._permission_applies_to_current_episode()
        ):
            return False

        # ==================================================
        # HRI — VERIFY COMPLETED TRANSACTION CLEANUP
        # ==================================================

        if (
            self.pending_hri_close is not None
            or self.pending_dialogue_request_id
            or self.active_interaction_id
            or self.dialogue_audio_recovery_pending
            or getattr(
                self,
                "_hri_detached_close",
                None,
            ) is not None
            or self._hri_retry_after_close is not None
            or getattr(
                self,
                "_directional_next_stage",
                None,
            ) is not None
            or getattr(
                self,
                "_directional_finalization",
                None,
            ) is not None
        ):
            return False

        # ==================================================
        # OMS-08 — REPORT TERMINAL AGREEMENT
        # ==================================================

        return self._mode_coordination.publish_dialogue_finished(
            context=context,
            outcome="AGREEMENT",
            dialogue_still_required=False,
            resolution_mode="C",
        )

    

    