"""Manage explicit human refusal policies for configuration N-D.

Purpose:
    Preserve the public navigation goal when the human explicitly
    refuses passage.

    Maintain the robot in WAIT and coordinate the refusal
    transaction before restarting social dialogue.

    Elapsed waiting time never constitutes human consent.

Workflow:
    Detect a reliable explicit negative response.

    Invalidate the previous passage permission and preserve
    the active navigation goal.

    Establish the refusal WAIT transaction and publish
    an informational acknowledgement.

    Monitor the refusal deadline without authorizing navigation.

    Restart dialogue only after the existing physical stop,
    HRI closure and directional revocation conditions are satisfied.

Flow:
    ┌──────────────────────────────────────────────────────────┐
    │                       dialogue.py                       │
    │                 Human negative response                 │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │             _handle_explicit_human_refusal()             │
    │                                                          │
    │          Validate utterance, intent and confidence       │
    └────────────────────────────┬─────────────────────────────┘
                                 │
                  ┌──────────────┴───────────────┐
                  ▼                              ▼
    ┌───────────────────────────┐ ┌────────────────────────────┐
    │      Invalid refusal      │ │      Explicit refusal      │
    │                           │ │                            │
    │       Return False        │ │       DENY_CONFIRMED       │
    └───────────────────────────┘ └──────────────┬─────────────┘
                                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                Invalidate passage consent               │
    │                Close the exact HRI turn                 │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                   _hold_after_denial()                  │
    │                                                          │
    │                       WAITING                           │
    │                     SOCIAL_DENIED                       │
    │                Preserve public goal G                  │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                Register refusal transaction             │
    │                  One owned WAIT deadline                │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                  _announce_refusal_wait()               │
    │                                                          │
    │                Informational acknowledgement            │
    │               Speech is not an execution gate           │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                _watch_refusal_transaction()              │
    │                                                          │
    │                  Monitor refusal deadline               │
    └────────────────────────────┬─────────────────────────────┘
                                 │
                  ┌──────────────┴───────────────┐
                  ▼                              ▼
    ┌───────────────────────────┐ ┌────────────────────────────┐
    │     Deadline pending      │ │      Deadline reached      │
    │                           │ │                            │
    │       Maintain WAIT       │ │    Verify prerequisites    │
    └───────────────────────────┘ └──────────────┬─────────────┘
                                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                  Restart prerequisites                  │
    │                                                          │
    │               Confirmed physical stop                   │
    │               No pending Gate transaction               │
    │               Exact HRI closure                         │
    │               Directional constraint revocation         │
    │               Valid social context                      │
    │               No competing adaptation owner            │
    └────────────────────────────┬─────────────────────────────┘
                                 │
                  ┌──────────────┴───────────────┐
                  ▼                              ▼
    ┌───────────────────────────┐ ┌────────────────────────────┐
    │    Prerequisite missing   │ │     All checks satisfied   │
    │                           │ │                            │
    │       Maintain WAIT       │ │  Consume refusal deadline  │
    └───────────────────────────┘ └──────────────┬─────────────┘
                                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │               Clear previous dialogue context           │
    │                                                          │
    │               Preserve public navigation goal           │
    │               Preserve physical stop evidence           │
    │               Do not restore previous consent           │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │             _start_human_initiative_window()            │
    │                       dialogue.py                       │
    │                                                          │
    │                  Fresh N-D negotiation                  │
    └──────────────────────────────────────────────────────────┘

Components:
    ModeDRefusalMixin
        Provides explicit refusal recognition, the base denial
        hold policy and the existing denied-dialogue restart.

    RefusalTransactionMixin
        Provides the final-node refusal transaction override,
        acknowledgement and existing refusal watchdogs.

Transaction ownership:
    Preserve the existing timer dispatch order.

    The active refusal transaction retains ownership while
    waiting for its deadline or restart prerequisites.

    Legacy restart mechanisms are preserved during extraction
    but must not be scheduled as competing refusal owners.

Integration:
    dialogue.py
        Routes explicit negative responses to the refusal policy.

    directional_confirmation.py
        Distinguishes perspective corrections from explicit refusal.

    directional_constraints.py
        Provides directional constraint revocation.

    communication/hri_transactions.py
        Provides exact HRI closure and transaction ownership.

    communication/announcements.py
        Provides shared announcement mechanisms.

    supervision/
        Coordinates watchdog scheduling and timer ownership.

    execution/stop_barrier.py
        Provides confirmed physical stop evidence.

    adaptation/
        Coordinates ownership of denied adaptation transactions.

Constraints:
    - Explicit refusal is not human silence.
    - Recognition failure is not automatically human refusal.
    - Technical audio failure is not human refusal.
    - Preserve the public navigation goal.
    - Preserve existing refusal deadline behavior.
    - Do not restart the deadline on duplicate refusal callbacks.
    - Do not interpret elapsed waiting time as consent.
    - Do not open competing HRI transactions.
    - Preserve exact directional revocation requirements.
    - Do not authorize navigation from the refusal watchdog.
    - Preserve the original method override hierarchy.
"""

import re
import time
import uuid

from g1_social_msgs.msg import ExplanationText

from g1_social_common import (
    STATE_WAITING,
    RefusalCommunication,
)


class ModeDRefusalMixin:
    """Provide the base explicit refusal and dialogue restart policy."""

    # --------------------------------------------------
    # HANDLE EXPLICIT HUMAN REFUSAL
    # --------------------------------------------------

    def _handle_explicit_human_refusal(self, msg):
        """
        Stop negotiation after an explicit, reliable human refusal.

        A rejected ASR interpretation is not automatically a refusal.
        The navigation goal is retained in WAIT.
        """
        import re

        intent = str(msg.intent or "").strip().upper()
        utterance = str(msg.utterance or "").strip().lower()
        confidence = float(msg.confidence)

        normalized = re.sub(
            r"[.!?¡¿,;:]+",
            " ",
            utterance,
        )
        normalized = " ".join(normalized.split())

        # Only a confirmed refusal in the current HRI turn can establish restrictions.
        no_questions = normalized in {
            "no don't ask me again", "no do not ask me again",
            "do not ask me again", "don't ask me again", "ne me redemandez plus",
            "no me lo vuelva a preguntar", "non ne me redemandez plus", "no no me lo vuelva a preguntar",
        }
        silent_detour = normalized in {
            "no please pass quietly", "non passez en silence", "no pase en silencio",
        }
        explicit_negative = no_questions or silent_detour or normalized in {
            "no",
            "nope",
            "no thanks",
            "no thank you",
            "non",
            "non merci",
            "no gracias",
            "you cannot pass",
            "you can't pass",
        }

        if not self._scope or (msg.person_id and msg.person_id != self._scope[4]):
            return False
        if not (
            explicit_negative
            and intent in {"REJECT", "DENY_PASSAGE"}
            and 0.5 <= confidence <= 1.0
        ):
            return False

        self.get_logger().info(
            "[HRI REFUSAL] Explicit human refusal | "
            f"utterance={utterance!r} | "
            f"confidence={confidence:.3f} | "
            "policy=KEEP_GOAL_IN_WAIT"
        )

        previous = getattr(self, "_refusal_communication", None)
        if previous is None or previous.scope != self._scope:
            previous = RefusalCommunication(self._scope)
        self._refusal_communication = previous.record(
            no_further_questions=no_questions, silent_detour_requested=silent_detour
        )

        self.dialogue_started_at = None
        self.dialogue_outcome = "DENY_CONFIRMED"

        self.confirmed_human_intent = "DENY_PASSAGE"
        self.confirmed_human_direction = "NONE"
        self.authorized_episode_key = None

        self._direction_semantic_ready = False
        self._directional_next_stage = None
        self._hri_retry_after_close = None

        self._clear_pending_human_preference()

        # Close the exact dialogue turn.
        # A failed closure must not trigger another permission question.
        if self.pending_hri_close is None:
            self._request_hri_close(
                "HUMAN_EXPLICIT_REFUSAL"
            )

        # Keep the active goal and prevent a new route search
        # within the refused social scope.
        self._hold_after_denial()

        return True

    # --------------------------------------------------
    # HOLD AFTER DENIAL
    # --------------------------------------------------

    def _hold_after_denial(self):
        """
        Confirmed human refusal:
        retain G in WAIT and start one 180-second timer.

        Repeated refusal callbacks must not restart the timer.
        """
        if not self._scope:
            return

        now = time.monotonic()
        goal = str(
            self.active_navigation_goal_id or ""
        )

        same_refusal = bool(
            getattr(self, "_denial_wait_started_at", None)
                is not None
            and getattr(self, "_denial_wait_goal", "")
                == goal
            and getattr(self, "_denial_wait_scope", None)
                == self._scope
        )

        if not same_refusal:
            self._denial_wait_started_at = now
            self._denial_wait_goal = goal
            self._denial_wait_scope = self._scope

            self.get_logger().info(
                "[SOCIAL DENIAL] Timer started | "
                f"goal={goal} | "
                "deadline_sec=180.0 | "
                "next=FRESH_DIALOGUE"
            )

        self._denied_scope = self._scope
        self._handled.add(self._scope)

        self._silence_pending = False
        self._released = False
        self._nav_phase = "SOCIAL_DENIED"

        self._transition_to(
            STATE_WAITING,
    RefusalCommunication,
            reason="HUMAN_DENIED_PASSAGE",
        )

        self._refusal_wait_id = self._publish_wait(
            "HUMAN_DENIED_PASSAGE"
        )

    # --------------------------------------------------
    # RESTART DENIED DIALOGUE
    # --------------------------------------------------

    def _restart_denied_dialogue(self):
        """
        Restart social dialogue after the refusal timeout.

        Preserve the public goal, the social scope and
        the already established physical stop.

        Do not authorize navigation.
        """
        if (
            not self.active_navigation_goal_id
            or not self._scope
            or self.pending_terminal_stop is not None
        ):
            return False

        if (
            not self.nav2_cancel_confirmed
            or not self._stopped()
            or self._control is not None
        ):
            return False

        # A previous HRI transaction must be completely
        # detached before a new one is created.
        if (
            self.pending_hri_close is not None
            or self.pending_dialogue_request_id
            or getattr(
                self,
                "_hri_detached_close",
                None,
            ) is not None
            or self.dialogue_audio_recovery_pending
        ):
            return False

        if not self._revoke_optional_directional_mask(
            "NEW_DIALOGUE_AFTER_DENIAL"
        ):
            return False

        goal = self.active_navigation_goal_id
        scope = self._scope

        # The old refusal applies only to the old
        # dialogue, not to the upcoming one.
        self._denied_scope = None
        self._handled.discard(scope)

        self.confirmed_human_intent = "UNKNOWN"
        self.confirmed_human_direction = "NONE"

        self.pending_human_intent = "UNKNOWN"
        self.pending_human_direction = "NONE"

        self.authorized_episode_key = None
        self._retained_same_person_consent = None

        self.dialogue_outcome = "NONE"
        self.dialogue_resolution_complete = False

        self.dialogue_retry_count = 0
        self.dialogue_speech_retry_count = 0
        self.dialogue_started_at = None

        self._direction_semantic_candidate = None
        self._direction_semantic_ready = False
        self._directional_finalization = None
        self._directional_announcement_complete = False

        self._hri_retry_after_close = None
        self._hri_retry_notice = "MISSED"

        self._episode_mode = "D"
        self._direction = "NONE"
        self._released = False
        self._nav_phase = "HELD"

        self._denial_wait_started_at = None
        self._denial_wait_goal = ""
        self._denial_wait_scope = None

        self._social_wait_started_at = None
        self._social_wait_goal_id = ""
        self._social_wait_timeout_triggered = False

        self.get_logger().info(
            "[SOCIAL DENIAL] Restarting negotiation | "
            f"goal={goal} | "
            f"scope={scope} | "
            "navigation_start=False"
        )

        self._start_human_initiative_window()

        return True



class RefusalTransactionMixin:
    """Preserve final-node refusal transaction ownership."""

    # --------------------------------------------------
    # HOLD AFTER DENIAL
    # --------------------------------------------------

    def _hold_after_denial(self):
        """
        Register an explicit human NO.

        Start exactly one deadline for this refusal.
        Keep the public goal G and the robot in WAIT.
        A spoken acknowledgement is informational.
        """


        goal = str(
            self.active_navigation_goal_id or ""
        ).strip()

        if not goal or not self._scope:
            return

        previous = self._refusal_transaction

        if (
            previous is not None
            and previous["goal"] == goal
            and previous["scope"] == self._scope
        ):
            return

        super()._hold_after_denial()
        duration = 180.0

        now = time.monotonic()

        self._refusal_transaction = {
            "goal": goal,
            "epoch": self._goal_epoch,
            "hold": self._refusal_wait_id,
            "communication": (
                self._refusal_communication
                if getattr(self, "_refusal_communication", None) is not None
                and self._refusal_communication.scope == self._scope
                else RefusalCommunication(self._scope)
            ),
            "encounter": self._current_coordinated_encounter_id() if self._coordination_enabled else "",
            "recovery_until": None,
            "scope": self._scope,
            "started_at": now,
            "deadline": now + duration,
            "duration": duration,
            "announced": False,
            "restarting": False,
        }

        self._released = False
        self._episode_mode = "D"
        self._nav_phase = "SOCIAL_DENIED"

        self.get_logger().info(
            "[REFUSAL] CONFIRMED | "
            f"goal={goal} | "
            f"duration={duration:.1f}s | "
            "next=ANNOUNCE_THEN_FRESH_DIALOGUE"
        )

        self._announce_refusal_wait()

    # --------------------------------------------------
    # ANNOUNCE REFUSAL WAIT
    # --------------------------------------------------

    def _announce_refusal_wait(self):
        """
        Acknowledge the NO and explain the configured WAIT.

        The result of speech synthesis is deliberately
        NOT an authorization gate and does not affect
        the refusal deadline.
        """
        import uuid

        tx = self._refusal_transaction

        if tx is None or tx["announced"]:
            return

        # Reserve before publishing to avoid duplicate speech.
        tx["announced"] = True

        duration = tx["duration"]

        if duration >= 60.0:
            minutes = duration / 60.0

            if minutes.is_integer():
                en_duration = (
                    f"{int(minutes)} minutes"
                )
                fr_duration = (
                    f"{int(minutes)} minutes"
                )
                es_duration = (
                    f"{int(minutes)} minutos"
                )
            else:
                seconds = int(round(duration))
                en_duration = f"{seconds} seconds"
                fr_duration = f"{seconds} secondes"
                es_duration = f"{seconds} segundos"
        else:
            seconds = int(round(duration))
            en_duration = f"{seconds} seconds"
            fr_duration = f"{seconds} secondes"
            es_duration = f"{seconds} segundos"

        texts = {
            "en": (
                "I understand your instruction. "
                f"I will wait and keep checking the passage. After {en_duration}, "
                "I may ask again if the passage is still blocked and you allow it."
            ),
            "fr": (
                "J'ai compris votre instruction. "
                f"Je vais attendre et observer le passage. Après {fr_duration}, "
                "je pourrai vous redemander le passage si nécessaire et si vous le permettez."
            ),
            "es": (
                "He entendido su instrucción. "
                f"Esperaré y observaré el paso. Después de {es_duration}, "
                "podré volver a preguntar si sigue siendo necesario y usted lo permite."
            ),
        }

        language = str(
            self.language or "en"
        ).strip().lower()

        if language not in texts:
            language = "en"

        msg = ExplanationText()

        msg.header.stamp = (
            self.get_clock().now().to_msg()
        )
        msg.context_stamp = msg.header.stamp

        msg.decision_id = (
            "REFUSAL_WAIT_" + uuid.uuid4().hex
        )

        msg.language = language
        if tx["communication"].no_further_questions:
            texts = {"en": "I understand. I will not ask again for this passage.",
                     "fr": "J’ai compris. Je ne vous redemanderai pas ce passage.",
                     "es": "Entendido. No volveré a pedirle este paso."}
        msg.text = texts[language]

        msg.fallback_language = "en"
        msg.fallback_text = texts["en"]

        msg.provider = "g1_robot_collaboration"
        msg.model = ""
        msg.used_fallback = False
        msg.used_cache = False

        msg.speech_kind = "DIALOGUE"

        msg.navigation_goal_id = tx["goal"]
        msg.navigation_state = self.navigation_state
        msg.navigation_active = False
        msg.social_conflict_active = True

        try:
            self.directional_announcement_pub.publish(
                msg
            )

        except Exception as exc:
            self.get_logger().error(
                "[REFUSAL] Acknowledgement publication failed | "
                f"error={exc} | "
                "wait_timer_continues=True"
            )

    # --------------------------------------------------
    # WATCH REFUSAL TRANSACTION
    # --------------------------------------------------
    @staticmethod
    def _select_post_refusal_action(
        *,
        deadline_reached: bool,
        initial_passage_clear: bool,
        lateral_detour_valid: bool,
        autonomous_search_exhausted: bool,
        same_person_still_blocks: bool,
        cooperation_can_free_passage: bool,
        renewed_dialogue_permitted: bool,
    ) -> str:
        """Select the next action for the current refused passage."""
        if initial_passage_clear:
            return "RESUME_INITIAL_ROUTE"

        if lateral_detour_valid:
            return "TAKE_LATERAL_DETOUR"

        if not deadline_reached:
            return "CONTINUE_OBSERVATION"

        if (
            autonomous_search_exhausted
            and same_person_still_blocks
            and cooperation_can_free_passage
            and renewed_dialogue_permitted
        ):
            return "REQUEST_RENEGOTIATION"

        return "ENTER_BOUNDED_ROUTE_RECOVERY"
    
    def _watch_refusal_transaction(self, now):
        """Own observation, bounded recovery and the single renewal of a refused passage."""
        tx = self._refusal_transaction
        if tx is None:
            return False
        if self.pending_terminal_stop is not None or tx["goal"] != self.active_navigation_goal_id:
            self._refusal_transaction = None
            return False

        self._evaluate_stop_barrier()
        self._watch_hri_close(now)
        self._watch_terminal_stop(now)
        if tx is not self._refusal_transaction or self.pending_terminal_stop is not None:
            return True

        due = now >= tx["deadline"]
        if tx.get("recovery_until") is not None and now >= tx["recovery_until"]:
            self._request_terminal_stop(reason="POST_REFUSAL_ROUTE_UNRESOLVED")
            return True

        matching = tx["scope"] == self._scope and tx["epoch"] == self._goal_epoch
        if (matching and self._coordination_enabled and tx.get("renewal_requested")
                and self._control is None and self.nav2_cancel_confirmed and self.stable_stop_confirmed
                and self._stopped() and not self.pending_hri_close and not self.pending_dialogue_request_id
                and not self.dialogue_audio_recovery_pending and not getattr(self, "_hri_detached_close", None)
                and self._current_coordinated_encounter_id() == tx["encounter"]
                and self._mode_coordination.take_dialogue_confirmation(tx["encounter"])):
            self._coordinated_dialogue_entry = (
                tx["goal"], self._goal_epoch, self._scope, self._mode_coordination.dialogue_completion_context())
            fresh, same, useful, allowed = self._post_refusal_evidence(tx)
            if fresh and same and useful and allowed:
                self._open_post_refusal_dialogue(tx)
            else:
                self._mode_coordination.publish_dialogue_finished(
                    context=self._coordinated_dialogue_entry[3], outcome="CANCELLED",
                    dialogue_still_required=False, resolution_mode="C")
            return True

        key = self._mode_c_resume_key() if matching else None
        stopped = bool(key and key.hold == tx["hold"] and self._control is None
                       and self.nav2_cancel_confirmed and self.stable_stop_confirmed
                       and self._stopped() and self.pending_hri_close is None
                       and not self.pending_dialogue_request_id
                       and not getattr(self, "active_interaction_id", "")
                       and not self.dialogue_audio_recovery_pending
                       and not getattr(self, "_hri_detached_close", None))
        if stopped and self._revoke_optional_directional_mask("POST_REFUSAL_ROUTE_REVIEW"):
            ready_mode = not self._coordination_enabled or (
                self._mode_coordination.state is not None
                and self._mode_coordination.state.mode == "N-C"
                and self._current_coordinated_encounter_id() == tx["encounter"])
            if ready_mode:
                initial = self._initial_path_ready(key)
                candidate = self._current_reviewed_detour()
                fresh, same, useful, allowed = self._post_refusal_evidence(tx)
                action = self._select_post_refusal_action(
                    deadline_reached=due, initial_passage_clear=initial and fresh,
                    lateral_detour_valid=candidate is not None and fresh,
                    autonomous_search_exhausted=self._detour_cycle_key == key
                    and self._detour_evaluation_result[0] == "EXHAUSTED",
                    same_person_still_blocks=same, cooperation_can_free_passage=useful,
                    renewed_dialogue_permitted=allowed)
                if action in {"RESUME_INITIAL_ROUTE", "TAKE_LATERAL_DETOUR"}:
                    chosen = candidate if action == "TAKE_LATERAL_DETOUR" else None
                    if self._submit_post_refusal_route(tx, key, chosen):
                        return True
                elif action == "REQUEST_RENEGOTIATION" and not tx.get("renewal_requested"):
                    if self._coordination_enabled:
                        tx["renewal_requested"] = self._request_coordinated_dialogue(
                            encounter_id=tx["encounter"], reason="POST_REFUSAL_RENEWAL",
                            human_blockage_confirmed=same, negotiation_can_free_passage=useful)
                    else:
                        self._open_post_refusal_dialogue(tx)
                        return True

        if due and tx.get("recovery_until") is None:
            tx["recovery_until"] = now + float(self.planning_reconciliation_timeout_sec)
            self.get_logger().warning("[REFUSAL] Unresolved passage; bounded route recovery started")
            if hasattr(self, "directional_announcement_pub") and not tx.get("renewal_requested"):
                self._announce_post_refusal("post_refusal_unresolved")
            if not tx.get("renewal_requested"):
                self._detour_cycle_key = None
        return True

    def _post_refusal_evidence(self, tx):
        """Bind current observations to the refusing participant and reviewed route."""
        decision = self.latest_social_decision
        fresh = bool(decision and decision.navigation_goal_id == tx["goal"]
                     and decision.decision_id.split(":")[:2] == list(tx["scope"][1:3])
                     and self._is_fresh_social_decision(decision)
                     and decision.observation_complete
                     and any(p.observed and (p.tracking_session_id, p.person_id) == tx["scope"][3:5]
                             for p in decision.participants))
        blockers = [person for person in decision.participants if person.conflict] if fresh else []
        same = bool(len(blockers) == 1 and blockers[0].observed
                    and (blockers[0].tracking_session_id, blockers[0].person_id) == tx["scope"][3:5])
        conflict = self._detour_conflict_validation
        scan = self._detour_conflict_geometry_stamp_ns
        current_ns = self.get_clock().now().nanoseconds
        useful = bool(same and conflict and conflict.person_id == blockers[0].person_id
                      and conflict.reason == "PATH_INTERSECTS_SOCIAL_ZONE"
                      and conflict.validation == "CONFLICT" and scan
                      and 0 <= current_ns - scan <= self._seconds_ns(
                          self.get_parameter("mode_c_resume.max_scan_gap_s").value)
                      and 0 <= current_ns - (conflict.header.stamp.sec * 10**9
                          + conflict.header.stamp.nanosec) <= self._seconds_ns(
                              self.trajectory_validation_max_age_sec))
        allowed = tx["communication"].renewal_permitted(
            self._scope, dialogue_permitted=self.interaction == "dialogue")
        return fresh, same, useful, allowed

    def _open_post_refusal_dialogue(self, tx):
        """Open one contextual request after exact fixed or supervisory admission."""
        self._refusal_transaction = None
        self._denied_scope = None
        self._handled.discard(tx["scope"])
        if self._adaptation is not None and self._adaptation.get("phase") == "DENIED":
            self._adaptation = None
        self._episode_mode = "D"
        self._nav_phase = "HELD"
        self._renewal_scope = tx["scope"]
        self._denial_wait_started_at = None
        self._social_wait_started_at = None
        self._d_wait_started_at = None
        self.dialogue_retry_count = self.dialogue_speech_retry_count = 0
        self.confirmed_human_intent = "UNKNOWN"
        self.confirmed_human_direction = "NONE"
        self.authorized_episode_key = None
        self.dialogue_outcome = "PENDING"
        self._request_passage_clarification()

    def _submit_post_refusal_route(self, tx, key, candidate):
        """Submit one reviewed route while the exact confirmed refusal hold is active."""
        if (tx.get("submitted") or self.pending_speech_decision_id or self._generation is not None
                or getattr(self, "pending_generation_request_id", "")
                or getattr(self, "uncertain_generation_request_id", "")
                or self.gate_ready_goal_id != key.goal or self.active_navigation_goal_pose is None
                or self.stop_request_stamp_sec is not None and
                (self.motion_state_stamp_sec is None or self.motion_state_stamp_sec < self.stop_request_stamp_sec)):
            return False
        if self._adaptation is not None and self._adaptation.get("phase") != "DENIED":
            return False
        path = candidate.path_id if candidate is not None else ""
        if tx.get("failed_path") == path:
            return False
        if candidate is not None and tx["communication"].should_announce_detour(
                self._scope, context_requires_silence=self.get_parameter("post_refusal.silent_detour").value):
            if tx.get("announced_path") != candidate.path_id:
                self._announce_post_refusal("post_refusal_detour")
                tx["announced_path"] = candidate.path_id
        reason = "POST_REFUSAL_VALIDATED_DETOUR" if path else "AUTONOMOUS_MODE_C_NAV2_HANDOFF"
        request = self._publish_collaborative_decision(
            action="START", outcome="NAVIGATION_TRANSACTION", reason=reason,
            human_intent="DENY_PASSAGE" if path else "UNKNOWN",
            directional_constraint="NONE", path_id=path)
        if not request:
            return False
        self._episode_mode = "C"
        tx["submitted_path"] = path
        tx["submitted"] = request
        self._control = dict(action="START", goal=key.goal, path=path, request_id=request,
                             encounter_id=tx["encounter"], sent=time.monotonic())
        self._nav_phase = "DIRECT_NAV2_START_PENDING"
        self._execution_sent_at = time.monotonic()
        return True

    def _announce_post_refusal(self, text_key):
        """Announce the selected alternative once without requesting cooperation."""
        from g1_social_common.dialogue_texts import get_dialogue_text, normalize_dialogue_language
        msg = ExplanationText()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.context_stamp = msg.header.stamp
        msg.decision_id = "REFUSAL_DETOUR_" + uuid.uuid4().hex
        msg.language = normalize_dialogue_language(self.language)
        msg.text = get_dialogue_text(text_key, msg.language)
        msg.fallback_language = "en"
        msg.fallback_text = get_dialogue_text(text_key, "en")
        msg.provider = "g1_robot_collaboration"
        msg.speech_kind = "SOCIAL_EXPLANATION"
        msg.navigation_goal_id = self.active_navigation_goal_id
        msg.navigation_state = self.navigation_state
        msg.navigation_active = False
        msg.social_conflict_active = True
        self.directional_announcement_pub.publish(msg)

    # --------------------------------------------------
    # WATCH REFUSAL RESTART
    # --------------------------------------------------

    def _watch_refusal_restart(self):
        """
        Independent refusal watchdog owned by the final node.

        Returns True when it has started a new HRI dialogue.
        Returns False otherwise.

        Never starts navigation by itself.
        """
        started = getattr(
            self, "_refusal_restart_started_at", None
        )

        if started is None:
            return False

        goal = str(
            self.active_navigation_goal_id or ""
        ).strip()

        if (
            not goal
            or goal != getattr(
                self, "_refusal_restart_goal", ""
            )
            or self.pending_terminal_stop is not None
        ):
            self._refusal_restart_started_at = None
            self._refusal_restart_goal = ""
            return False

        elapsed = time.monotonic() - started

        if elapsed < 180.0:
            return False

        # The deadline is reached. Do not reset it while
        # waiting for a prerequisite.
        if not self._scope:
            self.get_logger().warning(
                "[REFUSAL RESTART] BLOCKED_NO_SOCIAL_SCOPE | "
                f"goal={goal} | elapsed={elapsed:.1f}s",
                throttle_duration_sec=10.0,
            )
            return False

        if (
            not self.nav2_cancel_confirmed
            or not self._stopped()
            or self._control is not None
        ):
            self.get_logger().warning(
                "[REFUSAL RESTART] BLOCKED_STOP_BARRIER | "
                f"goal={goal} | elapsed={elapsed:.1f}s",
                throttle_duration_sec=10.0,
            )
            return False

        if (
            self.pending_hri_close is not None
            or self.pending_dialogue_request_id
            or getattr(
                self, "_hri_detached_close", None
            ) is not None
            or self.dialogue_audio_recovery_pending
        ):
            self.get_logger().warning(
                "[REFUSAL RESTART] BLOCKED_HRI_TRANSACTION | "
                f"goal={goal} | elapsed={elapsed:.1f}s",
                throttle_duration_sec=10.0,
            )
            return False

        if not self._revoke_optional_directional_mask(
            "REFUSAL_DIALOGUE_RESTART"
        ):
            self.get_logger().warning(
                "[REFUSAL RESTART] BLOCKED_MASK_REVOCATION | "
                f"goal={goal} | elapsed={elapsed:.1f}s",
                throttle_duration_sec=10.0,
            )
            return False

        # If an old adaptation owns the refusal, close
        # that finished transaction before opening another.
        recovery = getattr(self, "_adaptation", None)

        if recovery is not None:
            if recovery.get("phase") != "DENIED":
                self.get_logger().warning(
                    "[REFUSAL RESTART] "
                    "BLOCKED_ACTIVE_ADAPTATION"
                )
                return False

            self._adaptation = None

        # Clear only the old negotiation, never G
        # or the real physical stop evidence.
        self._denied_scope = None
        self._handled.discard(self._scope)

        self.confirmed_human_intent = "UNKNOWN"
        self.confirmed_human_direction = "NONE"
        self.pending_human_intent = "UNKNOWN"
        self.pending_human_direction = "NONE"

        self.authorized_episode_key = None
        self._retained_same_person_consent = None

        self.dialogue_outcome = "NONE"
        self.dialogue_resolution_complete = False
        self.dialogue_retry_count = 0
        self.dialogue_speech_retry_count = 0
        self.dialogue_started_at = None

        self._direction_semantic_candidate = None
        self._direction_semantic_ready = False
        self._directional_finalization = None
        self._directional_announcement_complete = False

        self._hri_retry_after_close = None
        self._hri_retry_notice = "MISSED"
        self._hri_nav_fallback_active = False

        self._episode_mode = "D"
        self._direction = "NONE"
        self._released = False
        self._nav_phase = "HELD"

        # Disable the older, independent social timeout
        # for this completed refusal transaction.
        self._social_wait_started_at = None
        self._social_wait_goal_id = ""
        self._social_wait_timeout_triggered = False

        # Consume the old deadline before publishing
        # a new interaction.
        self._refusal_restart_started_at = None
        self._refusal_restart_goal = ""

        self.get_logger().info(
            "[REFUSAL RESTART] Deadline satisfied | "
            f"goal={goal} | elapsed={elapsed:.1f}s | "
            "action=FRESH_HUMAN_INITIATIVE | "
            "nav2_start=False"
        )

        self._start_human_initiative_window()

        return True
