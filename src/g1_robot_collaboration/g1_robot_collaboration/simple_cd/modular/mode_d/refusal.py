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

from g1_social_common.collaboration_states import (
    STATE_WAITING,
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

        explicit_negative = normalized in {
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

        if not (
            explicit_negative
            and intent in {"REJECT", "DENY_PASSAGE"}
            and confidence >= 0.5
        ):
            return False

        self.get_logger().info(
            "[HRI REFUSAL] Explicit human refusal | "
            f"utterance={utterance!r} | "
            f"confidence={confidence:.3f} | "
            "policy=KEEP_GOAL_IN_WAIT"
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
            reason="HUMAN_DENIED_PASSAGE",
        )

        self._publish_wait(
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
        super()._hold_after_denial()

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

        duration = float(
            self.social_resolution_timeout_sec
        )

        now = time.monotonic()

        self._refusal_transaction = {
            "goal": goal,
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
                f"I will remain stopped for {en_duration}, "
                "then ask you again before continuing."
            ),
            "fr": (
                "J'ai compris votre instruction. "
                f"Je vais rester à l'arrêt pendant {fr_duration}, "
                "puis vous demander à nouveau avant de continuer."
            ),
            "es": (
                "He entendido su instrucción. "
                f"Permaneceré detenido durante {es_duration} "
                "y después volveré a preguntarle antes de continuar."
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

    def _watch_refusal_transaction(self, now):
        """
        Own the complete refusal WAIT transaction.

        Return True while this watchdog owns the timer,
        so no other mixin may start navigation or launch
        a competing dialogue.

        Once the configured deadline expires:
        - preserve public G;
        - verify physical hold;
        - wait for exact HRI closure;
        - clear only the previous dialogue permission;
        - open a fresh human initiative window.

        Never turn the elapsed time into consent.
        """
        tx = self._refusal_transaction

        if tx is None:
            return False

        goal = str(
            self.active_navigation_goal_id or ""
        ).strip()

        if (
            not goal
            or goal != tx["goal"]
            or self.pending_terminal_stop is not None
        ):
            self.get_logger().info(
                "[REFUSAL] Transaction ended | "
                "reason=GOAL_CHANGED_OR_TERMINATED"
            )

            self._refusal_transaction = None
            return False

        # Keep physical and HRI close supervision alive.
        self._evaluate_stop_barrier()
        self._watch_hri_close(now)
        self._watch_terminal_stop(now)

        if now < tx["deadline"]:
            return True

        elapsed = now - tx["started_at"]

        # Physical hold must remain confirmed.
        if (
            not self.nav2_cancel_confirmed
            or not self._stopped()
            or self._control is not None
        ):
            self.get_logger().warning(
                "[REFUSAL] RESTART_BLOCKED_STOP | "
                f"goal={goal} | elapsed={elapsed:.1f}s",
                throttle_duration_sec=10.0,
            )
            return True

        # Do not open a new HRI turn until the previous
        # one has been closed through its actual protocol.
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
            self.get_logger().warning(
                "[REFUSAL] RESTART_BLOCKED_HRI | "
                f"goal={goal} | "
                f"pending_close={self.pending_hri_close is not None} | "
                f"pending_turn={bool(self.pending_dialogue_request_id)} | "
                f"elapsed={elapsed:.1f}s",
                throttle_duration_sec=10.0,
            )
            return True

        # Preserve any exact D-mask revocation contract.
        if not self._revoke_optional_directional_mask(
            "REFUSAL_DIALOGUE_RESTART"
        ):
            self.get_logger().warning(
                "[REFUSAL] RESTART_BLOCKED_MASK | "
                f"goal={goal} | elapsed={elapsed:.1f}s",
                throttle_duration_sec=10.0,
            )
            return True

        if not self._scope:
            self.get_logger().warning(
                "[REFUSAL] RESTART_BLOCKED_SOCIAL_CONTEXT | "
                f"goal={goal} | elapsed={elapsed:.1f}s",
                throttle_duration_sec=10.0,
            )
            return True

        # A previous adaptation may still own the
        # denied transaction. Do not leave two owners.
        recovery = getattr(
            self,
            "_adaptation",
            None,
        )

        if recovery is not None:
            if recovery.get("phase") != "DENIED":
                self.get_logger().warning(
                    "[REFUSAL] RESTART_BLOCKED_ADAPTATION | "
                    f"phase={recovery.get('phase')}",
                    throttle_duration_sec=10.0,
                )
                return True

            self._adaptation = None

        # The old refusal is finished. It cannot be
        # carried forward as consent or as a new refusal.
        self._denied_scope = None

        self._handled.discard(
            tx["scope"]
        )

        self.authorized_episode_key = None
        self._retained_same_person_consent = None

        self.confirmed_human_intent = "UNKNOWN"
        self.confirmed_human_direction = "NONE"
        self.pending_human_intent = "UNKNOWN"
        self.pending_human_direction = "NONE"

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

        # Prevent the old social wait timer from
        # firing a second unrelated recovery.
        self._social_wait_started_at = None
        self._social_wait_goal_id = ""
        self._social_wait_timeout_triggered = False

        # Consume the old deadline exactly once.
        self._refusal_transaction = None

        self.get_logger().info(
            "[REFUSAL] WAIT_COMPLETED | "
            f"goal={goal} | "
            f"elapsed={elapsed:.1f}s | "
            "next=FRESH_HUMAN_INITIATIVE | "
            "nav2_start=False"
        )

        self._start_human_initiative_window()

        return True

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
