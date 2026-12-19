"""Existing autonomous fallback policies for configurations N-C and N-D.

Purpose:
    Preserve the original autonomous readaptation mechanisms.

    Separate autonomous fallback from negotiated adaptation
    transaction management.

    Preserve the distinction between human silence, unclear
    human responses and technical communication failures.

    Preserve explicit refusal and confirmed permission semantics.

    Retain the original navigation execution admission conditions.

Workflow:
    Receive an existing autonomous recovery request.

    Validate the current navigation goal and social episode.

    Preserve the existing recorded human decision.

    Process the applicable communication recovery cause.

    Maintain the original announcement transaction identity.

    Delegate subsequent resolution to the existing shared
    navigation handoff policy.

Flow:
    ┌──────────────────────────────────────────────────────────┐
    │                   Social resolution                     │
    │                                                          │
    │                   Existing policy owner                  │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                 AutonomousFallbackMixin                 │
    │                                                          │
    │             Existing fallback admission policy           │
    │             Preserve goal and social scope              │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                 Communication context                   │
    └────────────────────────────┬─────────────────────────────┘
                                 │
          ┌──────────────────────┼──────────────────────┐
          ▼                      ▼                      ▼
    ┌─────────────────┐ ┌─────────────────┐ ┌─────────────────┐
    │ Human silence   │ │ Unclear human   │ │ Technical       │
    │                 │ │ response        │ │ failure         │
    │ NO_RESPONSE     │ │ NOT_UNDERSTOOD  │ │ HRI failure     │
    └────────┬────────┘ └────────┬────────┘ └────────┬────────┘
             │                   │                   │
             └───────────────────┼───────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │              Existing communication recovery             │
    │                                                          │
    │                 Preserve announcement identity           │
    │                 Preserve original outcome semantics      │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                  Existing resolution policy              │
    │                                                          │
    │              ProtectedAutonomousFallbackMixin            │
    │              Shared navigation admission interface       │
    └──────────────────────────────────────────────────────────┘

    Explicit refusal and applicable confirmed permission
    retain their existing policy ownership.

    Communication recovery is not independent physical
    navigation authorization.

Components:
    AutonomousFallbackMixin

        _begin_autonomous_readaptation_announcement()
            Preserve the original autonomous recovery entry
            conditions and communication outcome handling.

        _freeze_after_audio_fault()
            Preserve the original technical audio failure
            recovery entry point.

        _try_silence_announcement()
            Preserve existing announcement construction,
            publication and transaction identity.

        _complete_silence_announcement()
            Preserve the original announcement completion
            and technical recovery policy.

        _use_unconstrained_nav2()
            Preserve the original autonomous routing policy.

    ProtectedAutonomousFallbackMixin

        _use_unconstrained_nav2()
            Preserve the existing Mode-D directional
            recovery override.

        _release_navigation()
            Preserve negotiated adaptation ownership
            before delegating to the existing common
            navigation release implementation.

Communication availability policy:
    HRI means Human-Robot Interaction.

    Missing audio closure confirmation must not introduce
    a new unconditional and permanent navigation hold.

    Preserve the original communication recovery mechanisms.

    Technical communication failure is not human silence.

    Communication termination is not human consent.

    Preserve all applicable independent execution conditions.

Transaction ownership:
    _hri_nav_fallback_active
        Represents existing autonomous fallback ownership.

    _hri_fallback_reason
        Preserves the original fallback reason.

    _hri_fallback_cause
        Preserves the classified communication cause.

    _hri_fallback_goal
        Identifies the public navigation goal associated
        with the existing fallback transaction.

    _hri_fallback_scope
        Identifies the associated social episode.

    _silence_pending
        Represents pending announcement processing.

    _silence_announcement_id
        Identifies the existing announcement transaction.

    _silence_announcement_started_at
        Preserves the announcement start timestamp.

    _silence_announcement_fault
        Preserves technical announcement failure status.

    _adaptation_c_scope
        Preserves the existing negotiated adaptation scope.

Integration:
    fsm/resolution.py
        Provides existing social resolution dispatch.

    mode_d/dialogue.py
        Provides existing dialogue recovery entry points.

    mode_d/directional_retry.py
        Provides the existing directional retry policy.

    adaptation/negotiated_adaptation.py
        Owns negotiated configuration adaptation.

    communication/announcements.py
        Provides existing speech status processing.

    communication/hri_transactions.py
        Provides existing dialogue closure mechanisms.

    supervision/watchdogs.py
        Provides announcement timeout supervision.

    supervision/social_wait.py
        Provides global social waiting supervision.

    execution/nav2_handoff.py
        Provides the existing common navigation release
        and independent execution admission mechanisms.

Method resolution order:
    MRO (Method Resolution Order) must preserve the original
    protected and ordinary fallback implementations.

    ProtectedAutonomousFallbackMixin must precede
    AutonomousFallbackMixin.

    ProtectedAutonomousFallbackMixin must precede the
    common navigation release implementation.

    The final manager must preserve all existing protected
    execution and transaction ownership checks.

Constraints:
    - Preserve all extracted method implementations.
    - Preserve existing human decision semantics.
    - Preserve the original navigation goal and social scope.
    - Preserve existing transaction identity.
    - Preserve existing communication recovery policies.
    - Do not introduce unconditional audio closure holds.
    - Do not introduce new navigation authorization.
    - Do not weaken existing physical execution conditions.
    - Do not bypass explicit refusal.
    - Do not infer consent from technical failure.
    - Preserve existing directional recovery ownership.
    - Preserve the original method override hierarchy.
    - Validate integration before activating this module.
"""

import time
import uuid
from g1_social_common import (
    HRI_CLOSURE_PENDING,
    HRI_CLOSURE_CLOSED,
    HRI_CLOSURE_UNCONFIRMED,
    HRI_CLOSURE_NOT_OPENED,
    valid_fallback_closure,
)


class AutonomousFallbackMixin:
    """Preserve autonomous fallback mechanisms and OMS-08 reporting."""

    # --------------------------------------------------
    # OMS-08 — PRESERVE FALLBACK TRANSACTION
    # --------------------------------------------------

    def _detach_fallback_hri_turn(
        self,
        reason,
        *,
        not_opened_entry=None,
    ):
        """Preserve exact fallback ownership and HRI closure evidence."""

        # --------------------------------------------------
        # 1. FALLBACK CONTEXT
        # --------------------------------------------------

        self._oms08_fallback_report = None

        entry = getattr(
            self,
            "_coordinated_dialogue_entry",
            None,
        )

        technical = (
            self._hri_fallback_cause
            == "HRI_TECHNICAL_FAILURE"
        )

        timeout = reason == "NO_HUMAN_RESPONSE"

        misunderstanding = (
            reason == "UNUSABLE_HUMAN_RESPONSE"
        )

        requires_current_turn = (
            timeout or misunderstanding
        )

        turn = (
            self.active_interaction_id,
            self.pending_dialogue_request_id,
        )

        # --------------------------------------------------
        # 2. TERMINAL OUTCOME CLASSIFICATION
        # --------------------------------------------------

        if technical:

            terminal_outcome = "TECHNICAL_FAILURE"

        elif timeout:

            terminal_outcome = "TIMEOUT"

        elif misunderstanding:

            terminal_outcome = (
                "CANCELLED_BECAUSE_OF_MISUNDERSTANDING"
            )

        else:

            terminal_outcome = None

        # --------------------------------------------------
        # 3. REPORT ELIGIBILITY
        # --------------------------------------------------

        eligible = (
            self._coordination_enabled
            and self._episode_mode == "D"
            and entry is not None
            and entry[:3] == (
                self.active_navigation_goal_id,
                self._goal_epoch,
                self._scope,
            )
            and entry[3] is not None
            and entry[3] == (
                self._mode_coordination
                .dialogue_completion_context()
            )
            and (
                technical
                or (
                    requires_current_turn
                    and all(turn)
                    and self.pending_dialogue_scope
                        == self._scope
                    and self.pending_hri_close is None
                    and getattr(
                        self,
                        "_hri_detached_close",
                        None,
                    ) is None
                    and not self.dialogue_audio_recovery_pending
                )
            )
        )

        # --------------------------------------------------
        # 4. EXPLICIT HRI NON-OPENING EVIDENCE
        # --------------------------------------------------

        not_opened = (
            eligible
            and technical
            and reason == "INITIAL_SPEECH_UNAVAILABLE"
            and not_opened_entry is not None
            and not_opened_entry == entry
            and not any(turn)
            and self.pending_dialogue_scope is None
            and self.pending_hri_close is None
            and getattr(
                self,
                "_hri_detached_close",
                None,
            ) is None
            and not self.dialogue_audio_recovery_pending
        )

        # --------------------------------------------------
        # 5. EXISTING HRI DETACHMENT
        # --------------------------------------------------

        self._detach_hri_turn()

        if not eligible:
            return

        # --------------------------------------------------
        # 6. DETACHED CLOSURE IDENTIFICATION
        # --------------------------------------------------

        detached = getattr(
            self,
            "_hri_detached_close",
            None,
        )

        close_key = None

        if detached is not None:

            close_key = tuple(
                detached.get(key)
                for key in (
                    "close_id",
                    "interaction_id",
                    "request_id",
                )
            )

            if (
                not all(close_key)
                or detached.get(
                    "_oms08_dialogue_entry"
                ) != entry
                or (
                    any(turn)
                    and close_key[1:] != turn
                )
            ):
                return

        # --------------------------------------------------
        # 7. HRI CLOSURE CLASSIFICATION
        # --------------------------------------------------

        if close_key is not None:

            closure = HRI_CLOSURE_PENDING

        elif not_opened:

            closure = HRI_CLOSURE_NOT_OPENED

        else:

            closure = HRI_CLOSURE_UNCONFIRMED

        # --------------------------------------------------
        # 8. TERMINAL REPORT TRANSACTION
        # --------------------------------------------------

        self._oms08_fallback_report = {
            "entry": entry,
            "reason": reason,
            "cause": self._hri_fallback_cause,
            "outcome": (
                "TECHNICAL_FAILURE"
                if close_key is None
                else terminal_outcome
            ),
            "close_key": close_key,
            "closure": closure,
        }
    
    # --------------------------------------------------
    # OMS-08 — CONFIRM FALLBACK HRI CLOSURE
    # --------------------------------------------------

    def _confirm_fallback_hri_closed(self, detached):
        """Record confirmed closure for the exact negotiation owner."""

        # --------------------------------------------------
        # 1. REPORT CONTEXT VALIDATION
        # --------------------------------------------------

        report = self._oms08_fallback_report

        if (
            report is None
            or report["closure"] != HRI_CLOSURE_PENDING
        ):
            return

        # --------------------------------------------------
        # 2. CLOSURE IDENTITY VALIDATION
        # --------------------------------------------------

        close_key = tuple(
            detached.get(key)
            for key in (
                "close_id",
                "interaction_id",
                "request_id",
            )
        )

        # --------------------------------------------------
        # 3. NEGOTIATION OWNERSHIP VALIDATION
        # --------------------------------------------------

        if (
            close_key == report["close_key"]
            and detached.get("_oms08_dialogue_entry")
                == report["entry"]
        ):
            report["closure"] = HRI_CLOSURE_CLOSED

    # --------------------------------------------------
    # OMS-08 — RECORD FALLBACK HRI CLOSURE FAILURE
    # --------------------------------------------------

    def _record_fallback_hri_close_failure(self, detached):
        """Record closure failure for the exact negotiation owner."""

        # --------------------------------------------------
        # 1. REPORT CONTEXT VALIDATION
        # --------------------------------------------------

        report = self._oms08_fallback_report

        if (
            report is None
            or report["closure"] != HRI_CLOSURE_PENDING
        ):
            return

        # --------------------------------------------------
        # 2. CLOSURE IDENTITY VALIDATION
        # --------------------------------------------------

        close_key = tuple(
            detached.get(key)
            for key in (
                "close_id",
                "interaction_id",
                "request_id",
            )
        )

        # --------------------------------------------------
        # 3. NEGOTIATION OWNERSHIP VALIDATION
        # --------------------------------------------------

        if (
            close_key == report["close_key"]
            and detached.get("_oms08_dialogue_entry")
                == report["entry"]
        ):
            report["closure"] = HRI_CLOSURE_UNCONFIRMED
            report["outcome"] = "TECHNICAL_FAILURE"

    # --------------------------------------------------
    # OMS-08 — REPORT TERMINAL HRI FALLBACK
    # --------------------------------------------------

    def _report_terminal_hri_fallback(self):
        """Report terminal fallback through the shared OMS-08 client."""

        # --------------------------------------------------
        # 1. REPORT AVAILABILITY
        # --------------------------------------------------

        report = self._oms08_fallback_report

        if (
            not self._coordination_enabled
            or report is None
        ):
            return False

        outcome = report["outcome"]
        closure = report["closure"]

        # --------------------------------------------------
        # 2. SHARED TERMINAL CLOSURE VALIDATION
        # --------------------------------------------------

        if not valid_fallback_closure(outcome, closure):
            return False

        # --------------------------------------------------
        # 3. NEGOTIATION CONTEXT
        # --------------------------------------------------

        entry = report["entry"]

        goal_id, goal_epoch, scope, context = entry

        if (
            entry != self._coordinated_dialogue_entry
            or (
                goal_id,
                goal_epoch,
                scope,
            ) != (
                self.active_navigation_goal_id,
                self._goal_epoch,
                self._scope,
            )
            or context != (
                self._mode_coordination.dialogue_completion_context()
            )
        ):
            return False

        # --------------------------------------------------
        # 4. EXPECTED LOCAL DIALOGUE OUTCOME
        # --------------------------------------------------

        expected_outcome = {
            "HRI_TECHNICAL_FAILURE":
                "HRI_TECHNICAL_FAILURE",

            "NO_USABLE_HUMAN_RESPONSE":
                "NO_RESPONSE",

            "HUMAN_RESPONSE_UNCLEAR":
                "NOT_UNDERSTOOD",

        }.get(report["cause"])

        # --------------------------------------------------
        # 5. AUTONOMOUS FALLBACK CONTEXT
        # --------------------------------------------------

        if (
            expected_outcome is None
            or not self._hri_nav_fallback_active
            or self._hri_fallback_goal != goal_id
            or self._hri_fallback_scope != scope
            or self._hri_fallback_reason != report["reason"]
            or self._hri_fallback_cause != report["cause"]
            or self.dialogue_outcome != expected_outcome
            or self.confirmed_human_intent != "UNKNOWN"
            or self._episode_mode != "C"
        ):
            return False

        # --------------------------------------------------
        # 6. SOCIAL RESOLUTION PROTECTION
        # --------------------------------------------------

        if (
            self._denied_scope
            or getattr(
                self,
                "_refusal_transaction",
                None,
            ) is not None
            or self._released
            or self.pending_terminal_stop is not None
        ):
            return False

        # --------------------------------------------------
        # 7. HRI TRANSACTION PROTECTION
        # --------------------------------------------------

        if (
            self.pending_hri_close is not None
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
        # 8. CENTRALIZED OMS-08 PUBLICATION
        # --------------------------------------------------

        return self._mode_coordination.publish_dialogue_finished(
            context=context,
            outcome=outcome,
            dialogue_still_required=False,
            resolution_mode="C",
        )
    
    # --------------------------------------------------
    # BEGIN AUTONOMOUS READAPTATION ANNOUNCEMENT
    # --------------------------------------------------

    def _begin_autonomous_readaptation_announcement(
        self,
        reason,
        *,
        not_opened_entry=None,
    ):
        """
        Start announced Mode-C recovery.

        Preserve the distinction between human silence,
        misunderstanding and technical HRI failure.

        Explicit refusal and confirmed permission retain
        their existing resolution ownership.

        Navigation remains subject to independent
        execution admission conditions.
        """

        # --------------------------------------------------
        # 1. FALLBACK REASON NORMALIZATION
        # --------------------------------------------------

        reason = str(
            reason or "HRI_UNAVAILABLE"
        ).strip().upper()

        # --------------------------------------------------
        # 2. SOCIAL CONTEXT VALIDATION
        # --------------------------------------------------

        if (
            not self._scope
            or self._released
            or self.pending_terminal_stop is not None
            or not self.active_navigation_goal_id
        ):
            return False

        # --------------------------------------------------
        # 3. HUMAN DECISION PROTECTION
        # --------------------------------------------------

        if (
            self._denied_scope
            or self.dialogue_outcome == "DENY_CONFIRMED"
            or self.confirmed_human_intent == "DENY_PASSAGE"
        ):
            return False

        if self.dialogue_outcome == "ALLOW_CONFIRMED":
            return False

        # --------------------------------------------------
        # 4. EXISTING FALLBACK TRANSACTION PROTECTION
        # --------------------------------------------------

        if getattr(
            self,
            "_hri_nav_fallback_active",
            False,
        ):
            return False

        # --------------------------------------------------
        # 5. FALLBACK CAUSE CLASSIFICATION
        # --------------------------------------------------

        technical_reasons = {
            "INITIAL_SPEECH_UNAVAILABLE",
            "HRI_TECHNICAL_FAILURE",
            "HRI_CLOSE_UNCONFIRMED",
            "HRI_CLOSE_TIMEOUT",
            "HRI_RESULT_MISSING",
            "HRI_TURN_UNAVAILABLE",
            "HRI_CLOSE_UNAVAILABLE",
            "HRI_RETRY_UNAVAILABLE",
        }

        if reason == "NO_HUMAN_RESPONSE":
            cause = "NO_USABLE_HUMAN_RESPONSE"

        elif reason == "UNUSABLE_HUMAN_RESPONSE":
            cause = "HUMAN_RESPONSE_UNCLEAR"

        elif reason == "AUTONOMOUS_RESUME_AFTER_WAIT_TIMEOUT":
            cause = "GLOBAL_WAIT_TIMEOUT"

        elif reason in technical_reasons:
            cause = "HRI_TECHNICAL_FAILURE"

        else:
            cause = "HRI_UNRESOLVED"

        # --------------------------------------------------
        # 6. FALLBACK TRANSACTION RESERVATION
        # --------------------------------------------------

        self._hri_nav_fallback_active = True
        self._hri_fallback_reason = reason
        self._hri_fallback_cause = cause

        self._hri_fallback_goal = (
            self.active_navigation_goal_id
        )

        self._hri_fallback_scope = self._scope

        self.get_logger().warning(
            "[HRI FALLBACK] Started | "
            f"goal={self._hri_fallback_goal} | "
            f"reason={reason} | "
            f"cause={cause} | "
            "navigation_authorized=False"
        )

        # --------------------------------------------------
        # 7. LOCAL DIALOGUE OUTCOME
        # --------------------------------------------------

        if cause == "HUMAN_RESPONSE_UNCLEAR":
            self.dialogue_outcome = "NOT_UNDERSTOOD"

        elif cause == "HRI_TECHNICAL_FAILURE":
            self.dialogue_outcome = "HRI_TECHNICAL_FAILURE"

        else:
            self.dialogue_outcome = "NO_RESPONSE"

        # --------------------------------------------------
        # 8. UNCONFIRMED HUMAN PERMISSION RELEASE
        # --------------------------------------------------

        self.confirmed_human_intent = "UNKNOWN"
        self.confirmed_human_direction = "NONE"
        self.authorized_episode_key = None

        # --------------------------------------------------
        # 9. DIRECTIONAL TRANSACTION RELEASE
        # --------------------------------------------------

        self._direction_semantic_ready = False
        self._directional_next_stage = None
        self._directional_finalization = None
        self._directional_announcement_complete = False

        self._hri_retry_after_close = None
        self.dialogue_started_at = None

        self._clear_pending_human_preference()

        # --------------------------------------------------
        # 10. HRI DETACHMENT AND OMS-08 CONTEXT PRESERVATION
        # --------------------------------------------------

        self._detach_fallback_hri_turn(
            reason,
            not_opened_entry=not_opened_entry,
        )
        # --------------------------------------------------
        # 11. LOCAL AUTONOMOUS RESOLUTION MODE
        # --------------------------------------------------

        # Preserve the launch-wide interaction configuration.
        self._episode_mode = "C"
        self._direction = "NONE"

        # --------------------------------------------------
        # 12. READAPTATION ANNOUNCEMENT PREPARATION
        # --------------------------------------------------

        self._silence_announcement_fault = False
        self._silence_pending = True

        self.get_logger().info(
            "[HRI FALLBACK] Announcement requested | "
            f"cause={cause} | "
            "next=MODE_C_AFTER_ANNOUNCEMENT"
        )

        # --------------------------------------------------
        # 13. ANNOUNCEMENT DISPATCH
        # --------------------------------------------------

        self._try_silence_announcement()

        return True

    # --------------------------------------------------
    # FREEZE AFTER AUDIO FAULT
    # --------------------------------------------------

    def _freeze_after_audio_fault(self, reason):
        """Escalate an audio failure through the existing fallback."""

        self.get_logger().warning(
            "[HRI AUDIO] Unavailable | "
            f"reason={reason} | fallback=REPLAN"
        )

        self._begin_autonomous_readaptation_announcement(
            "HRI_TECHNICAL_FAILURE"
        )

    # --------------------------------------------------
    # TRY SILENCE ANNOUNCEMENT
    # --------------------------------------------------

    def _try_silence_announcement(self):
        """
        Announce the exact autonomous recovery cause.

        Preserve the distinction between silence,
        misunderstanding and technical failure.

        Never publish a second announcement for the same
        recovery transaction.
        """

        from g1_social_msgs.msg import ExplanationText

        # --------------------------------------------------
        # 1. ANNOUNCEMENT AVAILABILITY
        # --------------------------------------------------

        if not self._silence_pending:
            return False

        # --------------------------------------------------
        # 2. SOCIAL CONTEXT VALIDATION
        # --------------------------------------------------

        if (
            not self._scope
            or self._released
            or self._denied_scope
            or self.pending_terminal_stop is not None
        ):
            self._silence_pending = False
            return False

        # --------------------------------------------------
        # 3. HUMAN REFUSAL PROTECTION
        # --------------------------------------------------

        if (
            self.dialogue_outcome == "DENY_CONFIRMED"
            or self.confirmed_human_intent == "DENY_PASSAGE"
        ):
            self._silence_pending = False
            return False

        # --------------------------------------------------
        # 4. FALLBACK TRANSACTION VALIDATION
        # --------------------------------------------------

        if (
            self._hri_fallback_goal
                != self.active_navigation_goal_id
            or self._hri_fallback_scope != self._scope
        ):
            self._silence_pending = False
            return False

        # --------------------------------------------------
        # 5. HRI TRANSACTION PROTECTION
        # --------------------------------------------------

        if getattr(
            self,
            "_hri_detached_close",
            None,
        ) is not None:
            return False

        if self._silence_announcement_id:
            return False

        # --------------------------------------------------
        # 6. ANNOUNCEMENT LANGUAGE
        # --------------------------------------------------

        language = str(
            self.language or "en"
        ).strip().lower()[:2]

        if language not in {"fr", "en", "es"}:
            language = "en"

        # --------------------------------------------------
        # 7. FALLBACK REASON AND CAUSE
        # --------------------------------------------------

        reason = str(
            self._hri_fallback_reason or ""
        ).strip().upper()

        cause = str(
            self._hri_fallback_cause or ""
        ).strip().upper()

        # --------------------------------------------------
        # 8. TECHNICAL FAILURE ANNOUNCEMENT
        # --------------------------------------------------

        if cause == "HRI_TECHNICAL_FAILURE":
            texts = {
                "fr": (
                    "Un problème technique empêche de "
                    "poursuivre notre dialogue. Je vais "
                    "rechercher un autre itinéraire, "
                    "en respectant les distances de sécurité."
                ),
                "en": (
                    "A technical problem prevents me from "
                    "continuing our dialogue. I will look "
                    "for another route while maintaining "
                    "safe distances."
                ),
                "es": (
                    "Un problema técnico impide continuar "
                    "nuestro diálogo. Buscaré otra ruta "
                    "manteniendo las distancias de seguridad."
                ),
            }

        # --------------------------------------------------
        # 9. HUMAN SILENCE ANNOUNCEMENT
        # --------------------------------------------------

        elif reason == "NO_HUMAN_RESPONSE":
            texts = {
                "fr": (
                    "Je n'ai pas reçu de réponse. "
                    "Je vais rechercher un autre itinéraire "
                    "en tenant compte de votre présence et "
                    "en respectant une distance de sécurité."
                ),
                "en": (
                    "I did not receive an answer. "
                    "I will look for another route, "
                    "taking your presence into account "
                    "and maintaining a safe distance."
                ),
                "es": (
                    "No he recibido respuesta. "
                    "Buscaré otra ruta teniendo en cuenta "
                    "su presencia y manteniendo "
                    "una distancia segura."
                ),
            }

        # --------------------------------------------------
        # 10. HUMAN RESPONSE MISUNDERSTANDING
        # --------------------------------------------------

        elif reason == "UNUSABLE_HUMAN_RESPONSE":
            texts = {
                "fr": (
                    "Je n'ai pas pu comprendre suffisamment "
                    "votre réponse. Je vais rechercher un "
                    "autre itinéraire en respectant "
                    "les distances de sécurité."
                ),
                "en": (
                    "I could not understand your answer "
                    "well enough. I will look for another "
                    "route while maintaining safe distances."
                ),
                "es": (
                    "No he podido comprender bien su respuesta. "
                    "Buscaré otra ruta manteniendo "
                    "las distancias de seguridad."
                ),
            }

        # --------------------------------------------------
        # 11. UNRESOLVED DIALOGUE ANNOUNCEMENT
        # --------------------------------------------------

        else:
            texts = {
                "fr": (
                    "Je n'ai pas pu finaliser notre échange. "
                    "Je vais reprendre la recherche d'un "
                    "itinéraire adapté en respectant "
                    "les distances de sécurité."
                ),
                "en": (
                    "I could not complete our exchange. "
                    "I will resume searching for a suitable "
                    "route while maintaining safe distances."
                ),
                "es": (
                    "No he podido finalizar nuestro diálogo. "
                    "Volveré a buscar una ruta adecuada "
                    "manteniendo las distancias de seguridad."
                ),
            }

        # --------------------------------------------------
        # 12. ANNOUNCEMENT IDENTIFICATION
        # --------------------------------------------------

        decision_id = (
            f"HRI_AUTONOMOUS_RESUME_{uuid.uuid4().hex}"
        )

        # --------------------------------------------------
        # 13. EXPLANATION MESSAGE CONSTRUCTION
        # --------------------------------------------------

        message = ExplanationText()

        message.header.stamp = (
            self.get_clock().now().to_msg()
        )

        message.decision_id = decision_id
        message.language = language
        message.text = texts[language]

        message.fallback_language = "en"
        message.fallback_text = texts["en"]

        message.provider = "g1_robot_collaboration"
        message.model = ""

        message.used_fallback = False
        message.used_cache = False
        message.speech_kind = "DIALOGUE"

        message.context_stamp = message.header.stamp

        message.navigation_goal_id = (
            self.active_navigation_goal_id
        )

        message.navigation_state = self.navigation_state
        message.navigation_active = False
        message.social_conflict_active = True

        # --------------------------------------------------
        # 14. SPEECH TRANSACTION RESERVATION
        # --------------------------------------------------

        self._silence_announcement_id = decision_id

        self._silence_announcement_started_at = (
            time.monotonic()
        )

        self._silence_announcement_fault = False
        self._silence_pending = False

        # --------------------------------------------------
        # 15. ANNOUNCEMENT PUBLICATION
        # --------------------------------------------------

        try:
            self.directional_announcement_pub.publish(
                message
            )

        except Exception as exc:
            self.get_logger().error(
                "[HRI ANNOUNCEMENT] Publication failed | "
                f"decision={decision_id} | "
                f"error={exc}"
            )

            self._silence_announcement_fault = True
            self._complete_silence_announcement()

            return False

        # --------------------------------------------------
        # 16. ANNOUNCEMENT PUBLICATION STATUS
        # --------------------------------------------------

        self.get_logger().info(
            "[HRI ANNOUNCEMENT] Published | "
            f"decision={decision_id} | "
            f"cause={cause} | "
            f"goal={self.active_navigation_goal_id} | "
            "navigation_authorized=False | "
            "waiting_for_speech_completion=True"
        )

        return True

    # --------------------------------------------------
    # COMPLETE SILENCE ANNOUNCEMENT
    # --------------------------------------------------

    def _complete_silence_announcement(self):
        """
        Complete the existing autonomous fallback announcement.

        Report the terminal negotiation outcome without
        changing the existing navigation authorization policy.
        """

        # --------------------------------------------------
        # 1. ANNOUNCEMENT TRANSACTION RELEASE
        # --------------------------------------------------

        announcement_id = self._silence_announcement_id

        self._silence_announcement_id = ""
        self._silence_announcement_started_at = None
        self._silence_pending = False

        # --------------------------------------------------
        # 2. CURRENT RECOVERY CONTEXT
        # --------------------------------------------------

        if (
            self._hri_fallback_goal
                != self.active_navigation_goal_id
            or self._hri_fallback_scope != self._scope
            or self._released
            or self._denied_scope
            or self.pending_terminal_stop is not None
        ):
            return

        # --------------------------------------------------
        # 3. ANNOUNCEMENT COMPLETION
        # --------------------------------------------------

        self.get_logger().info(
            "[HRI FALLBACK] Mode-C announcement ended | "
            f"announcement={announcement_id} | "
            f"audio_fault={self._silence_announcement_fault} | "
            "next=AUTONOMOUS_ROUTE_SEARCH"
        )

        # --------------------------------------------------
        # 4. OMS-08 TERMINAL FALLBACK REPORT
        # --------------------------------------------------

        if announcement_id:
            self._report_terminal_hri_fallback()

        # --------------------------------------------------
        # 5. EXISTING AUTONOMOUS RESOLUTION
        # --------------------------------------------------

        self._release_navigation("NONE")

    # --------------------------------------------------
    # USE UNCONSTRAINED NAV2
    # --------------------------------------------------

    def _use_unconstrained_nav2(self, reason):
        """Select autonomous routing while retaining confirmed preference."""

        # --------------------------------------------------
        # 1. OPTIONAL DIRECTIONAL MASK REVOCATION
        # --------------------------------------------------

        self._revoke_optional_directional_mask(reason)

        # --------------------------------------------------
        # 2. EFFECTIVE AUTONOMOUS ROUTING
        # --------------------------------------------------

        self._direction = "NONE"
        self._episode_mode = "C"
        self._directional_retry_pending = False

        # --------------------------------------------------
        # 3. NAVIGATION PHASE ADAPTATION
        # --------------------------------------------------

        if self._nav_phase == "DIRECT_NAV2_WAIT_MASK":
            self._nav_phase = "DIRECT_NAV2_WAIT_STOP"

        # --------------------------------------------------
        # 4. ROUTING STATUS
        # --------------------------------------------------

        self.get_logger().warning(
            "[DIRECT NAV2] Optional direction unavailable | "
            f"reason={reason} | "
            f"remembered_direction={self.confirmed_human_direction} | "
            "effective_direction=NONE | "
            "route_selection=NAV2"
        )

        return True
    
class ProtectedAutonomousFallbackMixin:
    """Preserve protected fallback overrides."""

    # --------------------------------------------------
    # USE UNCONSTRAINED NAV2
    # --------------------------------------------------

    def _use_unconstrained_nav2(self, reason):
        """Never silently turn a confirmed D into C."""

        # --------------------------------------------------
        # 1. PROTECTED DIRECTIONAL RESOLUTION
        # --------------------------------------------------

        if self._episode_mode == "D":
            return self._drive_directional_attempts(reason)

        # --------------------------------------------------
        # 2. EXISTING AUTONOMOUS FALLBACK
        # --------------------------------------------------

        return super()._use_unconstrained_nav2(reason)

    # --------------------------------------------------
    # RELEASE NAVIGATION
    # --------------------------------------------------

    def _release_navigation(self, direction):
        """Apply the resolved adaptation policy to the same social scope."""

        # --------------------------------------------------
        # 1. ACTIVE ADAPTATION PROTECTION
        # --------------------------------------------------

        if (
            self._adaptation_enabled
            and self._adaptation is not None
        ):
            return False

        # --------------------------------------------------
        # 2. AUTONOMOUS ADAPTATION CONTEXT
        # --------------------------------------------------

        if (
            self._adaptation_enabled
            and self._scope
            and self._adaptation_c_scope == self._scope
        ):
            self._episode_mode = "C"
            self._hri_nav_fallback_active = True

            # --------------------------------------------------
            # AUTONOMOUS PERMISSION CONTEXT
            # --------------------------------------------------

            self.confirmed_human_direction = "NONE"
            self.confirmed_human_intent = "UNKNOWN"
            self.dialogue_outcome = "AUTONOMOUS_ADAPTATION"
            self.authorized_episode_key = None
            self._directional_confirmed_scope = None

            direction = "NONE"

        # --------------------------------------------------
        # 3. PROTECTED NAVIGATION RELEASE
        # --------------------------------------------------

        return super()._release_navigation(direction)

    