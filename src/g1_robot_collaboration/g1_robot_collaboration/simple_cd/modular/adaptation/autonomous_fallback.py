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


class AutonomousFallbackMixin:
    """Preserve autonomous fallback mechanisms."""


    # --------------------------------------------------
    # BEGIN AUTONOMOUS READAPTATION ANNOUNCEMENT
    # --------------------------------------------------

    def _begin_autonomous_readaptation_announcement(
        self,
        reason,
    ):
        """
        Start announced Mode-C recovery.

        Silence and technical HRI failure use the same
        autonomous recovery, with different messages.

        An explicit human NO remains a refusal and
        cannot enter this fallback.

        Navigation remains subject to the ordinary
        stop, HRI closure, mask revocation and Gate checks.
        """
        reason = str(
            reason or "HRI_UNAVAILABLE"
        ).strip().upper()

        if (
            not self._scope
            or self._released
            or self.pending_terminal_stop is not None
            or not self.active_navigation_goal_id
        ):
            return False

        if (
            self._denied_scope
            or self.dialogue_outcome == "DENY_CONFIRMED"
            or self.confirmed_human_intent == "DENY_PASSAGE"
        ):
            return False

        # A valid human permission belongs to its own
        # navigation handoff, not to autonomous fallback.
        if self.dialogue_outcome == "ALLOW_CONFIRMED":
            return False

        if getattr(
            self,
            "_hri_nav_fallback_active",
            False,
        ):
            return False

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

        # Reserve the exact recovery transaction.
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

        # Clear unconfirmed human permission.
        if cause == "HUMAN_RESPONSE_UNCLEAR":
            self.dialogue_outcome = "NOT_UNDERSTOOD"

        elif cause == "HRI_TECHNICAL_FAILURE":
            self.dialogue_outcome = "HRI_TECHNICAL_FAILURE"

        else:
            self.dialogue_outcome = "NO_RESPONSE"

        self.confirmed_human_intent = "UNKNOWN"
        self.confirmed_human_direction = "NONE"
        self.authorized_episode_key = None

        self._direction_semantic_ready = False
        self._directional_next_stage = None
        self._directional_finalization = None
        self._directional_announcement_complete = False

        self._hri_retry_after_close = None
        self.dialogue_started_at = None

        self._clear_pending_human_preference()

        # Preserve the existing HRI closure protocol.
        self._detach_hri_turn()

        # Select autonomous social navigation without
        # changing the launch-wide interaction parameter.
        self._episode_mode = "C"
        self._direction = "NONE"

        self._silence_announcement_fault = False

        # The announcement is required for BOTH human
        # silence and technical failure.
        self._silence_pending = True

        self.get_logger().info(
            "[HRI FALLBACK] Announcement requested | "
            f"cause={cause} | "
            "next=MODE_C_AFTER_ANNOUNCEMENT"
        )

        # If the old HRI turn is still closing,
        # _try_silence_announcement() will defer.
        self._try_silence_announcement()

        return True

    # --------------------------------------------------
    # FREEZE AFTER AUDIO FAULT
    # --------------------------------------------------

    def _freeze_after_audio_fault(self, reason):
        """Escalate an HRI audio failure through the existing fallback."""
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

        Only the wording differs between human silence
        and technical HRI failure.

        Never publish a second announcement for the same
        recovery transaction.
        """
        from g1_social_msgs.msg import ExplanationText

        if not self._silence_pending:
            return False

        if (
            not self._scope
            or self._released
            or self._denied_scope
            or self.pending_terminal_stop is not None
        ):
            self._silence_pending = False
            return False

        if (
            self.dialogue_outcome == "DENY_CONFIRMED"
            or self.confirmed_human_intent == "DENY_PASSAGE"
        ):
            self._silence_pending = False
            return False

        if (
            self._hri_fallback_goal
                != self.active_navigation_goal_id
            or self._hri_fallback_scope != self._scope
        ):
            self._silence_pending = False
            return False

        # Never overlap the previous HRI speech/turn.
        if getattr(
            self,
            "_hri_detached_close",
            None,
        ) is not None:
            return False

        if self._silence_announcement_id:
            return False

        language = str(
            self.language or "en"
        ).strip().lower()[:2]

        if language not in {"fr", "en", "es"}:
            language = "en"

        reason = str(
            self._hri_fallback_reason or ""
        ).strip().upper()

        cause = str(
            self._hri_fallback_cause or ""
        ).strip().upper()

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

        decision_id = (
            f"HRI_AUTONOMOUS_RESUME_{uuid.uuid4().hex}"
        )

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

        # Reserve speech ownership before publication.
        self._silence_announcement_id = decision_id
        self._silence_announcement_started_at = (
            time.monotonic()
        )

        self._silence_announcement_fault = False
        self._silence_pending = False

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
        Continue Mode C after the announcement has ended,
        or when its audio transaction cannot complete.
        """
        announcement_id = self._silence_announcement_id

        self._silence_announcement_id = ""
        self._silence_announcement_started_at = None
        self._silence_pending = False

        if (
            self._hri_fallback_goal != self.active_navigation_goal_id
            or self._hri_fallback_scope != self._scope
            or self._released
            or self._denied_scope
            or self.pending_terminal_stop is not None
        ):
            return

        self.get_logger().info(
            "[HRI FALLBACK] Mode-C announcement ended | "
            f"announcement={announcement_id} | "
            f"audio_fault={self._silence_announcement_fault} | "
            "next=AUTONOMOUS_ROUTE_SEARCH"
        )

        self._release_navigation("NONE")

    # --------------------------------------------------
    # USE UNCONSTRAINED NAV2
    # --------------------------------------------------

    def _use_unconstrained_nav2(self, reason):
        """Select autonomous routing while retaining confirmed preference."""
        self._revoke_optional_directional_mask(reason)

        # Effective routing and remembered human preference are distinct.
        self._direction = "NONE"
        self._episode_mode = "C"
        self._directional_retry_pending = False

        if self._nav_phase == "DIRECT_NAV2_WAIT_MASK":
            self._nav_phase = "DIRECT_NAV2_WAIT_STOP"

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
        if self._episode_mode == "D":
            return self._drive_directional_attempts(reason)

        return super()._use_unconstrained_nav2(reason)

    # --------------------------------------------------
    # RELEASE NAVIGATION
    # --------------------------------------------------

    def _release_navigation(self, direction):
        """Apply the resolved adaptation policy to the same social scope."""
        if (
            self._adaptation_enabled
            and self._adaptation is not None
        ):
            return False

        if (
            self._adaptation_enabled
            and self._scope
            and self._adaptation_c_scope == self._scope
        ):
            self._episode_mode = "C"
            self._hri_nav_fallback_active = True

            # Autonomous recovery must not reuse directional consent.
            self.confirmed_human_direction = "NONE"
            self.confirmed_human_intent = "UNKNOWN"
            self.dialogue_outcome = "AUTONOMOUS_ADAPTATION"
            self.authorized_episode_key = None
            self._directional_confirmed_scope = None

            direction = "NONE"

        return super()._release_navigation(direction)
