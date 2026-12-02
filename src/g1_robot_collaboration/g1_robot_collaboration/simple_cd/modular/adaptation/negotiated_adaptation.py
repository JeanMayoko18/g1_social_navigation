"""Coordinate negotiated adaptation between navigation configurations N-D and N-C.

Purpose:
    Manage the existing negotiated adaptation transaction when
    directional social resolution becomes unavailable.

    Preserve the public navigation goal and the original
    directional permission context until an adaptation
    outcome has been established.

    Separate adaptation decisions from shared navigation
    execution and retry mechanisms.

Workflow:
    Directional resolution failure delegates recovery to the
    negotiated adaptation policy.

    The adaptation transaction requests an exact physical
    hold before initiating a new human interaction.

    Human permission, refusal, silence, recognition uncertainty
    and technical communication failure remain distinct outcomes.

    Autonomous resolution is entered through the existing
    guarded navigation release mechanism.

Flow:
    ┌──────────────────────────────────────────────────────────┐
    │                    Mode D failure                      │
    │                                                          │
    │       Directional installation / Route execution        │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                   _start_adaptation()                   │
    │                                                          │
    │             Register adaptation transaction            │
    │                    Preserve goal G                      │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                          STOP                            │
    │                                                          │
    │                   _adaptation_wait()                    │
    │              Exact Gate WAIT transaction               │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │             _on_adaptation_gate_result()                │
    │                                                          │
    │                 Matching HOLD_CONFIRMED                 │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                 Physical stop validation                │
    │                                                          │
    │               execution/stop_barrier.py                 │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                       QUESTION                          │
    │                                                          │
    │                    _ask_adaptation()                    │
    │              Request Mode-C adaptation                  │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                 _human_intent_callback()                │
    │                Exact adaptation HRI turn                │
    └────────────────────────────┬─────────────────────────────┘
                                 │
       ┌───────────┬─────────────┼──────────────┬───────────┐
       ▼           ▼             ▼              ▼           ▼
    ┌────────┐ ┌────────┐ ┌────────────┐ ┌────────────┐ ┌────────┐
    │ ALLOW  │ │  DENY  │ │ NO_RESPONSE│ │ TECHNICAL  │ │ RETRY  │
    │        │ │        │ │            │ │  FAILURE   │ │        │
    └────┬───┘ └────┬───┘ └─────┬──────┘ └─────┬──────┘ └───┬────┘
         │          │           │              │             │
         └──────────┴───────────┼──────────────┴─────────────┘
                                ▼
    ┌──────────────────────────────────────────────────────────┐
    │                        CLOSING                           │
    │                                                          │
    │                  _close_adaptation()                    │
    │                _send_adaptation_close()                 │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │          _hri_dialogue_control_result_callback()        │
    │                                                          │
    │               Exact HRI closure processing             │
    │               Bounded closure supervision              │
    └────────────────────────────┬─────────────────────────────┘
                                 │
                  ┌──────────────┴───────────────┐
                  ▼                              ▼
    ┌───────────────────────────┐ ┌────────────────────────────┐
    │     Retry permitted       │ │      Outcome established   │
    │                           │ │                            │
    │     Repeat QUESTION       │ │    _announce_adaptation() │
    └───────────────────────────┘ └──────────────┬─────────────┘
                                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                   Adaptation outcome                    │
    └────────────────────────────┬─────────────────────────────┘
                                 │
                  ┌──────────────┴───────────────┐
                  ▼                              ▼
    ┌───────────────────────────┐ ┌────────────────────────────┐
    │          DENIED           │ │          ANNOUNCE          │
    │                           │ │                            │
    │     Existing refusal      │ │     Track exact speech     │
    │      recovery policy      │ │    transaction outcome     │
    └─────────────┬─────────────┘ └──────────────┬─────────────┘
                  ▼                              ▼
    ┌───────────────────────────┐ ┌────────────────────────────┐
    │      mode_d/recovery.py   │ │           RESUME           │
    │                           │ │                            │
    │   Retain D or fresh HRI   │ │     Validate physical hold │
    └───────────────────────────┘ └──────────────┬─────────────┘
                                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │               Directional constraint revocation         │
    │                                                          │
    │                Existing revocation contract            │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                  Shared navigation release              │
    │                                                          │
    │                  Mode C - Direction NONE               │
    │                   Same public goal G                    │
    └──────────────────────────────────────────────────────────┘

Transaction supervision:
    _watch_negotiated_adaptation()
        Supervises the currently owned adaptation transaction.

        STOP
            Wait for exact Gate hold and physical stop evidence.

        QUESTION
            Monitor the adaptation response deadline.

        CLOSING
            Monitor exact HRI closure and bounded cleanup.

        ANNOUNCE
            Monitor the adaptation speech transaction.

        RESUME
            Delegate guarded autonomous navigation release.

        DENIED
            Preserve the existing refusal recovery deadline.

    Timer scheduling remains external to this policy helper.
    Ordinary Nav2 retries are handled by the shared execution
    and supervision mechanisms.

Components:
    _start_adaptation()
        Establishes adaptation transaction ownership.

    _adaptation_wait()
        Requests the exact adaptation navigation hold.

    _on_adaptation_gate_result()
        Processes Gate feedback owned by the adaptation transaction.

    _adaptation_text()
        Provides multilingual adaptation questions and outcomes.

    _ask_adaptation()
        Creates the adaptation-specific dialogue request.

    _human_intent_callback()
        Processes the exact adaptation HRI response.

    _close_adaptation()
        Establishes the adaptation closure transaction.

    _send_adaptation_close()
        Publishes the owned HRI closure request.

    _hri_dialogue_control_result_callback()
        Processes the exact HRI closure acknowledgement.

    _announce_adaptation()
        Publishes the established adaptation outcome.

    _on_speech_status()
        Processes speech feedback owned by the adaptation.

    _watch_negotiated_adaptation()
        Supervises the existing adaptation transaction phases.

Integration:
    mode_d/directional_retry.py
        Delegates exhausted directional installation attempts.

    mode_d/recovery.py
        Handles refusal of Mode C and negotiated recovery.

    mode_d/directional_constraints.py
        Provides directional readiness and revocation mechanisms.

    mode_c/autonomous_resolution.py
        Provides autonomous resolution preparation.

    autonomous_fallback.py
        Provides the existing autonomous readaptation policies.

    communication/
        Provides shared HRI and speech transaction mechanisms.

    supervision/
        Owns timer scheduling and transaction dispatch.

    execution/
        Provides Gate transactions, physical stop validation,
        navigation handoff and same-goal retry mechanisms.

Constraints:
    - Preserve exact adaptation transaction identity.
    - Preserve the original public navigation goal.
    - Preserve existing adaptation decision semantics.
    - Distinguish silence from technical communication failure.
    - Distinguish refusal of Mode C from refusal of passage.
    - Do not interpret unconfirmed HRI closure as confirmed.
    - Preserve the existing bounded communication policy.
    - Preserve physical stop and Gate confirmation requirements.
    - Preserve directional constraint revocation requirements.
    - Do not inherit a directional mask in Mode C.
    - Do not duplicate shared navigation execution mechanisms.
    - Preserve existing method override and delegation chains.
"""

import json
import math
import time
import uuid

from std_msgs.msg import String

from g1_social_msgs.msg import (
    DialogueRequest,
    ExplanationText,
)

from g1_social_common.collaboration_states import (
    STATE_WAITING,
)


class NegotiatedAdaptationMixin:
    """Coordinate the existing negotiated adaptation transaction."""

    # --------------------------------------------------
    # ADAPTATION TRANSACTION INITIALIZATION
    # --------------------------------------------------

    def _start_adaptation(self, reason):
        """Own one bounded recovery transaction for the current scope."""
        if (
            self._adaptation is not None
            or not self._scope
            or not self.active_navigation_goal_id
            or self.pending_terminal_stop is not None
        ):
            return

        # A new negotiation supersedes the previous adaptation decision.
        self._explicit_adaptation_key = None

        self._adaptation = {
            "goal": self.active_navigation_goal_id,
            "scope": self._scope,
            "reason": str(reason),
            "phase": "STOP",
            "hold_id": "",
            "held": False,
            "last_wait": 0.0,
            "attempts": 0,
            "interaction_id": "",
            "request_id": "",
            "close_id": "",
            "close_sent": 0.0,
            "decision": "",
            "speech_id": "",
            "deadline": 0.0,
        }

        # Reserve the episode while WAIT supersedes any earlier START.
        self._released = True
        self._nav_phase = "ADAPTATION_STOP"
        self.nav2_cancel_confirmed = False

        self.stop_request_stamp_sec = (
            self.get_clock().now().nanoseconds / 1e9
        )

        self._transition_to(
            STATE_WAITING,
            reason="ADAPTATION_REQUESTED",
        )
        self._adaptation_wait()

    # --------------------------------------------------
    # ADAPTATION NAVIGATION HOLD
    # --------------------------------------------------

    def _adaptation_wait(self):
        """Submit a hold whose exact acknowledgement is required."""
        recovery = self._adaptation

        recovery["last_wait"] = time.monotonic()
        recovery["hold_id"] = self._command(
            "WAIT",
            "ADAPTATION_STOP_REQUIRED",
        )

    # --------------------------------------------------
    # MULTILINGUAL ADAPTATION CONTENT
    # --------------------------------------------------

    def _adaptation_text(self, key):
        """Return the adaptation question or outcome announcement."""
        language = str(
            self.language or "en"
        ).strip().lower()[:2]

        if language not in {"fr", "en", "es"}:
            language = "en"

        texts = {
            "question": {
                "fr": (
                    "Je ne parviens pas à garantir un passage "
                    "du côté demandé. M'autorisez-vous à "
                    "rechercher un autre itinéraire sans "
                    "contrainte directionnelle, en respectant "
                    "votre espace personnel ?"
                ),
                "en": (
                    "I cannot guarantee passage on the "
                    "requested side. May I look for another "
                    "route without a directional constraint, "
                    "while respecting your personal space?"
                ),
                "es": (
                    "No puedo garantizar el paso por el lado "
                    "solicitado. ¿Me permite buscar otra ruta "
                    "sin restricción direccional, respetando "
                    "su espacio personal?"
                ),
            },
            "ALLOW": {
                "fr": (
                    "Merci pour votre accord. Je vais rechercher "
                    "un autre itinéraire sans contrainte "
                    "directionnelle, en respectant les "
                    "distances de sécurité."
                ),
                "en": (
                    "Thank you for your permission. I will look "
                    "for another route without a directional "
                    "constraint, while maintaining safe distances."
                ),
                "es": (
                    "Gracias por su autorización. Buscaré otra "
                    "ruta sin restricción direccional, "
                    "manteniendo las distancias de seguridad."
                ),
            },
            "DENY": {
                "fr": (
                    "J'ai compris votre refus. Je reste arrêté "
                    "pendant trois minutes, puis je reprendrai "
                    "notre échange."
                ),
                "en": (
                    "I understand your refusal. I will remain "
                    "stopped for three minutes, then I will "
                    "start our dialogue again."
                ),
                "es": (
                    "He comprendido su negativa. Permaneceré "
                    "detenido durante tres minutos y después "
                    "volveré a iniciar nuestro diálogo."
                ),
            },
            "NO_RESPONSE": {
                "fr": (
                    "Je n'ai pas reçu de réponse. Je vais "
                    "rechercher un autre itinéraire sans "
                    "contrainte directionnelle, en respectant "
                    "les distances de sécurité."
                ),
                "en": (
                    "I did not receive an answer. I will look "
                    "for another route without a directional "
                    "constraint, while maintaining safe distances."
                ),
                "es": (
                    "No he recibido respuesta. Buscaré otra "
                    "ruta sin restricción direccional, "
                    "manteniendo las distancias de seguridad."
                ),
            },
            "TECHNICAL_FAILURE": {
                "fr": (
                    "Un problème technique empêche de poursuivre "
                    "notre dialogue. Je vais rechercher un autre "
                    "itinéraire sans contrainte directionnelle, "
                    "en respectant les distances de sécurité."
                ),
                "en": (
                    "A technical problem prevents me from "
                    "continuing our dialogue. I will look for "
                    "another route without a directional "
                    "constraint, while maintaining safe distances."
                ),
                "es": (
                    "Un problema técnico impide continuar nuestro "
                    "diálogo. Buscaré otra ruta sin restricción "
                    "direccional, manteniendo las distancias "
                    "de seguridad."
                ),
            },
        }

        return texts[key][language]

    # --------------------------------------------------
    # ADAPTATION QUESTION
    # --------------------------------------------------

    def _ask_adaptation(self):
        """Open a fresh HRI turn after the exact hold is confirmed."""
        recovery = self._adaptation

        recovery["attempts"] += 1
        recovery["interaction_id"] = "ADAPT_" + uuid.uuid4().hex
        recovery["request_id"] = "TURN_" + uuid.uuid4().hex
        recovery["phase"] = "QUESTION"

        # Includes speech, cue, capture, transcription and transport.
        # The actual response window remains five seconds.
        recovery["deadline"] = time.monotonic() + 60.0

        request = DialogueRequest()
        request.header.stamp = self.get_clock().now().to_msg()
        request.interaction_id = recovery["interaction_id"]
        request.request_id = recovery["request_id"]
        request.person_id = self.active_person_id
        request.request_type = "INTENT_CONFIRMATION"
        request.context = "AUTONOMOUS_ADAPTATION_PERMISSION"
        request.question = self._adaptation_text("question")
        request.intent_to_confirm = "ALLOW_PASSAGE"
        request.direction_to_confirm = "NONE"
        request.robot_initiated = True
        request.response_timeout = 5.0
        request.language = self.language

        self.dialogue_request_pub.publish(request)

    # --------------------------------------------------
    # ADAPTATION RESPONSE PROCESSING
    # --------------------------------------------------

    def _human_intent_callback(self, msg):
        """
        Process the exact adaptation dialogue response.

        YES:
            Announce and resume in Mode C.

        Explicit, reliable NO:
            Retain G in WAIT for 180 seconds.

        Human silence:
            Announce absence of response, then Mode C.

        Technical audio failure:
            Announce technical difficulty, then Mode C.

        An unclear recognition is never treated as consent
        or refusal.
        """
        import re

        recovery = (
            self._adaptation
            if self._adaptation_enabled
            else None
        )

        if recovery is None:
            return super()._human_intent_callback(msg)

        if (
            recovery["phase"] not in {
                "QUESTION",
                "CLOSING",
                "ANNOUNCE",
                "RESUME",
            }
            or str(msg.interaction_id)
                != recovery["interaction_id"]
            or str(msg.request_id)
                != recovery["request_id"]
            or str(msg.person_id)
                != str(self.active_person_id)
            or not self._message_is_recent(msg, 2.0)
        ):
            return

        intent = str(
            msg.intent or ""
        ).strip().upper()

        source = str(
            msg.source or ""
        ).strip().upper()

        direction = str(
            msg.direction or "NONE"
        ).strip().upper()

        utterance = re.sub(
            r"[.!?¡¿,;:]+",
            " ",
            str(msg.utterance or "").lower(),
        )

        utterance = " ".join(utterance.split())

        try:
            confidence = float(msg.confidence)
        except (ValueError, TypeError):
            confidence = float("nan")

        reliable = (
            math.isfinite(confidence)
            and confidence >= 0.5
        )

        technical_sources = {
            "ROBOT_SPEECH_FAILED",
            "ROBOT_SPEECH_TIMEOUT",
            "DIALOGUE_REQUEST_REJECTED",
            "AUDIO_TERMINATION_UNCONFIRMED",
        }

        explicit_negative = utterance in {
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

        if source in technical_sources:
            decision = "TECHNICAL_FAILURE"

        elif source in {
            "HUMAN_RESPONSE_TIMEOUT",
            "TIMEOUT",
        }:
            decision = "NO_RESPONSE"

        elif (
            intent in {"DENY_PASSAGE", "REJECT"}
            and reliable
            and explicit_negative
        ):
            decision = "DENY"

        elif (
            intent in {"CONFIRM", "ALLOW_PASSAGE"}
            and reliable
            and direction == "NONE"
        ):
            decision = "ALLOW"

        else:
            decision = "RETRY"

        if (
            recovery["phase"] != "QUESTION"
            and decision != "DENY"
        ):
            return

        if decision == "DENY":
            recovery.setdefault(
                "refusal_started_at",
                time.monotonic(),
            )

        if recovery["phase"] != "QUESTION":
            if recovery.get("speech_id"):
                self._ros_cancel_speech(
                    recovery["speech_id"]
                )

            recovery["decision"] = "DENY"
            self._announce_adaptation()
            return

        self._close_adaptation(decision)

    # --------------------------------------------------
    # ADAPTATION HRI CLOSURE
    # --------------------------------------------------

    def _close_adaptation(self, decision):
        """Close the exact HRI turn before retrying or resolving recovery."""
        recovery = self._adaptation

        recovery["decision"] = decision
        recovery["phase"] = "CLOSING"
        recovery["close_id"] = "CLOSE_" + uuid.uuid4().hex
        recovery["deadline"] = time.monotonic() + 10.0

        self._send_adaptation_close()

    # --------------------------------------------------
    # HRI CLOSURE PUBLICATION
    # --------------------------------------------------

    def _send_adaptation_close(self):
        """Send an idempotent closure request for the owned HRI turn."""
        recovery = self._adaptation
        recovery["close_sent"] = time.monotonic()

        payload = {
            "version": 1,
            "command": "CLOSE",
            "close_id": recovery["close_id"],
            "interaction_id": recovery["interaction_id"],
            "request_id": recovery["request_id"],
            "reason": "ADAPTATION_TURN_FINISHED",
        }

        self.hri_dialogue_control_pub.publish(
            String(data=json.dumps(payload))
        )

    # --------------------------------------------------
    # HRI CLOSURE RESULT PROCESSING
    # --------------------------------------------------

    def _hri_dialogue_control_result_callback(self, msg):
        """
        Process an exact HRI closure acknowledgment.

        Never interpret TERMINATION_UNCONFIRMED as CLOSED.
        A technical audio failure remains separate from
        human silence and human refusal.
        """
        recovery = self._adaptation

        if recovery is None:
            return super()._hri_dialogue_control_result_callback(
                msg
            )

        data = self._json(msg, "hri_manager")

        if (
            data is None
            or recovery["phase"] != "CLOSING"
        ):
            return

        if any(
            data.get(key) != recovery.get(key)
            for key in (
                "close_id",
                "interaction_id",
                "request_id",
            )
        ):
            return

        status = str(
            data.get("status") or ""
        ).strip().upper()

        if status == "TERMINATION_UNCONFIRMED":
            self.get_logger().error(
                "[ADAPTATION HRI] Audio closure unconfirmed | "
                f"goal={recovery['goal']} | "
                f"interaction={recovery['interaction_id']} | "
                "navigation_remains_held=True"
            )

            recovery["audio_closure_unconfirmed"] = True
            return

        if status != "CLOSED":
            return

        recovery["audio_closure_unconfirmed"] = False

        decision = str(
            recovery.get("decision") or ""
        ).strip().upper()

        if decision == "RETRY":
            if recovery["attempts"] < 2:
                self._ask_adaptation()
                return

            decision = "NO_RESPONSE"
            recovery["decision"] = decision

        if decision not in {
            "ALLOW",
            "DENY",
            "NO_RESPONSE",
            "TECHNICAL_FAILURE",
        }:
            recovery["decision"] = "TECHNICAL_FAILURE"

        self._announce_adaptation()

    # --------------------------------------------------
    # ADAPTATION OUTCOME ANNOUNCEMENT
    # --------------------------------------------------

    def _announce_adaptation(self):
        """
        Announce the current adaptation outcome.

        DENY:
            remain stopped and restart negotiation after
            the refusal deadline.

        ALLOW / NO_RESPONSE / TECHNICAL_FAILURE:
            announce the appropriate outcome, then Mode C.
        """
        recovery = self._adaptation

        if recovery is None:
            return

        decision = str(
            recovery.get("decision") or ""
        ).strip().upper()

        allowed_decisions = {
            "ALLOW",
            "DENY",
            "NO_RESPONSE",
            "TECHNICAL_FAILURE",
        }

        if decision not in allowed_decisions:
            decision = "TECHNICAL_FAILURE"
            recovery["decision"] = decision

        speech = ExplanationText()
        speech.header.stamp = self.get_clock().now().to_msg()
        speech.context_stamp = speech.header.stamp

        speech.decision_id = (
            "ADAPT_SPEECH_" + uuid.uuid4().hex
        )

        speech.language = self.language
        speech.text = self._adaptation_text(decision)
        speech.fallback_language = "en"

        original_language = self.language

        try:
            self.language = "en"
            speech.fallback_text = self._adaptation_text(
                decision
            )
        finally:
            self.language = original_language

        speech.provider = "deterministic"
        speech.model = "negotiated_adaptation"
        speech.speech_kind = "SOCIAL_EXPLANATION"

        speech.navigation_goal_id = recovery["goal"]
        speech.navigation_state = "WAITING"
        speech.navigation_active = False
        speech.social_conflict_active = True

        recovery["speech_id"] = speech.decision_id
        recovery["deadline"] = (
            time.monotonic()
            + float(self.speech_completion_timeout_sec)
        )

        if decision == "DENY":
            recovery["phase"] = "DENIED"
            self._denied_scope = self._scope
            self.dialogue_outcome = "DENY_CONFIRMED"

            recovery.setdefault(
                "refusal_started_at",
                time.monotonic(),
            )

        else:
            recovery["phase"] = "ANNOUNCE"

            if decision == "ALLOW":
                self.dialogue_outcome = "ALLOW_CONFIRMED"

            elif decision == "NO_RESPONSE":
                self.dialogue_outcome = "NO_RESPONSE"

            elif decision == "TECHNICAL_FAILURE":
                self.dialogue_outcome = (
                    "HRI_TECHNICAL_FAILURE"
                )

        self._adaptation_speech_pub.publish(speech)

        self.get_logger().info(
            "[ADAPTATION] Outcome announced | "
            f"decision={decision} | "
            f"phase={recovery['phase']} | "
            f"goal={recovery['goal']} | "
            f"mode_c_next="
            f"{decision in {'ALLOW', 'NO_RESPONSE', 'TECHNICAL_FAILURE'}}"
        )

    # --------------------------------------------------
    # ADAPTATION SPEECH TRANSACTION
    # --------------------------------------------------

    def _on_speech_status(self, msg):
        """
        Track the exact adaptation announcement.

        Only an explicit DENY produces a refusal WAIT.
        All other adaptation outcomes proceed to Mode C
        after announcement completion or terminal failure.
        """
        recovery = (
            self._adaptation
            if self._adaptation_enabled
            else None
        )

        if recovery is None:
            return super()._on_speech_status(msg)

        speech_id = str(
            msg.decision_id or ""
        ).strip()

        if (
            not recovery["speech_id"]
            or speech_id != recovery["speech_id"]
        ):
            return super()._on_speech_status(msg)

        state = str(
            msg.state or ""
        ).strip().upper()

        if state not in {
            "COMPLETED",
            "FAILED",
            "CANCELED",
            "TIMEOUT",
        }:
            return

        if (
            recovery["phase"] == "DENIED"
            and recovery["decision"] == "DENY"
        ):
            recovery["denial_announcement_done"] = True
            return

        if recovery["phase"] != "ANNOUNCE":
            return

        if recovery["decision"] not in {
            "ALLOW",
            "NO_RESPONSE",
            "TECHNICAL_FAILURE",
        }:
            return

        if state != "COMPLETED":
            self.get_logger().warning(
                "[ADAPTATION] Speech not completed | "
                f"state={state} | "
                f"decision={recovery['decision']} | "
                "next=MODE_C"
            )

        recovery["phase"] = "RESUME"

    # --------------------------------------------------
    # ADAPTATION GATE RESULT OWNERSHIP
    # --------------------------------------------------

    def _on_adaptation_gate_result(
        self,
        action,
        status,
        request_id,
    ):
        """Consume Gate results owned by negotiated adaptation.

        The shared Gate dispatcher must validate the goal
        and preserve the original dispatch priority before
        calling this helper.

        Return True when adaptation owns the result.
        Return False when ordinary processing may continue.
        """

        adaptation = (
            self._adaptation
            if self._adaptation_enabled
            else None
        )

        if adaptation is not None:
            if (
                action == "WAIT"
                and request_id == adaptation["hold_id"]
                and status == "HOLD_CONFIRMED"
            ):
                adaptation["held"] = True
                self.nav2_cancel_confirmed = True
                self._control = None

            return True

        return False

    # --------------------------------------------------
    # NEGOTIATED ADAPTATION SUPERVISION
    # --------------------------------------------------

    def _watch_negotiated_adaptation(
        self,
        now,
        recovery,
    ):
        """Supervise the active negotiated adaptation transaction.

        The shared timer dispatcher owns transaction selection
        and must preserve the original timer priority.

        This helper receives the active recovery transaction
        after ordinary retry and adaptation admission checks.
        """
        if (
            recovery["goal"] != self.active_navigation_goal_id
            or recovery["scope"] != self._scope
            or self.pending_terminal_stop is not None
        ):
            if (
                recovery["interaction_id"]
                and recovery["close_id"]
                and recovery["phase"] == "CLOSING"
            ):
                self._send_adaptation_close()

            if recovery["speech_id"]:
                self._ros_cancel_speech(recovery["speech_id"])

            self._adaptation = None
            return

        self._watch_terminal_stop(now)

        phase = recovery["phase"]

        # ==============================================
        # D. CONFIRMED PHYSICAL STOP
        # ==============================================
        if phase == "STOP":
            if not recovery["held"]:
                if now - recovery["last_wait"] >= 5.0:
                    self._adaptation_wait()
                return

            if not self._stopped():
                return

            if (
                self.motion_state_stamp_sec is None
                or self.motion_state_stamp_sec < self.stop_request_stamp_sec
            ):
                return

            self._ask_adaptation()
            return

        # ==============================================
        # E. HRI QUESTION
        # ==============================================
        if phase == "QUESTION":
            if now >= recovery["deadline"]:
                self._close_adaptation("NO_RESPONSE")
            return

        # ==============================================
        # F. BOUNDED HRI CLOSURE
        # ==============================================
        if phase == "CLOSING":
            if now < recovery["deadline"]:
                if now - recovery["close_sent"] >= 2.0:
                    self._send_adaptation_close()
                return

            # Exact CLOSED was not received in time.
            # Do not pretend HRI confirmed closure.
            # Preserve any explicit human refusal.
            recovery["audio_closure_unconfirmed"] = True

            self.get_logger().warning(
                "[ADAPTATION HRI] Closure timeout | "
                f"goal={recovery['goal']} | "
                f"decision={recovery['decision']} | "
                "closure_confirmed=False"
            )

            if recovery["decision"] != "DENY":
                recovery["decision"] = "TECHNICAL_FAILURE"

            # HRI cleanup was attempted, but must not
            # become an unbounded software dependency.
            self._announce_adaptation()
            return

        # ==============================================
        # G. BOUNDED ANNOUNCEMENT
        # ==============================================
        if phase == "ANNOUNCE":
            if now < recovery["deadline"]:
                return

            speech_id = recovery.get("speech_id", "")

            if speech_id:
                try:
                    self._ros_cancel_speech(speech_id)
                except Exception as exc:
                    self.get_logger().warning(
                        "[ADAPTATION] Speech cancel failed | "
                        f"error={exc}"
                    )

            self.get_logger().warning(
                "[ADAPTATION] Speech deadline exceeded | "
                f"decision={recovery['decision']} | "
                "next=MODE_C_RECOVERY"
            )

            # A speech timeout is not a human NO.
            recovery["announcement_failed"] = True
            recovery["phase"] = "RESUME"
            return

        # ==============================================
        # H. MODE C RESUMPTION
        # ==============================================
        if phase == "RESUME":
            if recovery["decision"] not in {
                "ALLOW",
                "NO_RESPONSE",
                "TECHNICAL_FAILURE",
            }:
                return

            # Physical stopping is a separate safety barrier.
            if (
                not self.nav2_cancel_confirmed
                or not self._stopped()
                or self._control is not None
            ):
                return

            # C must not inherit an active directional mask.
            if not self._revoke_optional_directional_mask(
                "NEGOTIATED_MODE_C"
            ):
                return

            self._adaptation_c_scope = self._scope
            self._directional_attempt_state = None

            # Temporarily release adaptation ownership
            # to enter the existing Mode-C handoff.
            self._adaptation = None
            self._released = False

            released = self._release_navigation("NONE")

            if released:
                # Preserve an explicit agreement to seek another route.
                # Episode and producer IDs are local to the social event.
                if recovery["decision"] == "ALLOW":
                    goal, _, _, tracking, person = recovery["scope"]
                    self._explicit_adaptation_key = (
                        goal,
                        tracking,
                        person,
                    )

                self.get_logger().info(
                    "[ADAPTATION] Mode C handoff prepared | "
                    f"goal={recovery['goal']} | "
                    "direction=NONE"
                )
                return

            # A deferred Gate/Nav2 handoff must be retried.
            # Do not lose the adaptation transaction.
            self._adaptation = recovery
            self._released = True
            recovery["phase"] = "RESUME"

            self.get_logger().warning(
                "[ADAPTATION] Mode C handoff deferred | "
                f"goal={recovery['goal']} | "
                "retry_on_next_timer=True",
                throttle_duration_sec=5.0,
            )
            return

        # ==============================================
        # I. EXPLICIT NO — WAIT 180 SECONDS
        # ==============================================
        if phase == "DENIED":
            if recovery["decision"] != "DENY":
                return

            started_at = recovery.get("refusal_started_at")

            if started_at is None:
                started_at = now
                recovery["refusal_started_at"] = now

            if "wait_restart_at" not in recovery:
                recovery["wait_restart_at"] = started_at

                self.get_logger().info(
                    "[ADAPTATION REFUSAL] "
                    f"goal={recovery['goal']} | "
                    "wait=180s | "
                    "goal_preserved=True"
                )

            if now - started_at < 180.0:
                return

            if (
                not self.nav2_cancel_confirmed
                or not self._stopped()
                or self._control is not None
            ):
                return

            self._restart_adaptation_dialogue()
            return
