"""Manage directional confirmation policies for configuration N-D.

Workflow:
    Preserve the original human-requested direction and its
    spatial reference throughout negotiated passage.

    Clarify ambiguous references before directional confirmation.
    Preserve the exact HRI transaction identity during corrections,
    confirmation, closure and final announcement.

    Delegate navigation release to the shared execution mechanism
    only through the existing confirmation protocol.

Flow:
    ┌──────────────────────────────────────────────────────────┐
    │                       dialogue.py                       │
    │               Human directional preference             │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                  direction_semantics.py                 │
    │                Interpret spatial reference             │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │              _request_intent_confirmation()            │
    │                 Confirmation routing                   │
    └────────────────────────────┬─────────────────────────────┘
                                 │
                  ┌──────────────┴───────────────┐
                  ▼                              ▼
    ┌───────────────────────────┐ ┌────────────────────────────┐
    │    Reference ambiguous    │ │    Reference established   │
    │                           │ │                            │
    │  Reference clarification  │ │   Direction confirmation   │
    └─────────────┬─────────────┘ └──────────────┬─────────────┘
                  │                              │
                  └──────────────┬───────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │          _request_directional_dialogue_turn()            │
    │                                                          │
    │       Question construction and HRI transaction          │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │              WAITING_FOR_CONFIRMATION                   │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │          _handle_directional_dialogue_response()         │
    │                 Validate exact HRI turn                 │
    └────────────────────────────┬─────────────────────────────┘
                                 │
          ┌──────────────┬───────┴────────┬──────────────┐
          ▼              ▼                ▼              ▼
    ┌────────────┐ ┌────────────┐ ┌──────────────┐ ┌─────────────┐
    │ Correction │ │  Unclear   │ │   Refusal    │ │ Confirmation│
    │            │ │  response  │ │              │ │             │
    │ New turn   │ │   Retry    │ │  refusal.py  │ │ Finalization│
    └────────────┘ └────────────┘ └──────┬───────┘ └──────┬──────┘
                                         ▼                 │
                                        WAIT               │
                                                           ▼
    ┌──────────────────────────────────────────────────────────┐
    │                      CLOSING_HRI                        │
    │              Confirm exact dialogue closure             │
    │              communication/hri_transactions.py          │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                  READY_TO_ANNOUNCE                      │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │          _publish_directional_final_announcement()       │
    │                     ANNOUNCING                          │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │            _complete_directional_final_speech()          │
    │              Validate matching speech outcome           │
    └────────────────────────────┬─────────────────────────────┘
                                 │
                  ┌──────────────┴───────────────┐
                  ▼                              ▼
    ┌───────────────────────────┐ ┌────────────────────────────┐
    │     Speech unavailable    │ │      Speech completed      │
    │                           │ │                            │
    │   Technical readaptation  │ │     Validate finalization  │
    │       adaptation/         │ │      Commit consent        │
    └───────────────────────────┘ └──────────────┬─────────────┘
                                                 ▼
                                  ┌────────────────────────────┐
                                  │          ANNOUNCED         │
                                  │   Confirmed human consent  │
                                  └──────────────┬─────────────┘
                                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                  Shared release mechanism               │
    │                                                          │
    │        Directional constraints and execution guards      │
    └──────────────────────────────────────────────────────────┘

Demonstration policy:
    The existing demonstration-specific confirmation branches
    are retained without modifying their admission conditions,
    semantic requirements or HRI closure checks.

Integration:
    dialogue.py
        Collects human responses and maintains dialogue context.

    direction_semantics.py
        Provides directional interpretation and spatial references.

    refusal.py
        Handles explicit negative responses.

    communication/hri_transactions.py
        Provides dialogue request identity and HRI closure.

    communication/announcements.py
        Routes speech status to its owning transaction.

    directional_constraints.py
        Manages the directional constraint lifecycle.

    adaptation/
        Handles authorized recovery from communication failure.

    execution/
        Provides shared navigation release and execution guards.

Constraints:
    - Preserve the original requested direction.
    - Preserve exact episode, interaction and request identity.
    - Do not interpret an ambiguous reference as confirmed consent.
    - Preserve existing clarification and confirmation conditions.
    - Preserve existing HRI closure and speech completion checks.
    - Distinguish explicit refusal from communication failure.
    - Human permission does not authorize physical motion.
    - Preserve the original public navigation goal.
    - Do not duplicate navigation execution mechanisms.
"""

import re
import time
import uuid

from .direction_semantics import interpret_passage_direction

from g1_social_common import (
    STATE_WAITING,
    STATE_WAITING_FOR_CONFIRMATION,
)


class DirectionalConfirmationMixin:
    """Manage perspective-aware directional confirmation policies."""

    # --------------------------------------------------
    # INTENT CONFIRMATION ROUTING
    # --------------------------------------------------

    def _request_intent_confirmation(self):
        """
        Route passage permission through perspective-aware HRI turns.

        Demo:
          - YES without direction: retain existing direct C handling.
          - Explicit PERSON/ROBOT direction: finalize D without
            another confirmation question.
          - Ambiguous LEFT/RIGHT: ask whose left/right.

        Normal:
          - Preserve the existing directional confirmation protocol.

        Never resolve an ambiguous reference automatically.
        """

        demo = bool(
            getattr(
                self,
                "demo_robot_only_single_yes",
                False,
            )
        )

        if (
            demo
            and self.active_dialogue_request_type
                == "PASSAGE_CLARIFICATION"
            and self.pending_human_intent == "ALLOW_PASSAGE"
            and self.pending_hri_close is None
            and self.pending_dialogue_scope
                == self._social_scope_key()
        ):
            direction = self._normalize_direction(
                self.pending_human_direction
            )

            # YES without a directional preference.
            if direction == "NONE":
                self._handle_confirmation_response(
                    "CONFIRM"
                )
                return True

            if direction in {"LEFT", "RIGHT"}:
                candidate = getattr(
                    self,
                    "_direction_semantic_candidate",
                    None,
                )

                if (
                    isinstance(candidate, dict)
                    and candidate.get("scope") == self._scope
                    and candidate.get("interaction_id")
                        == self.active_interaction_id
                    and candidate.get("direction") == direction
                ):
                    reference = str(
                        candidate.get("reference") or ""
                    ).strip().upper()

                    # Only an EXPLICIT perspective can bypass
                    # the final confirmation in demo mode.
                    #
                    # AMBIGUOUS deliberately falls through
                    # to the directional clarification below.
                    if reference in {"PERSON", "ROBOT"}:

                        resolved = (
                            "RIGHT"
                            if direction == "LEFT"
                            else "LEFT"
                        ) if reference == "PERSON" else direction

                        candidate[
                            "resolved_robot_direction"
                        ] = resolved

                        candidate["spatial_relation"] = (
                            "FACE_TO_FACE_ASSUMED"
                            if reference == "PERSON"
                            else "ROBOT_REFERENCE"
                        )

                        candidate[
                            "final_confirmation_received"
                        ] = True

                        candidate[
                            "final_confirmation_request_id"
                        ] = self.pending_dialogue_request_id

                        self._direction_semantic_ready = False
                        self._directional_announcement_complete = False

                        self._directional_finalization = {
                            "scope": self._scope,
                            "interaction_id":
                                self.active_interaction_id,
                            "request_id":
                                self.pending_dialogue_request_id,
                            "candidate": dict(candidate),
                            "phase": "CLOSING_HRI",
                            "announcement_id": "",
                            "started_at": time.monotonic(),
                            "demo_single_turn_consent": True,
                        }

                        self.dialogue_started_at = None

                        if not self._request_hri_close(
                            "DEMO_DIRECTIONAL_PERMISSION"
                        ):
                            self._directional_finalization = None

                            self._publish_wait(
                                "DEMO_HRI_CLOSURE_UNAVAILABLE"
                            )
                            return False

                        self._transition_to(
                            STATE_WAITING,
                            reason=(
                                "DEMO_DIRECTIONAL_"
                                "PERMISSION_CLOSING"
                            ),
                        )

                        self.get_logger().info(
                            "[HRI DEMO] Direction accepted | "
                            f"human={direction} | "
                            f"robot={resolved} | "
                            "additional_confirmation=False"
                        )

                        return True

        # --------------------------------------------------
        # COMMON DIRECTIONAL ROUTING
        #
        # Also reached in demo mode when the human says
        # "on the left" without identifying the perspective.
        # --------------------------------------------------

        candidate = getattr(
            self,
            "_direction_semantic_candidate",
            None,
        )

        direction = self._normalize_direction(
            self.pending_human_direction
        )

        if (
            self.pending_human_intent != "ALLOW_PASSAGE"
            or direction not in {"LEFT", "RIGHT"}
        ):
            return super()._request_intent_confirmation()

        if (
            not isinstance(candidate, dict)
            or candidate.get("scope") != self._scope
            or candidate.get("interaction_id")
                != self.active_interaction_id
            or candidate.get("direction") != direction
        ):
            self._publish_wait(
                "DIRECTION_SEMANTIC_CONTEXT_MISSING"
            )

            self._transition_to(
                STATE_WAITING,
                reason="DIRECTION_SEMANTIC_CONTEXT_MISSING",
            )
            return False

        reference = str(
            candidate.get("reference") or ""
        ).strip().upper()

        if reference == "AMBIGUOUS":
            stage = "DIRECTION_REFERENCE_CLARIFICATION"

        elif reference in {"PERSON", "ROBOT"}:
            stage = "DIRECTION_FINAL_CONFIRMATION"

        else:
            self._publish_wait(
                "INVALID_DIRECTIONAL_REFERENCE"
            )

            self._transition_to(
                STATE_WAITING,
                reason="INVALID_DIRECTIONAL_REFERENCE",
            )
            return False

        # Actually schedule the next directional dialogue.
        self.dialogue_retry_count = 0
        self._directional_next_stage = stage
        self.dialogue_started_at = None

        # Closing the previous turn is necessary before
        # the next question can be published.
        if not self._request_hri_close(
            "DIRECTIONAL_NEXT_TURN"
        ):
            self._directional_next_stage = None

            self._begin_autonomous_readaptation_announcement(
                "HRI_CLOSE_UNAVAILABLE"
            )
            return False

        self._transition_to(
            STATE_WAITING,
            reason="DIRECTIONAL_NEXT_TURN_CLOSING",
        )

        return True

    # --------------------------------------------------
    # MULTILINGUAL DIRECTIONAL QUESTIONS
    # --------------------------------------------------

    def _directional_question(
        self,
        stage,
        retry_count=0,
        *,
        retry_reason=None,
    ):
        """Build the initial question and at most two polite reminders."""
        candidate = self._direction_semantic_candidate

        direction = str(
            candidate["direction"]
        ).strip().upper()

        reference = str(
            candidate["reference"]
        ).strip().upper()

        if direction not in {"LEFT", "RIGHT"}:
            raise ValueError("INVALID_DIRECTION")

        retry_count = int(retry_count)

        if retry_count not in {0, 1, 2}:
            raise ValueError("DIRECTIONAL_RETRY_LIMIT_EXCEEDED")

        language = str(self.language or "en").lower()[:2]

        if language not in {"fr", "en", "es"}:
            language = "en"

        sides = {
            "fr": {"LEFT": "gauche", "RIGHT": "droite"},
            "en": {"LEFT": "left", "RIGHT": "right"},
            "es": {"LEFT": "izquierda", "RIGHT": "derecha"},
        }

        side = sides[language][direction]

        if stage == "DIRECTION_REFERENCE_CLARIFICATION":
            questions = {
                "fr": (
                    f"Pour être certain de bien comprendre votre indication, "
                    # fr — questions["fr"][1]
                    f"Pouvez-vous préciser si vous parlez de votre {side} ou de la mienne ?",
                    f"Excusez-moi, je n'ai pas reçu votre réponse. "
                    f"Pourriez-vous me préciser s'il s'agit de votre "
                    f"{side} ou de la mienne ?",
                    f"Je vous remercie de votre patience. "
                    f"Pour éviter toute confusion, pourriez-vous me "
                    f"confirmer s'il s'agit de votre {side} "
                    f"ou de la mienne ?",
                ),
                "en": (
                    f"To make sure I understand your instruction "
                    # en — questions["en"][1]
                    f"Could you clarify whether you mean your {side} or mine?",
                    f"Excuse me, I didn't receive your answer. "
                    f"Could you please clarify whether you mean "
                    f"your {side} or mine?",
                    f"Thank you for your patience. "
                    f"To avoid any misunderstanding, could you "
                    f"please confirm whether you mean your "
                    f"{side} or mine?",
                ),
                "es": (
                    f"Para asegurarme de haber comprendido bien "
                    # es — questions["es"][1]
                    f"¿Podría aclararme si se refiere a su {side} o a la mía?",
                    f"Disculpe, no he recibido su respuesta. "
                    f"¿Podría indicarme, por favor, si se refiere "
                    f"a su {side} o a la mía?",
                    f"Le agradezco su paciencia. "
                    f"Para evitar cualquier confusión, "
                    f"¿podría confirmarme si se refiere "
                    f"a su {side} o a la mía?",
                ),
            }

            # A spoken reply was received, but its meaning was unclear.
            if retry_count == 1 and retry_reason == "UNRECOGNIZED_REPLY":
                return {
                    "en": (
                        "I heard your answer, but I'm not sure I understood. "
                        "Could you repeat it?"
                    ),
                    "fr": (
                        "J’ai entendu votre réponse, mais je ne suis pas "
                        "sûr de l’avoir comprise. Pourriez-vous répéter ?"
                    ),
                    "es": (
                        "He oído su respuesta, pero no estoy seguro de "
                        "haberla entendido. ¿Podría repetirla?"
                    ),
                }[language]

            return questions[language][retry_count]


        if stage != "DIRECTION_FINAL_CONFIRMATION":
            raise ValueError("INVALID_DIRECTIONAL_STAGE")

        if reference == "PERSON":
            resolved = (
                "RIGHT" if direction == "LEFT"
                else "LEFT"
            )

            robot_side = sides[language][resolved]

            statements = {
                "fr": (
                    f"Vous souhaitez que je passe à votre {side}. "
                    f"En supposant que nous nous faisons face, "
                    f"cela correspond à ma {robot_side}. "
                ),
                "en": (
                    f"You would like me to pass on your {side}. "
                    f"Assuming we are facing each other, "
                    f"that corresponds to my {robot_side}. "
                ),
                "es": (
                    f"Desea que pase por su {side}. "
                    f"Suponiendo que estamos frente a frente, "
                    f"eso corresponde a mi {robot_side}. "
                ),
            }

        elif reference == "ROBOT":
            statements = {
                "fr": f"Vous souhaitez que je passe à ma {side}. ",
                "en": f"You would like me to pass on my {side}. ",
                "es": f"Desea que pase por mi {side}. ",
            }

        else:
            raise ValueError("DIRECTION_REFERENCE_UNRESOLVED")

        statement = statements[language]

        prefixes = {
            "fr": (
                "Pour être certain de respecter votre indication, ",
                "",
                "Je vous remercie de votre patience. ",
            ),
            "en": (
                "To make sure I respect your instruction, ",
                "",
                "Thank you for your patience. ",
            ),
            "es": (
                "Para asegurarme de respetar su indicación, ",
                "",
                "Le agradezco su paciencia. ",
            ),
        }

        endings = {
            "fr": (
                "Est-ce bien ce que vous souhaitez ?",
                "Pourriez-vous me confirmer que c'est bien cela ?",
                "Pourriez-vous me confirmer une dernière fois votre choix ?",
            ),
            "en": (
                "Is that what you would like?",
                "Could you please confirm that this is correct?",
                "Could you please confirm your preference one last time?",
            ),
            "es": (
                "¿Es eso lo que desea?",
                "¿Podría confirmarme, por favor, que es correcto?",
                "¿Podría confirmarme su elección una última vez?",
            ),
        }

        return (
            prefixes[language][retry_count]
            + statement
            + endings[language][retry_count]
        )

    # --------------------------------------------------
    # DIRECTIONAL DIALOGUE REQUEST
    # --------------------------------------------------

    def _request_directional_dialogue_turn(self, stage, *, retry_reason=None):
        """
        Publish a perspective-aware dialogue turn.

        Preserve the human-requested direction, reference,
        robot-resolved direction, and retry number.
        """
        candidate = getattr(
            self,
            "_direction_semantic_candidate",
            None,
        )

        if (
            not isinstance(candidate, dict)
            or candidate.get("scope") != self._scope
            or candidate.get("interaction_id")
                != self.active_interaction_id
            or self.pending_hri_close is not None
        ):
            return False

        direction = str(
            candidate.get("direction", "")
        ).strip().upper()

        reference = str(
            candidate.get("reference", "")
        ).strip().upper()

        if direction not in {"LEFT", "RIGHT"}:
            return False

        retry_count = int(self.dialogue_retry_count)

        if retry_count not in {0, 1, 2}:
            return False

        if stage == "DIRECTION_REFERENCE_CLARIFICATION":
            if reference != "AMBIGUOUS":
                return False

            resolved = "NONE"

        elif stage == "DIRECTION_FINAL_CONFIRMATION":
            if reference == "PERSON":
                resolved = (
                    "RIGHT" if direction == "LEFT"
                    else "LEFT"
                )

            elif reference == "ROBOT":
                resolved = direction

            else:
                return False

        else:
            return False

        try:
            question = self._directional_question(
                stage,
                retry_count=retry_count,
                retry_reason=retry_reason,
            )
        except (ValueError, KeyError, TypeError):
            return False

        request = self._new_dialogue_request()

        if request is None:
            self._publish_wait(
                "DIRECTIONAL_HRI_TURN_UNAVAILABLE"
            )
            return False

        request.request_type = stage
        request.context = "DIRECTIONAL_PERMISSION"
        request.question = question
        request.language = self.language

        request.intent_to_confirm = "ALLOW_PASSAGE"
        request.direction_to_confirm = direction

        # Explicit spatial semantics for multilingual fallback.
        request.directional_reference = reference
        request.resolved_robot_direction = resolved
        request.directional_retry_index = retry_count

        request.robot_initiated = True
        request.response_timeout = min(
            15.0,
            float(self.dialogue_response_timeout_sec),
        )

        self.active_dialogue_request_type = stage
        self.waiting_for_human_initiative = False
        self.dialogue_outcome = "PENDING"
        self.dialogue_started_at = time.monotonic()

        self._transition_to(
            STATE_WAITING_FOR_CONFIRMATION,
            reason=stage,
        )

        self.dialogue_request_pub.publish(request)

        self.get_logger().info(
            "[HRI DIRECTION] Question submitted | "
            f"stage={stage} | "
            f"language={request.language} | "
            f"human_direction={direction} | "
            f"reference={reference} | "
            f"robot_direction={resolved} | "
            f"retry={retry_count}/2 | "
            f"request={request.request_id}"
        )

        return True

    # --------------------------------------------------
    # DEMONSTRATION-SPECIFIC FINALIZATION
    # --------------------------------------------------

    def _finalize_demo_clarified_direction(self, candidate):
        """
        Finalize an explicit robot/person directional correction
        in demo mode.

        Accept corrections during:
        - reference clarification;
        - final directional confirmation.

        Preserve HRI ownership and the exact closing barrier.
        Never issue START directly.
        """
        if not getattr(
            self,
            "demo_robot_only_single_yes",
            False,
        ):
            return False

        scope = self._social_scope_key()

        turn_key = (
            self.active_interaction_id,
            self.pending_dialogue_request_id,
        )

        owner = self.mode_d_hri_turns.get(turn_key)

        accepted_stages = {
            "DIRECTION_REFERENCE_CLARIFICATION",
            "DIRECTION_FINAL_CONFIRMATION",
        }

        if not (
            isinstance(candidate, dict)
            and scope
            and scope == self._scope
            and candidate.get("scope") == scope
            and candidate.get("interaction_id")
                == self.active_interaction_id
            and self.pending_dialogue_scope == scope
            and owner is not None
            and owner == self.mode_d_hri_owner
            and self.pending_hri_close is None
            and self.active_dialogue_request_type
                in accepted_stages
        ):
            return False

        direction = self._normalize_direction(
            candidate.get("direction")
        )

        reference = str(
            candidate.get("reference") or ""
        ).strip().upper()

        if (
            direction not in {"LEFT", "RIGHT"}
            or reference not in {"PERSON", "ROBOT"}
        ):
            return False

        resolved = (
            (
                "RIGHT"
                if direction == "LEFT"
                else "LEFT"
            )
            if reference == "PERSON"
            else direction
        )

        candidate["resolved_robot_direction"] = resolved

        candidate["spatial_relation"] = (
            "FACE_TO_FACE_ASSUMED"
            if reference == "PERSON"
            else "ROBOT_REFERENCE"
        )

        candidate["final_confirmation_received"] = True

        candidate["final_confirmation_request_id"] = (
            self.pending_dialogue_request_id
        )

        self._direction_semantic_ready = False
        self._directional_announcement_complete = False
        self._directional_next_stage = None

        self._directional_finalization = {
            "scope": scope,
            "interaction_id": self.active_interaction_id,
            "request_id": self.pending_dialogue_request_id,
            "candidate": dict(candidate),
            "phase": "CLOSING_HRI",
            "announcement_id": "",
            "started_at": time.monotonic(),
            "demo_single_turn_consent": True,
            "demo_reference_clarified": True,
        }

        self.dialogue_started_at = None

        if not self._request_hri_close(
            "DEMO_DIRECTION_CLARIFIED"
        ):
            self._directional_finalization = None

            self._publish_wait(
                "DEMO_DIRECTION_HRI_CLOSE_UNAVAILABLE"
            )

            self._transition_to(
                STATE_WAITING,
                reason="DEMO_DIRECTION_HRI_CLOSE_UNAVAILABLE",
            )

            return False

        self._publish_wait(
            "DEMO_DIRECTION_HRI_CLOSURE_PENDING"
        )

        self._transition_to(
            STATE_WAITING,
            reason="DEMO_DIRECTION_HRI_CLOSURE_PENDING",
        )

        self.get_logger().info(
            "[HRI DEMO] Clarified direction accepted | "
            f"human={direction} | "
            f"robot={resolved} | "
            "final_question_skipped=True | "
            "navigation_authorized=False"
        )

        return True

    # --------------------------------------------------
    # DIRECTIONAL RESPONSE PROCESSING
    # --------------------------------------------------

    def _handle_directional_dialogue_response(self, msg):
        """
        Process perspective clarification and final confirmation.

        A perspective correction starts a new confirmation turn.
        An unclear answer triggers bounded retries.
        An explicit refusal retains the goal in WAIT.
        """
        import re

        candidate = getattr(
            self,
            "_direction_semantic_candidate",
            None,
        )

        if (
            not isinstance(candidate, dict)
            or candidate.get("scope") != self._scope
            or candidate.get("interaction_id")
                != self.active_interaction_id
            or str(msg.interaction_id)
                != self.active_interaction_id
            or str(msg.request_id)
                != self.pending_dialogue_request_id
            or self.pending_hri_close is not None
        ):
            self._publish_wait(
                "DIRECTIONAL_CONTEXT_INVALID"
            )
            return

        stage = str(
            self.active_dialogue_request_type or ""
        ).strip().upper()

        intent = str(
            msg.intent or ""
        ).strip().upper()

        utterance = str(
            msg.utterance or ""
        ).strip().lower()

        if intent == "REQUEST_STOP":
            self._direction_semantic_ready = False
            self._publish_wait("HUMAN_REQUESTED_STOP")
            self._transition_to(
                STATE_WAITING,
                reason="HUMAN_REQUESTED_STOP",
            )
            return

        if stage not in {
            "DIRECTION_REFERENCE_CLARIFICATION",
            "DIRECTION_FINAL_CONFIRMATION",
        }:
            self._publish_wait(
                "INVALID_DIRECTIONAL_DIALOGUE_STAGE"
            )
            return

        left = bool(
            re.search(
                r"\b(?:left|gauche|izquierda)\b",
                utterance,
            )
        )

        right = bool(
            re.search(
                r"\b(?:right|droite|derecha)\b",
                utterance,
            )
        )

        # Conflicting directions cannot be treated as consent.
        if left and right:
            self._handle_rejected_human_response()
            return

        requested_direction = str(
            candidate.get("direction", "NONE")
        ).strip().upper()

        mentioned_direction = (
            "LEFT" if left
            else "RIGHT" if right
            else requested_direction
        )

        interpretation = interpret_passage_direction(
            mentioned_direction,
            utterance,
        )

        reference_recognized = bool(
            interpretation is not None
            and interpretation.reference in {"PERSON", "ROBOT"}
        )

        correction = bool(
            reference_recognized
            and (
                stage == "DIRECTION_REFERENCE_CLARIFICATION"
                or interpretation.direction
                    != candidate.get("direction")
                or interpretation.reference
                    != candidate.get("reference")
            )
        )

        if correction:
            self.get_logger().info(
                "[HRI DIRECTION] Perspective correction | "
                f"old_direction={candidate.get('direction')} | "
                f"old_reference={candidate.get('reference')} | "
                f"new_direction={interpretation.direction} | "
                f"new_reference={interpretation.reference}"
            )

            candidate["direction"] = interpretation.direction
            candidate["reference"] = interpretation.reference
            candidate["explicit_reference"] = True
            candidate["final_confirmation_received"] = False
            candidate["resolved_robot_direction"] = "NONE"

            self.pending_human_direction = (
                interpretation.direction
            )

            self._direction_semantic_ready = False
            self.dialogue_retry_count = 0

            if (
                getattr(
                    self, "demo_robot_only_single_yes", False
                )
                and stage == "DIRECTION_REFERENCE_CLARIFICATION"
            ):
                if self._finalize_demo_clarified_direction(
                    candidate
                ):
                    return

                # Do not open another question while an HRI
                # closure is already pending.
                if self.pending_hri_close is not None:
                    return

            self._directional_next_stage = (
                "DIRECTION_FINAL_CONFIRMATION"
            )

            self.dialogue_started_at = None

            if not self._request_hri_close(
                "DIRECTIONAL_REFERENCE_UPDATED"
            ):
                self._directional_next_stage = None
                self._publish_wait(
                    "DIRECTIONAL_HRI_CLOSE_UNAVAILABLE"
                )
                self._transition_to(
                    STATE_WAITING,
                    reason="DIRECTIONAL_HRI_CLOSE_UNAVAILABLE",
                )
                return

            self._transition_to(
                STATE_WAITING,
                reason="DIRECTIONAL_REFERENCE_UPDATE_PENDING",
            )
            return

        # A standalone explicit negative answer is not silence.
        if self._handle_explicit_human_refusal(msg):
            return

        # Clarification requires an actual perspective.
        if stage == "DIRECTION_REFERENCE_CLARIFICATION":
            self._hri_retry_notice = "UNCLEAR"
            self._handle_rejected_human_response()
            return

        # In final confirmation, an unclear or rejected response
        # triggers a polite retry, not immediate indefinite WAIT.
        if intent != "CONFIRM":
            candidate["final_confirmation_received"] = False
            self._direction_semantic_ready = False

            self._hri_retry_notice = "UNCLEAR"
            self._handle_rejected_human_response()
            return

        direction = str(
            candidate.get("direction", "")
        ).strip().upper()

        reference = str(
            candidate.get("reference", "")
        ).strip().upper()

        if direction not in {"LEFT", "RIGHT"}:
            self._publish_wait(
                "INVALID_CONFIRMED_DIRECTION"
            )
            return

        if reference == "PERSON":
            resolved = (
                "RIGHT" if direction == "LEFT"
                else "LEFT"
            )
            spatial_relation = "FACE_TO_FACE_ASSUMED"

        elif reference == "ROBOT":
            resolved = direction
            spatial_relation = "ROBOT_REFERENCE"

        else:
            self._hri_retry_notice = "UNCLEAR"
            self._handle_rejected_human_response()
            return

        scope = self._social_scope_key()

        turn_key = (
            self.active_interaction_id,
            self.pending_dialogue_request_id,
        )

        owner = self.mode_d_hri_turns.get(turn_key)

        if (
            scope != candidate["scope"]
            or owner is None
            or owner != self.mode_d_hri_owner
            or self.pending_dialogue_scope != scope
        ):
            self._publish_wait(
                "DIRECTIONAL_FINAL_TURN_MISMATCH"
            )
            return

        candidate["resolved_robot_direction"] = resolved
        candidate["spatial_relation"] = spatial_relation
        candidate["final_confirmation_received"] = True
        candidate["final_confirmation_request_id"] = (
            self.pending_dialogue_request_id
        )

        self._direction_semantic_ready = False
        self._directional_announcement_complete = False

        finalization = {
            "scope": scope,
            "interaction_id": self.active_interaction_id,
            "request_id": self.pending_dialogue_request_id,
            "candidate": dict(candidate),
            "phase": "CLOSING_HRI",
            "announcement_id": "",
            "started_at": time.monotonic(),
        }

        self._directional_finalization = finalization
        self.dialogue_started_at = None

        if not self._request_hri_close(
            "DIRECTIONAL_FINAL_CONFIRMATION"
        ):
            self._directional_finalization = None

            self._publish_wait(
                "DIRECTIONAL_HRI_CLOSE_UNAVAILABLE"
            )

            self._transition_to(
                STATE_WAITING,
                reason="DIRECTIONAL_HRI_CLOSE_UNAVAILABLE",
            )
            return

        self._publish_wait(
            "DIRECTIONAL_HRI_CLOSURE_PENDING"
        )

        self._transition_to(
            STATE_WAITING,
            reason="DIRECTIONAL_HRI_CLOSURE_PENDING",
        )

        self.get_logger().info(
            "[HRI DIRECTION] Final confirmation received | "
            f"requested={direction} | "
            f"reference={reference} | "
            f"resolved_robot_direction={resolved} | "
            f"spatial_relation={spatial_relation} | "
            "navigation_authorized=False"
        )

    # --------------------------------------------------
    # FINAL ANNOUNCEMENT CONTENT
    # --------------------------------------------------

    def _directional_final_announcement_text(self, candidate):
        """Announce confirmed robot-relative passage in fr, en, es."""
        direction = str(
            candidate["resolved_robot_direction"]
        ).strip().upper()

        reference = str(
            candidate["reference"]
        ).strip().upper()

        if direction not in {"LEFT", "RIGHT"}:
            raise ValueError("UNRESOLVED_ROBOT_DIRECTION")

        if reference not in {"PERSON", "ROBOT"}:
            raise ValueError("DIRECTION_REFERENCE_UNRESOLVED")

        language = str(self.language or "en").lower()[:2]

        if language not in {"fr", "en", "es"}:
            language = "en"

        sides = {
            "fr": {"LEFT": "gauche", "RIGHT": "droite"},
            "en": {"LEFT": "left", "RIGHT": "right"},
            "es": {"LEFT": "izquierda", "RIGHT": "derecha"},
        }

        side = sides[language][direction]

        if language == "fr":
            if reference == "PERSON":
                return (
                    "J'ai bien compris votre indication. "
                    "En supposant que nous nous faisons face, "
                    f"je vais chercher un passage à ma {side}, "
                    "en respectant votre espace et la distance de sécurité."
                )

            return (
                "J'ai bien compris votre indication. "
                f"Je vais chercher un passage à ma {side}, "
                "en respectant votre espace et la distance de sécurité."
            )

        if language == "es":
            if reference == "PERSON":
                return (
                    "He comprendido su indicación. "
                    "Suponiendo que estamos frente a frente, "
                    f"buscaré un paso por mi {side}, "
                    "respetando su espacio personal "
                    "y manteniendo una distancia segura."
                )

            return (
                "He comprendido su indicación. "
                f"Buscaré un paso por mi {side}, "
                "respetando su espacio personal "
                "y manteniendo una distancia segura."
            )

        if reference == "PERSON":
            return (
                "I understand your instruction. "
                "Assuming we are facing each other, "
                f"I will look for a passage on my {side}, "
                "while respecting your personal space "
                "and maintaining a safe distance."
            )

        return (
            "I understand your instruction. "
            f"I will look for a passage on my {side}, "
            "while respecting your personal space "
            "and maintaining a safe distance."
        )

    # --------------------------------------------------
    # FINAL ANNOUNCEMENT PUBLICATION
    # --------------------------------------------------

    def _publish_directional_final_announcement(self):
        """Publish the confirmed side without initiating movement."""
        from g1_social_msgs.msg import ExplanationText

        finalization = self._directional_finalization

        if (
            finalization is None
            or finalization["phase"] != "READY_TO_ANNOUNCE"
            or self._social_scope_key() != finalization["scope"]
        ):
            return False

        candidate = finalization["candidate"]

        decision_id = (
            f"DIRECTION_FINAL_{uuid.uuid4().hex}"
        )

        message = ExplanationText()
        message.header.stamp = self.get_clock().now().to_msg()
        message.decision_id = decision_id

        message.language = self.language
        message.text = (
            self._directional_final_announcement_text(
                candidate
            )
        )

        message.fallback_language = "en"

        # English is constructed from the confirmed semantics,
        # not from an unverified free-form translation.
        original_language = self.language

        try:
            self.language = "en"
            message.fallback_text = (
                self._directional_final_announcement_text(
                    candidate
                )
            )
        finally:
            self.language = original_language

        message.provider = "g1_robot_collaboration"
        message.model = ""
        message.used_fallback = False
        message.used_cache = False
        message.speech_kind = "DIALOGUE"

        message.context_stamp = message.header.stamp
        message.navigation_goal_id = finalization["scope"][0]
        message.navigation_state = self.navigation_state
        message.navigation_active = False
        message.social_conflict_active = True

        finalization["announcement_id"] = decision_id
        finalization["phase"] = "ANNOUNCING"
        finalization["started_at"] = time.monotonic()

        self.directional_announcement_pub.publish(
            message
        )

        return True

    # --------------------------------------------------
    # OMS-08 — REPORT DIRECTIONAL AGREEMENT
    # --------------------------------------------------

    def _report_closed_directional_agreement(self, finalization):
        """
        Report a terminal directional agreement after
        confirmed HRI closure and final speech completion.

        Preserve:
            - the original human-requested direction;
            - the resolved robot-relative direction;
            - the confirmed social permission;
            - the existing directional execution policy.

        OMS-08 closes negotiation only.
        It does not authorize navigation or revoke constraints.
        """
        if not self._coordination_enabled:
            return False

        entry = self._coordinated_dialogue_entry

        # ==================================================
        # COMMON — SOCIAL EPISODE ADMISSION
        # ==================================================

        if (
            entry is None
            or not self._scope
            or self._denied_scope
            or self._refusal_transaction is not None
            or self._adaptation is not None
            or self.pending_terminal_stop is not None
        ):
            return False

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
            return False

        # ==================================================
        # DIRECTIONAL FINALIZATION — EXACT OWNERSHIP
        # ==================================================

        if (
            not isinstance(finalization, dict)
            or finalization is not self._directional_finalization
            or finalization.get("phase") != "ANNOUNCED"
            or finalization.get("scope") != scope
            or not self._directional_announcement_complete
            or not self._direction_semantic_ready
        ):
            return False

        candidate = finalization.get("candidate")

        if not isinstance(candidate, dict):
            return False

        if (
            candidate.get("scope") != scope
            or candidate.get("final_confirmation_received")
                is not True
            or candidate.get("interaction_id")
                != finalization.get("interaction_id")
            or candidate.get("final_confirmation_request_id")
                != finalization.get("request_id")
            or self._directional_confirmed_scope != scope
            or self._directional_confirmed_interaction_id
                != finalization.get("interaction_id")
        ):
            return False

        # ==================================================
        # AGREEMENT — PRESERVE HUMAN AND ROBOT REFERENCES
        # ==================================================

        requested = self._normalize_direction(
            candidate.get("direction")
        )

        resolved = self._normalize_direction(
            candidate.get("resolved_robot_direction")
        )

        if (
            requested not in {"LEFT", "RIGHT"}
            or resolved not in {"LEFT", "RIGHT"}
            or self.confirmed_human_direction != requested
            or self.confirmed_human_intent != "ALLOW_PASSAGE"
            or self.dialogue_outcome != "ALLOW_CONFIRMED"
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
            or self._hri_retry_after_close is not None
            or getattr(
                self,
                "_hri_detached_close",
                None,
            ) is not None
            or getattr(
                self,
                "_directional_next_stage",
                None,
            ) is not None
        ):
            return False

        # ==================================================
        # OMS-08 — TERMINAL AGREEMENT PUBLICATION
        # ==================================================

        return self._mode_coordination.publish_dialogue_finished(
            context=context,
            outcome="AGREEMENT",
            dialogue_still_required=False,
            resolution_mode="D",
        )
    
    # --------------------------------------------------
    # CONFIRMED DIRECTIONAL CONSENT
    # --------------------------------------------------

    def _complete_directional_final_speech(self, msg):
        """
        Commit confirmed directional consent after the exact
        final announcement completes.

        Report the terminal agreement to OMS-08 without
        changing the effective directional execution policy.

        Return True only if this speech status belongs to
        the directional finalization transaction.
        """
        finalization = getattr(
            self,
            "_directional_finalization",
            None,
        )

        if not isinstance(finalization, dict):
            return False

        if (
            finalization.get("phase") != "ANNOUNCING"
            or str(msg.decision_id or "").strip()
                != finalization.get("announcement_id")
        ):
            return False

        state = str(msg.state or "").strip().upper()

        if state not in {"COMPLETED", "FAILED", "CANCELED"}:
            return True

        # ==================================================
        # SPEECH FAILURE — EXISTING TECHNICAL RECOVERY
        # ==================================================

        if state != "COMPLETED":
            finalization["phase"] = "FAILED"
            self._directional_announcement_complete = False
            self._direction_semantic_ready = False

            self._begin_autonomous_readaptation_announcement(
                "HRI_TECHNICAL_FAILURE"
            )
            return True

        # ==================================================
        # DIRECTIONAL CONFIRMATION — EXACT SOCIAL CONTEXT
        # ==================================================

        candidate = finalization.get("candidate")
        scope = self._social_scope_key()

        if (
            not isinstance(candidate, dict)
            or scope != finalization.get("scope")
            or scope != candidate.get("scope")
            or self._released
            or self._denied_scope
            or self.pending_terminal_stop is not None
            or candidate.get("final_confirmation_received")
                is not True
            or candidate.get("final_confirmation_request_id")
                != finalization.get("request_id")
            or candidate.get("interaction_id")
                != finalization.get("interaction_id")
        ):
            finalization["phase"] = "FAILED"

            self._begin_autonomous_readaptation_announcement(
                "HRI_TURN_UNAVAILABLE"
            )
            return True

        # ==================================================
        # DIRECTION — PRESERVE BOTH SPATIAL REFERENCES
        # ==================================================

        requested = self._normalize_direction(
            candidate.get("direction")
        )

        resolved = self._normalize_direction(
            candidate.get("resolved_robot_direction")
        )

        if (
            requested not in {"LEFT", "RIGHT"}
            or resolved not in {"LEFT", "RIGHT"}
        ):
            finalization["phase"] = "FAILED"

            self._begin_autonomous_readaptation_announcement(
                "HRI_TURN_UNAVAILABLE"
            )
            return True

        # ==================================================
        # CONSENT — RECORD ORIGINAL HUMAN PERMISSION
        # ==================================================

        self.confirmed_human_intent = "ALLOW_PASSAGE"
        self.confirmed_human_direction = requested
        self.dialogue_outcome = "ALLOW_CONFIRMED"
        self.authorized_episode_key = scope
        self.executed_social_scope = None

        person_scope = self._mode_d_person_scope(
            self.active_person_id
        )

        case = self._mode_d_case(person_scope)

        if case is not None:
            case["confirmed_intent"] = "ALLOW_PASSAGE"
            case["confirmed_direction"] = requested
            case["dialogue_outcome"] = "ALLOW_CONFIRMED"
            case["hri_closed"] = True

        # ==================================================
        # HRI — PRESERVE EXACT CONFIRMATION IDENTITY
        # ==================================================

        self._directional_confirmed_scope = scope

        self._directional_confirmed_interaction_id = (
            finalization["interaction_id"]
        )

        self._clear_pending_human_preference()

        self.dialogue_retry_count = 0
        self.dialogue_speech_retry_count = 0

        # ==================================================
        # FINALIZATION — CONFIRMED AND ANNOUNCED
        # ==================================================

        finalization["phase"] = "ANNOUNCED"

        self._directional_announcement_complete = True
        self._direction_semantic_ready = True

        self.get_logger().info(
            "[HRI DIRECTION] Confirmed and announced | "
            f"human={requested} | robot={resolved} | "
            "next=DIRECTIONAL_NAV2_HANDOFF"
        )

        # ==================================================
        # OMS-08 — NEGOTIATION COMPLETED
        # ==================================================

        self._report_closed_directional_agreement(
            finalization
        )

        # ==================================================
        # MODE D — EXISTING DIRECTIONAL RESOLUTION
        # ==================================================

        self._release_navigation(requested)

        return True

