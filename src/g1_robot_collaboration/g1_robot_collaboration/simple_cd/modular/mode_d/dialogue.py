"""Dialogue-based social resolution policies for configuration N-D.

Workflow:
    Initialize negotiated social resolution through the central FSM.
    Restore applicable retained consent before starting a new dialogue.
    Collect human preferences through bounded HRI transactions.
    Distinguish consent, directional requests, refusal, silence,
    ambiguous responses and technical communication failures.

Flow:
    ┌──────────────────────────────────────────────────────────┐
    │                   fsm/resolution.py                      │
    │                  Central policy dispatch                 │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │               _enter_mode_d_resolution()                │
    │                      NEGOTIATE                          │
    │               Initialize dialogue context               │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │             _start_human_initiative_window()            │
    │                  Check HRI availability                 │
    └────────────────────────────┬─────────────────────────────┘
                                 │
                  ┌──────────────┴───────────────┐
                  ▼                              ▼
    ┌───────────────────────────┐ ┌────────────────────────────┐
    │      HRI unavailable      │ │       HRI available        │
    │       adaptation/         │ │      Dialogue request      │
    └───────────────────────────┘ └──────────────┬─────────────┘
                                                 ▼
                                  ┌────────────────────────────┐
                                  │     WAITING_FOR_HUMAN      │
                                  │     Await human response   │
                                  └──────────────┬─────────────┘
                                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                 _human_intent_callback()                │
    │             Validate exact HRI transaction              │
    │                 Dispatch human response                 │
    └────────────────────────────┬─────────────────────────────┘
                                 │
          ┌──────────────┬───────┴────────┬──────────────┐
          ▼              ▼                ▼              ▼
    ┌────────────┐ ┌────────────┐ ┌──────────────┐ ┌─────────────┐
    │ Direction  │ │ Permission │ │   Refusal    │ │ No response │
    │ preference │ │            │ │              │ │ Audio fault │
    │            │ │ Confirm    │ │  refusal.py  │ │             │
    │ Directional│ │ intent     │ │              │ │ adaptation/ │
    │ policy     │ │            │ │     WAIT     │ │             │
    └──────┬─────┘ └──────┬─────┘ └──────────────┘ └─────────────┘
           │              │
           └──────┬───────┘
                  ▼
    ┌──────────────────────────────────────────────────────────┐
    │               Confirmed resolution context              │
    │                 Shared execution guards                 │
    └──────────────────────────────────────────────────────────┘

Unclear response and dialogue retry:
    ┌──────────────────────────────────────────────────────────┐
    │         Unrecognized response / Retryable timeout       │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                Evaluate dialogue retry budget           │
    └────────────────────────────┬─────────────────────────────┘
                                 │
                  ┌──────────────┴───────────────┐
                  ▼                              ▼
    ┌───────────────────────────┐ ┌────────────────────────────┐
    │      Budget available     │ │       Budget exhausted     │
    │                           │ │                            │
    │    Close current HRI      │ │        adaptation/         │
    └─────────────┬─────────────┘ └────────────────────────────┘
                  ▼
    ┌───────────────────────────┐
    │    Confirm HRI closure    │
    │      communication/       │
    └─────────────┬─────────────┘
                  ▼
    ┌───────────────────────────┐
    │    Retry dialogue turn    │
    │  Preserve pending intent  │
    └───────────────────────────┘

Retained consent:
    ┌──────────────────────────────────────────────────────────┐
    │              Previously confirmed permission           │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                Identity and semantic checks             │
    │          Goal - Tracking session - Person               │
    │          Direction - Reference - Confirmation          │
    └────────────────────────────┬─────────────────────────────┘
                                 │
                  ┌──────────────┴───────────────┐
                  ▼                              ▼
    ┌───────────────────────────┐ ┌────────────────────────────┐
    │      Invalid context      │ │       Valid context        │
    │        Reject reuse       │ │ Restore confirmed consent  │
    └───────────────────────────┘ └────────────────────────────┘

Integration:
    fsm/resolution.py
        Provides central social resolution dispatch.

    fsm/goal_context.py
        Maintains navigation goal and participant identity.

    direction_semantics.py
        Interprets spatial references and ambiguous directions.

    directional_confirmation.py
        Handles directional clarification and final confirmation.

    refusal.py
        Handles explicit human refusal.

    communication/hri_transactions.py
        Provides shared HRI transaction mechanisms.

    adaptation/
        Handles authorized autonomous readaptation.

    execution/
        Provides guarded navigation release and Nav2 handoff.

Constraints:
    - Preserve exact dialogue transaction identity.
    - Preserve existing method override and delegation chains.
    - Distinguish refusal from recognition failure.
    - Distinguish human silence from technical audio failure.
    - Do not infer consent from ambiguous spatial expressions.
    - Preserve directional confirmation evidence.
    - Human permission does not authorize physical motion.
    - Preserve the original public navigation goal.
"""

import copy
import re
import time

from .direction_semantics import interpret_passage_direction

from g1_social_common.collaboration_states import (
    STATE_WAITING,
    STATE_WAITING_FOR_HUMAN,
    STATE_WAITING_FOR_CONFIRMATION,
)
from g1_social_common.dialogue_texts import get_dialogue_text


class ModeDDialogueMixin:
    """Provide configuration-specific negotiated dialogue policies."""

    # --------------------------------------------------
    # MODE-D RESOLUTION ENTRY
    # --------------------------------------------------

    def _enter_mode_d_resolution(self):
        """Initialize the negotiated resolution policy."""

        self.dialogue_response_timeout_sec = min(
            15.0,
            float(self.dialogue_response_timeout_sec),
        )

        self.dialogue_retry_count = 0
        self.dialogue_speech_retry_count = 0

        self._hri_retry_after_close = None
        self._hri_retry_notice = "MISSED"
        self._hri_nav_fallback_active = False

        self._start_human_initiative_window()

    # --------------------------------------------------
    # RETAINED HUMAN CONSENT
    # --------------------------------------------------

    def _restore_retained_same_person_consent(self):
        """
        Restore an already confirmed human permission.

        Reuse requires the exact same public navigation goal,
        person ID and tracking session.

        A new social episode may have a different identity,
        but no new human permission is inferred.

        This method does not authorize physical motion.
        """
        import copy

        retained = getattr(
            self,
            "_retained_same_person_consent",
            None,
        )

        if not isinstance(retained, dict):
            return False

        scope = self._social_scope_key()

        if (
            not scope
            or len(scope) != 5
            or not all(scope)
            or self._scope != scope
            or retained.get("scope") != scope
            or scope[0] != self.active_navigation_goal_id
            or self.interaction != "dialogue"
            or self._denied_scope
            or self.pending_terminal_stop is not None
        ):
            return False

        requested = self._normalize_direction(
            retained.get("direction")
        )

        if requested not in {"NONE", "LEFT", "RIGHT"}:
            return False

        finalization = retained.get("finalization")
        restored_finalization = None

        if requested in {"LEFT", "RIGHT"}:
            if not isinstance(finalization, dict):
                return False

            candidate = finalization.get("candidate")

            if not isinstance(candidate, dict):
                return False

            reference = str(
                candidate.get("reference") or ""
            ).strip().upper()

            resolved = str(
                candidate.get("resolved_robot_direction") or ""
            ).strip().upper()

            original_direction = str(
                candidate.get("direction") or ""
            ).strip().upper()

            interaction_id = str(
                retained.get("interaction_id") or ""
            ).strip()

            if reference == "PERSON":
                expected = (
                    "RIGHT" if requested == "LEFT"
                    else "LEFT"
                )
                expected_relation = "FACE_TO_FACE_ASSUMED"

            elif reference == "ROBOT":
                expected = requested
                expected_relation = "ROBOT_REFERENCE"

            else:
                return False

            if not (
                interaction_id
                and finalization.get("phase") == "ANNOUNCED"
                and candidate.get(
                    "final_confirmation_received"
                ) is True
                and original_direction == requested
                and resolved == expected
                and candidate.get("spatial_relation")
                    == expected_relation
                and candidate.get("interaction_id")
                    == interaction_id
                and finalization.get("interaction_id")
                    == interaction_id
                and candidate.get(
                    "final_confirmation_request_id"
                ) == finalization.get("request_id")
            ):
                return False

            restored_finalization = copy.deepcopy(
                finalization
            )

            # The human decision is retained, but its new
            # social episode receives a new canonical scope.
            restored_finalization["scope"] = scope
            restored_finalization["candidate"]["scope"] = scope

        # The original human permission is restored only
        # after every semantic and identity check succeeds.
        self.confirmed_human_intent = "ALLOW_PASSAGE"
        self.confirmed_human_direction = requested
        self.dialogue_outcome = "ALLOW_CONFIRMED"
        self.authorized_episode_key = scope

        if restored_finalization is not None:
            self._directional_finalization = (
                restored_finalization
            )
            self._directional_announcement_complete = True
            self._direction_semantic_ready = True
            self._directional_confirmed_scope = scope
            self._directional_confirmed_interaction_id = (
                str(retained["interaction_id"])
            )

        else:
            # A simple YES grants passage without
            # imposing a directional preference.
            self._directional_finalization = None
            self._directional_announcement_complete = False
            self._direction_semantic_ready = False
            self._directional_confirmed_scope = None
            self._directional_confirmed_interaction_id = ""

        self._retained_same_person_consent = None

        self.get_logger().info(
            "[SOCIAL CONSENT] Previous permission restored | "
            f"goal={scope[0]} | "
            f"person={scope[4]} | "
            f"tracking_session={scope[3]} | "
            f"human_direction={requested} | "
            "dialogue_repeated=False | "
            "motion_authorized=False"
        )

        return True

    # --------------------------------------------------
    # HUMAN INITIATIVE
    # --------------------------------------------------

    def _start_human_initiative_window(self):
        """Offer the person an initial turn before clarification."""
        if (
            not self._scope
            or self._released
            or self._denied_scope
            or self.pending_terminal_stop is not None
        ):
            return

        if (
            self.pending_hri_close is not None
            or self.pending_dialogue_request_id
            or self.dialogue_audio_recovery_pending
            or getattr(self, "_hri_detached_close", None) is not None
        ):
            self._begin_autonomous_readaptation_announcement(
                "HRI_TURN_UNAVAILABLE"
            )
            return

        if getattr(
            self,
            "demo_robot_only_single_yes",
            False,
        ):
            self.get_logger().info(
                "[HRI DEMO] Skipping human initiative window | "
                "next=ROBOT_PASSAGE_QUESTION"
            )

            return self._request_passage_clarification()

        request = self._new_dialogue_request()

        if request is None:
            self._begin_autonomous_readaptation_announcement(
                "HRI_TURN_UNAVAILABLE"
            )
            return


        request.request_type = "HUMAN_INITIATIVE_WINDOW"
        request.context = "SOCIAL_CONFLICT"
        request.question = ""
        request.intent_to_confirm = ""
        request.direction_to_confirm = "NONE"
        request.robot_initiated = False
        request.response_timeout = float(
            self.human_initiative_timeout_sec
        )

        self.active_dialogue_request_type = request.request_type
        self.waiting_for_human_initiative = True
        self.dialogue_outcome = "PENDING"
        self.dialogue_started_at = time.monotonic()

        self._transition_to(
            STATE_WAITING_FOR_HUMAN,
            reason="HUMAN_INITIATIVE_WINDOW",
        )

        self.dialogue_request_pub.publish(request)

    # --------------------------------------------------
    # PASSAGE CLARIFICATION
    # --------------------------------------------------

    def _request_passage_clarification(self):
        """Ask for passage clarification using the existing HRI policy."""
        if (
            not self._scope
            or self._released
            or self._denied_scope
        ):
            return

        if (
            self.pending_hri_close is not None
            or self.pending_dialogue_request_id
            or getattr(self, "_hri_detached_close", None) is not None
        ):
            self._begin_autonomous_readaptation_announcement(
                "HRI_TURN_UNAVAILABLE"
            )
            return

        request = self._new_dialogue_request()

        if request is None:
            self._begin_autonomous_readaptation_announcement(
                "HRI_TURN_UNAVAILABLE"
            )
            return

        request.request_type = "PASSAGE_CLARIFICATION"
        request.context = "SOCIAL_CONFLICT"
        request.question = get_dialogue_text(
            "passage",
            self.language,
        )

        request.intent_to_confirm = ""
        request.direction_to_confirm = "NONE"
        request.robot_initiated = True
        request.response_timeout = min(
            15.0,
            float(self.dialogue_response_timeout_sec),
        )

        self.active_dialogue_request_type = request.request_type
        self.waiting_for_human_initiative = False
        self.dialogue_outcome = "PENDING"
        self.dialogue_started_at = time.monotonic()

        self._transition_to(
            STATE_WAITING_FOR_HUMAN,
            reason="PASSAGE_CLARIFICATION_REQUESTED",
        )

        self.dialogue_request_pub.publish(request)

    # --------------------------------------------------
    # HUMAN INTENT DISPATCH
    # --------------------------------------------------

    def _human_intent_callback(self, msg):
        """
        Route the exact current HRI response.

        Human silence -> announce, then Mode C.
        Audio failure -> technical announcement, then Mode C.
        Explicit NO -> existing 180-second refusal procedure.
        Direction correction -> existing directional finalization.

        No direct Nav2 START is issued here.
        """
        import re

        if not self._scope or self._released:
            return

        source = str(
            msg.source or ""
        ).strip().upper()

        intent = str(
            msg.intent or ""
        ).strip().upper()

        interaction_id = str(
            msg.interaction_id or ""
        ).strip()

        request_id = str(
            msg.request_id or ""
        ).strip()

        current_turn = bool(
            self.active_interaction_id
            and self.pending_dialogue_request_id
            and interaction_id == self.active_interaction_id
            and request_id == self.pending_dialogue_request_id
        )

        if not current_turn:
            return

        if self.pending_hri_close is not None:
            return

        technical_sources = {
            "ROBOT_SPEECH_FAILED",
            "ROBOT_SPEECH_TIMEOUT",
            "DIALOGUE_REQUEST_REJECTED",
            "AUDIO_TERMINATION_UNCONFIRMED",
        }

        # A real human-response timeout is not a refusal
        # and does not require another question.
        if source in {
            "HUMAN_RESPONSE_TIMEOUT",
            "TIMEOUT",
        }:
            self._hri_retry_notice = "MISSED"
            self._begin_autonomous_readaptation_announcement(
                "NO_HUMAN_RESPONSE"
            )
            return

        if source in technical_sources:
            self._begin_autonomous_readaptation_announcement(
                "HRI_TECHNICAL_FAILURE"
            )
            return

        directional_stages = {
            "DIRECTION_REFERENCE_CLARIFICATION",
            "DIRECTION_FINAL_CONFIRMATION",
        }

        stage = str(
            self.active_dialogue_request_type or ""
        ).strip().upper()

        # In demo mode, an explicit correction received during
        # final confirmation must not become REJECT.
        #
        # The existing directional handler already handles
        # corrections during reference clarification.
        if (
            getattr(
                self,
                "demo_robot_only_single_yes",
                False,
            )
            and stage == "DIRECTION_FINAL_CONFIRMATION"
        ):
            spoken = re.sub(
                r"[,.!?;:]+",
                " ",
                str(msg.utterance or "").lower(),
            )

            spoken = " ".join(spoken.split())

            match = re.fullmatch(
                r"no\s+(?:on\s+)?your\s+(left|right)",
                spoken,
            )

            if match is not None:
                candidate = getattr(
                    self,
                    "_direction_semantic_candidate",
                    None,
                )

                corrected_direction = (
                    match.group(1).upper()
                )

                passage = interpret_passage_direction(
                    corrected_direction,
                    msg.utterance,
                )

                if (
                    isinstance(candidate, dict)
                    and candidate.get("scope") == self._scope
                    and candidate.get("interaction_id")
                        == interaction_id
                    and passage is not None
                    and passage.reference == "ROBOT"
                ):
                    candidate["direction"] = (
                        corrected_direction
                    )
                    candidate["reference"] = "ROBOT"
                    candidate["explicit_reference"] = True

                    candidate[
                        "resolved_robot_direction"
                    ] = "NONE"

                    candidate[
                        "final_confirmation_received"
                    ] = False

                    self.pending_human_direction = (
                        corrected_direction
                    )

                    self._direction_semantic_ready = False
                    self.dialogue_retry_count = 0

                    if self._finalize_demo_clarified_direction(
                        candidate
                    ):
                        return

                    if self.pending_hri_close is not None:
                        return

                    self._publish_wait(
                        "DIRECTION_CORRECTION_NOT_FINALIZED"
                    )
                    return

        if stage in directional_stages:
            # Keep the transcript tied to this validated turn during dispatch.
            # The handler can resolve the reply, refuse, or schedule a retry.
            self._directional_spoken_turn = (
                (interaction_id, request_id)
                if str(msg.utterance or "").strip()
                else None
            )
            try:
                return self._handle_directional_dialogue_response(msg)
            finally:
                self._directional_spoken_turn = None

        if self._spatial_response_is_ambiguous(msg):
            self.get_logger().warning(
                "[HRI SPATIAL AMBIGUITY] "
                f"utterance={msg.utterance!r} | "
                f"intent={intent} | "
                f"direction={msg.direction} | "
                "authorization=False | "
                "action=REQUEST_CLARIFICATION"
            )

            self._direction_semantic_candidate = None
            self._direction_semantic_ready = False

            self._hri_retry_notice = "UNCLEAR"
            self._handle_rejected_human_response()
            return

        if self._handle_explicit_human_refusal(msg):
            return

        if intent == "REJECT":
            self._handle_rejected_human_response()
            return

        # Preserve the perspective of the initial answer.
        if self.fsm_state == STATE_WAITING_FOR_HUMAN:
            direction = self._normalize_direction(
                msg.direction
            )

            expected = {
                "REQUEST_LEFT": "LEFT",
                "REQUEST_RIGHT": "RIGHT",
            }.get(intent)

            if (
                expected is not None
                and direction == "NONE"
            ):
                direction = expected

            if (
                intent in {
                    "REQUEST_LEFT",
                    "REQUEST_RIGHT",
                    "ALLOW_PASSAGE",
                    "CONFIRM",
                }
                and direction in {"LEFT", "RIGHT"}
                and (
                    expected is None
                    or expected == direction
                )
            ):
                passage = interpret_passage_direction(
                    direction,
                    msg.utterance,
                )

                if passage is not None:
                    self._direction_semantic_candidate = {
                        "scope": self._scope,
                        "interaction_id": interaction_id,
                        "request_id": request_id,
                        "direction": passage.direction,
                        "reference": passage.reference,
                        "explicit_reference": (
                            passage.explicit_reference
                        ),
                        "resolved_robot_direction": "NONE",
                        "final_confirmation_received": False,
                    }

                    self._direction_semantic_ready = False

                    self.get_logger().info(
                        "[HRI DIRECTION] Candidate captured | "
                        f"direction={passage.direction} | "
                        f"reference={passage.reference} | "
                        f"interaction={interaction_id} | "
                        "authorization=False"
                    )

        return super()._human_intent_callback(msg)

    # --------------------------------------------------
    # INITIAL INTENT NORMALIZATION
    # --------------------------------------------------

    def _handle_initial_human_intent(self, intent, direction):
        """
        Normalize the initial human response.

        Demo mode:
            - YES without direction -> Mode C, through
              _request_intent_confirmation().
            - Explicit LEFT/RIGHT -> Mode D, through
              _request_intent_confirmation().
            - No additional final confirmation question.

        Normal mode:
            - Preserve the complete confirmation protocol.

        This method never authorizes navigation directly.
        """
        intent = str(intent or "").strip().upper()
        direction = self._normalize_direction(direction)

        requested_directions = {
            "REQUEST_LEFT": "LEFT",
            "REQUEST_RIGHT": "RIGHT",
        }

        # ---------------------------------------------
        # EXPLICIT DIRECTIONAL REQUEST
        # ---------------------------------------------

        if intent in requested_directions:
            expected = requested_directions[intent]

            if direction not in {"NONE", expected}:
                self.get_logger().warning(
                    "[HRI] Contradictory directional request | "
                    f"intent={intent} | "
                    f"direction={direction}"
                )

                self._handle_rejected_human_response()
                return

            self.get_logger().info(
                "[HRI] Explicit directional request | "
                f"direction={expected} | "
                "next=INTENT_CONFIRMATION_ROUTING"
            )

            return super()._handle_initial_human_intent(
                "ALLOW_PASSAGE",
                expected,
            )

        # ---------------------------------------------
        # DIRECTION PROVIDED WITH CONFIRM
        # ---------------------------------------------

        if (
            intent == "CONFIRM"
            and self.waiting_for_human_initiative
            and direction in {"LEFT", "RIGHT"}
        ):
            self.get_logger().info(
                "[HRI] Directed confirmation | "
                f"direction={direction} | "
                "next=INTENT_CONFIRMATION_ROUTING"
            )

            return super()._handle_initial_human_intent(
                "ALLOW_PASSAGE",
                direction,
            )

        # ---------------------------------------------
        # ALL OTHER HUMAN RESPONSES
        # ---------------------------------------------

        # Includes:
        # - YES / CONFIRM without direction
        # - ALLOW_PASSAGE without direction
        # - DENY_PASSAGE
        # - REJECT
        # - REQUEST_STOP
        # - REQUEST_FOLLOW
        #
        # The parent handles intent normalization.
        # _request_intent_confirmation() decides whether
        # the demo shortcut is active.

        return super()._handle_initial_human_intent(
            intent,
            direction,
        )

    # --------------------------------------------------
    # UNRECOGNIZED HUMAN RESPONSE
    # --------------------------------------------------

    def _handle_rejected_human_response(self):
        """
        Retry an unrecognized human response.

        Preserve pending semantic context during confirmation.
        A recognition failure is not a human refusal.
        """
        request_type = str(
            self.active_dialogue_request_type or ""
        ).strip().upper()

        if request_type not in {
            "INTENT_CONFIRMATION",
            "ALTERNATIVE_PROPOSAL",
            "DIRECTION_REFERENCE_CLARIFICATION",
            "DIRECTION_FINAL_CONFIRMATION",
        }:
            # No confirmed proposition is being clarified.
            self._clear_pending_human_preference()

        # During confirmation, retain:
        # - pending_human_intent
        # - pending_human_direction
        # The next question must confirm the same proposition.

        self._hri_retry_notice = "UNCLEAR"

        self.get_logger().warning(
            "[HRI] Unrecognized human response | "
            f"request_type={request_type} | "
            f"pending_intent={self.pending_human_intent} | "
            f"pending_direction={self.pending_human_direction} | "
            "action=RETRY_SAME_QUESTION"
        )

        self._handle_dialogue_timeout()

    # --------------------------------------------------
    # BOUNDED DIALOGUE RETRIES
    # --------------------------------------------------

    def _handle_dialogue_timeout(self, retry_reason=None):
        """
        Close a timed-out HRI turn before bounded retries.

        Directional dialogue: maximum two reminders.
        Other dialogue types: preserve the existing limit.
        """
        if (
            not self._scope
            or self._released
            or self._denied_scope
            or self.pending_terminal_stop is not None
            or self.pending_hri_close is not None
            or getattr(
                self,
                "_hri_nav_fallback_active",
                False,
            )
        ):
            return

        if (
            not self.active_interaction_id
            or not self.pending_dialogue_request_id
        ):
            self._begin_autonomous_readaptation_announcement(
                "HRI_TURN_UNAVAILABLE"
            )
            return

        initiative = bool(
            self.waiting_for_human_initiative
        )

        request_type = str(
            self.active_dialogue_request_type or ""
        ).strip().upper()

        directional = request_type in {
            "DIRECTION_REFERENCE_CLARIFICATION",
            "DIRECTION_FINAL_CONFIRMATION",
        }

        if (
            request_type == "DIRECTION_REFERENCE_CLARIFICATION"
            and retry_reason is None
            and getattr(self, "_directional_spoken_turn", None)
                == (self.active_interaction_id, self.pending_dialogue_request_id)
        ):
            retry_reason = "UNRECOGNIZED_REPLY"

        max_retries = 2 if directional else 3

        if initiative:
            # Preserve the existing initiative-window behavior.
            self.dialogue_retry_count = 0

        elif self.dialogue_retry_count >= max_retries:
            unclear = (
                getattr(self, "_hri_retry_notice", "MISSED")
                == "UNCLEAR"
            )

            fallback_reason = (
                "UNUSABLE_HUMAN_RESPONSE"
                if unclear
                else "NO_HUMAN_RESPONSE"
            )

            self.get_logger().info(
                "[HRI RETRY] Limit reached | "
                f"stage={request_type} | "
                f"retries={self.dialogue_retry_count} | "
                f"reason={fallback_reason} | "
                "fallback=MODE_C_WITH_ANNOUNCEMENT"
            )

            self._begin_autonomous_readaptation_announcement(
                fallback_reason
            )
            return
        else:
            self.dialogue_retry_count += 1

        self._hri_retry_after_close = {
            "goal": self.active_navigation_goal_id,
            "scope": self._scope,
            "interaction_id": self.active_interaction_id,
            "request_id": self.pending_dialogue_request_id,
            "request_type": self.active_dialogue_request_type,
            "initiative": initiative,
            "retry_reason": retry_reason,
        }

        self.dialogue_started_at = None

        close_reason = (
            "HUMAN_RESPONSE_NOT_UNDERSTOOD"
            if self._hri_retry_notice == "UNCLEAR"
            else "HUMAN_RESPONSE_TIMEOUT"
        )

        if not self._request_hri_close(close_reason):
            self._hri_retry_after_close = None

            self._begin_autonomous_readaptation_announcement(
                "HRI_CLOSE_UNAVAILABLE"
            )
            return

        self._transition_to(
            STATE_WAITING,
            reason="HRI_RETRY_AWAITING_CLOSE",
        )

    # --------------------------------------------------
    # DIALOGUE REQUEST RECONSTRUCTION
    # --------------------------------------------------

    def _retry_active_dialogue_request(self, retry_reason=None):
        """Retry a question after the previous HRI turn closes."""
        if (
            not self._scope
            or self._released
            or self._denied_scope
            or self.pending_hri_close is not None
            or self.pending_dialogue_request_id
            or getattr(self, "_hri_detached_close", None) is not None
        ):
            return

        request_type = str(
            self.active_dialogue_request_type or ""
        ).strip().upper()

        if request_type in {
            "DIRECTION_REFERENCE_CLARIFICATION",
            "DIRECTION_FINAL_CONFIRMATION",
        }:
            candidate = getattr(
                self,
                "_direction_semantic_candidate",
                None,
            )

            if (
                isinstance(candidate, dict)
                and candidate.get("scope") == self._scope
                and not self.active_interaction_id
                and not self.pending_dialogue_request_id
            ):
                self.active_interaction_id = (
                    candidate["interaction_id"]
                )

            return self._request_directional_dialogue_turn(
                request_type,
                retry_reason=retry_reason,
            )

        if request_type == "PASSAGE_CLARIFICATION":
            question_key = "passage"
            context = "SOCIAL_CONFLICT"
            intent = ""
            direction = "NONE"
            target_state = STATE_WAITING_FOR_HUMAN

        elif request_type == "INTENT_CONFIRMATION":
            intent = str(
                self.pending_human_intent or ""
            ).strip().upper()

            direction = self._normalize_direction(
                self.pending_human_direction
            )

            if intent == "DENY_PASSAGE":
                question_key = "confirm_deny"

            elif intent == "ALLOW_PASSAGE":
                question_key = {
                    "LEFT": "confirm_allow_left",
                    "RIGHT": "confirm_allow_right",
                }.get(direction, "confirm_allow")

            else:
                self._begin_autonomous_readaptation_announcement(
                    "HRI_CONFIRMATION_CONTEXT_LOST"
                )
                return

            context = "INTENT_REQUIRES_CONFIRMATION"
            target_state = STATE_WAITING_FOR_CONFIRMATION

        elif request_type == "ALTERNATIVE_PROPOSAL":
            direction = self._normalize_direction(
                self.active_alternative_direction
            )

            if direction not in {"LEFT", "RIGHT"}:
                self._begin_autonomous_readaptation_announcement(
                    "HRI_ALTERNATIVE_CONTEXT_LOST"
                )
                return

            question_key = (
                "alternative_left"
                if direction == "LEFT"
                else "alternative_right"
            )

            intent = "ALLOW_PASSAGE"
            context = "REQUESTED_ROUTE_UNAVAILABLE"
            target_state = STATE_WAITING_FOR_CONFIRMATION

        else:
            self._begin_autonomous_readaptation_announcement(
                "HRI_QUESTION_CONTEXT_LOST"
            )
            return

        request = self._new_dialogue_request()

        if request is None:
            self._begin_autonomous_readaptation_announcement(
                "HRI_RETRY_UNAVAILABLE"
            )
            return

        unclear = (
            getattr(self, "_hri_retry_notice", "MISSED")
            == "UNCLEAR"
        )

        if self.language == "fr":
            prefix = (
                "Je n'ai pas compris votre réponse. "
                if unclear
                else "Je n'ai pas pu enregistrer votre réponse. "
            )
        else:
            prefix = (
                "I couldn't understand your answer. "
                if unclear
                else "I couldn't register your answer. "
            )

        request.request_type = request_type
        request.context = context
        request.question = (
            prefix
            + get_dialogue_text(question_key, self.language)
        )

        request.intent_to_confirm = intent
        request.direction_to_confirm = direction
        request.robot_initiated = True
        request.response_timeout = min(
            15.0,
            float(self.dialogue_response_timeout_sec),
        )

        self.active_dialogue_request_type = request_type
        self.waiting_for_human_initiative = False
        self.dialogue_outcome = "PENDING"
        self.dialogue_started_at = time.monotonic()

        self._transition_to(
            target_state,
            reason="HRI_QUESTION_RETRY",
        )

        self.dialogue_request_pub.publish(request)

        self.get_logger().info(
            "[HRI RETRY] Question submitted | "
            f"retry={self.dialogue_retry_count}/3 | "
            f"request={request.request_id}"
        )
