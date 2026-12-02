"""Negotiated recovery policies for navigation configuration N-D.

Purpose:
    Preserve negotiated passage preferences during directional
    navigation recovery.

    Handle exhausted directional resolution without terminating
    the public navigation goal.

    Keep configuration-specific recovery decisions separate from
    shared navigation retry, supervision and execution mechanisms.

Workflow:
    Directional recovery may follow failed constraint installation,
    failed directional route execution or missing assistance feedback.

    A refusal to switch to Mode C is distinct from a refusal
    of the previously authorized directional passage.

    Exhausted directional resolution retains the public goal and
    delegates subsequent negotiation to the existing dialogue policy.

Flow:
    ┌──────────────────────────────────────────────────────────┐
    │                  N-D directional recovery               │
    │                                                          │
    │         Constraint failure / Route failure              │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                 directional_retry.py                    │
    │               Existing recovery budget                  │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                     adaptation/                          │
    │                 Mode-C adaptation question              │
    └────────────────────────────┬─────────────────────────────┘
                                 │
                  ┌──────────────┴───────────────┐
                  ▼                              ▼
    ┌───────────────────────────┐ ┌────────────────────────────┐
    │      Other outcomes       │ │    Explicit refusal of C   │
    │                           │ │                            │
    │    Adaptation policy      │ │ _after_confirmed_no_to_c() │
    └───────────────────────────┘ └──────────────┬─────────────┘
                                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │             Restore original directional context         │
    │                                                          │
    │                  Mode D retained                        │
    │               Original public goal retained            │
    └────────────────────────────┬─────────────────────────────┘
                                 │
                  ┌──────────────┴───────────────┐
                  ▼                              ▼
    ┌───────────────────────────┐ ┌────────────────────────────┐
    │ Previous route failures   │ │ Previous mask failures     │
    │                           │ │                            │
    │ Retain existing mask      │ │ Existing CLEAR phase       │
    │ Directional route retry   │ │ Final installation policy  │
    └─────────────┬─────────────┘ └──────────────┬─────────────┘
                  │                              │
                  └──────────────┬───────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                Shared execution supervision             │
    │                    Existing guards                      │
    └────────────────────────────┬─────────────────────────────┘
                                 │
                  ┌──────────────┴───────────────┐
                  ▼                              ▼
    ┌───────────────────────────┐ ┌────────────────────────────┐
    │      Recovery succeeds    │ │      Recovery exhausted    │
    │                           │ │                            │
    │  Guarded navigation       │ │   Final failure announcement│
    └───────────────────────────┘ └──────────────┬─────────────┘
                                                 ▼
                                  ┌────────────────────────────┐
                                  │           WAIT             │
                                  │    Preserve public goal    │
                                  └──────────────┬─────────────┘
                                                 ▼
                                  ┌────────────────────────────┐
                                  │ Existing recovery deadline │
                                  │       and supervision      │
                                  └──────────────┬─────────────┘
                                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │              _restart_adaptation_dialogue()              │
    │                                                          │
    │             Validate goal and social context            │
    │             Confirm physical stop                       │
    │             Confirm HRI closure                         │
    │             Revoke previous directional constraint      │
    └────────────────────────────┬─────────────────────────────┘
                                 │
                  ┌──────────────┴───────────────┐
                  ▼                              ▼
    ┌───────────────────────────┐ ┌────────────────────────────┐
    │     Context unavailable   │ │     Context established    │
    │                           │ │                            │
    │       Defer restart       │ │   Clear previous consent   │
    └───────────────────────────┘ └──────────────┬─────────────┘
                                                 ▼
                                  ┌────────────────────────────┐
                                  │        dialogue.py         │
                                  │    Fresh N-D negotiation   │
                                  └────────────────────────────┘

Assistance recovery:
    ┌──────────────────────────────────────────────────────────┐
    │                Missing assistance feedback              │
    │                 supervision/watchdogs.py                │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │              Shared assistance recovery dispatch        │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │          _recover_mode_d_missing_assistance()            │
    │                                                          │
    │              Preserve assistance memory                 │
    │              ASSISTANCE_AUDIO_FAILURE                   │
    │              Do not authorize navigation                │
    └──────────────────────────────────────────────────────────┘

Components:
    _after_confirmed_no_to_c()
        Restore the existing Mode-D recovery context after
        an explicit refusal to switch to Mode C.

    _announce_final_directional_failure()
        Announce exhausted directional resolution without
        terminating the public navigation goal.

    _restart_adaptation_dialogue()
        Restart negotiation through the normal dialogue entry
        point after the existing recovery conditions are met.

    _recover_mode_d_missing_assistance()
        Preserve the existing Mode-D assistance audio
        failure policy.

            _mode_d_assistance()
        Apply the existing directional assistance policy
        using shared transaction initialization and
        explanation publication.

    _complete_mode_d_assistance(state)
        Process the existing Mode-D assistance speech
        outcome after shared transaction validation.

    _on_directional_execution_failure()
        Process existing directional execution failure
        results and delegate recovery decisions.

Integration:
    directional_retry.py
        Owns bounded directional installation attempts.

    directional_constraints.py
        Provides constraint readiness and revocation mechanisms.

    dialogue.py
        Provides the normal negotiated dialogue entry point.

    refusal.py
        Handles explicit refusal of passage.

    adaptation/
        Owns adaptation questions, decisions and transactions.

    communication/
        Provides shared announcement and HRI mechanisms.

    supervision/
        Monitors recovery deadlines and assistance feedback.

    execution/
        Provides shared stop confirmation, navigation retry
        and guarded execution.

Constraints:
    - Refusal of Mode C is not necessarily refusal of passage.
    - Preserve the original negotiated directional preference.
    - Preserve existing recovery and retry budgets.
    - Preserve existing stop and constraint validation.
    - Do not infer consent from elapsed waiting time.
    - Do not infer consent from assistance audio failure.
    - Do not introduce an additional autonomous fallback.
    - Preserve the original public navigation goal.
    - Do not duplicate shared navigation execution mechanisms.
"""

import copy
import time
import uuid

from g1_social_msgs.msg import ExplanationText

from g1_social_common.collaboration_states import (
    STATE_WAITING,
    STATE_ANNOUNCING_DETECTION,
)


class ModeDRecoveryMixin:
    """Provide configuration-specific negotiated recovery policies."""

    # --------------------------------------------------
    # RECOVERY AFTER MODE-C REFUSAL
    # --------------------------------------------------

    def _after_confirmed_no_to_c(self, recovery):
        """
        Human refused C, not the original LEFT/RIGHT.

        Perform exactly one final D installation.
        """
        old = self._directional_request
        tx = self._directional_attempt_state

        if old is None and isinstance(tx, dict):
            old = tx.get("old")

        direction = str(
            self._direction or ""
        ).strip().upper()

        if direction not in {"LEFT", "RIGHT"}:
            return False

        self._directional_attempt_state = {
            "key": (
                self.active_navigation_goal_id,
                self._scope,
                direction,
            ),
            "count": 2,
            "phase": "CLEAR",
            "started": time.monotonic(),
            "old": copy.deepcopy(old),
            "revoke_sent": False,
        }

        if (
            str(recovery.get("reason") or "").upper()
            == "TWO_DIRECTIONAL_ROUTE_FAILURES"
        ):
            self._d_route_after_c_refusal = True
            self._d_route_after_c_refusal_goal = (
                self.active_navigation_goal_id
            )

            # The existing D mask remains installed.
            # No REVOKE, no new INSTALL.
            self._directional_attempt_state = None
            self._adaptation = None
            self._denied_scope = None

            self.dialogue_outcome = "ALLOW_CONFIRMED"
            self._episode_mode = "D"
            self._released = True
            self._control = None
            self._nav_phase = "DIRECT_NAV2_WAIT_MASK"

            return True

        self._adaptation = None
        self._denied_scope = None

        # Restore the original confirmed D authorization.
        # This is NOT an authorization to navigate in C.
        self.dialogue_outcome = "ALLOW_CONFIRMED"

        self._episode_mode = "D"
        self._released = True
        self._nav_phase = "DIRECT_NAV2_WAIT_MASK"
        self._control = None

        return True

    # --------------------------------------------------
    # FINAL DIRECTIONAL FAILURE ANNOUNCEMENT
    # --------------------------------------------------

    def _announce_final_directional_failure(self):
        """Announce exhaustion of D without terminating G."""
        speech = ExplanationText()

        speech.header.stamp = (
            self.get_clock().now().to_msg()
        )
        speech.context_stamp = speech.header.stamp

        speech.decision_id = (
            "D_FINAL_" + uuid.uuid4().hex
        )

        texts = {
            "fr": (
                "Je ne parviens toujours pas à suivre "
                "la direction demandée. Je reste arrêté "
                "et reprendrai notre échange."
            ),
            "en": (
                "I still cannot follow the requested direction. "
                "I will stay stopped and ask again."
            ),
            "es": (
                "Todavía no puedo seguir la dirección solicitada. "
                "Permaneceré detenido y volveré a preguntar."
            ),
        }

        language = str(
            self.language or "en"
        ).lower()[:2]

        speech.language = (
            language if language in texts else "en"
        )
        speech.text = texts[speech.language]

        speech.fallback_language = "en"
        speech.fallback_text = texts["en"]

        speech.provider = "deterministic"
        speech.model = "directional_recovery"
        speech.speech_kind = "SOCIAL_EXPLANATION"

        speech.navigation_goal_id = (
            self.active_navigation_goal_id
        )
        speech.navigation_state = "WAITING"
        speech.navigation_active = False
        speech.social_conflict_active = True

        self._adaptation_speech_pub.publish(speech)

    # --------------------------------------------------
    # NEGOTIATED DIALOGUE RESTART
    # --------------------------------------------------

    def _restart_adaptation_dialogue(self):
        """
        Restart Mode-D dialogue after the 180-second recovery WAIT.

        Keep the public goal and physical stop evidence.
        Discard previous HRI permission and directional semantics.
        Never authorize movement merely because time expired.
        """
        recovery = self._adaptation

        if recovery is None or recovery["phase"] != "DENIED":
            return False

        if (
            recovery["goal"] != self.active_navigation_goal_id
            or recovery["scope"] != self._scope
            or not self._scope
            or self.pending_terminal_stop is not None
            or not self.nav2_cancel_confirmed
            or not self._stopped()
            or self._control is not None
        ):
            return False

        # Do not create a new HRI turn while another closure
        # still owns the dialogue manager.
        if (
            self.pending_hri_close is not None
            or getattr(self, "_hri_detached_close", None) is not None
        ):
            return False

        # Remove the previous directional constraint before
        # restarting negotiation.
        if not self._revoke_optional_directional_mask(
            "DIALOGUE_RESTART_AFTER_180_SECONDS"
        ):
            return False

        goal_id = self.active_navigation_goal_id
        scope = self._scope

        # The previous recovery transaction is finished.
        self._adaptation = None
        self._directional_attempt_state = None
        self._adaptation_c_scope = None

        # Clear previous human decision and refusal.
        self._denied_scope = None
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

        self.pending_dialogue_request_id = ""
        self.pending_dialogue_scope = None
        self.active_dialogue_request_type = ""
        self.active_alternative_direction = "NONE"
        self.active_interaction_id = ""

        self._hri_retry_after_close = None
        self._hri_retry_notice = "MISSED"
        self._hri_nav_fallback_active = False

        # A previous directional confirmation is no longer
        # transferable into this fresh negotiation.
        self._direction_semantic_candidate = None
        self._direction_semantic_ready = False
        self._directional_finalization = None
        self._directional_announcement_complete = False
        self._directional_confirmed_scope = None
        self._directional_confirmed_interaction_id = ""

        # A fresh dialogue always starts in Mode D.
        self._episode_mode = "D"
        self._direction = "NONE"

        # Keep the public goal and the exact confirmed hold.
        self._released = False
        self._nav_phase = "HELD"

        # Prevent the ordinary social timeout from interpreting
        # this reset as permission for autonomous navigation.
        self._social_wait_started_at = None
        self._social_wait_goal_id = ""
        self._social_wait_timeout_triggered = False

        self._transition_to(
            STATE_WAITING,
            reason="MODE_D_DIALOGUE_RESET_AFTER_180_SECONDS",
        )

        self.get_logger().info(
            "[MODE D] Dialogue restarted from zero | "
            f"goal={goal_id} | "
            f"scope={scope} | "
            "nav2_start=False | "
            "old_permission_reused=False | "
            "nav2_abort_retry_budget_preserved=True"
        )

        # Launch the normal HRI entry point rather than
        # creating a second dialogue implementation.
        self._start_human_initiative_window()

        return True

    # --------------------------------------------------
    # DIRECTIONAL ASSISTANCE
    # --------------------------------------------------

    def _mode_d_assistance(self):
        """Apply the existing Mode-D passage assistance policy."""

        self._initialize_assistance_transaction()

        self._transition_to(
            STATE_ANNOUNCING_DETECTION,
            reason="PASSAGE_ASSISTANCE",
        )

        self._assistance_id = self._explain(
            "WAIT",
            "PASSAGE_ASSISTANCE",
            self.active_person_id,
            "The currently permitted passage has no executable route.",
            "Politely ask the person to move slightly toward their "
            "own right, if convenient, to free their own left. "
            "Do not claim permission for another direction.",
        )

        return bool(self._assistance_id)

    # --------------------------------------------------
    # DIRECTIONAL ASSISTANCE SPEECH OUTCOME
    # --------------------------------------------------

    def _complete_mode_d_assistance(self, state):
        """Preserve the original Mode-D assistance speech outcome."""

        if state == "COMPLETED":
            self._attempts = 0
            self._recovery_phase = "LEFT_AFTER_ASSISTANCE"

            self._retry(
                "MODE_D_REPLAN_LEFT_AFTER_ASSISTANCE"
            )
            return

        self._recovery_phase = "ASSISTANCE_AUDIO_FAILURE"
        self._nav_phase = "ASSISTANCE_AUDIO_FAILURE"

    # --------------------------------------------------
    # DIRECTIONAL ASSISTANCE AUDIO FAILURE
    # --------------------------------------------------

    def _recover_mode_d_missing_assistance(self, now, reason):
        """Apply the existing Mode-D assistance audio failure policy."""

        self._assisted = True
        self._recovery_phase = "ASSISTANCE_AUDIO_FAILURE"
        self._nav_phase = "ASSISTANCE_AUDIO_FAILURE"

        self.get_logger().warning(
            "[MODE D] Directional assistance audio unconfirmed | "
            f"reason={reason} | "
            "navigation_remains_held=True"
        )


    # --------------------------------------------------
    # DIRECTIONAL EXECUTION FAILURE RESULTS
    # --------------------------------------------------

    def _on_directional_execution_failure(self, goal_id, action, status, reason, request_id):
        """Process the existing Mode-D execution failure policy."""
        if action == 'START' and status == 'EXECUTION_FAILED' and (reason in {'NAV2_D_NO_RECOVERY_ABORT', 'D_BT_XML_NOT_CONFIGURED', 'D_BT_FIELD_UNAVAILABLE'}):
            last = getattr(self, '_nav2_last_start', None)
            exact_d_start = bool(isinstance(last, dict) and last.get('goal') == goal_id and (last.get('scope') == self._scope) and (last.get('mode') == 'D') and (last.get('request_id') == request_id) and self._scope and (self.pending_terminal_stop is None))
            if not exact_d_start:
                return True
            handled = getattr(self, '_handled_d_failure_requests', None)
            if handled is None:
                self._handled_d_failure_requests = set()
                handled = self._handled_d_failure_requests
            failure_key = (goal_id, request_id)
            if failure_key in handled:
                return True
            handled.add(failure_key)
            self._nav2_same_goal_retry = None
            pending = self._control
            if pending is not None and pending.get('action') == 'START' and (pending.get('request_id') == request_id):
                self._control = None
            if getattr(self, '_d_route_after_c_refusal', False) and getattr(self, '_d_route_after_c_refusal_goal', None) == goal_id:
                self._nav_phase = 'D_FINAL_WAIT'
                self._released = True
                self._command('WAIT', 'FINAL_DIRECTIONAL_ROUTE_FAILURE')
                self._announce_final_directional_failure()
            else:
                self.get_logger().warning(f'[MODE D] No-recovery execution failed | goal={goal_id} | reason={reason} | same_goal=True | next=ASK_MODE_C')
                self._start_adaptation('D_DIRECTIONAL_NAVIGATION_UNAVAILABLE')
            return True
        if action == 'START' and status == 'EXECUTION_FAILED' and (reason == 'NAV2_D_ROUTE_RETRY_EXHAUSTED'):
            last = getattr(self, '_nav2_last_start', None)
            if isinstance(last, dict) and last.get('goal') == goal_id and (last.get('mode') == 'D') and (last.get('request_id') == request_id):
                if getattr(self, '_d_route_after_c_refusal', False) and getattr(self, '_d_route_after_c_refusal_goal', None) == goal_id:
                    self._nav_phase = 'D_FINAL_WAIT'
                    self._released = True
                    self._command('WAIT', 'FINAL_DIRECTIONAL_ROUTE_FAILURE')
                    self._announce_final_directional_failure()
                else:
                    self._start_adaptation('TWO_DIRECTIONAL_ROUTE_FAILURES')
                return True
        return False
