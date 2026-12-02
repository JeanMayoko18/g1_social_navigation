"""Shared announcement mechanisms for configurations N-C and N-D.

Purpose:
    Centralize common verbal explanation mechanisms and speech
    transaction dispatch.

    Preserve the original announcement behavior while separating
    communication mechanisms from social resolution policies.

    Keep configuration-specific decisions owned by their
    corresponding policy modules.

Workflow:
    Receive an announcement request from an existing social
    resolution or adaptation policy.

    Construct and publish the corresponding explanation context.

    Preserve the existing speech transaction identity.

    Receive speech status feedback through the manager's ROS
    callback entry point.

    Dispatch the result to the corresponding transaction owner.

Flow:
    ┌──────────────────────────────────────────────────────────┐
    │                   Social resolution                     │
    └────────────────────────────┬─────────────────────────────┘
                                 │
                  ┌──────────────┴───────────────┐
                  ▼                              ▼
    ┌───────────────────────────┐ ┌────────────────────────────┐
    │           Mode C          │ │           Mode D           │
    │          DEVIATE          │ │          NEGOTIATE         │
    └─────────────┬─────────────┘ └──────────────┬─────────────┘
                  │                              │
                  └──────────────┬───────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                   AnnouncementsMixin                   │
    │                                                          │
    │                      _explain()                          │
    │                                                          │
    │               Build explanation context                 │
    │               Preserve transaction identity             │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │              Existing ROS publication interface          │
    │                                                          │
    │              _ros_publish_explanation()                 │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                Explainability and speech                 │
    │                                                          │
    │                 Existing external modules               │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                    SpeechStatus                          │
    │                                                          │
    │               Exact decision identifier                 │
    │               Existing speech status                    │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                SpeechStatusDispatchMixin                │
    │                                                          │
    │                  Ordered speech dispatch                │
    └────────────────────────────┬─────────────────────────────┘
                                 │
         ┌───────────────────────┼───────────────────────┐
         ▼                       ▼                       ▼
    ┌──────────────────┐ ┌──────────────────┐ ┌──────────────────┐
    │ Directional      │ │ Autonomous       │ │ Other speech     │
    │ confirmation     │ │ readaptation     │ │ transactions     │
    │                  │ │                  │ │                  │
    │ mode_d/          │ │ adaptation/      │ │ _on_speech_status│
    └──────────────────┘ └──────────────────┘ └────────┬─────────┘
                                                       ▼
    ┌──────────────────────────────────────────────────────────┐
    │                Existing transaction owner              │
    │                                                          │
    │                Process applicable speech result          │
    │                Preserve existing outcome policy          │
    └──────────────────────────────────────────────────────────┘

    Assistance flow:

    ┌──────────────────────────────────────────────┐
    │ AnnouncementsMixin                           │
    │ _assistance()                                │
    │                                              │
    │ Common eligibility and execution conditions  │
    └──────────────────────┬───────────────────────┘
                           │
             ┌─────────────┴─────────────┐
             ▼                           ▼
    ┌─────────────────────┐  ┌─────────────────────┐
    │ Mode C              │  │ Mode D              │
    │                     │  │                     │
    │ Autonomous          │  │ Directional         │
    │ assistance policy   │  │ assistance policy   │
    └──────────┬──────────┘  └──────────┬──────────┘
               │                        │
               └────────────┬───────────┘
                            ▼
    ┌──────────────────────────────────────────────┐
    │ _initialize_assistance_transaction()         │
    │                                              │
    │ Shared assistance transaction state          │
    └──────────────────────┬───────────────────────┘
                           ▼
    ┌──────────────────────────────────────────────┐
    │ _explain()                                   │
    │ Shared explanation publication               │
    └──────────────────────┬───────────────────────┘
                           ▼
    ┌──────────────────────────────────────────────┐
    │ Speech status dispatch                       │
    │ Exact transaction identity                   │
    └──────────────────────┬───────────────────────┘
                           │
             ┌─────────────┴─────────────┐
             ▼                           ▼
    ┌─────────────────────┐  ┌─────────────────────┐
    │ Mode C outcome      │  │ Mode D outcome      │
    │ Original policy     │  │ Original policy     │
    └─────────────────────┘  └─────────────────────┘

Components:
    AnnouncementsMixin
        Provides shared explanation construction,
        assistance eligibility checks, assistance
        transaction initialization and speech result
        dispatch.

        Delegates configuration-specific assistance
        policies to their corresponding owners.

    InitialAnnouncementMixin
        Preserves the existing initial social
        announcement entry policy.

    SpeechStatusDispatchMixin
        Preserves the original ordered speech result
        dispatcher.

Integration:
    fsm/
        Provides social episode context and resolution dispatch.

    mode_c/
        Owns autonomous assistance and resolution decisions.

    mode_d/
        Owns directional confirmation, refusal and negotiated
        recovery decisions.

    adaptation/
        Owns autonomous and negotiated adaptation outcomes.

    communication/hri_transactions.py
        Provides HRI transaction closure and coordination.

    supervision/
        Provides speech transaction deadline monitoring.

    execution/
        Provides independent navigation execution conditions.

    simple_collaboration_manager.py
        Provides ROS communication interfaces and policy
        composition through ordered mixins.

Constraints:
    - Preserve the original announcement methods.
    - Preserve exact speech transaction identity.
    - Preserve the original speech dispatch order.
    - Preserve the distinction between completed and failed speech.
    - Preserve the original social resolution policies.
    - Do not infer human consent from speech completion.
    - Do not independently authorize navigation.
    - Do not bypass physical stop or Gate requirements.
    - Do not duplicate adaptation-specific decisions.
    - Preserve existing method override relationships.
    - Validate integration before activating the generated module.
"""

import time
import uuid

from g1_social_msgs.msg import ExplanationContext

from g1_social_common.collaboration_states import (
    STATE_WAITING,
)

class AnnouncementsMixin:
    """Provide existing common announcement mechanisms."""


    # --------------------------------------------------
    # EXPLAIN
    # --------------------------------------------------

    def _explain(self, action, reason, person, summary, goal):
        """Publish an explanation request without claiming speech was produced."""
        context = ExplanationContext()

        context.header.stamp = (
            self.get_clock().now().to_msg()
        )

        context.decision_id = (
            "SIMPLE_SPEECH_" + uuid.uuid4().hex
        )

        context.navigation_goal_id = (
            self.active_navigation_goal_id
        )

        context.navigation_state = self.navigation_state
        context.navigation_active = bool(self.navigation_active)

        context.person_id = str(person or "")
        context.language = self.language
        context.action = action
        context.reason_code = reason

        context.situation_summary = summary
        context.robot_intention = goal
        context.explanation_goal = goal

        self._ros_publish_explanation(context)

        return context.decision_id

    # --------------------------------------------------
    # ASSISTANCE TRANSACTION INITIALIZATION
    # --------------------------------------------------

    def _initialize_assistance_transaction(self):
        """Initialize the shared assistance transaction.

        This mechanism is used by both autonomous and
        negotiated assistance policies.

        It does not publish an explanation, infer human
        permission or authorize navigation.
        """

        self._assisted = True
        self._nav_phase = "ASSISTANCE"
        self._assistance_started = time.monotonic()

    # --------------------------------------------------
    # ASSISTANCE DISPATCH
    # --------------------------------------------------

    def _assistance(self):
        """Dispatch passage assistance to the active policy."""

        if (
            not self._scope
            or not self._released
            or not self.active_navigation_goal_id
            or self.pending_terminal_stop is not None
            or self.navigation_active
            or not self._stopped()
        ):
            return False

        mode = str(
            getattr(self, "_episode_mode", "") or ""
        ).strip().upper()

        if mode == "C":
            return self._mode_c_assistance()

        if mode != "D" or self._assisted:
            self._nav_phase = "FAILED"
            return False

        return self._mode_d_assistance()

    # --------------------------------------------------
    # ANNOUNCE NO FEASIBLE ROUTE
    # --------------------------------------------------

    def _announce_no_feasible_route(self):
        """Report a confirmed two-sided planning failure once per recovery scope."""

        # Both directional searches must be exhausted first.
        if (
            getattr(self, "_recovery_phase", "")
            != "RIGHT_EXHAUSTED"
        ):
            self.get_logger().warning(
                "[ROUTE RECOVERY] Route-unavailable announcement rejected: "
                "both directions have not been established as exhausted."
            )
            return False

        if (
            not self._scope
            or not self.active_navigation_goal_id
            or self.navigation_active
            or getattr(self, "_no_feasible_route_id", "")
            or getattr(self, "_no_feasible_announced_scope", None)
                == self._scope
        ):
            return False

        self._no_feasible_announced_scope = self._scope
        self._recovery_phase = "NO_FEASIBLE_ROUTE_ANNOUNCING"
        self._nav_phase = "NO_FEASIBLE_ROUTE_ANNOUNCING"

        self._no_feasible_route_started = time.monotonic()

        self._no_feasible_route_id = self._explain(
            "WAIT",
            "NO_FEASIBLE_ROUTE",
            self.active_person_id,
            "Neither person-relative route has produced "
            "an executable path.",
            "Inform the person that neither side currently "
            "has a practicable path and that I remain stopped "
            "while searching for an alternative.",
        )

        return True

    # --------------------------------------------------
    # ASSISTANCE SPEECH STATUS DISPATCH
    # --------------------------------------------------

    def _on_speech_status(self, msg):
        """Dispatch terminal assistance speech results.

        Preserve transaction identity and delegate each
        outcome to the corresponding configuration policy.
        """

        decision_id = str(
            msg.decision_id or ""
        ).strip()

        state = str(
            msg.state or ""
        ).strip().upper()

        if (
            self._assistance_id
            and decision_id == self._assistance_id
        ):
            if state not in {
                "COMPLETED",
                "FAILED",
                "CANCELED",
            }:
                return

            mode = str(
                getattr(self, "_episode_mode", "") or ""
            ).strip().upper()

            if mode == "C":
                self._assistance_id = ""
                self._complete_mode_c_assistance()
                return

            if mode == "D":
                self._assistance_id = ""
                self._complete_mode_d_assistance(state)
                return

        if not self._released:
            return super()._speech_status_callback(msg)

    # --------------------------------------------------
    # SPEECH STATUS CALLBACK
    # --------------------------------------------------

    def _speech_status_callback(self, msg):
        """Dispatch ROS speech status to the current assistance policy."""
        return self._on_speech_status(msg)


class InitialAnnouncementMixin:
    """Preserve the initial social announcement policy."""


    # --------------------------------------------------
    # ENTER ANNOUNCEMENT
    # --------------------------------------------------
    def _can_reuse_autonomous_resolution(self):
        """Check whether the current episode can resume in Mode C."""
        scope = self._scope

        # Admission must have retained a resolution for this exact episode.
        if not scope or getattr(self, "_reuse_autonomous_scope", None) != scope:
            return False

        # Preserve the existing autonomous Mode-C policy.
        if self.interaction == "none":
            return True

        # In a dialogue deployment, reuse requires explicit permission
        # to seek an unrestricted route for this goal and participant.
        if (
            self.interaction != "dialogue"
            or self._episode_mode != "C"
            or getattr(self, "_adaptation_c_scope", None) != scope
            or len(scope) != 5
        ):
            return False

        goal, _, _, tracking, person = scope

        return (
            goal == self.active_navigation_goal_id
            and getattr(self, "_explicit_adaptation_key", None)
                == (goal, tracking, person)
        )

    def _enter_announcement(self):
        """
        Avoid repeating the announcement and dialogue when a valid
        same-person resolution has been retained across social episodes.
        """
        self._restore_retained_same_person_consent()

        reuse_permission = self._permission_applies_to_current_episode()
        reuse_autonomous = self._can_reuse_autonomous_resolution()

        if (
            self._scope
            and not self._released
            and not self._denied_scope
            and self.pending_terminal_stop is None
            and (reuse_permission or reuse_autonomous)
        ):
            self.announcement_context_key = None
            self.current_announcement_action = ""

            self._transition_to(
                STATE_WAITING,
                reason="EXISTING_SOCIAL_RESOLUTION_REUSED",
            )

            # An unrestricted Mode-C adaptation carries no requested side.
            direction = (
                self.confirmed_human_direction
                if reuse_permission
                else "NONE"
            )

            self._release_navigation(direction)
            return

        return super()._enter_announcement()


class SpeechStatusDispatchMixin:
    """Preserve the ordered speech result dispatcher."""


    # --------------------------------------------------
    # SPEECH STATUS CALLBACK
    # --------------------------------------------------

    def _speech_status_callback(self, msg):
        """Dispatch speech completion to the owning transaction."""
        decision_id = str(
            msg.decision_id or ""
        ).strip()

        state = str(
            msg.state or ""
        ).strip().upper()

        if decision_id.startswith("PRE_GOAL_GREETING_"):
            return

        # Confirmed directional announcement.
        # This handler performs the exact confirmation handoff.
        if self._complete_directional_final_speech(msg):
            return

        # Autonomous recovery announcement.
        resume_id = str(
            getattr(
                self,
                "_silence_announcement_id",
                "",
            ) or ""
        ).strip()

        if resume_id and decision_id == resume_id:
            if state == "COMPLETED":
                self._complete_silence_announcement()

            elif state in {"FAILED", "CANCELED"}:
                self._silence_announcement_fault = True
                self._complete_silence_announcement()

            # Intermediate states are part of this transaction.
            return

        # Other speech transactions, including negotiated adaptation.
        return self._on_speech_status(msg)
