"""Shared physical stop verification for configurations N-C and N-D.

Purpose:
    Centralize physical stop evidence and social interruption
    barrier evaluation.

    Distinguish navigation cancellation, physical stopping
    and social resolution admission.

    Preserve the existing adaptation transaction protection
    without duplicating physical verification between modes.

Workflow:
    Receive robot motion observations through the existing
    ROS callback mechanism.

    Validate observation freshness before updating physical
    stop evidence.

    Evaluate the exact social interruption barrier using
    Gate cancellation confirmation and fresh motion evidence.

    Once the physical stop is established, evaluate the
    available social context and delegate the next action
    to the existing collaboration policy.

Flow:
    ┌──────────────────────────────────────────────────────────┐
    │                  Robot motion observation                │
    │                    ROS subscription                      │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │              _robot_motion_state_callback()             │
    │                                                          │
    │                Validate message freshness               │
    │                Update stable stop evidence              │
    │                Preserve source timestamp                 │
    │                Preserve receipt timestamp                │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                 _evaluate_stop_barrier()                │
    │                                                          │
    │                ProtectedStopBarrierMixin                 │
    └────────────────────────────┬─────────────────────────────┘
                                 │
                  ┌──────────────┴───────────────┐
                  ▼                              ▼
    ┌───────────────────────────┐ ┌────────────────────────────┐
    │ Active adaptation owner   │ │ No active adaptation owner │
    │                           │ │                            │
    │ Preserve transaction      │ │ Delegate through super()   │
    │ ownership                 │ │                            │
    └───────────────────────────┘ └──────────────┬─────────────┘
                                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                     StopBarrierMixin                    │
    │                 _evaluate_stop_barrier()                │
    │                                                          │
    │       STOPPING_FOR_SOCIAL_CONFLICT state required        │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                    Barrier conditions                   │
    │                                                          │
    │                Cancellation requested                  │
    │                Cancellation confirmed                  │
    │                Stable stop confirmed                   │
    │                Fresh receipt timestamp                  │
    │                Fresh source timestamp                   │
    │                Observation after stop request           │
    └────────────────────────────┬─────────────────────────────┘
                                 │
                  ┌──────────────┴───────────────┐
                  ▼                              ▼
    ┌───────────────────────────┐ ┌────────────────────────────┐
    │    Conditions missing     │ │     Conditions satisfied   │
    │                           │ │                            │
    │    Return without        │ │    Physical stop confirmed │
    │    completing barrier    │ │                            │
    └───────────────────────────┘ └──────────────┬─────────────┘
                                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                Evaluate social context                  │
    │                                                          │
    │                Observation availability                 │
    │                Intrusion snapshot                       │
    │                Episode validity                         │
    │                Human proximity                          │
    └────────────────────────────┬─────────────────────────────┘
                                 │
          ┌──────────────────────┼──────────────────────┐
          ▼                      ▼                      ▼
    ┌─────────────────┐ ┌─────────────────┐ ┌─────────────────┐
    │ Context missing │ │ Context valid   │ │ Social clear    │
    │ or unresolved   │ │                 │ │                 │
    │                 │ │ Enter existing  │ │ Existing        │
    │ Maintain WAIT   │ │ announcement    │ │ revalidation    │
    └─────────────────┘ └────────┬────────┘ └─────────────────┘
                                  ▼
    ┌──────────────────────────────────────────────────────────┐
    │                   Shared announcement                  │
    │                    communication/                        │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                    fsm/resolution.py                     │
    │                   Policy dispatch                        │
    └────────────────────────────┬─────────────────────────────┘
                                 │
                  ┌──────────────┴───────────────┐
                  ▼                              ▼
    ┌───────────────────────────┐ ┌────────────────────────────┐
    │           N-C             │ │           N-D              │
    │         DEVIATE           │ │         NEGOTIATE          │
    └───────────────────────────┘ └────────────────────────────┘

Shared physical stop predicate:
    ┌──────────────────────────────────────────────────────────┐
    │                       _stopped()                        │
    │                                                          │
    │                Shared C/D stop predicate                │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                 Navigation state evidence               │
    │                                                          │
    │                 Matching public goal                    │
    │                 Fresh navigation state                 │
    │                 Navigation inactive                    │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                   Physical stop evidence                │
    │                                                          │
    │                 Stable stop confirmed                   │
    │                 Fresh receipt timestamp                  │
    │                 Fresh source timestamp                   │
    └────────────────────────────┬─────────────────────────────┘
                                 │
                  ┌──────────────┴───────────────┐
                  ▼                              ▼
    ┌───────────────────────────┐ ┌────────────────────────────┐
    │      Invalid evidence     │ │       Valid evidence       │
    │                           │ │                            │
    │       Return False        │ │        Return True         │
    └───────────────────────────┘ └────────────────────────────┘

    The shared predicate does not independently grant motion
    authorization or replace exact Gate transaction checks.

Components:
    StopBarrierMixin

        _robot_motion_state_callback()
            Update the existing physical stop evidence from
            robot motion observations.

        _stopped()
            Evaluate the shared physical and navigation-state
            stop predicate.

        _evaluate_stop_barrier()
            Complete the existing social interruption barrier
            and evaluate the available social context.

    ProtectedStopBarrierMixin

        _evaluate_stop_barrier()
            Preserve active negotiated adaptation ownership
            before delegating the ordinary stop barrier.

Evidence ownership:
    stable_stop_confirmed
        Stores the latest accepted stable-stop evidence.

    stable_stop_source
        Identifies the source of the motion observation.

    motion_state_received_at
        Stores the local monotonic receipt timestamp.

    motion_state_stamp_sec
        Stores the original ROS observation timestamp.

    stop_request_stamp_sec
        Stores the ROS timestamp of the stop request.

    nav2_cancel_requested
        Indicates that navigation cancellation was requested.

    nav2_cancel_confirmed
        Stores the existing Gate cancellation confirmation.

    latest_navigation_state
        Provides the latest navigation-state observation.

    navigation_active
        Represents the existing navigation activity state.

Integration:
    gate_transactions.py
        Provides exact Gate hold and cancellation confirmation.

    nav2_handoff.py
        Consumes the shared physical stop predicate before
        guarded navigation release.

    nav2_retry.py
        Reuses physical stop evidence during navigation recovery.

    mode_d/directional_retry.py
        Reuses stop verification during directional recovery.

    mode_d/refusal.py
        Reuses stop verification before restarting negotiation.

    mode_d/recovery.py
        Reuses stop verification during negotiated recovery.

    adaptation/
        Owns adaptation decisions and transaction protection.

    communication/
        Owns announcement and HRI transaction mechanisms.

    supervision/
        Monitors physical stop and transaction deadlines.

    fsm/
        Provides canonical collaboration states and
        social resolution dispatch.

    simple_collaboration_manager.py
        SimpleCDCollaborationManager

        Owns the ROS interface integration and ordered
        policy mixin composition.

Constraints:
    - Preserve the original physical stop verification conditions.
    - Preserve the original observation freshness requirements.
    - Preserve source and receipt timestamp semantics.
    - Preserve the original stop request timestamp comparison.
    - Preserve exact navigation goal identity checks.
    - Do not interpret Gate cancellation as physical stop alone.
    - Do not interpret missing observations as confirmed stopping.
    - Do not bypass physical stop on social observation loss.
    - Preserve existing adaptation transaction ownership.
    - Preserve the original social context evaluation.
    - Preserve the original public navigation goal.
    - Do not independently authorize navigation.
    - Do not duplicate stop verification between Modes C and D.
    - Preserve the original method override hierarchy.
"""

import math
import time

from g1_social_common.collaboration_states import (
    STATE_STOPPING_FOR_SOCIAL_CONFLICT,
    STATE_WAITING,
)


class StopBarrierMixin:
    """Provide shared physical stop evidence and barrier evaluation."""

    # --------------------------------------------------
    # ROBOT MOTION STATE CALLBACK
    # --------------------------------------------------

    def _robot_motion_state_callback(self, msg):
        fresh = self._message_is_recent(msg, 0.5)

        self.stable_stop_confirmed = (
            fresh and bool(msg.stable_stop_confirmed)
        )
        self.stable_stop_source = str(msg.source or "")
        self.motion_state_received_at = (
            time.monotonic() if fresh else None
        )
        self.motion_state_stamp_sec = (
            self._stamp_to_seconds(msg.header.stamp) if fresh else None
        )

        self._evaluate_stop_barrier()

    # --------------------------------------------------
    # STOPPED
    # --------------------------------------------------

    def _stopped(self):
        """Require fresh physical and Gate navigation-stop evidence."""
        now = time.monotonic()
        nav = self.latest_navigation_state

        return bool(
            nav is not None
            and nav.navigation_goal_id
                == self.active_navigation_goal_id
            and self._message_is_recent(nav, 1.0)
            and not self.navigation_active
            and self.stable_stop_confirmed
            and self.motion_state_received_at is not None
            and 0.0
                <= now - self.motion_state_received_at
                <= 0.5
            and self.motion_state_stamp_sec is not None
            and -0.1 <= (
                self.get_clock().now().nanoseconds / 1e9
                - self.motion_state_stamp_sec
            ) <= 0.5
        )

    # --------------------------------------------------
    # EVALUATE STOP BARRIER
    # --------------------------------------------------

    def _evaluate_stop_barrier(self):
        """
        Complete a social interruption only after:

          1. Nav2 hold/cancellation confirmed by the Gate.
          2. A fresh stable-stop observation.
          3. Stop observation newer than the stop request.

        Observation loss never bypasses these conditions.
        """
        if self.fsm_state != STATE_STOPPING_FOR_SOCIAL_CONFLICT:
            return

        self.get_logger().info(
            "[STOP BARRIER] "
            f"cancel_requested={self.nav2_cancel_requested} | "
            f"cancel_confirmed={self.nav2_cancel_confirmed} | "
            f"stable_stop={self.stable_stop_confirmed} | "
            f"observation={self.social_observation_available}",
            throttle_duration_sec=1.0,
        )

        if not self.nav2_cancel_requested:
            return

        if not self.nav2_cancel_confirmed:
            return

        if not self.stable_stop_confirmed:
            return

        if (
            self.motion_state_received_at is None
            or self.motion_state_stamp_sec is None
            or self.stop_request_stamp_sec is None
        ):
            return

        now_monotonic = time.monotonic()

        now_ros = (
            self.get_clock().now().nanoseconds / 1e9
        )

        receipt_age = (
            now_monotonic - self.motion_state_received_at
        )

        source_age = (
            now_ros - self.motion_state_stamp_sec
        )

        if (
            not math.isfinite(receipt_age)
            or not 0.0 <= receipt_age <= 0.5
            or not math.isfinite(source_age)
            or not -0.1 <= source_age <= 0.5
        ):
            self.stable_stop_confirmed = False
            return

        if (
            self.motion_state_stamp_sec
            < self.stop_request_stamp_sec
        ):
            self.stable_stop_confirmed = False
            return

        self.get_logger().info(
            "[STOP BARRIER] Physical stop confirmed | "
            f"goal={self.active_navigation_goal_id} | "
            f"source={self.stable_stop_source}"
        )

        # The physical stop is now established.
        # Whether social perception is available determines
        # the next interaction state, not whether cancellation
        # was successful.
        if not self.social_observation_available:
            self.waiting_for_observation_reacquisition = True

            self._invalidate_trajectory_validation(
                reason="SOCIAL_OBSERVATION_LOST_AFTER_STOP"
            )

            # The robot remains held by the Goal Gate.
            # Observation loss does not invalidate the
            # already confirmed intrusion snapshot.
            if (
                self.announcement_social_decision is not None
                and self.announcement_decision_id
            ):
                self.get_logger().warning(
                    "[STOP BARRIER] Physical stop confirmed "
                    "with observation unavailable. "
                    "Preserving the confirmed intrusion snapshot "
                    "and starting the announcement. "
                    "Navigation remains unauthorized."
                )

                self._transition_to(
                    STATE_WAITING,
                    reason="STOP_CONFIRMED_WITH_INTRUSION_SNAPSHOT",
                )

                self._enter_announcement()
                return

            # No trustworthy intrusion snapshot exists.
            # Remain stopped and wait for valid context.
            self._publish_wait(
                reason="SOCIAL_CONTEXT_MISSING_AFTER_STOP"
            )

            self._transition_to(
                STATE_WAITING,
                reason="STOP_CONFIRMED_CONTEXT_UNAVAILABLE",
            )
            return

        if (
            self.social_loss_expired
            or self.social_episode_retired
        ):
            self._publish_wait(
                reason="UNRESOLVED_SOCIAL_EPISODE_AFTER_STOP"
            )

            self._transition_to(
                STATE_WAITING,
                reason="STOP_CONFIRMED_SOCIAL_REASSESSMENT_REQUIRED",
            )
            return

        if not self.human_proximity_active:
            self._publish_wait(
                reason="SOCIAL_CLEAR_REVALIDATION_REQUIRED"
            )

            self._transition_to(
                STATE_WAITING,
                reason="STOP_CONFIRMED_SOCIAL_CLEAR",
            )

            if self.active_navigation_goal_id:
                self._enter_replanning(
                    reason="SOCIAL_CLEAR_AFTER_STOP",
                    directional_constraint="NONE",
                )
            return

        if (
            self.announcement_social_decision is None
            or not self.announcement_decision_id
        ):
            self._publish_wait(
                reason="SOCIAL_CONTEXT_MISSING_AFTER_STOP"
            )

            self._transition_to(
                STATE_WAITING,
                reason="STOP_CONFIRMED_CONTEXT_UNAVAILABLE",
            )
            return

        self._transition_to(
            STATE_WAITING,
            reason="NAVIGATION_CANCELLED_AND_STABLE_STOP_CONFIRMED",
        )

        self._enter_announcement()



class ProtectedStopBarrierMixin:
    """Preserve adaptation ownership during stop barrier evaluation."""

    # --------------------------------------------------
    # EVALUATE STOP BARRIER
    # --------------------------------------------------

    def _evaluate_stop_barrier(self):
        """Keep the ordinary stop barrier from reopening the old dialogue."""
        if (
            self._adaptation_enabled
            and self._adaptation is not None
        ):
            return

        return super()._evaluate_stop_barrier()
