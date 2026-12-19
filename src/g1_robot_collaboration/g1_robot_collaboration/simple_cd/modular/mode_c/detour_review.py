"""Review one alternative route while a coordinated N-C hold is active."""

from dataclasses import dataclass, field
from typing import Dict, Optional
from uuid import uuid4
import json
from std_msgs.msg import String

from g1_social_msgs.msg import (
    CandidateTrajectory,
    PathClearanceObservation,
    TrajectoryGenerationRequest,
    TrajectorySocialValidation,
)

from g1_navigation_coordination.navigation import ResumeKey


def _stamp_ns(stamp):
    """Convert a ROS message timestamp to nanoseconds."""
    return stamp.sec * 1_000_000_000 + stamp.nanosec


@dataclass
class _DetourReview:
    """Keep the request, candidate and evidence for one hold."""

    key: ResumeKey
    request_id: str
    requested_ns: int

    candidate: Optional[CandidateTrajectory] = None

    terminal_status: str = ""

    evidence_wait_ns: Optional[int] = None
    last_revalidation_ns: Optional[int] = None

    validations: Dict[
        str, TrajectorySocialValidation
    ] = field(default_factory=dict)


class ModeCDetourReviewMixin:
    """Request and correlate an alternative without issuing a Gate command."""

    def _initialize_mode_c_path_resume(self):
        """Initialize the bounded N-C evaluation cycle."""

        self._detour_review = None

        self._detour_scan_key = None
        self._detour_scan_stamp_ns = 0
        self._detour_scan_state = PathClearanceObservation.UNKNOWN

        self._detour_geometry_ids = None
        self._detour_geometry_report_ids = None

        self._detour_cycle_key = None
        self._detour_cycle_started_ns = 0

        self._detour_observation_wait_ns = None

        self._detour_attempts = 0
        self._detour_last_failure = ""
        self._detour_conflict_validation = None
        self._detour_conflict_geometry_stamp_ns = None

        self._detour_evaluation_result = ("INACTIVE", None)

        super()._initialize_mode_c_path_resume()

        self._detour_revalidation_pub = self.create_publisher(
            CandidateTrajectory,
            "/social_navigation/trajectory_revalidation_request",
            10,
        )

        self._detour_result_sub = self.create_subscription(
            String,
            "/social_navigation/trajectory_generation_result",
            self._on_detour_generation_result,
            10,
        )

        period = min(
            0.1,
            float(
                self.get_parameter(
                    "mode_c_resume.max_scan_gap_s"
                ).value
            ) / 2.0,
        )

        if period <= 0:
            raise ValueError("Invalid scan gap")

        self._detour_evaluation_timer = self.create_timer(
            period,
            self._tick_detour_evaluation,
        )

    def _seconds_ns(self, seconds):
        return int(float(seconds) * 1_000_000_000)

    def _finish_detour_evaluation(self, status, candidate=None):
        """
        Record the autonomous route evaluation result.

        Separate route evaluation from social escalation.

        During an explicit refusal transaction, the evaluation
        result remains available to the refusal policy.

        This method does not authorize navigation.
        """
        previous = self._detour_evaluation_result[0]

        self._detour_evaluation_result = (
            status,
            candidate,
        )

        # Dispatch only the applicable social consequences.
        self._dispatch_detour_evaluation_result(status)

        if previous == status:
            return self._detour_evaluation_result

        self.get_logger().info(
            f"[MODE C REVIEW] {previous} -> {status}"
        )

        if status == "INSUFFICIENT_OBSERVATION":
            self.get_logger().warning(
                "[MODE C] Insufficient observations | "
                "resolution_unavailable=True"
            )

        elif status == "EXHAUSTED":
            self.get_logger().warning(
                "[MODE C] Autonomous alternatives exhausted | "
                f"attempts={self._detour_attempts} | "
                f"reason={self._detour_last_failure}"
            )

        elif status == "PLANNING_UNCONFIRMED":
            self.get_logger().error(
                "[MODE C] Planning termination unconfirmed"
            )

        return self._detour_evaluation_result

    def _dispatch_detour_evaluation_result(self, status):
        """
        Dispatch the social consequences of a route evaluation.

        Ordinary coordinated N-C:
            Preserve the existing observation and dialogue
            request mechanisms.

        Active refusal:
            Leave escalation decisions to RefusalTransactionMixin.
            Preserve the recorded refusal and waiting transaction.

        Route evaluation does not authorize physical motion.
        """

        # ==================================================
        # POST-REFUSAL — PRESERVE TRANSACTION OWNERSHIP
        # ==================================================

        if self._refusal_transaction is not None:
            return

        if (
            self._denied_scope
            or self.dialogue_outcome == "DENY_CONFIRMED"
        ):
            return

        # ==================================================
        # ORDINARY N-C — INSUFFICIENT OBSERVATION
        # ==================================================

        if status == "INSUFFICIENT_OBSERVATION":

            key = self._mode_c_resume_key()

            if (
                key is not None
                and key == self._detour_cycle_key
            ):
                self._mode_coordination.request_observation_insufficient(
                    encounter_id=key.encounter,
                )

        # ==================================================
        # ORDINARY N-C — AUTONOMOUS SEARCH EXHAUSTED
        # ==================================================

        if status == "EXHAUSTED":
            self._request_dialogue_for_unavailable_detour()

    def _request_dialogue_for_unavailable_detour(self):
        """Request dialogue for a reviewed alternative blocked by a current person."""
        key = self._mode_c_resume_key()
        if (
            not self._coordination_enabled
            or key is None
            or key != self._detour_cycle_key
            or not self._detour_review_is_current(key)
            or self._current_coordinated_encounter_id() != key.encounter
        ):
            return False

        conflict = self._detour_conflict_validation
        geometry_ns = self._detour_conflict_geometry_stamp_ns
        if (
            self._detour_last_failure != "CONFLICT"
            or conflict is None
            or conflict.validation != "CONFLICT"
            or conflict.reason != "PATH_INTERSECTS_SOCIAL_ZONE"
            or not conflict.path_id
            or not conflict.person_id
            or geometry_ns is None
        ):
            return False

        now_ns = self.get_clock().now().nanoseconds
        social_ns = _stamp_ns(conflict.header.stamp)
        validation_limit = self._seconds_ns(self.trajectory_validation_max_age_sec)
        scan_limit = self._seconds_ns(
            self.get_parameter("mode_c_resume.max_scan_gap_s").value
        )
        if (
            social_ns <= 0
            or geometry_ns <= 0
            or not 0 <= now_ns - social_ns <= validation_limit
            or not 0 <= now_ns - geometry_ns <= scan_limit
        ):
            return False

        decision = self.latest_social_decision
        if (
            decision is None
            or decision.navigation_goal_id != key.goal
            or not self._is_fresh_social_decision(decision)
            or not decision.observation_complete
            or not decision.social_conflict_active
            or not self._scope
        ):
            return False

        try:
            producer, episode, _ = decision.decision_id.split(":")
        except (AttributeError, ValueError):
            return False

        if self._scope[:3] != (key.goal, producer, episode):
            return False

        blockers = [person for person in decision.participants if person.conflict]
        if len(blockers) != 1:
            return False

        person = blockers[0]
        if (
            not person.observed
            or not person.tracking_session_id
            or person.person_id != conflict.person_id
        ):
            return False

        state = self._mode_coordination.state
        if state is None or state.mode != "N-C":
            return False

        block = self._mode_coordination.executed_block
        reason = "SECOND_DETOUR_UNAVAILABLE"
        reference = None

        if block is not None:
            current_block = (
                block.encounter_id == key.encounter
                and block.navigation_goal_id == key.goal
                and block.tracking_session_id == person.tracking_session_id
                and block.person_id == person.person_id
                and 0 <= now_ns - block.scan_ns <= scan_limit
                and 0 <= now_ns - block.image_ns <= scan_limit
            )
            if current_block:
                reason = "SECOND_DETOUR_BLOCKED"
                reference = block

        evidence_key = (
            key,
            state.revision,
            reason,
            reference.evidence_id if reference is not None else conflict.path_id,
            person.tracking_session_id,
            person.person_id,
        )
        if getattr(self, "_submitted_detour_dialogue", None) == evidence_key:
            return False

        submitted = self._request_coordinated_dialogue(
            encounter_id=key.encounter,
            reason=reason,
            human_blockage_confirmed=True,
            negotiation_can_free_passage=True,
            executed_block=reference,
        )
        if submitted:
            self._submitted_detour_dialogue = evidence_key
        return submitted
       
    def _tick_detour_evaluation(self):
        """Run one bounded autonomous route evaluation."""

        key = self._mode_c_resume_key()
        now = self.get_clock().now().nanoseconds

        finish = self._finish_detour_evaluation

        if key is None or not self._detour_review_is_current(key):
            return finish("INACTIVE")

        if now <= 0:
            return finish("INSUFFICIENT_OBSERVATION")

        if key != self._detour_cycle_key:
            self._reset_detour_cycle(key, now)

        if now < self._detour_cycle_started_ns:
            return finish("INSUFFICIENT_OBSERVATION")

        total_ns = self._seconds_ns(
            self.social_resolution_timeout_sec
        )

        plan_ns = self._seconds_ns(
            self.planning_reconciliation_timeout_sec
        )

        observation_ns = self._seconds_ns(
            self.get_parameter(
                "mode_c_resume.max_social_age_s"
            ).value
        )

        scan_ns = self._seconds_ns(
            self.get_parameter(
                "mode_c_resume.max_scan_gap_s"
            ).value
        )

        validation_ns = self._seconds_ns(
            self.trajectory_validation_max_age_sec
        )

        if min(
            total_ns,
            plan_ns,
            observation_ns,
            scan_ns,
            validation_ns,
        ) <= 0:
            return finish("INSUFFICIENT_OBSERVATION")

        expired = (
            now - self._detour_cycle_started_ns >= total_ns
        )

        # ==================================================
        # 1. INITIAL ROUTE PRIORITY
        # ==================================================

        if self._initial_path_ready(key):
            self._detour_observation_wait_ns = None
            return finish("INITIAL")

        # ==================================================
        # 2. REVIEWED ALTERNATIVE
        # ==================================================

        detour = self._current_reviewed_detour()

        if detour is not None:
            self._detour_observation_wait_ns = None
            self._detour_review.evidence_wait_ns = None

            return finish("DETOUR", detour)

        # ==================================================
        # 3. OBSERVATION AVAILABILITY
        # ==================================================

        fresh_block = (
            self._detour_scan_key == key
            and self._detour_scan_stamp_ns > 0
            and 0 <= now - self._detour_scan_stamp_ns <= scan_ns
            and self._detour_scan_state
                == PathClearanceObservation.BLOCKED
        )

        if not fresh_block:

            if self._detour_observation_wait_ns is None:
                self._detour_observation_wait_ns = now

            if (
                expired
                or now - self._detour_observation_wait_ns
                    >= observation_ns
            ):
                return finish("INSUFFICIENT_OBSERVATION")

            return finish("WAIT")

        self._detour_observation_wait_ns = None

        # ==================================================
        # 4. PLANNING RECONCILIATION
        # ==================================================

        review = self._detour_review

        if review is not None:

            if review.terminal_status in {
                "FAILED",
                "TERMINATED",
            }:
                self._detour_last_failure = (
                    review.terminal_status
                )

                self._detour_review = None
                self._detour_geometry_ids = None
                review = None

            elif (
                review.terminal_status
                    == "TERMINATION_UNCONFIRMED"
                or review.candidate is None
            ):
                if (
                    expired
                    or now - review.requested_ns >= plan_ns
                ):
                    return finish("PLANNING_UNCONFIRMED")

                return finish("WAIT")

        # ==================================================
        # 5. CANDIDATE REVALIDATION AND RENEWAL
        # ==================================================

        if review is not None:

            candidate = review.candidate

            result = review.validations.get(
                candidate.path_id
            )

            status = getattr(
                result,
                "validation",
                "UNKNOWN",
            )

            fresh = (
                result is not None
                and 0 <= now - _stamp_ns(result.header.stamp)
                    <= validation_ns
            )

            if fresh and status == "CONFLICT":
                self._detour_last_failure = "CONFLICT"
                self._detour_conflict_validation = result

                candidate_ids = (candidate.request_id, candidate.path_id)
                self._detour_conflict_geometry_stamp_ns = (
                    self._detour_scan_stamp_ns
                    if self._detour_geometry_ids == candidate_ids
                    else None
                )

                self._detour_review = None
                self._detour_geometry_ids = None
                review = None

            else:

                if review.evidence_wait_ns is None:
                    review.evidence_wait_ns = now

                if (
                    expired
                    or now - review.evidence_wait_ns
                        >= observation_ns
                ):
                    matching_negative = (
                        fresh
                        and status == "VALID"
                        and self._detour_geometry_report_ids == (
                            candidate.request_id,
                            candidate.path_id,
                        )
                        and self._detour_geometry_ids is None
                    )

                    if (
                        matching_negative
                        and not expired
                        and self._detour_attempts
                            < self.route_search_max_attempts
                    ):
                        self._detour_last_failure = (
                            "GEOMETRY_UNCONFIRMED"
                        )

                        self._detour_review = None
                        self._request_mode_c_detour(key)

                        return finish("WAIT")

                    return finish("INSUFFICIENT_OBSERVATION")

                if (
                    (not fresh or status != "VALID")
                    and (
                        review.last_revalidation_ns is None
                        or now - review.last_revalidation_ns
                            >= validation_ns
                    )
                ):
                    review.last_revalidation_ns = now

                    self._detour_revalidation_pub.publish(
                        candidate
                    )

                return finish("WAIT")

        # ==================================================
        # 6. BOUNDED ALTERNATIVE SEARCH
        # ==================================================

        if review is None:

            if (
                self._detour_attempts
                    >= self.route_search_max_attempts
                or expired
            ):
                if self._detour_last_failure in {
                    "FAILED",
                    "TERMINATED",
                    "CONFLICT",
                }:
                    return finish("EXHAUSTED")

                return finish("INSUFFICIENT_OBSERVATION")

            if self.active_navigation_goal_pose is None:
                return finish("INSUFFICIENT_OBSERVATION")

            self._request_mode_c_detour(key)

            return finish("WAIT")
        
    def _reset_detour_cycle(self, key, now_ns):
        """Reset the review for a new coordinated hold."""

        self._detour_cycle_key = key
        self._detour_cycle_started_ns = now_ns

        self._detour_observation_wait_ns = None
        self._detour_attempts = 0
        self._detour_last_failure = ""
        self._detour_conflict_validation = None
        self._detour_conflict_geometry_stamp_ns = None

        self._detour_scan_key = key
        self._detour_scan_stamp_ns = 0
        self._detour_scan_state = PathClearanceObservation.UNKNOWN

        self._detour_geometry_ids = None
        self._detour_geometry_report_ids = None

        self._detour_review = None

    def _on_mode_c_path_clearance(self, msg):
        """Update initial and alternative route evidence."""

        super()._on_mode_c_path_clearance(msg)

        key = self._mode_c_resume_key()

        if key is None or msg.encounter_id != key.encounter:
            return

        now_ns = self.get_clock().now().nanoseconds

        if now_ns <= 0:
            return

        if self._detour_cycle_key != key:
            self._reset_detour_cycle(key, now_ns)

        stamp_ns = _stamp_ns(msg.stamp)

        if stamp_ns <= self._detour_scan_stamp_ns:
            return

        if stamp_ns > now_ns:
            self._detour_scan_stamp_ns = 0
            self._detour_scan_state = PathClearanceObservation.UNKNOWN
            self._detour_geometry_ids = None
            self._detour_geometry_report_ids = None
            return

        self._detour_scan_stamp_ns = stamp_ns
        self._detour_scan_state = msg.state

        self._detour_geometry_ids = None
        self._detour_geometry_report_ids = None

        review = self._detour_review

        if (
            msg.state == PathClearanceObservation.BLOCKED
            and review is not None
            and msg.candidate_request_id == review.request_id
            and msg.candidate_path_id
            and stamp_ns >= review.requested_ns
        ):
            self._detour_geometry_report_ids = (
                msg.candidate_request_id,
                msg.candidate_path_id,
            )

            if msg.candidate_avoids_hits:
                self._detour_geometry_ids = (
                    self._detour_geometry_report_ids
                )

    def _current_executable_detour(self):
        """Return the reviewed candidate under the existing handoff guards."""
        review = self._detour_review

        if review is None:
            return None

        if not self._detour_hold_is_current(review.key):
            return None

        return self._current_reviewed_detour()
    
    def _current_reviewed_detour(self):
        """Return the candidate with matching social and geometric evidence."""
        candidate = self._current_socially_validated_detour()

        if candidate is None:
            return None

        if self._detour_geometry_ids != (
            candidate.request_id,
            candidate.path_id,
        ):
            return None

        return candidate

    def _detour_review_is_current(self, key):
        """Identify the active coordinated N-C route review."""
        tx = self._refusal_transaction
        if tx is not None:
            return bool(key and key == self._mode_c_resume_key()
                        and key.hold == tx["hold"] and tx["scope"] == self._scope
                        and not self._released and self._control is None
                        and self.pending_terminal_stop is None)
        return (
            key is not None
            and key == self._mode_c_resume_key()
            and key != self._submitted_resume_key
            and self._episode_mode == "C"
            and self._control is None
            and self.pending_terminal_stop is None
            and not self._denied_scope
            and self._adaptation is None
            and self.dialogue_outcome != "DENY_CONFIRMED"
            and (
                not self._released
                or self._nav_phase == "DIRECT_NAV2_WAIT_STOP"
            )
        )
    
    def _detour_hold_is_current(self, key):
        """Check that the robot is still preparing START for this exact hold."""
        return (
            key == self._initial_resume_key
            and key == self._mode_c_resume_key()
            and key != self._submitted_resume_key
            and self._episode_mode == "C"
            and self._nav_phase == "DIRECT_NAV2_WAIT_STOP"
            and self._control is None
            and self.pending_terminal_stop is None
            and not self._denied_scope
            and self._adaptation is None
        )

    def _request_mode_c_detour(self, key):
        """Request one non-directional alternative to the same public goal."""
        goal = self.active_navigation_goal_pose
        if goal is None:
            return

        request = TrajectoryGenerationRequest()
        request.header.stamp = self.get_clock().now().to_msg()
        request.request_id = f"MODE_C_DETOUR_{uuid4().hex}"
        request.navigation_goal_id = key.goal
        request.goal = goal
        request.use_start = False
        request.planner_id = ""
        request.generation_reason = "ALTERNATIVE"
        request.directional_constraint = "NONE"
        request.person_id = ""

        self._detour_review = _DetourReview(
            key=key,
            request_id=request.request_id,
            requested_ns=_stamp_ns(request.header.stamp),
        )
        self._detour_conflict_validation = None
        self._detour_conflict_geometry_stamp_ns = None

        self._detour_attempts += 1

        self._detour_geometry_ids = None
        self._detour_geometry_report_ids = None

        self.trajectory_generation_request_pub.publish(request)

        self.get_logger().info(
            "[MODE C] Alternative route requested | "
            f"goal={key.goal} | encounter={key.encounter} | "
            f"hold={key.hold} | request={request.request_id}"
        )

    def _on_detour_generation_result(self, msg):
        """Reconcile the exact alternative planning request."""

        try:
            data = json.loads(msg.data)
        except (ValueError, TypeError):
            return

        review = self._detour_review

        if (
            review is None
            or not isinstance(data, dict)
            or data.get("version") != 1
            or data.get("producer") != "trajectory_manager"
            or data.get("request_id") != review.request_id
            or data.get("navigation_goal_id") != review.key.goal
        ):
            return

        status = data.get("status")

        if status not in {
            "FAILED",
            "TERMINATED",
            "TERMINATION_UNCONFIRMED",
        }:
            return

        if review.terminal_status in {
            "FAILED",
            "TERMINATED",
        }:
            return

        review.terminal_status = status
        self._detour_geometry_ids = None
        self._detour_geometry_report_ids = None
        

    def _on_candidate_trajectory(self, msg):
        """Accept only the exact candidate produced for the active review."""
        review = self._detour_review
        if review is None or not self._detour_review_is_current(review.key):
            return

        if (
            msg.request_id != review.request_id
            or msg.navigation_goal_id != review.key.goal
            or msg.generation_reason != "ALTERNATIVE"
            or not msg.path_id
            or not msg.path.header.frame_id
            or len(msg.path.poses) < 2
        ):
            return

        stamp_ns = _stamp_ns(msg.header.stamp)
        now_ns = self.get_clock().now().nanoseconds
        if not review.requested_ns <= stamp_ns <= now_ns:
            return

        # The request owns one immutable path identifier.
        if review.candidate is not None:
            return

        review.candidate = msg
        early = review.validations.get(msg.path_id)
        review.validations.clear()
        if early is not None:
            review.validations[msg.path_id] = early

        self.get_logger().info(
            "[MODE C] Alternative route received | "
            f"request={review.request_id} | path={msg.path_id}"
        )

    def _on_trajectory_validation(self, msg):
        """Keep validation by path ID, including validation received first."""
        review = self._detour_review

        if (
            review is None
            or review.terminal_status
            or not self._detour_review_is_current(review.key)
        ):
            return

        if not msg.path_id:
            return

        if review.candidate is not None:
            if msg.path_id != review.candidate.path_id:
                return

        now_ns = self.get_clock().now().nanoseconds
        age_limit_ns = int(
            self.trajectory_validation_max_age_sec * 1_000_000_000
        )

        # A stale or future VALID cannot establish a fresh positive result.
        # A non-positive result can invalidate previously accepted evidence.
        stamp_ns = _stamp_ns(msg.header.stamp)
        positive = msg.validation == "VALID"
        if positive and (
            stamp_ns <= 0 or not 0 <= now_ns - stamp_ns <= age_limit_ns
        ):
            return

        previous = review.validations.get(msg.path_id)
        if previous is not None and positive:
            previous_ns = _stamp_ns(previous.header.stamp)
            if stamp_ns < previous_ns:
                return
            if stamp_ns == previous_ns and previous.validation != "VALID":
                return

        # Before the candidate arrives, only fresh early results are useful.
        if review.candidate is None:
            review.validations = {
                path_id: result
                for path_id, result in review.validations.items()
                if 0 <= now_ns - _stamp_ns(result.header.stamp) <= age_limit_ns
            }

        review.validations[msg.path_id] = msg

    def _current_socially_validated_detour(self):
        """Return the reviewed candidate while its hold and evidence are fresh."""
        review = self._detour_review
        if review is None or not self._detour_review_is_current(review.key):
            return None

        if self._detour_scan_state != PathClearanceObservation.BLOCKED:
            return None

        now_ns = self.get_clock().now().nanoseconds
        max_gap_s = self.get_parameter("mode_c_resume.max_scan_gap_s").value
        if not 0 <= now_ns - self._detour_scan_stamp_ns <= int(
            max_gap_s * 1_000_000_000
        ):
            return None

        candidate = review.candidate
        if candidate is None:
            return None

        result = review.validations.get(candidate.path_id)
        if result is None or result.validation != "VALID":
            return None

        age_ns = now_ns - _stamp_ns(result.header.stamp)
        limit_ns = int(self.trajectory_validation_max_age_sec * 1_000_000_000)
        if not 0 <= age_ns <= limit_ns:
            return None

        return candidate

    def _mode_c_route_preference(self):
        """Expose the latest autonomous route evaluation."""
        return self._detour_evaluation_result