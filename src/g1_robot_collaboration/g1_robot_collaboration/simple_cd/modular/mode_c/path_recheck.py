"""Adapt coordinated path observations to the shared restart check."""

from typing import Optional

from g1_social_msgs.msg import PathClearanceObservation
from g1_social_common import (
    Corridor,
    ResumeCheck,
    ResumeKey,
)
from g1_social_common import (
    STATE_REPLANNING,
    STATE_STOPPING_FOR_SOCIAL_CONFLICT,
)

class ModeCPathResumeMixin:
    """Connect social clearance, path observations and the existing Gate handoff."""

    def _initialize_mode_c_path_resume(self):
        """Create one path observer for the modular collaborator."""
        self.declare_parameter("post_refusal.silent_detour", False)
        min_duration = self.declare_parameter(
            "mode_c_resume.min_clear_duration_s", 0.5
        ).value
        max_gap = self.declare_parameter(
            "mode_c_resume.max_scan_gap_s", 0.4
        ).value
        max_social_age = self.declare_parameter(
            "mode_c_resume.max_social_age_s", 3.0
        ).value

        self._path_recheck = ModeCPathRecheck(
            min_duration_ns=int(min_duration * 1_000_000_000),
            max_gap_ns=int(max_gap * 1_000_000_000),
            max_social_age_ns=int(max_social_age * 1_000_000_000),
        )

        self._initial_resume_key = None
        self._submitted_resume_key = None
        self._social_clear_binding = None

        if self._coordination_enabled:
            self._path_clearance_subscription = self.create_subscription(
                PathClearanceObservation,
                "/coordination/path_clearance",
                self._on_mode_c_path_clearance,
                10,
            )
        elif self.interaction == "dialogue":
            from .fixed_observation import FixedRouteObserver
            self._fixed_route_observer = FixedRouteObserver(self)

    def _mode_c_resume_key(self):
        """Identify the physical hold for the current coordinated encounter."""
        hold_id = self._current_mode_c_hold_id()
        if not hold_id:
            return None

        if not self._coordination_enabled:
            tx = self._refusal_transaction
            if not tx or tx["scope"] != self._scope or tx["epoch"] != self._goal_epoch:
                return None
            return ResumeKey(session=self._scope[1], encounter=self._scope[2],
                             goal=tx["goal"], hold=hold_id)
        state = self._mode_coordination.state
        return ResumeKey(
            session=state.supervisor_session_id,
            encounter=state.encounter_id,
            goal=self.active_navigation_goal_id,
            hold=hold_id,
        )

    def _on_mode_c_path_clearance(self, msg):
        """Feed each path observation to the check for its current hold."""
        key = self._mode_c_resume_key()
        if key is None or msg.encounter_id != key.encounter:
            return

        now_ns = self.get_clock().now().nanoseconds
        if now_ns <= 0:
            return

        self._path_recheck.begin(key, now_ns)
        self._path_recheck.observe(msg, now_ros_ns=now_ns)

    def _initial_path_ready(self, key):
        """Check both sources again using the current ROS time."""
        if key is None or key != self._mode_c_resume_key():
            return False

        if key == self._submitted_resume_key:
            return False

        decision = self._mode_c_clear_decision
        binding = (key.session, key.encounter, key.goal, self._goal_epoch, self._scope)
        if decision is None or self._social_clear_binding != binding:
            return False

        stamp = decision.header.stamp
        social_ns = stamp.sec * 1_000_000_000 + stamp.nanosec

        return self._path_recheck.ready(
            key,
            now_ros_ns=self.get_clock().now().nanoseconds,
            social_clear_ns=social_ns,
        )

    def _consider_initial_path_resume(self):
        """Prefer the initial route while the robot still holds the same goal."""
        key = self._mode_c_resume_key()
        if not self._initial_path_ready(key):
            return

        if (
            self._control is not None
            or self.pending_terminal_stop is not None
            or self._denied_scope
            or self.dialogue_outcome == "DENY_CONFIRMED"
            or self._adaptation is not None
            or self.pending_hri_close is not None
            or self.pending_dialogue_request_id
            or self.active_interaction_id
            or self.dialogue_audio_recovery_pending
            or self.pending_speech_decision_id
            or self._assistance_id
            or self.fsm_state == STATE_STOPPING_FOR_SOCIAL_CONFLICT
        ):
            return

        if self._released:
            # START may still be pending preparation for an autonomous detour.
            # Only a handoff that has not submitted START can change preference.
            if (
                self._episode_mode != "C"
                or self._nav_phase != "DIRECT_NAV2_WAIT_STOP"
                or self._direction != "NONE"
            ):
                return
        else:
            # A directional agreement belongs to the negotiated handoff.
            if self._permission_applies_to_current_episode():
                return

            if (
                not self.active_navigation_goal_id
                or self.active_navigation_goal_pose is None
                or self._generation is not None
                or getattr(self, "pending_generation_request_id", "")
                or getattr(self, "uncertain_generation_request_id", "")
            ):
                return

            # The supervisor has confirmed N-C for this exact encounter.
            # Dialogue availability alone does not require negotiation.
            if not self._prepare_mode_c_resolution("NONE"):
                return
            if not self._begin_direct_nav2_handoff("NONE"):
                return

            self._handled.add(self._scope)
            self._transition_to(
                STATE_REPLANNING,
                reason="MODE_C_INITIAL_PATH_CLEAR",
            )

        self._initial_resume_key = key
        self._try_direct_nav2_handoff()

class ModeCPathRecheck:
    """Bind the shared restart check to a confirmed hold and its ROS time."""

    def __init__(
        self,
        *,
        min_duration_ns: int,
        max_gap_ns: int,
        max_social_age_ns: int,
    ) -> None:
        self._durations = (min_duration_ns, max_gap_ns, max_social_age_ns)
        self._check = ResumeCheck(*self._durations)
        self._opened_ns = 0

    def reset(self) -> None:
        """Discard evidence when the goal, hold, encounter or social state changes."""
        self._check = ResumeCheck(*self._durations)
        self._opened_ns = 0

    def begin(self, key: ResumeKey, now_ros_ns: int) -> None:
        """Open once for this hold, after the social and physical checks pass."""
        if key == self._check.key:
            return
        if now_ros_ns <= 0:
            raise ValueError("A positive ROS timestamp is required")

        self._check.begin(key)
        self._opened_ns = now_ros_ns

    def observe(
        self,
        msg: PathClearanceObservation,
        *,
        now_ros_ns: int,
    ) -> None:
        """Adapt coordinated ROS observations to the shared check."""

        key = self._check.key

        if key is None or msg.encounter_id != key.encounter:
            return

        stamp_ns = (
            msg.stamp.sec * 1_000_000_000
            + msg.stamp.nanosec
        )

        if msg.state == PathClearanceObservation.BLOCKED:
            state = Corridor.BLOCKED

        elif msg.state == PathClearanceObservation.CLEAR:
            state = Corridor.CLEAR

        else:
            state = Corridor.UNKNOWN

        self.fixed_encounter_observe(
            key,
            stamp_ns=stamp_ns,
            state=state,
            now_ros_ns=now_ros_ns,
        )

    def fixed_encounter_observe(
        self,
        key: ResumeKey,
        *,
        stamp_ns: int,
        state: Corridor,
        now_ros_ns: int,
    ) -> None:
        """Feed corridor evidence independently of its ROS adapter."""

        if key != self._check.key:
            return

        if (
            stamp_ns <= self._opened_ns
            or stamp_ns <= self._check.latest_ns
        ):
            return

        # Preserve the existing future-timestamp policy.
        if stamp_ns > now_ros_ns:
            self.reset()
            return

        self._check.observe(
            key,
            stamp_ns,
            state,
        )

    def ready(
        self,
        key: ResumeKey,
        *,
        now_ros_ns: int,
        social_clear_ns: Optional[int],
    ) -> bool:
        """Recheck geometric persistence and social freshness at submission time."""
        return self._check.ready(key, now_ros_ns, social_clear_ns)

    def mark_submitted(self, key: ResumeKey) -> None:
        """Consume this review after the Gate returns a START request ID."""
        self._check.mark_submitted(key)