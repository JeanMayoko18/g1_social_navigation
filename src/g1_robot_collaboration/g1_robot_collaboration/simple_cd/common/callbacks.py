"""Shared ROS callback routing for C/D architectures.

Purpose:
    Route ROS events to the policy implementation selected
    by the final manager composition.

Integration:
    Shared by the legacy and modular managers.

Constraints:
    Preserve callback bodies and signatures.
    Do not implement architecture-specific policies.
"""


class CDCallbacksMixin:
    """Provide shared ROS callback interfaces."""

    def _directional_constraint_status_callback(self, msg):
        """Retain status only for the currently owned constraint request."""
        current = self._directional_request

        if current is None:
            return

        if (
            str(msg.request_id) != str(current.request_id)
            or str(msg.navigation_goal_id)
                != str(current.navigation_goal_id)
            or str(msg.interaction_id)
                != str(current.interaction_id)
            or str(msg.person_id)
                != str(current.person_id)
            or str(msg.tracking_session_id)
                != str(current.tracking_session_id)
            or int(msg.identity_generation)
                != int(current.identity_generation)
            or str(msg.directional_constraint).upper()
                != str(current.directional_constraint).upper()
        ):
            return

        self._directional_status = msg

        if msg.state == "FAILED":
            self.get_logger().error(
                "[DIRECTIONAL KEEPOUT] Constraint failed | "
                f"goal={msg.navigation_goal_id} | "
                f"direction={msg.directional_constraint} | "
                f"reason={msg.reason}"
            )


    def _initialize_social_reassessment(self):
        """Initialize inherited reassessment without anticipatory planning."""
        super()._initialize_social_reassessment()
        self.anticipatory_planning_enabled = False


    def _individual_situation_callback(self, msg):
        """Prevent individual observations from opening social episodes."""
        return


    def _social_episode_retirement_callback(self, msg):
        """Prevent retirement events from reopening social episodes."""
        return


    def _social_decision_callback(self, msg):
        """Route social decisions to the social event policy."""
        return self._on_social_decision(msg)


    def _navigation_goal_context_callback(self, msg):
        """Route public goal context to the goal context policy."""
        return self._on_navigation_goal_context(msg)


    def _navigation_state_callback(self, msg):
        """Route navigation state updates to the goal context policy."""
        return self._on_navigation_state(msg)


    def _gate_command_result_callback(self, msg):
        """Route Gate results through the ordered policy mixins."""
        return self._on_gate_command_result(msg)


    def _candidate_trajectory_callback(self, msg):
        """Route candidate trajectories to the navigation pipeline."""
        return self._on_candidate_trajectory(msg)


    def _trajectory_generation_result_callback(self, msg):
        """Route trajectory generation results to the navigation pipeline."""
        return self._on_trajectory_generation_result(msg)


    def _trajectory_validation_callback(self, msg):
        """Route trajectory validation results to the navigation pipeline."""
        return self._on_trajectory_validation(msg)
