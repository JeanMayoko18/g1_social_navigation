"""Announce autonomous waiting and route reevaluation in N-C.

The common dispatcher admits the event and manages the speech transaction.
This module describes the robot's own action and delegates reevaluation
to the shared navigation retry mechanism. A terminal speech event closes
the announcement. Route clearance and motion release have separate guards.
"""


class ModeCAssistanceMixin:
    """Provide configuration-specific autonomous assistance policies."""

    # --------------------------------------------------
    # OPTIONAL PASSAGE ASSISTANCE
    # --------------------------------------------------

    def _mode_c_assistance(self):
        """Announce the robot's own waiting action once per recovery cycle."""
        if self._assisted:
            self._attempts = 0
            self._retry("MODE_C_BOUNDED_REEVALUATION")
            return True

        self._initialize_assistance_transaction()

        summary = "The robot has not found an executable route yet."
        goal = (
            "Briefly explain that the robot is stopped and will check "
            "the route again. Describe only the robot's own action."
        )

        try:
            self._assistance_id = self._explain(
                "WAIT",
                "PASSAGE_ASSISTANCE_MODE_C",
                self.active_person_id,
                summary,
                goal,
            )
        except Exception as exc:
            self._assistance_id = ""
            self.get_logger().warning(
                "[MODE C] Waiting announcement unavailable | "
                f"error={exc}"
            )

        if not self._assistance_id:
            self._attempts = 0
            self._retry("MODE_C_ASSISTANCE_UNAVAILABLE")
            return False

        return True
    
    def _mode_c_assistance_old(self):
        """Apply the Mode-C assistance policy."""

        if self._assisted:
            # Request reevaluation without repeating assistance.
            self._attempts = 0
            self._retry("MODE_C_BOUNDED_REEVALUATION")
            return True

        # Initialize the shared assistance transaction.
        self._initialize_assistance_transaction()

        # Define and publish the Mode-C-specific explanation.
        try:
            message_ = (
                "No executable route has been found yet. "
                "Politely ask the person to move slightly if "
                "convenient, without requesting an answer or "
                "directional authorization. Remain stopped."
            )
            message =(
                "No executable route has been found yet.",
                "Briefly announce that the robot will remain stopped "
                "and check for another route. Describe only the robot's "
                "own action. Do not ask the person to move, answer, "
                "choose a side, or authorize passage.",
            )
            self._assistance_id = self._explain(
                "WAIT",
                "PASSAGE_ASSISTANCE_MODE_C",
                self.active_person_id,
                message,
            )

        except Exception as exc:
            self._assistance_id = ""

            self.get_logger().warning(
                "[MODE C] Assistance announcement unavailable | "
                f"error={exc}"
            )

        # Apply the existing Mode-C publication failure policy.
        if not self._assistance_id:
            self._attempts = 0
            self._retry("MODE_C_ASSISTANCE_UNAVAILABLE")
            return False

        return True

    # --------------------------------------------------
    # ASSISTANCE COMPLETION POLICY
    # --------------------------------------------------

    def _complete_mode_c_assistance(self):
        """Handle a terminal assistance speech outcome in Mode C."""

        self._attempts = 0

        # Request reevaluation through the existing retry mechanism.
        # Speech completion does not authorize physical motion.
        self._retry(
            "MODE_C_REPLAN_AFTER_ASSISTANCE"
        )