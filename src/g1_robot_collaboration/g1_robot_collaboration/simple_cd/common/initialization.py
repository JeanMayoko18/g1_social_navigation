"""Shared initialization for C/D architectures.

Purpose:
    Initialize common transaction state and interfaces.

Workflow:
    ┌───────────────────────────────────┐
    │ Common state initialization        │
    └─────────────────┬─────────────────┘
                      ▼
    ┌───────────────────────────────────┐
    │ Cooperative parent initialization │
    └─────────────────┬─────────────────┘
                      ▼
    ┌───────────────────────────────────┐
    │ Common ROS interface initialization│
    └───────────────────────────────────┘

Constraints:
    Preserve initialization order.
    Avoid duplicate parameter declarations.
    Keep architecture-specific initialization separate.
"""

from g1_social_msgs.msg import (
    DirectionalConstraintRequest,
    DirectionalConstraintStatus,
    ExplanationText,
)


class CDInitializationMixin:
    """Initialize state shared by both C/D architectures."""

    def __init__(self):
        """Execute the common initialization sequence."""

        self._initialize_common_state()

        super().__init__()

        self._initialize_common_interfaces()

    def _initialize_common_state(self):
        """Initialize shared transaction state."""

        self._scope = None
        self._handled = set()
        self._watermarks = {}
        self._goal_epoch = 0
        
        # Terminal cleanup ownership is independent of the active goal.
        self._terminal_cleanup = None
        self._ready_goals = set()

        self._released = False

        self._control = None
        self._generation = None
        self._candidate = None
        self._validation = None
        self._early_validations = {}

        self._nav_phase = "IDLE"
        self._attempts = 0
        self._next_attempt = 0.0
        self._direction = "NONE"

        self._assisted = False
        self._assistance_id = ""
        self._idle_seen = set()

        self._denied_scope = None
        self._silence_pending = False
        self._silence_announcement_id = ""
        self._silence_announcement_started_at = None
        self._silence_announcement_fault = False

        # Directional semantics are scoped to one exact human dialogue turn.
        self._direction_semantic_candidate = None
        self._direction_semantic_ready = False

        # Exact closure and announcement state for a confirmed direction.
        self._directional_finalization = None
        self._directional_announcement_complete = False
        # Global social waiting interval, independent of HRI turns.
        self._social_wait_started_at = None
        self._social_wait_goal_id = ""
        self._social_wait_timeout_triggered = False

        self._refusal_restart_started_at = None
        self._refusal_restart_goal = ""
        # Unique refusal transaction, owned by this final node.
        self._refusal_transaction = None
        self._d_wait_started_at = None
        self._d_wait_goal = ""
        self._d_wait_recovery_last_at = 0.0
        self._d_wait_scope = None

    def _initialize_common_interfaces(self):
        """Initialize shared parameters and ROS interfaces."""

        self.declare_parameter(
            "directional_robot_frame",
            "base_footprint",
        )

        self.directional_robot_frame = str(
            self.get_parameter(
                "directional_robot_frame"
            ).value
        ).strip()

        if not self.directional_robot_frame:
            raise ValueError(
                "directional_robot_frame must not be empty"
            )

        self.declare_parameter(
            "demo_robot_only_single_yes",
            False,
        )

        self.demo_robot_only_single_yes = bool(
            self.get_parameter(
                "demo_robot_only_single_yes"
            ).value
        )

        self.get_logger().info(
            "[HRI DEMO] "
            f"robot_only_single_yes="
            f"{self.demo_robot_only_single_yes}"
        )
        # The parent constructor has loaded the ROS interaction parameter.
        self._episode_mode = (
            "D" if self.interaction == "dialogue" else "C"
        )

        # Directional constraint interfaces for dialogue-based navigation.
        self._directional_request = None
        self._directional_status = None

        self.directional_constraint_pub = self.create_publisher(
            DirectionalConstraintRequest,
            "/social_navigation/directional_constraint_request",
            10,
        )
        self.directional_announcement_pub = self.create_publisher(
            ExplanationText,
            "/explainability/text",
            10,
        )

        self.directional_constraint_status_sub = self.create_subscription(
            DirectionalConstraintStatus,
            "/social_navigation/directional_constraint_status",
            self._directional_constraint_status_callback,
            10,
        )
