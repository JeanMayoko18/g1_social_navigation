"""Modular adaptation initialization.

Purpose:
    Preserve initialization previously provided by the
    historical adaptation constructor.

Workflow:
    ┌───────────────────────────────────┐
    │ Adaptation state                   │
    └─────────────────┬─────────────────┘
                      ▼
    ┌───────────────────────────────────┐
    │ Cooperative parent initialization │
    └─────────────────┬─────────────────┘
                      ▼
    ┌───────────────────────────────────┐
    │ Adaptation parameters and interfaces│
    └───────────────────────────────────┘

Constraints:
    Preserve original values and ordering.
    Do not initialize adaptation twice.
    Do not execute navigation policies.
"""

from g1_social_msgs.msg import ExplanationText


class ModularAdaptationInitializationMixin:
    """Initialize adaptation state for the modular manager."""

    def __init__(self):
        """Execute the modular adaptation initialization."""

        self._adaptation_enabled = False
        self._adaptation = None
        self._adaptation_c_scope = None
        self._adaptation_start_id = ""
        self._directional_attempt_state = None

        super().__init__()

        self.declare_parameter(
            "negotiated_adaptation_enabled",
            False,
        )

        configured = bool(
            self.get_parameter(
                "negotiated_adaptation_enabled"
            ).value
        )

        # Mode D always owns negotiated directional recovery.
        # Mode C remains autonomous and independent.

        self._adaptation_enabled = bool(
            configured or self.interaction == "dialogue"
        )

        self._adaptation_speech_pub = self.create_publisher(
            ExplanationText,
            "/explainability/text",
            10,
        )
