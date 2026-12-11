"""Exchange navigation mode state and dialogue requests with modular_cd."""

from typing import Callable, Optional, Tuple
from uuid import uuid4
import json
from std_msgs.msg import String

from g1_social_msgs.msg import NavigationModeState, SocialDialogueRequest
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

from ..om_supervisor import DialogueReason, DialogueRequest, SocialModeTransition


class ModeCoordination:
    """Publish committed mode state and receive scoped dialogue requests."""

    def __init__(
        self,
        node: Node,
        *,
        initial_mode: str,
        on_dialogue_requested: Callable[
            [DialogueRequest], Optional[SocialModeTransition]
        ],
        on_observation_insufficient: Callable[
            [str], Optional[SocialModeTransition]
        ],
    ) -> None:

        self._node = node
        self._on_dialogue_requested = on_dialogue_requested
        self._on_observation_insufficient = (
            on_observation_insufficient
        )

        self._session_id = uuid4().hex
        self._revision = 0
        self._mode = initial_mode
        self._encounter_id = ""

        self._initial_identity: Optional[
            Tuple[str, str, int]
        ] = None

        state_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        self._state_pub = node.create_publisher(
            NavigationModeState,
            "/coordination/navigation_mode",
            state_qos,
        )

        self._request_sub = node.create_subscription(
            SocialDialogueRequest,
            "/coordination/dialogue_request",
            self._receive_request,
            10,
        )

        self._observation_sub = node.create_subscription(
            String,
            "/coordination/mode_c_observation_insufficient",
            self._receive_observation_insufficient,
            10,
        )

        self.publish_state(
            initial_mode,
            "",
            "SUPERVISOR_STARTED",
        )
        
    def publish_state(
        self,
        mode: str,
        encounter_id: str,
        reason: str,
        *,
        confirmed_identity: Optional[Tuple[str, str, int]] = None,
    ) -> None:
        """Publish the mode and the identity that opened this encounter."""
        if mode in ("N-A", "N-B") or encounter_id != self._encounter_id:
            self._initial_identity = None

        if (
            mode in ("N-C", "N-D")
            and encounter_id
            and confirmed_identity is not None
            and self._initial_identity is None
        ):
            self._initial_identity = confirmed_identity

        self._revision += 1
        self._mode = mode
        self._encounter_id = encounter_id

        msg = NavigationModeState()
        msg.stamp = self._node.get_clock().now().to_msg()
        msg.supervisor_session_id = self._session_id
        msg.revision = self._revision
        msg.mode = mode
        msg.encounter_id = encounter_id
        msg.reason = reason

        if self._initial_identity is not None:
            session_id, person_id, generation = self._initial_identity
            msg.initial_tracking_session_id = session_id
            msg.initial_person_id = person_id
            msg.initial_identity_generation = generation

        self._state_pub.publish(msg)

    def _receive_observation_insufficient(
        self,
        msg: String,
    ) -> None:
        """Validate an observation-loss report for the current encounter."""

        try:
            data = json.loads(msg.data)
        except (ValueError, TypeError):
            return

        if (
            not isinstance(data, dict)
            or type(data.get("version")) is not int
            or data["version"] != 1
            or data.get("reason") != "INSUFFICIENT_OBSERVATION"
            or self._mode != "N-C"
            or not self._encounter_id
            or data.get("supervisor_session_id") != self._session_id
            or type(data.get("mode_revision")) is not int
            or data["mode_revision"] != self._revision
            or data.get("encounter_id") != self._encounter_id
        ):
            return

        transition = self._on_observation_insufficient(
            self._encounter_id
        )

        if transition is None:
            return


        self.publish_state(
            transition.current_mode,
            "",
            transition.reason,
        )

        self._node.get_logger().warning(
            f"{transition.previous_mode} -> "
            f"{transition.current_mode} | "
            f"encounter={transition.encounter_id} | "
            f"reason={transition.reason}"
        )
     
    def _receive_request(self, msg: SocialDialogueRequest) -> None:
        """Accept requests only for the current N-C encounter and revision."""
        if (
            self._mode != "N-C"
            or not self._encounter_id
            or msg.supervisor_session_id != self._session_id
            or msg.mode_revision != self._revision
            or msg.encounter_id != self._encounter_id
        ):
            return

        try:
            reason = DialogueReason(msg.reason)
        except ValueError:
            self._node.get_logger().warning(
                f"Unknown dialogue request reason: {msg.reason}"
            )
            return

        request = DialogueRequest(
            encounter_id=msg.encounter_id,
            reason=reason,
            human_blockage_confirmed=msg.human_blockage_confirmed,
            negotiation_can_free_passage=msg.negotiation_can_free_passage,
        )
        transition = self._on_dialogue_requested(request)
        if transition is None:
            return

        self.publish_state(
            transition.current_mode,
            transition.encounter_id,
            transition.reason,
        )
        self._node.get_logger().info(
            f"{transition.previous_mode} -> {transition.current_mode} "
            f"encounter_id={transition.encounter_id} "
            f"reason={transition.reason}"
        )