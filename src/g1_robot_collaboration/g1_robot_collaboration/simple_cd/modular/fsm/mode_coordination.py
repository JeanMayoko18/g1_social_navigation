"""Connect modular C/D collaboration to the navigation mode supervisor."""

from typing import Optional, Tuple

from g1_social_msgs.msg import NavigationModeState, SocialDialogueRequest
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy


# Supervisor session, encounter and revision that originated the request.
RequestKey = Tuple[str, str, int]


class CollaborationModeClient:
    """Track supervisor state and correlate dialogue requests with replies."""

    def __init__(self, node: Node) -> None:
        self._state: Optional[NavigationModeState] = None
        self._pending: Optional[RequestKey] = None
        self._confirmed: Optional[RequestKey] = None

        state_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        self._request_pub = node.create_publisher(
            SocialDialogueRequest,
            "/coordination/dialogue_request",
            10,
        )
        self._state_sub = node.create_subscription(
            NavigationModeState,
            "/coordination/navigation_mode",
            self._on_state,
            state_qos,
        )

    @property
    def state(self) -> Optional[NavigationModeState]:
        """Return the latest supervisor state received by this client."""
        return self._state

    def _on_state(self, msg: NavigationModeState) -> None:
        if not msg.supervisor_session_id or msg.revision == 0:
            return

        previous = self._state
        if (
            previous is not None
            and msg.supervisor_session_id == previous.supervisor_session_id
            and msg.revision <= previous.revision
        ):
            return

        pending = self._pending
        self._state = msg
        self._pending = None
        self._confirmed = None

        if pending is None:
            return

        session_id, encounter_id, requested_revision = pending
        if (
            msg.mode == "N-D"
            and msg.supervisor_session_id == session_id
            and msg.encounter_id == encounter_id
            and msg.revision == requested_revision + 1
        ):
            self._confirmed = pending

    def request_dialogue(
        self,
        *,
        encounter_id: str,
        reason: str,
        human_blockage_confirmed: bool,
        negotiation_can_free_passage: bool,
    ) -> bool:
        """Submit one request for the current N-C revision."""
        state = self._state
        if (
            state is None
            or state.mode != "N-C"
            or not encounter_id
            or encounter_id != state.encounter_id
            or not human_blockage_confirmed
            or not negotiation_can_free_passage
        ):
            return False

        key = (state.supervisor_session_id, encounter_id, state.revision)
        if self._pending == key:
            return False

        msg = SocialDialogueRequest()
        msg.supervisor_session_id = state.supervisor_session_id
        msg.mode_revision = state.revision
        msg.encounter_id = encounter_id
        msg.reason = reason
        msg.human_blockage_confirmed = human_blockage_confirmed
        msg.negotiation_can_free_passage = negotiation_can_free_passage

        self._request_pub.publish(msg)
        self._pending = key
        return True

    def take_dialogue_confirmation(self, encounter_id: str) -> bool:
        """Consume the matching confirmation once the FSM is ready."""
        confirmed = self._confirmed
        if confirmed is None or confirmed[1] != encounter_id:
            return False

        self._confirmed = None
        return True