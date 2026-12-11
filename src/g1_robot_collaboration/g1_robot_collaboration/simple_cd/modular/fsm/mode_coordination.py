"""Connect modular C/D collaboration to the navigation mode supervisor."""

from typing import Callable, Optional, Tuple
import json
from std_msgs.msg import String

from g1_social_msgs.msg import (
    ModeCNavigationResumed,
    NavigationModeState,
    SocialDialogueRequest,
)
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy


# Supervisor session, encounter and revision that originated the request.
RequestKey = Tuple[str, str, int]


class CollaborationModeClient:
    """Track supervisor state and correlate dialogue requests with replies."""

    def __init__(
        self,
        node: Node,
        *,
        on_state_updated: Callable[[], None],
    ) -> None:
        self._on_state_updated = on_state_updated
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

        self._observation_pending: Optional[RequestKey] = None

        self._observation_pub = node.create_publisher(
            String,
            "/coordination/mode_c_observation_insufficient",
            10,
        )
        
        self._resume_pub = node.create_publisher(
            ModeCNavigationResumed,
            "/coordination/mode_c_navigation_resumed",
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
    
    @property
    def observation_exit_pending(self) -> bool:
        return self._observation_pending is not None
    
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
        self._observation_pending = None

        if pending is not None:
            session_id, encounter_id, requested_revision = pending
            if (
                msg.mode == "N-D"
                and msg.supervisor_session_id == session_id
                and msg.encounter_id == encounter_id
                and msg.revision == requested_revision + 1
            ):
                self._confirmed = pending

        self._on_state_updated()

    def request_observation_insufficient(
        self,
        *,
        encounter_id: str,
    ) -> bool:

        state = self._state

        if (
            state is None
            or state.mode != "N-C"
            or not encounter_id
            or encounter_id != state.encounter_id
        ):
            return False

        key = (
            state.supervisor_session_id,
            encounter_id,
            state.revision,
        )

        if self._observation_pending == key:
            return False

        msg = String()

        msg.data = json.dumps({
            "version": 1,
            "supervisor_session_id": state.supervisor_session_id,
            "mode_revision": state.revision,
            "encounter_id": encounter_id,
            "reason": "INSUFFICIENT_OBSERVATION",
        })

        self._observation_pub.publish(msg)
        self._observation_pending = key

        return True
         
    def publish_navigation_resumed(
        self,
        *,
        encounter_id: str,
        goal_id: str,
        request_id: str,
        navigation_stamp,
    ) -> None:
        """Report a confirmed navigation restart for the current N-C encounter."""
        state = self._state
        if (
            state is None
            or state.mode != "N-C"
            or state.encounter_id != encounter_id
            or not encounter_id
            or not goal_id
            or not request_id
        ):
            return

        msg = ModeCNavigationResumed()
        msg.navigation_stamp = navigation_stamp
        msg.encounter_id = encounter_id
        msg.navigation_goal_id = goal_id
        msg.start_request_id = request_id
        self._resume_pub.publish(msg)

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