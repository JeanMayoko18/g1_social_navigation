"""Exchange navigation mode state and dialogue requests with modular_cd."""

from typing import Callable, Optional, Tuple
from uuid import uuid4
import json
from std_msgs.msg import String

from g1_social_msgs.msg import NavigationModeState, SocialDialogueRequest, ExplanationText
from g1_social_msgs.msg import SocialDialogueRejection
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

from g1_social_common import (
    DIALOGUE_REPORT_TOPIC,
    DIALOGUE_REPORT_ACK_TOPIC,
    DIALOGUE_REPORT_ACK_ACCEPTED,
    DIALOGUE_REPORT_CACHE_SIZE,
    DEFAULT_DIALOGUE_LANGUAGE,
    get_dialogue_text,
    normalize_dialogue_language,
    DIALOGUE_RESULT_VERSION,
    valid_dialogue_completion,
    parse_coordination_report,
    DIRECTIONAL_RECOVERY_EVENT,
)

from ..om_supervisor import DialogueReason, DialogueRequest, SocialModeTransition


class ModeCoordination:
    """Publish committed mode state and receive scoped dialogue requests."""

    # --------------------------------------------------
    # INITIALIZATION
    # --------------------------------------------------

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
        """Initialize operational mode coordination interfaces."""

        # --------------------------------------------------
        # 1. NODE AND SUPERVISOR CALLBACKS
        # --------------------------------------------------

        self._node = node

        self._on_dialogue_requested = on_dialogue_requested

        self._on_observation_insufficient = (
            on_observation_insufficient
        )

        # --------------------------------------------------
        # 2. SUPERVISOR SESSION AND OPERATIONAL STATE
        # --------------------------------------------------

        self._session_id = uuid4().hex
        self._revision = 0
        self._mode = initial_mode
        self._encounter_id = ""

        # --------------------------------------------------
        # 3. COMMITTED OPERATIONAL STATE
        # --------------------------------------------------

        self._last_committed_mode_state = None

        # --------------------------------------------------
        # 4. ENCOUNTER AND NEGOTIATION IDENTITY
        # --------------------------------------------------

        self._initial_identity: Optional[
            Tuple[str, str, int]
        ] = None

        self._accepted_dialogue_id = ""

        # --------------------------------------------------
        # 5. LANGUAGE CONFIGURATION
        # --------------------------------------------------

        if not node.has_parameter("language"):
            node.declare_parameter("language", "en")

        # --------------------------------------------------
        # 6. OPERATIONAL STATE QUALITY OF SERVICE
        # --------------------------------------------------

        state_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        # --------------------------------------------------
        # 7. OPERATIONAL STATE PUBLICATION
        # --------------------------------------------------

        self._state_pub = node.create_publisher(
            NavigationModeState,
            "/coordination/navigation_mode",
            state_qos,
        )

        # --------------------------------------------------
        # 8. EXPLAINABILITY PUBLICATION
        # --------------------------------------------------

        self._speech_pub = node.create_publisher(
            ExplanationText,
            "/explainability/text",
            10,
        )

        # --------------------------------------------------
        # 9. DIALOGUE REJECTION PUBLICATION
        # --------------------------------------------------

        self._rejection_pub = node.create_publisher(
            SocialDialogueRejection,
            "/coordination/dialogue_rejection",
            10,
        )

        # --------------------------------------------------
        # 10. DIALOGUE REQUEST SUBSCRIPTION
        # --------------------------------------------------

        self._request_sub = node.create_subscription(
            SocialDialogueRequest,
            "/coordination/dialogue_request",
            self._receive_request,
            10,
        )

        # --------------------------------------------------
        # 11. OBSERVATION INSUFFICIENCY SUBSCRIPTION
        # --------------------------------------------------

        self._observation_sub = node.create_subscription(
            String,
            "/coordination/mode_c_observation_insufficient",
            self._receive_observation_insufficient,
            10,
        )

        # --------------------------------------------------
        # 12. INITIAL OPERATIONAL STATE PUBLICATION
        # --------------------------------------------------

        self.publish_state(
            initial_mode,
            "",
            "SUPERVISOR_STARTED",
        )
      
    # --------------------------------------------------
    # PUBLISH OPERATIONAL MODE STATE
    # --------------------------------------------------

    def publish_state(
        self,
        mode: str,
        encounter_id: str,
        reason: str,
        *,
        confirmed_identity: Optional[Tuple[str, str, int]] = None,
        dialogue_request_id: str = "",
    ) -> None:
        """
        Publish the committed supervisor state.

        Preserve the latest committed state for exact republication
        without generating a new revision or repeating the mode
        change announcement.
        """

        # --------------------------------------------------
        # 1. PREVIOUS OPERATIONAL STATE
        # --------------------------------------------------

        previous_mode = self._mode

        # --------------------------------------------------
        # 2. PREVIOUS SOCIAL IDENTITY INVALIDATION
        # --------------------------------------------------

        if (
            mode in ("N-A", "N-B")
            or encounter_id != self._encounter_id
        ):
            self._initial_identity = None

        # --------------------------------------------------
        # 3. CONFIRMED SOCIAL IDENTITY PRESERVATION
        # --------------------------------------------------

        if (
            mode in ("N-C", "N-D")
            and encounter_id
            and confirmed_identity is not None
            and self._initial_identity is None
        ):
            self._initial_identity = confirmed_identity

        # --------------------------------------------------
        # 4. OPERATIONAL STATE COMMITMENT
        # --------------------------------------------------

        self._revision += 1
        self._mode = mode
        self._encounter_id = encounter_id

        # --------------------------------------------------
        # 5. NAVIGATION MODE MESSAGE CONSTRUCTION
        # --------------------------------------------------

        msg = NavigationModeState()

        msg.stamp = self._node.get_clock().now().to_msg()

        msg.supervisor_session_id = self._session_id
        msg.revision = self._revision
        msg.mode = mode
        msg.encounter_id = encounter_id
        msg.reason = reason
        msg.dialogue_request_id = dialogue_request_id

        # --------------------------------------------------
        # 6. ACCEPTED NEGOTIATION IDENTITY
        # --------------------------------------------------

        if mode != "N-D" or dialogue_request_id:
            self._accepted_dialogue_id = dialogue_request_id

        # --------------------------------------------------
        # 7. INITIAL SOCIAL IDENTITY
        # --------------------------------------------------

        if self._initial_identity is not None:

            session_id, person_id, generation = (
                self._initial_identity
            )

            msg.initial_tracking_session_id = session_id
            msg.initial_person_id = person_id
            msg.initial_identity_generation = generation

        # --------------------------------------------------
        # 8. COMMITTED OPERATIONAL STATE PRESERVATION
        # --------------------------------------------------

        self._last_committed_mode_state = msg

        # --------------------------------------------------
        # 9. OPERATIONAL STATE PUBLICATION
        # --------------------------------------------------

        self._state_pub.publish(msg)

        # --------------------------------------------------
        # 10. EFFECTIVE MODE CHANGE ANNOUNCEMENT
        # --------------------------------------------------

        if mode != previous_mode:
            self._announce_mode_change(msg)
            
    def _announce_mode_change(self, state: NavigationModeState) -> None:
        """Publish one localized explanation of a committed navigation mode change."""
        language = normalize_dialogue_language(
            self._node.get_parameter("language").value
        )
        mode_key = "navigation_mode_" + state.mode.lower().replace("-", "_")
        reason_key = "navigation_reason_" + state.reason.lower()

        def announcement_text(code: str) -> str:
            mode_text = get_dialogue_text(mode_key, code)
            try:
                reason_text = get_dialogue_text(reason_key, code)
            except KeyError:
                self._node.get_logger().warning(
                    f"Missing navigation reason translation | "
                    f"language={code} | reason={state.reason}"
                )
                template = get_dialogue_text("navigation_reason_untranslated", code)
                reason_text = template.format(reason=state.reason.replace("_", " "))

            return f"{mode_text} {reason_text}"

        speech = ExplanationText()
        speech.header.stamp = state.stamp
        speech.context_stamp = state.stamp
        speech.decision_id = (
            f"navigation_mode:{state.supervisor_session_id}:{state.revision}"
        )
        speech.speech_kind = "SOCIAL_EXPLANATION"
        speech.provider = "deterministic"
        speech.language = language
        speech.text = announcement_text(language)
        speech.fallback_language = DEFAULT_DIALOGUE_LANGUAGE
        speech.fallback_text = (
            speech.text
            if language == DEFAULT_DIALOGUE_LANGUAGE
            else announcement_text(DEFAULT_DIALOGUE_LANGUAGE)
        )

        self._speech_pub.publish(speech)
                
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

    # --------------------------------------------------
    # REPLAY COMMITTED OPERATIONAL STATE
    # --------------------------------------------------

    def _replay_committed_mode_state(self) -> bool:
        """Republish the latest committed state without a new transition."""

        # --------------------------------------------------
        # 1. COMMITTED STATE VALIDATION
        # --------------------------------------------------

        state = self._last_committed_mode_state

        if (
            state is None
            or state.supervisor_session_id != self._session_id
            or state.revision != self._revision
            or state.mode != self._mode
            or state.encounter_id != self._encounter_id
        ):
            return False

        # --------------------------------------------------
        # 2. EXACT STATE REPUBLICATION
        # --------------------------------------------------

        try:
            self._state_pub.publish(state)

        except Exception as exc:
            self._node.get_logger().error(
                "[OMS-08] State replay failed | "
                f"error={exc}"
            )
            return False

        return True
        
    # --------------------------------------------------
    # OMS-08 — BIND DIALOGUE COMPLETION
    # --------------------------------------------------

    def bind_dialogue_completion(
        self,
        on_dialogue_finished,
        *,
        on_directional_recovery=None,
    ) -> None:
        """Bind terminal negotiation reception and acknowledgement."""

        # --------------------------------------------------
        # 1. SUPERVISOR CALLBACK
        # --------------------------------------------------

        self._on_dialogue_finished = (
            on_dialogue_finished
        )

        # --------------------------------------------------
        # 2. ACCEPTED REPORT HISTORY
        # --------------------------------------------------

        self._accepted_dialogue_reports = {}
        self._on_directional_recovery = on_directional_recovery

        # --------------------------------------------------
        # 3. ACKNOWLEDGEMENT PUBLICATION
        # --------------------------------------------------

        self._dialogue_ack_pub = self._node.create_publisher(
            String,
            DIALOGUE_REPORT_ACK_TOPIC,
            10,
        )

        # --------------------------------------------------
        # 4. TERMINAL REPORT SUBSCRIPTION
        # --------------------------------------------------

        self._dialogue_finished_sub = (
            self._node.create_subscription(
                String,
                DIALOGUE_REPORT_TOPIC,
                self._receive_dialogue_finished,
                10,
            )
        )
        
    # --------------------------------------------------
    # OMS-08 — PUBLISH DIALOGUE ACKNOWLEDGEMENT
    # --------------------------------------------------

    def _publish_dialogue_ack(self, data):
        """Acknowledge an already accepted terminal negotiation report."""

        try:
            msg = String()

            msg.data = json.dumps(
                dict(
                    data,
                    status=DIALOGUE_REPORT_ACK_ACCEPTED,
                )
            )

            self._dialogue_ack_pub.publish(msg)

        except Exception as exc:
            self._node.get_logger().error(
                "[OMS-08] ACK publication failed | "
                f"error={exc}"
            )

    # --------------------------------------------------
    # OMS-08 — RECEIVE DIALOGUE FINISHED
    # --------------------------------------------------

    def _receive_dialogue_finished(self, msg: String) -> None:
        """Accept terminal and recovery reports independently, exactly once."""

        # --------------------------------------------------
        # 1. REPORT DECODING AND CORRELATION
        # --------------------------------------------------

        try:
            data = json.loads(msg.data)

        except (TypeError, ValueError):
            return

        identity = parse_coordination_report(data)

        if identity is None:
            return

        key, outcome, resolution_mode = identity
        context = key[:4]

        recovery = (
            len(key) == 5
            and key[4] == DIRECTIONAL_RECOVERY_EVENT
        )

        if context[0] != self._session_id:
            return

        # --------------------------------------------------
        # 2. IDEMPOTENT RECEPTION
        # --------------------------------------------------

        previous = self._accepted_dialogue_reports.get(key)

        if previous is not None:

            if (
                previous == identity
                and self._replay_committed_mode_state()
            ):
                self._publish_dialogue_ack(data)

            return

        # --------------------------------------------------
        # 3. ACTIVE NEGOTIATION CONTEXT
        # --------------------------------------------------

        if (
            self._mode != "N-D"
            or context != (
                self._session_id,
                self._encounter_id,
                self._revision,
                self._accepted_dialogue_id,
            )
        ):
            return

        # --------------------------------------------------
        # 4. AUTHORITATIVE SUPERVISOR ACCEPTANCE
        # --------------------------------------------------

        if recovery:

            if (
                self._on_directional_recovery is None
                or self._accepted_dialogue_reports.get(context)
                    != (context, "AGREEMENT", "D")
            ):
                return

            transition = self._on_directional_recovery(
                self._encounter_id
            )

            accepted = transition is not None

        else:

            accepted, transition = self._on_dialogue_finished(
                self._encounter_id,
                outcome,
                dialogue_still_required=False,
                resolution_mode=resolution_mode,
            )

        if not accepted:
            return

        # --------------------------------------------------
        # 5. INDEPENDENT REPORT PERSISTENCE
        # --------------------------------------------------

        self._accepted_dialogue_reports[key] = identity

        while (
            len(self._accepted_dialogue_reports)
            > DIALOGUE_REPORT_CACHE_SIZE
        ):
            oldest = next(iter(self._accepted_dialogue_reports))

            self._accepted_dialogue_reports.pop(oldest)

        # --------------------------------------------------
        # 6. AUTHORITATIVE STATE PUBLICATION
        # --------------------------------------------------

        if transition is not None:

            try:
                self.publish_state(
                    transition.current_mode,
                    transition.encounter_id,
                    transition.reason,
                )

            except Exception as exc:
                self._node.get_logger().error(
                    "[OMS-08] State publication incomplete | "
                    f"error={exc}"
                )
                return

        # --------------------------------------------------
        # 7. EXACT REPORT ACKNOWLEDGEMENT
        # --------------------------------------------------

        self._publish_dialogue_ack(data)
        
    def _reject_dialogue(self, msg: SocialDialogueRequest, reason: str) -> None:
        reply = SocialDialogueRejection()
        reply.request_id = msg.request_id
        reply.supervisor_session_id = msg.supervisor_session_id
        reply.mode_revision = msg.mode_revision
        reply.encounter_id = msg.encounter_id
        reply.reason = reason
        self._rejection_pub.publish(reply)

    def _receive_request(self, msg: SocialDialogueRequest) -> None:
        """Accept requests only for the current N-C encounter and revision."""
        if not msg.request_id:
            return

        if self._mode == "N-D" and msg.request_id == self._accepted_dialogue_id:
            return

        if self._node.get_clock().now().nanoseconds >= msg.valid_until_ns:
            self._reject_dialogue(msg, "EXPIRED")
            return

        if (
            self._mode != "N-C"
            or not self._encounter_id
            or msg.supervisor_session_id != self._session_id
            or msg.mode_revision != self._revision
            or msg.encounter_id != self._encounter_id
        ):
            self._reject_dialogue(msg, "SUPERSEDED")
            return

        try:
            reason = DialogueReason(msg.reason)
        except ValueError:
            self._reject_dialogue(msg, "INVALID_REASON")
            self._node.get_logger().warning(
                f"Unknown dialogue request reason: {msg.reason}"
            )
            return

        request = DialogueRequest(
            encounter_id=msg.encounter_id,
            reason=reason,
            navigation_goal_id=msg.navigation_goal_id,
            start_request_id=msg.start_request_id,
            blockage_evidence_id=msg.blockage_evidence_id,
            human_blockage_confirmed=msg.human_blockage_confirmed,
            negotiation_can_free_passage=msg.negotiation_can_free_passage,
        )
        transition = self._on_dialogue_requested(request)
        if transition is None:
            self._reject_dialogue(msg, "NOT_ADMITTED")
            return

        self.publish_state(
            transition.current_mode,
            transition.encounter_id,
            transition.reason,
            dialogue_request_id=msg.request_id,
        )
        self._node.get_logger().info(
            f"{transition.previous_mode} -> {transition.current_mode} "
            f"encounter_id={transition.encounter_id} "
            f"reason={transition.reason}"
        )