"""Connect modular C/D collaboration to the navigation mode supervisor."""

from typing import Callable, Optional, Tuple
import json
from math import isfinite
from time import monotonic
from uuid import uuid4
from rclpy.clock import Clock, ClockType
from g1_social_msgs.msg import SocialDialogueRejection
from std_msgs.msg import String

from g1_social_msgs.msg import (
    ModeCNavigationResumed,
    NavigationModeState,
    SocialDialogueRequest,
    ExecutedDetourBlock,
)

from g1_social_common import (
    DIALOGUE_RESULT_VERSION,
    DIALOGUE_REPORT_TOPIC,
    DIALOGUE_REPORT_ACK_TOPIC,
    DIALOGUE_REPORT_ACK_ACCEPTED,
    DIALOGUE_REPORT_RETRY_S,
    DIALOGUE_REPORT_TIMEOUT_S,
    DIALOGUE_REPORT_MAX_ATTEMPTS,
    DIALOGUE_REPORT_TIMER_S,
    DIALOGUE_REPORT_CACHE_SIZE,
    DIALOGUE_REPORT_STATUS_PENDING,
    DIALOGUE_REPORT_STATUS_ACCEPTED,
    DIALOGUE_REPORT_STATUS_UNCONFIRMED,
    parse_dialogue_result,
    parse_coordination_report,
    DIRECTIONAL_RECOVERY_EVENT,
    DIRECTIONAL_RECOVERY_REASON,
    valid_dialogue_completion,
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
        self._pending: Optional[Tuple[RequestKey, str, float]] = None
        self._clock = node.get_clock()
        self._logger = node.get_logger()
        parameter = "dialogue_request_timeout_s"
        if not node.has_parameter(parameter):
            node.declare_parameter(parameter, 3.0)
        self._request_timeout_s = float(node.get_parameter(parameter).value)
        if not isfinite(self._request_timeout_s) or self._request_timeout_s <= 0:
            raise ValueError("dialogue_request_timeout_s must be finite and positive")

        self._expiry_timer = node.create_timer(
            min(0.25, self._request_timeout_s),
            self._expire_dialogue_request,
            clock=Clock(clock_type=ClockType.STEADY_TIME),
        )
        self._rejection_sub = node.create_subscription(
            SocialDialogueRejection,
            "/coordination/dialogue_rejection",
            self._on_dialogue_rejected,
            10,
        )
        self._confirmed: Optional[RequestKey] = None

        # OMS-08 — exact consumed N-D admission.
        self._dialogue_completion_context = None
        self._reported_dialogue_context = None

        # --------------------------------------------------
        # OMS-08 — DIALOGUE REPORT TRANSACTIONS
        # --------------------------------------------------

        self._pending_dialogue_reports = {}

        # --------------------------------------------------
        # OMS-08 — DIALOGUE REPORT TRANSACTIONS
        # --------------------------------------------------

        self._pending_dialogue_reports = {}
        self._dialogue_report_history = {}

        # --------------------------------------------------
        # OMS-08 — DIALOGUE REPORT PUBLICATION
        # --------------------------------------------------

        self._dialogue_finished_pub = node.create_publisher(
            String,
            DIALOGUE_REPORT_TOPIC,
            10,
        )

        # --------------------------------------------------
        # OMS-08 — DIALOGUE REPORT ACKNOWLEDGEMENT
        # --------------------------------------------------

        self._dialogue_ack_sub = node.create_subscription(
            String,
            DIALOGUE_REPORT_ACK_TOPIC,
            self._on_dialogue_finished_ack,
            10,
        )

        # --------------------------------------------------
        # OMS-08 — DIALOGUE REPORT SUPERVISION
        # --------------------------------------------------

        self._dialogue_report_timer = node.create_timer(
            DIALOGUE_REPORT_TIMER_S,
            self._watch_dialogue_reports,
            clock=Clock(
                clock_type=ClockType.STEADY_TIME
            ),
        )

        state_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        self._last_resume = None
        self.executed_block = None
        self._block_sub = node.create_subscription(
            ExecutedDetourBlock,
            "/coordination/executed_detour_block",
            self._on_executed_block,
            10,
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
    
    def _expire_dialogue_request(self) -> None:
        pending = self._pending
        if pending is not None and monotonic() >= pending[2]:
            self._pending = None

    def _on_dialogue_rejected(self, msg: SocialDialogueRejection) -> None:
        scope = (msg.supervisor_session_id, msg.encounter_id, msg.mode_revision)
        pending = self._pending
        if pending is not None and pending[:2] == (scope, msg.request_id):
            self._pending = None

    def _on_executed_block(self, msg: ExecutedDetourBlock) -> None:
        state = self._state
        if state is None or state.mode != "N-C" or not msg.evidence_id:
            return

        resume_key = (
            state.supervisor_session_id,
            msg.encounter_id,
            msg.navigation_goal_id,
            msg.start_request_id,
        )
        if state.encounter_id != msg.encounter_id or resume_key != self._last_resume:
            return

        previous = self.executed_block
        if previous is not None and msg.image_ns <= previous.image_ns:
            return
        self.executed_block = msg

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

        self._expire_dialogue_request()
        pending = self._pending
        
        if (
            previous is None
            or previous.supervisor_session_id != msg.supervisor_session_id
            or previous.encounter_id != msg.encounter_id
            or msg.mode != "N-C"
        ):
            self._last_resume = None
            self.executed_block = None
        self._state = msg
        self._pending = None
        self._confirmed = None
        self._observation_pending = None

        if pending is not None:
            scope, request_id, _ = pending
            session_id, encounter_id, requested_revision = scope
            if (
                msg.mode == "N-D"
                and msg.supervisor_session_id == session_id
                and msg.encounter_id == encounter_id
                and msg.revision == requested_revision + 1
                and msg.dialogue_request_id == request_id
            ):
                self._confirmed = scope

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
        
        resume_key = (
            state.supervisor_session_id,
            encounter_id,
            goal_id,
            request_id,
        )
        if resume_key != self._last_resume:
            self._last_resume = resume_key
            self.executed_block = None

    def request_dialogue(
        self,
        *,
        encounter_id: str,
        reason: str,
        human_blockage_confirmed: bool,
        negotiation_can_free_passage: bool,
        executed_block: Optional[ExecutedDetourBlock] = None,
    ) -> bool:
        """Submit one dialogue request for the current N-C revision."""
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

        self._expire_dialogue_request()
        if self._pending is not None:
            return False

        if reason == "SECOND_DETOUR_BLOCKED":
            if executed_block is None or executed_block is not self.executed_block:
                return False

        key = (state.supervisor_session_id, encounter_id, state.revision)
        request_id = uuid4().hex

        msg = SocialDialogueRequest()
        msg.request_id = request_id
        msg.valid_until_ns = (
            self._clock.now().nanoseconds
            + int(self._request_timeout_s * 1_000_000_000)
        )
        msg.supervisor_session_id = state.supervisor_session_id
        msg.mode_revision = state.revision
        msg.encounter_id = encounter_id
        msg.reason = reason
        msg.human_blockage_confirmed = human_blockage_confirmed
        msg.negotiation_can_free_passage = negotiation_can_free_passage

        if reason == "SECOND_DETOUR_BLOCKED":
            msg.navigation_goal_id = executed_block.navigation_goal_id
            msg.start_request_id = executed_block.start_request_id
            msg.blockage_evidence_id = executed_block.evidence_id

        self._pending = (key, request_id, monotonic() + self._request_timeout_s)
        try:
            self._request_pub.publish(msg)
        except Exception:
            self._pending = None
            raise

        return True
   
    # --------------------------------------------------
    # OMS-08 — DIALOGUE REPORT DELIVERY HISTORY
    # --------------------------------------------------

    def _remember_dialogue_report_status(
        self,
        identity,
        status,
    ):
        """Retain the terminal delivery status of an exact report."""

        # --------------------------------------------------
        # 1. REPORT CONTEXT IDENTIFICATION
        # --------------------------------------------------

        context = identity[0]

        # --------------------------------------------------
        # 2. DELIVERY HISTORY UPDATE
        # --------------------------------------------------

        self._dialogue_report_history.pop(
            context,
            None,
        )

        self._dialogue_report_history[context] = (
            identity,
            status,
        )

        # --------------------------------------------------
        # 3. BOUNDED HISTORY
        # --------------------------------------------------

        while (
            len(self._dialogue_report_history)
                > DIALOGUE_REPORT_CACHE_SIZE
        ):
            oldest = next(
                iter(self._dialogue_report_history)
            )

            self._dialogue_report_history.pop(oldest)

    # --------------------------------------------------
    # OMS-08 — DIALOGUE REPORT DELIVERY STATUS
    # --------------------------------------------------

    def dialogue_report_status(self, context):
        """Return the known delivery status of an exact report."""

        # --------------------------------------------------
        # 1. PENDING REPORT
        # --------------------------------------------------

        if context in self._pending_dialogue_reports:
            return DIALOGUE_REPORT_STATUS_PENDING

        # --------------------------------------------------
        # 2. TERMINAL DELIVERY HISTORY
        # --------------------------------------------------

        record = self._dialogue_report_history.get(
            context
        )

        if record is None:
            return None

        return record[1]
    
    def take_dialogue_confirmation(
        self,
        encounter_id: str,
    ) -> bool:
        """
        Consume the exact N-D admission and retain its
        completion context.

        The confirmation remains consumable only once.

        Preserve the supervisor session, encounter,
        committed N-D revision and accepted dialogue request.

        This method does not authorize navigation.
        """
        confirmed = self._confirmed
        state = self._state

        if (
            confirmed is None
            or state is None
            or state.mode != "N-D"
            or not encounter_id
            or confirmed[1] != encounter_id
            or state.supervisor_session_id != confirmed[0]
            or state.encounter_id != encounter_id
            or state.revision != confirmed[2] + 1
            or not state.dialogue_request_id
        ):
            return False

        self._dialogue_completion_context = (
            state.supervisor_session_id,
            state.encounter_id,
            state.revision,
            state.dialogue_request_id,
        )

        self._reported_dialogue_context = None

        self._confirmed = None

        return True

    def dialogue_completion_context(self):
        """
        Return the consumed N-D admission while its
        supervisor state remains current.

        Never reconstruct a completion context from
        an unrelated or newer supervisor state.
        """
        context = self._dialogue_completion_context
        state = self._state

        if (
            context is None
            or state is None
            or state.mode != "N-D"
        ):
            return None

        if context != (
            state.supervisor_session_id,
            state.encounter_id,
            state.revision,
            state.dialogue_request_id,
        ):
            return None

        return context

    # --------------------------------------------------
    # OMS-08 — PUBLISH DIALOGUE FINISHED
    # --------------------------------------------------

    def publish_dialogue_finished(
        self,
        *,
        context,
        outcome: str,
        dialogue_still_required: bool,
        resolution_mode: str,
    ) -> bool:
        """
        Register and publish one terminal negotiation report.

        A successful return confirms local report registration,
        not remote supervisor acceptance.
        """

        # --------------------------------------------------
        # 1. NEGOTIATION CONTEXT VALIDATION
        # --------------------------------------------------

        if (
            context is None
            or context != self.dialogue_completion_context()
            or context == self._reported_dialogue_context
            or context in self._pending_dialogue_reports
        ):
            return False

        session_id, encounter_id, revision, request_id = context

        # --------------------------------------------------
        # 2. TERMINAL REPORT CONSTRUCTION
        # --------------------------------------------------

        data = {
            "version": DIALOGUE_RESULT_VERSION,
            "supervisor_session_id": session_id,
            "encounter_id": encounter_id,
            "mode_revision": revision,
            "dialogue_request_id": request_id,
            "outcome": outcome,
            "dialogue_still_required":
                dialogue_still_required,
            "resolution_mode": resolution_mode,
        }

        # --------------------------------------------------
        # 3. SHARED CONTRACT VALIDATION
        # --------------------------------------------------

        identity = parse_dialogue_result(data)

        if identity is None:
            return False

        # --------------------------------------------------
        # 4. REPORT TRANSACTION RESERVATION
        # --------------------------------------------------

        now = monotonic()

        report = {
            "identity": identity,
            "payload": json.dumps(data),
            "attempts": 0,
            "next_at": now,
            "deadline": now + DIALOGUE_REPORT_TIMEOUT_S,
        }

        self._pending_dialogue_reports[context] = report
        self._reported_dialogue_context = context

        # --------------------------------------------------
        # 5. INITIAL ROS PUBLICATION
        # --------------------------------------------------

        self._send_dialogue_report(
            report,
            now,
        )

        return True

    # --------------------------------------------------
    # OMS-08 — SEND DIALOGUE REPORT
    # --------------------------------------------------

    def publish_directional_recovery(
        self,
        *,
        context,
    ) -> bool:
        """Register recovery after acknowledged D agreement.

        This method reports operational recovery only.
        It never authorizes navigation or revokes constraints.
        """

        # --------------------------------------------------
        # 1. ORIGINAL AGREEMENT VALIDATION
        # --------------------------------------------------

        if (
            context is None
            or context != self.dialogue_completion_context()
            or self._dialogue_report_history.get(context) != (
                (context, "AGREEMENT", "D"),
                DIALOGUE_REPORT_STATUS_ACCEPTED,
            )
        ):
            return False

        # --------------------------------------------------
        # 2. RECOVERY REPORT CONSTRUCTION
        # --------------------------------------------------

        session, encounter, revision, request = context

        data = {
            "version": DIALOGUE_RESULT_VERSION,
            "event": DIRECTIONAL_RECOVERY_EVENT,
            "reason": DIRECTIONAL_RECOVERY_REASON,
            "supervisor_session_id": session,
            "encounter_id": encounter,
            "mode_revision": revision,
            "dialogue_request_id": request,
        }

        identity = parse_coordination_report(data)

        if identity is None:
            return False

        # --------------------------------------------------
        # 3. INDEPENDENT TRANSACTION RESERVATION
        # --------------------------------------------------

        key = identity[0]

        if (
            key in self._pending_dialogue_reports
            or key in self._dialogue_report_history
        ):
            return False

        now = monotonic()

        report = {
            "identity": identity,
            "payload": json.dumps(data),
            "attempts": 0,
            "next_at": now,
            "deadline": now + DIALOGUE_REPORT_TIMEOUT_S,
        }

        self._pending_dialogue_reports[key] = report

        # --------------------------------------------------
        # 4. EXISTING SUPERVISED TRANSPORT
        # --------------------------------------------------

        self._send_dialogue_report(report, now)

        return True

    def _send_dialogue_report(self, report, now):
        """Publish the immutable report payload."""

        # --------------------------------------------------
        # 1. PUBLICATION ATTEMPT ACCOUNTING
        # --------------------------------------------------

        report["attempts"] += 1

        report["next_at"] = (
            now + DIALOGUE_REPORT_RETRY_S
        )

        # --------------------------------------------------
        # 2. ROS PUBLICATION
        # --------------------------------------------------

        try:
            msg = String()
            msg.data = report["payload"]

            self._dialogue_finished_pub.publish(msg)

        except Exception as exc:
            self._logger.error(
                "[OMS-08] Publication failed | "
                f"identity={report['identity']} | "
                f"error={exc}"
            )
            return

        # --------------------------------------------------
        # 3. PUBLICATION STATUS
        # --------------------------------------------------

        self._logger.info(
            "[OMS-08] Dialogue result published | "
            f"identity={report['identity']} | "
            f"attempt={report['attempts']}"
        )

    # --------------------------------------------------
    # OMS-08 — DIALOGUE REPORT WATCHDOG
    # --------------------------------------------------

    def _watch_dialogue_reports(self):
        """Supervise bounded report delivery and retain failures."""

        now = monotonic()

        for context, report in list(
            self._pending_dialogue_reports.items()
        ):

            # --------------------------------------------------
            # 1. ACKNOWLEDGEMENT DEADLINE
            # --------------------------------------------------

            if now >= report["deadline"]:

                self._pending_dialogue_reports.pop(
                    context,
                    None,
                )

                self._remember_dialogue_report_status(
                    report["identity"],
                    DIALOGUE_REPORT_STATUS_UNCONFIRMED,
                )

                self._logger.error(
                    "[OMS-08] ACK timeout | "
                    f"identity={report['identity']}"
                )

                continue

            # --------------------------------------------------
            # 2. BOUNDED RETRANSMISSION
            # --------------------------------------------------

            if (
                report["attempts"]
                    < DIALOGUE_REPORT_MAX_ATTEMPTS
                and now >= report["next_at"]
            ):
                self._send_dialogue_report(
                    report,
                    now,
                )

    # --------------------------------------------------
    # OMS-08 — DIALOGUE REPORT ACKNOWLEDGEMENT CALLBACK
    # --------------------------------------------------

    def _on_dialogue_finished_ack(self, msg):
        """Accept exact acknowledgements, including delayed replies."""

        # --------------------------------------------------
        # 1. ACKNOWLEDGEMENT DECODING
        # --------------------------------------------------

        try:
            data = json.loads(msg.data)

        except (TypeError, ValueError):
            return

        # --------------------------------------------------
        # 2. SHARED CONTRACT VALIDATION
        # --------------------------------------------------

        identity = parse_coordination_report(data)

        if (
            identity is None
            or data.get("status")
                != DIALOGUE_REPORT_ACK_ACCEPTED
        ):
            return

        context = identity[0]

        # --------------------------------------------------
        # 3. PENDING REPORT IDENTIFICATION
        # --------------------------------------------------

        report = self._pending_dialogue_reports.get(
            context
        )

        if report is not None:

            if report["identity"] != identity:
                return

        # --------------------------------------------------
        # 4. DELAYED ACKNOWLEDGEMENT IDENTIFICATION
        # --------------------------------------------------

        else:

            record = self._dialogue_report_history.get(
                context
            )

            if record != (
                identity,
                DIALOGUE_REPORT_STATUS_UNCONFIRMED,
            ):
                return

        # --------------------------------------------------
        # 5. DELIVERY TRANSACTION COMPLETION
        # --------------------------------------------------

        self._pending_dialogue_reports.pop(
            context,
            None,
        )

        self._remember_dialogue_report_status(
            identity,
            DIALOGUE_REPORT_STATUS_ACCEPTED,
        )

        # --------------------------------------------------
        # 6. SUPERVISOR ACCEPTANCE STATUS
        # --------------------------------------------------

        self._logger.info(
            "[OMS-08] Dialogue result accepted | "
            f"identity={identity}"
        )
        
