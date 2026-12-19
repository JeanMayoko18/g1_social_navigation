"""Shared ROS communication interfaces.

Purpose:
    Centralize communication adapters used by C/D policies.

Integration:
    Shared by the legacy and modular architectures.

Constraints:
    Preserve existing message contracts.
    Do not introduce policy-specific behavior.
"""

import json

from std_msgs.msg import String
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from g1_social_common import PUBLIC_TERMINAL_EVIDENCE_TOPIC
from g1_social_msgs.msg import SpeechCancelRequest


class CDROSInterfacesMixin:
    """Provide shared ROS communication adapters."""

    def _ros_publish_dialogue_request(self, request):
        """Publish a dialogue request."""
        self.dialogue_request_pub.publish(request)


    def _ros_publish_trajectory_request(self, request):
        """Publish a trajectory generation request."""
        self.trajectory_generation_request_pub.publish(request)


    def _ros_publish_explanation(self, context):
        """Publish an explanation context."""
        self.explanation_context_pub.publish(context)


    def _ros_cancel_speech(self, decision_id):
        """Request cancellation of the identified speech transaction."""
        self.speech_cancel_pub.publish(
            SpeechCancelRequest(decision_id=decision_id)
        )

    # --------------------------------------------------
    # TERMINAL CLEANUP DIAGNOSTIC INTERFACES
    # --------------------------------------------------

    def _initialize_terminal_cleanup_reporting(self):
        """Initialize diagnostic cleanup communication."""

        if hasattr(self, "_receive_public_terminal_evidence"):
            qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self._init_public_terminal_tracking()
            self._public_terminal_sub = self.create_subscription(
                String, PUBLIC_TERMINAL_EVIDENCE_TOPIC,
                self._receive_public_terminal_evidence, qos,
            )

        self.terminal_cleanup_report_pub = (
            self.create_publisher(
                String,
                "/social_navigation/terminal_cleanup_report",
                10,
            )
        )

        self.terminal_cleanup_query_sub = (
            self.create_subscription(
                String,
                "/social_navigation/terminal_cleanup_query",
                self._terminal_cleanup_query_callback,
                10,
            )
        )

    # --------------------------------------------------
    # TERMINAL CLEANUP QUERY CALLBACK
    # --------------------------------------------------

    def _terminal_cleanup_query_callback(self, msg):
        """Answer cleanup queries with diagnostic evidence only."""

        try:
            query = json.loads(msg.data)

        except (TypeError, ValueError):
            return

        report = self._build_terminal_cleanup_report(query)

        if report is None:
            return

        self.terminal_cleanup_report_pub.publish(
            String(
                data=json.dumps(
                    report,
                    separators=(",", ":"),
                )
            )
        )
        
    def _ros_query_generation_status(self, job):
        """Query the status of an exact trajectory generation transaction."""
        self.generation_status_request_pub.publish(
            String(
                data=json.dumps({
                    "version": 1,
                    "navigation_goal_id": job["goal"],
                    "request_id": job["id"],
                })
            )
        )