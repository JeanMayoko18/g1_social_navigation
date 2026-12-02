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