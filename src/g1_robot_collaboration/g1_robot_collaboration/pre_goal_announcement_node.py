#!/usr/bin/env python3
"""Announce nearby people before a goal, independently of the collaboration FSM."""

import time
import uuid
import math
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rosidl_runtime_py.utilities import get_message

from g1_social_msgs.msg import (
    ExplanationText,
    NavigationState,
    SocialNavigationDecision,
    SpeechCancelRequest,
    SpeechStatus,
)


class PreGoalAnnouncementNode(Node):

    def __init__(self):
        super().__init__("pre_goal_announcement")

        self.declare_parameter("language", "en")
        self.declare_parameter("cooldown_sec", 35.0)
        self.declare_parameter("greeting_rearm_sec", 120.0)
        self.declare_parameter("max_event_age_sec", 2.0)

        # Local state owned by this node.
        self._goal_id = ""
        self._nav_state_received = False
        self._seen = {}
        self._greeted_until = {}
        self._last_announcement_at = float("-inf")

        self._speech_id = ""
        self._speech_sent_at = 0.0

        self._goal_context_sub = None

        # Social perception decisions.
        self.create_subscription(
            SocialNavigationDecision,
            "/social_navigation/decision",
            self._on_decision,
            qos_profile_sensor_data,
        )

        # Read-only navigation state.
        self.create_subscription(
            NavigationState,
            "/social_navigation/navigation_state",
            self._on_navigation_state,
            qos_profile_sensor_data,
        )

        # Speech status for greetings issued by this node.
        self.create_subscription(
            SpeechStatus,
            "/explainability/speech_status",
            self._on_speech_status,
            10,
        )

        # Publish greetings directly to the text-to-speech pipeline.
        self._text_pub = self.create_publisher(
            ExplanationText,
            "/explainability/text",
            10,
        )

        self._cancel_pub = self.create_publisher(
            SpeechCancelRequest,
            "/explainability/speech_cancel_request",
            10,
        )

        # Discover the message type used for public goal context.
        # The topic type is resolved when its publisher becomes available.
        self._goal_context_timer = self.create_timer(
            1.0,
            self._subscribe_goal_context,
        )

        self._maintenance_timer = self.create_timer(
            5.0,
            self._maintenance,
        )

    # --------------------------------------------------
    # PUBLIC GOAL MONITORING
    # --------------------------------------------------

    def _subscribe_goal_context(self):
        if self._goal_context_sub is not None:
            return

        topic = "/social_navigation/navigation_goal_context"

        for name, types in self.get_topic_names_and_types():
            if name != topic or len(types) != 1:
                continue

            try:
                msg_type = get_message(types[0])

                self._goal_context_sub = self.create_subscription(
                    msg_type,
                    topic,
                    self._on_goal_context,
                    10,
                )

            except Exception as exc:
                self.get_logger().warning(
                    "[PRE-GOAL] Cannot subscribe "
                    f"to goal context: {exc}"
                )
                return

            self.get_logger().info(
                "[PRE-GOAL] Goal context monitored"
            )

            self.destroy_timer(self._goal_context_timer)
            return

    def _on_goal_context(self, msg):
        goal_id = str(
            getattr(msg, "navigation_goal_id", "") or ""
        ).strip()

        if goal_id:
            self._goal_id = goal_id
            self._cancel_own_announcement()

    def _on_navigation_state(self, msg):
        self._nav_state_received = True

        goal_id = str(
            msg.navigation_goal_id or ""
        ).strip()

        state = str(
            msg.navigation_state or ""
        ).strip().upper()

        if goal_id and state in {
            "SUCCEEDED",
            "ABORTED",
            "CANCELED",
        }:
            if goal_id == self._goal_id:
                self._goal_id = ""
            return

        if goal_id:
            self._goal_id = goal_id
            self._cancel_own_announcement()

    # --------------------------------------------------
    # PRE-GOAL DETECTION
    # --------------------------------------------------

    def _on_decision(self, msg):
        """Publish at most one pre-goal greeting per person and social episode."""

        # --------------------------------------------------
        # PRE-GOAL ELIGIBILITY
        # --------------------------------------------------

        if str(msg.event).strip().upper() != "INTRUSION_CONFIRMED":
            return

        # A decision can retain the ID of a goal that has already ended.
        decision_goal_id = str(msg.navigation_goal_id or "").strip()
        decision_state = str(msg.navigation_state or "").strip().upper()
        terminal_goal = decision_state in {"SUCCEEDED", "ABORTED", "CANCELED"}

        if (
            not self._nav_state_received
            or self._goal_id
            or bool(msg.navigation_active)
            or (decision_goal_id and not terminal_goal)
        ):
            return

        # --------------------------------------------------
        # PERSON AND EPISODE IDENTITY
        # --------------------------------------------------

        person = str(msg.person_id or "").strip()
        tracking = str(msg.tracking_session_id or "").strip()

        # Canonical decision ID: producer:episode:sequence.
        parts = str(msg.decision_id or "").strip().split(":")
        if len(parts) != 3:
            return

        producer, episode, sequence = (part.strip() for part in parts)
        if not (person and tracking and producer and episode):
            return

        if not sequence.isascii() or not sequence.isdigit() or int(sequence) < 1:
            return

        # Multiple observations of the same person share this greeting key.
        key = (producer, episode, tracking, person)

        # --------------------------------------------------
        # OBSERVATION FRESHNESS
        # --------------------------------------------------

        stamp = msg.header.stamp
        stamp_ns = int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)
        age_sec = (self.get_clock().now().nanoseconds - stamp_ns) / 1e9
        max_age_sec = float(self.get_parameter("max_event_age_sec").value)

        if not (-0.2 <= age_sec <= max_age_sec):
            return

        # --------------------------------------------------
        # SPEECH AVAILABILITY AND GLOBAL COOLDOWN
        # --------------------------------------------------

        now = time.monotonic()
        cooldown = float(self.get_parameter("cooldown_sec").value)
        rearm = float(self.get_parameter("greeting_rearm_sec").value)
        identity = (tracking, person)
        # A new episode can start while the same person is still nearby.
        # Refresh the quiet period even for already greeted episodes.
        if key in self._seen or now < self._greeted_until.get(identity, 0.0):
            self._greeted_until[identity] = now + rearm
            return

        # A suppressed observation can be reconsidered on a later decision.
        # Only _publish_greeting() records a greeting attempt in _seen.
        if self._speech_id or now - self._last_announcement_at < cooldown:
            return

        self._publish_greeting(
            person,
            key,
            now,
            distance=msg.person_distance,
        )
        self._greeted_until[identity] = now + rearm

    # --------------------------------------------------
    # GREETING CONSTRUCTION
    # --------------------------------------------------

    def _publish_greeting(self, person, key, now, *, distance):
        """Announce presence and conditional future navigation awareness."""
        language = str(
            self.get_parameter("language").value
        ).strip().lower()

        try:
            distance_m = float(distance)
        except (TypeError, ValueError, OverflowError):
            distance_m = float("nan")

        # Only describe a usable measured distance.
        distance_available = (
            math.isfinite(distance_m)
            and distance_m > 0.0
        )

        if language.startswith("fr"):
            language = "fr"

            if distance_available:
                distance_text = (
                    f"{distance_m:.1f}".replace(".", ",")
                )

                greeting = (
                    "Bonjour, je vous ai repéré "
                    f"à environ {distance_text} mètre"
                    f"{'s' if round(distance_m, 1) > 1.0 else ''}. "
                    "Si je commence à naviguer, "
                    "je tiendrai compte de votre présence "
                    "pour adapter mon trajet."
                )
            else:
                greeting = (
                    "Bonjour, j'ai repéré votre présence "
                    "à proximité. "
                    "Si je commence à naviguer, "
                    "je tiendrai compte de votre présence "
                    "pour adapter mon trajet."
                )
        
        elif language.startswith("es"):
            language = "es"

            if distance_available:
                distance_text = (
                    f"{distance_m:.1f}".replace(".", ",")
                )
                unit = (
                    "metro"
                    if round(distance_m, 1) == 1.0
                    else "metros"
                )

                greeting = (
                    "Hola, he detectado su presencia "
                    f"a unos {distance_text} {unit} de distancia. "
                    "Si empiezo a desplazarme, "
                    "tendré en cuenta su presencia "
                    "para adaptar mi recorrido."
                )
            else:
                greeting = (
                    "Hola, he detectado su presencia cerca de mí. "
                    "Si empiezo a desplazarme, "
                    "tendré en cuenta su presencia "
                    "para adaptar mi recorrido."
                )

        else:
            language = "en"

            if distance_available:
                distance_text = f"{distance_m:.1f}"

                greeting = (
                    "Hello, I noticed you "
                    f"about {distance_text} "
                    f"{'meter' if round(distance_m, 1) == 1.0 else 'meters'} "
                    "away. "
                    "If I start navigating, "
                    "I will take your presence into account "
                    "when planning my route."
                )
            else:
                greeting = (
                    "Hello, I noticed you nearby. "
                    "If I start navigating, "
                    "I will take your presence into account "
                    "when planning my route."
                )

        speech = ExplanationText()

        speech.header.stamp = (
            self.get_clock().now().to_msg()
        )
        speech.context_stamp = speech.header.stamp

        speech.decision_id = (
            "PRE_GOAL_GREETING_" + uuid.uuid4().hex
        )

        speech.text = greeting
        speech.language = language
        speech.fallback_text = greeting
        speech.fallback_language = language

        speech.provider = "deterministic"
        speech.model = "pre_goal_greeting_v2"
        speech.used_fallback = False
        speech.used_cache = False
        speech.speech_kind = "SOCIAL_EXPLANATION"

        # This greeting does not represent a navigation transaction.
        speech.navigation_goal_id = ""
        speech.navigation_state = "UNKNOWN"
        speech.navigation_active = False
        speech.social_conflict_active = False

        self._seen[key] = now
        self._last_announcement_at = now

        self._speech_id = speech.decision_id
        self._speech_sent_at = now

        self._text_pub.publish(speech)

        distance_log = (
            f"{distance_m:.2f}"
            if distance_available
            else "UNKNOWN"
        )

        self.get_logger().info(
            "[PRE-GOAL] Greeting published | "
            f"person={person} | "
            f"distance_m={distance_log} | "
            f"decision={speech.decision_id}"
        )

    # --------------------------------------------------
    # CANCEL THE GREETING WHEN A GOAL ARRIVES
    # --------------------------------------------------

    def _cancel_own_announcement(self):

        if not self._speech_id:
            return

        cancel = SpeechCancelRequest()
        cancel.decision_id = self._speech_id

        self._cancel_pub.publish(cancel)

        self.get_logger().info(
            "[PRE-GOAL] Cancel own speech | "
            f"decision={self._speech_id}"
        )

        self._speech_id = ""

    # --------------------------------------------------
    # GREETING SPEECH STATUS
    # --------------------------------------------------

    def _on_speech_status(self, msg):

        if msg.decision_id != self._speech_id:
            return

        if msg.state in {
            "COMPLETED",
            "FAILED",
            "CANCELED",
        }:
            self.get_logger().info(
                "[PRE-GOAL] Speech result="
                f"{msg.state}"
            )

            self._speech_id = ""

    # --------------------------------------------------
    # LOCAL MAINTENANCE
    # --------------------------------------------------

    def _maintenance(self):
        """Cancel a stale speech transaction and retain episode greeting history."""

        now = time.monotonic()
        self._greeted_until = {
            identity: deadline for identity, deadline in self._greeted_until.items()
            if deadline > now
        }

        if (
            self._speech_id
            and now - self._speech_sent_at > 45.0
        ):
            self.get_logger().warning(
                "[PRE-GOAL] Speech timeout"
            )
            self._cancel_own_announcement()

        # Greeting history belongs to the lifetime of this node.
        # A long episode or a temporary observation loss must not
        # make an already greeted person eligible again.


def main(args=None):
    rclpy.init(args=args)

    node = PreGoalAnnouncementNode()

    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
