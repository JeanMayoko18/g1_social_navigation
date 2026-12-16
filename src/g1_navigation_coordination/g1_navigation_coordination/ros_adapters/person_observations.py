"""Convert measured RGB-D identities into evidence for obstacle verification."""

from dataclasses import dataclass
from typing import Tuple

from g1_social_msgs.msg import PersonDetectionArray

from ..uamm import PersonObservation


@dataclass(frozen=True)
class PersonObservationFrame:
    """Evidence from one RGB image, with its original acquisition time."""

    image_stamp_ns: int
    observation_complete: bool
    people: Tuple[PersonObservation, ...]


def convert_person_observations(
    msg: PersonDetectionArray,
    *,
    max_depth_skew_ns: int,
) -> PersonObservationFrame:
    """Convert one identity-stage message from detections_identified_odom."""
    if max_depth_skew_ns < 0:
        raise ValueError("max_depth_skew_ns must be non-negative")

    stamp = msg.image_header.stamp
    image_stamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
    incomplete = PersonObservationFrame(image_stamp_ns, False, ())

    if (
        image_stamp_ns <= 0
        or msg.header.stamp != stamp
        or msg.header.frame_id != "odom"
        or msg.processing_stage != PersonDetectionArray.IDENTITY
        or not msg.identity_evaluated
        or not msg.source_observation_complete
        or not msg.source_session_id
        or msg.source_sequence == 0
        or not msg.tracking_session_id
        or len(msg.candidates) != msg.source_detection_count
    ):
        return incomplete

    people = []
    for candidate in msg.candidates:
        position = candidate.position
        metadata = position.metadata
        depth = candidate.depth_evidence

        if (
            not candidate.identity_confirmed
            or not candidate.person_id
            or candidate.identity_generation == 0
            or metadata.status != metadata.AVAILABLE
            or metadata.header != msg.header
            or not 0.0 < metadata.quality <= 1.0
            or depth.status != depth.AVAILABLE
            or not depth.image_selected
            or not depth.calibration_available
            or abs(depth.image_offset_ns) > max_depth_skew_ns
        ):
            return incomplete

        people.append(
            PersonObservation(
                tracking_session_id=msg.tracking_session_id,
                person_id=candidate.person_id,
                identity_generation=candidate.identity_generation,
                x_odom_m=position.value.x,
                y_odom_m=position.value.y,
                detection_score=candidate.source_detection.score,
            )
        )

    return PersonObservationFrame(
        image_stamp_ns=image_stamp_ns,
        observation_complete=True,
        people=tuple(people),
    )