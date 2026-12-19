"""Connect navigation supervision, obstacle association, and YOLO control.

The coordinator node delivers serialized events to this module and
publishes each returned navigation transition.
"""

import math
import time
from dataclasses import replace
from typing import Optional, Tuple
from .navigation import LidarTarget, ObstacleClass, VerificationAttempt
from .om_supervisor import (
    NavigationTransition, 
    OMSupervisor,
    DialogueRequest,
    SocialModeTransition,
)
from .uamm import AssociationPolicy, ObstacleAssociation
from .ros_adapters import (
    PersonObservationFrame,
    YoloInferenceClient,
    YoloServiceResult,
)


class NavigationRuntime:
    """Coordinate one active navigation verification at a time."""

    def __init__(
        self,
        supervisor: OMSupervisor,
        yolo: YoloInferenceClient,
        policy: AssociationPolicy,
        *,
        standby_retry_s: float,
    ) -> None:
        if not math.isfinite(standby_retry_s) or standby_retry_s <= 0:
            raise ValueError("standby_retry_s must be finite and positive")

        self._supervisor = supervisor
        self._yolo = yolo
        self._policy = policy
        self._standby_retry_ns = max(1, int(standby_retry_s * 1e9))

        self._attempt: Optional[VerificationAttempt] = None
        self._association: Optional[ObstacleAssociation] = None

        self._standby_attempt_id: Optional[str] = None
        self._retry_at_ns: Optional[int] = None

    @property
    def navigation_mode(self) -> str:
        """Return the navigation mode committed by the supervisor."""
        return self._supervisor.navigation_mode
    
    @property
    def active_obstacle_id(self) -> Optional[str]:
        """Return the LiDAR track selected for the current verification."""
        if self._attempt is None:
            return None

        return self._attempt.initial_target.obstacle_id


    def on_lidar_observation(
        self,
        target: Optional[LidarTarget],
        *,
        on_path_in_anticipation_zone: bool,
        camera_permitted: bool,
    ) -> Optional[NavigationTransition]:
        """Ask N-A whether the selected LiDAR target requires verification."""
        transition = self._supervisor.on_lidar_observation(
            target,
            on_path_in_anticipation_zone=on_path_in_anticipation_zone,
            camera_permitted=camera_permitted,
        )
        return self._apply_transition(transition)

    def on_dialogue_requested(
        self,
        request: DialogueRequest,
        *,
        dialogue_permitted: bool,
    ) -> Optional[SocialModeTransition]:
        """Forward a collaboration request to the mode supervisor."""
        return self._supervisor.on_dialogue_requested(
            request,
            dialogue_permitted=dialogue_permitted,
        )

    # --------------------------------------------------
    # OMS-08 — FORWARD DIALOGUE COMPLETION
    # --------------------------------------------------

    def on_dialogue_finished(
        self,
        encounter_id: str,
        outcome: str,
        *,
        dialogue_still_required: bool,
        resolution_mode: str,
    ) -> Tuple[bool, Optional[SocialModeTransition]]:
        """Forward terminal negotiation acceptance to the ROS adapter."""

        return self._supervisor.on_dialogue_finished(
            encounter_id,
            outcome,
            dialogue_still_required=dialogue_still_required,
            resolution_mode=resolution_mode,
        )

    
    def on_directional_recovery(
        self,
        encounter_id: str,
    ) -> Optional[SocialModeTransition]:
        """Forward recovery to the sole operational mode authority."""

        return self._supervisor.on_directional_recovery(
            encounter_id
        )

    def on_mode_c_observation_insufficient(
        self,
        encounter_id: str,
    ) -> Optional[SocialModeTransition]:
        """Forward insufficient observation to the mode supervisor."""

        return self._supervisor.on_mode_c_observation_insufficient(
            encounter_id
        )
    
    def on_person_frame(
        self,
        frame: PersonObservationFrame,
        *,
        target: LidarTarget,
        now_ros_ns: int,
    ) -> Optional[NavigationTransition]:
        """Assess an RGB-D frame against a time-matched LiDAR observation."""
        association = self._association
        if association is None or target.obstacle_id != self.active_obstacle_id:
            return None

        classification = association.assess(
            target=target,
            image_stamp_ns=frame.image_stamp_ns,
            now_ros_ns=now_ros_ns,
            observation_complete=frame.observation_complete,
            people=frame.people,
        )
        if classification is None:
            return None

        transition = self._supervisor.on_verification_result(
            attempt_id=association.attempt_id,
            classification=classification,
            reason="PERSISTENT_SPATIAL_MATCH",
        )

        if transition is not None and transition.classification == ObstacleClass.HUMAN:
            transition = replace(
                transition,
                confirmed_identity=association.confirmed_identity,
            )

        return self._apply_transition(transition)

    def on_timer(self) -> Optional[NavigationTransition]:
        """Process the verification deadline before polling the YOLO service."""
        transition = self._supervisor.on_timer()
        if transition is not None:
            return self._apply_transition(transition)

        self._retry_standby_if_due()

        result = self._yolo.poll()
        if result is None:
            return None

        return self._on_yolo_result(result)

    def on_obstacle_retired(
        self,
        obstacle_id: str,
    ) -> Optional[NavigationTransition]:
        """Release a retired track and close verification if it was the target."""
        self._supervisor.on_obstacle_retired(obstacle_id)

        attempt = self._attempt
        if attempt is None or attempt.initial_target.obstacle_id != obstacle_id:
            return None

        transition = self._supervisor.on_verification_result(
            attempt_id=attempt.attempt_id,
            classification=ObstacleClass.UNKNOWN,
            reason="LIDAR_TARGET_RETIRED",
        )
        return self._apply_transition(transition)

    def _apply_transition(
        self,
        transition: Optional[NavigationTransition],
    ) -> Optional[NavigationTransition]:
        """Update the verification context after a supervisor transition."""
        if transition is None:
            return None

        self._association = None
        self._attempt = None
        self._standby_attempt_id = None
        self._retry_at_ns = None

        attempt_id = transition.attempt.attempt_id

        if transition.inference_request is True:
            self._attempt = transition.attempt
            self._yolo.request(attempt_id, True)

        elif transition.inference_request is False:
            self._standby_attempt_id = attempt_id
            self._yolo.request(attempt_id, False)

        return transition

    def _on_yolo_result(
        self,
        result: YoloServiceResult,
    ) -> Optional[NavigationTransition]:
        """Associate each service response with the command that produced it."""
        command = result.command

        if not command.enabled:
            if command.attempt_id == self._standby_attempt_id:
                if result.success:
                    self._standby_attempt_id = None
                else:
                    self._retry_at_ns = time.monotonic_ns() + self._standby_retry_ns
            return None

        attempt = self._attempt
        if attempt is None or command.attempt_id != attempt.attempt_id:
            return None

        if result.success:
            self._association = ObstacleAssociation(
                attempt=attempt,
                activation_stamp_ns=result.received_ros_ns,
                policy=self._policy,
            )
            return None

        transition = self._supervisor.on_verification_result(
            attempt_id=attempt.attempt_id,
            classification=ObstacleClass.UNKNOWN,
            reason=result.reason,
        )
        return self._apply_transition(transition)

    def _retry_standby_if_due(self) -> None:
        """Retry a failed standby request while it is still relevant."""
        if self._standby_attempt_id is None or self._retry_at_ns is None:
            return

        if time.monotonic_ns() >= self._retry_at_ns:
            self._yolo.request(self._standby_attempt_id, False)
            self._retry_at_ns = None