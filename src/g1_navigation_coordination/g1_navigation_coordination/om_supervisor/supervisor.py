"""Supervise navigation configuration transitions for obstacle verification.

The supervisor owns the active navigation configuration. ROS adapters
deliver serialized events and apply the requested perception changes.
"""

from dataclasses import dataclass
from typing import Optional, Tuple
from ..navigation import (
    LidarTarget,
    ObstacleClass,
    VerificationAttempt,
    VerificationAttemptManager,
)

from g1_social_common import (
    get_negotiation_reason,
    DIRECTIONAL_RECOVERY_REASON,
    valid_dialogue_completion,
)

from ..navigation import LidarMode, VerificationMode, VerificationOutcome
from .social_passage import DialogueRequest, SocialModeTransition

@dataclass(frozen=True)
class NavigationTransition:
    """Record a committed transition and its requested inference change."""

    previous_mode: str
    current_mode: str
    attempt: VerificationAttempt
    reason: str
    classification: Optional[ObstacleClass] = None

    # True: activate inference. False: return it to standby.
    # None: keep the current inference state across the transition.
    inference_request: Optional[bool] = None
    # Tracking session, person ID and identity generation confirmed in N-B.
    confirmed_identity: Optional[Tuple[str, str, int]] = None


class OMSupervisor:
    """Coordinate N-A and N-B and hand confirmed human encounters to N-C."""

    def __init__(self, timeout_s: float, retry_delay_s: float) -> None:
        self._attempts = VerificationAttemptManager(
            timeout_s=timeout_s,
            retry_delay_s=retry_delay_s,
        )
        self._lidar = LidarMode(self._attempts)
        self._verification = VerificationMode(self._attempts)
        self._navigation_mode = "N-A"
        self._social_encounter_id: Optional[str] = None
        
        # Terminal negotiation result for the current N-D entry.
        # This is operational state, not perceptual memory.
        self._dialogue_completion = None

    @property
    def navigation_mode(self) -> str:
        """Return the currently active navigation configuration."""
        return self._navigation_mode

    def on_lidar_observation(
        self,
        target: Optional[LidarTarget],
        *,
        on_path_in_anticipation_zone: bool,
        camera_permitted: bool,
    ) -> Optional[NavigationTransition]:
        """Open one verification attempt for an eligible LiDAR target."""
        if self._navigation_mode != "N-A":
            return None

        selected = self._lidar.select_target(
            target,
            on_path_in_anticipation_zone=on_path_in_anticipation_zone,
            camera_permitted=camera_permitted,
        )
        if selected is None:
            return None

        attempt = self._attempts.start(selected)
        if attempt is None:
            return None

        self._navigation_mode = "N-B"
        return NavigationTransition(
            previous_mode="N-A",
            current_mode=self._navigation_mode,
            attempt=attempt,
            reason="LIDAR_OBSTACLE_ON_PATH",
            inference_request=True,
        )

    def on_verification_result(
        self,
        attempt_id: str,
        classification: ObstacleClass,
        reason: str,
    ) -> Optional[NavigationTransition]:
        """Handle a terminal assessment or a failure for the named attempt."""
        if self._navigation_mode != "N-B":
            return None

        outcome = self._verification.on_result(
            attempt_id=attempt_id,
            classification=classification,
            reason=reason,
        )
        return self._apply_verification_outcome(outcome)

    def on_dialogue_requested(
        self,
        request: DialogueRequest,
        *,
        dialogue_permitted: bool,
    ) -> Optional[SocialModeTransition]:
        """Enter N-D for an admissible negotiated resolution."""

        # ==================================================
        # OPERATIONAL MODE ADMISSION
        # ==================================================

        if self._navigation_mode != "N-C":
            return None

        if (
            request.encounter_id
            != self._social_encounter_id
        ):
            return None

        if not (
            dialogue_permitted
            and request.human_blockage_confirmed
            and request.negotiation_can_free_passage
        ):
            return None

        # ==================================================
        # NEW NEGOTIATION
        # ==================================================

        if (request.reason.value == "POST_REFUSAL_RENEWAL"
                and self._dialogue_completion != (request.encounter_id, "REFUSAL", "C")):
            return None

        self._dialogue_completion = None

        self._navigation_mode = "N-D"

        return SocialModeTransition(
            encounter_id=request.encounter_id,
            previous_mode="N-C",
            current_mode="N-D",
            reason=request.reason.value,
        )
    
    # --------------------------------------------------
    # OMS-08 — DIALOGUE COMPLETION
    # --------------------------------------------------

    def on_dialogue_finished(
        self,
        encounter_id: str,
        outcome: str,
        *,
        dialogue_still_required: bool,
        resolution_mode: str,
    ) -> Tuple[bool, Optional[SocialModeTransition]]:
        """Accept a terminal result independently of mode transition."""

        # --------------------------------------------------
        # 1. OPERATIONAL CONTEXT VALIDATION
        # --------------------------------------------------

        if (
            self._navigation_mode != "N-D"
            or not encounter_id
            or encounter_id != self._social_encounter_id
            or self._dialogue_completion is not None
        ):
            return False, None

        # --------------------------------------------------
        # 2. SHARED NEGOTIATION CONTRACT VALIDATION
        # --------------------------------------------------

        if not valid_dialogue_completion(
            outcome,
            resolution_mode,
            dialogue_still_required,
        ):
            return False, None

        # --------------------------------------------------
        # 3. TERMINAL NEGOTIATION RECORD
        # --------------------------------------------------

        self._dialogue_completion = (
            encounter_id,
            outcome,
            resolution_mode,
        )

        # --------------------------------------------------
        # 4. PRESERVE NEGOTIATED DIRECTIONAL RESOLUTION
        # --------------------------------------------------

        if resolution_mode == "D":
            return True, None

        # --------------------------------------------------
        # 5. AUTONOMOUS RESOLUTION TRANSITION
        # --------------------------------------------------

        transition = SocialModeTransition(
            encounter_id=encounter_id,
            previous_mode="N-D",
            current_mode="N-C",
            reason=get_negotiation_reason(outcome),
        )

        self._navigation_mode = transition.current_mode

        return True, transition
    
    def on_directional_recovery(
        self,
        encounter_id: str,
    ) -> Optional[SocialModeTransition]:
        """Commit N-C after a previously accepted directional agreement."""

        # --------------------------------------------------
        # 1. OPERATIONAL CONTEXT
        # --------------------------------------------------

        if (
            self._navigation_mode != "N-D"
            or not encounter_id
            or encounter_id != self._social_encounter_id
            or self._dialogue_completion
                != (encounter_id, "AGREEMENT", "D")
        ):
            return None

        # --------------------------------------------------
        # 2. AUTHORITATIVE RECOVERY TRANSITION
        # --------------------------------------------------

        transition = SocialModeTransition(
            encounter_id=encounter_id,
            previous_mode="N-D",
            current_mode="N-C",
            reason=DIRECTIONAL_RECOVERY_REASON,
        )

        # Preserve the original terminal negotiation result.
        self._navigation_mode = transition.current_mode

        return transition

    def on_mode_c_observation_insufficient(
        self,
        encounter_id: str,
    ) -> Optional[SocialModeTransition]:

        if (
            self._navigation_mode != "N-C"
            or not encounter_id
            or encounter_id != self._social_encounter_id
        ):
            return None

        self._navigation_mode = "N-A"
        self._social_encounter_id = None

        return SocialModeTransition(
            encounter_id=encounter_id,
            previous_mode="N-C",
            current_mode="N-A",
            reason="INSUFFICIENT_OBSERVATION",
        )
    
    def on_timer(self) -> Optional[NavigationTransition]:
        """Enforce the verification deadline independently of sensor arrivals."""
        if self._navigation_mode != "N-B":
            return None

        outcome = self._verification.on_timer()
        return self._apply_verification_outcome(outcome)

    def on_obstacle_retired(self, obstacle_id: str) -> None:
        """Release the ordinary classification when its LiDAR track ends."""
        self._lidar.retire_obstacle(obstacle_id)

    def _apply_verification_outcome(
        self,
        outcome: Optional[VerificationOutcome],
    ) -> Optional[NavigationTransition]:
        """Commit an accepted N-B outcome and retain the target in the event."""
        if outcome is None:
            return None

        self._lidar.record_verification(outcome)
        previous_mode = self._navigation_mode
        self._navigation_mode = outcome.proposed_mode
        if self._navigation_mode == "N-C":
            self._social_encounter_id = outcome.attempt.attempt_id

        return NavigationTransition(
            previous_mode=previous_mode,
            current_mode=self._navigation_mode,
            attempt=outcome.attempt,
            reason=outcome.reason,
            classification=outcome.classification,
            inference_request=False if self._navigation_mode == "N-A" else None,
        )