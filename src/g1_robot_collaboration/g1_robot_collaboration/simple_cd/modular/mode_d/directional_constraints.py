"""Manage directional constraint mechanisms for negotiated navigation.

Purpose:
    Centralize the directional constraint lifecycle while preserving
    the existing distinction between base constraint checks and
    mandatory negotiated constraint validation.

    Constraint revocation is also reused by Mode C before
    autonomous navigation handoff.

Workflow:
    Directional confirmation provides the original human preference,
    its spatial reference and the resolved robot-relative direction.

    Constraint preparation validates the confirmed context and
    the available participant identity evidence.

    Constraint status and readiness are evaluated independently
    from human consent and navigation execution.

Flow:
    ┌──────────────────────────────────────────────────────────┐
    │              directional_confirmation.py               │
    │                Confirmed directional context             │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │            Directional constraint preparation           │
    │                                                          │
    │              Semantic and identity checks                │
    └────────────────────────────┬─────────────────────────────┘
                                 │
                  ┌──────────────┴───────────────┐
                  ▼                              ▼
    ┌───────────────────────────┐ ┌────────────────────────────┐
    │     Invalid evidence      │ │       Valid evidence       │
    │                           │ │                            │
    │      Reject request       │ │      Request prepared      │
    └───────────────────────────┘ └──────────────┬─────────────┘
                                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                Directional transaction                  │
    │                 Existing request owner                  │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │              Directional readiness checks                │
    │                                                          │
    │             Exact identity and fresh status              │
    │               Costmap confirmation                       │
    └────────────────────────────┬─────────────────────────────┘
                                 │
                  ┌──────────────┴───────────────┐
                  ▼                              ▼
    ┌───────────────────────────┐ ┌────────────────────────────┐
    │    Constraint not ready   │ │      Constraint ready      │
    │                           │ │                            │
    │     Retain safe hold      │ │    Execution guards        │
    │   Recovery supervision    │ │       execution/           │
    └───────────────────────────┘ └────────────────────────────┘

Revocation:
    ┌──────────────────────────────────────────────────────────┐
    │               Constraint revocation request             │
    │                  Shared C/D mechanism                    │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │            Existing revocation transaction              │
    │                Exact status verification                │
    └────────────────────────────┬─────────────────────────────┘
                                 │
                  ┌──────────────┴───────────────┐
                  ▼                              ▼
    ┌───────────────────────────┐ ┌────────────────────────────┐
    │     Revocation pending    │ │    Revocation confirmed    │
    │                           │ │                            │
    │      Defer handoff        │ │ Clear constraint context   │
    └───────────────────────────┘ └────────────────────────────┘

Components:
    DirectionalConstraintsMixin
        Provides constraint preparation, revocation,
        identity feedback and base readiness checks.

    MandatoryDirectionalConstraintsMixin
        Preserves the existing mandatory directional readiness
        override and its original delegation contract.

Integration:
    direction_semantics.py
        Provides spatial interpretation.

    directional_confirmation.py
        Provides confirmed directional transaction context.

    directional_retry.py
        Owns bounded directional recovery decisions.

    mode_c/autonomous_resolution.py
        Reuses the common constraint revocation mechanism.

    supervision/watchdogs.py
        Monitors constraint availability and lifecycle.

    execution/nav2_handoff.py
        Owns the final guarded navigation handoff.

    adaptation/
        Coordinates authorized configuration transitions.

Constraints:
    - Preserve exact directional transaction identity.
    - Preserve participant identity and freshness checks.
    - Preserve existing costmap confirmation requirements.
    - Preserve existing revocation confirmation requirements.
    - Preserve the original method override hierarchy.
    - Constraint readiness does not authorize physical motion.
    - Preserve the public navigation goal.
"""

import math
import time
import uuid

from g1_social_msgs.msg import DirectionalConstraintRequest

from g1_social_common import (
    STATE_WAITING,
)


class DirectionalConstraintsMixin:
    """Preserve existing directional constraint mechanisms."""

    # --------------------------------------------------
    # PREPARE DIRECTIONAL MASK REQUEST
    # --------------------------------------------------

    def _prepare_directional_mask_request(self, direction):
        """Build an optional mask request from bounded-age identity evidence."""
        direction = str(direction or "").strip().upper()

        def reject(reason):
            self.get_logger().warning(
                "[DIRECTIONAL MASK] Request unavailable | "
                f"reason={reason}",
                throttle_duration_sec=2.0,
            )
            return None

        if direction not in {"LEFT", "RIGHT"}:
            return reject("INVALID_DIRECTION")


        # Validate the exact human-confirmed directional transaction.
        finalization = getattr(
            self,
            "_directional_finalization",
            None,
        )

        if not isinstance(finalization, dict):
            return reject("FINALIZATION_MISSING")

        candidate = finalization.get("candidate")

        if not isinstance(candidate, dict):
            return reject("DIRECTIONAL_CANDIDATE_MISSING")

        if (
            finalization.get("phase") != "ANNOUNCED"
            or not getattr(
                self,
                "_directional_announcement_complete",
                False,
            )
            or not getattr(
                self,
                "_direction_semantic_ready",
                False,
            )
            or candidate.get("final_confirmation_received") is not True
        ):
            return reject("DIRECTIONAL_CONFIRMATION_INCOMPLETE")

        requested = str(
            candidate.get("direction", "")
        ).strip().upper()

        reference = str(
            candidate.get("reference", "")
        ).strip().upper()

        resolved = str(
            candidate.get("resolved_robot_direction", "")
        ).strip().upper()

        relation = str(
            candidate.get("spatial_relation", "")
        ).strip().upper()

        if (
            requested not in {"LEFT", "RIGHT"}
            or reference not in {"PERSON", "ROBOT"}
            or resolved not in {"LEFT", "RIGHT"}
        ):
            return reject("INVALID_DIRECTIONAL_SEMANTICS")

        if reference == "PERSON":
            if relation != "FACE_TO_FACE_ASSUMED":
                return reject("PERSON_REFERENCE_UNRESOLVED")

            expected = (
                "RIGHT" if requested == "LEFT"
                else "LEFT"
            )

        else:
            if relation != "ROBOT_REFERENCE":
                return reject("ROBOT_REFERENCE_UNRESOLVED")

            expected = requested

        if direction != expected or resolved != expected:
            return reject("RESOLVED_ROBOT_DIRECTION_MISMATCH")

        scope = self._social_scope_key()

        if (
            candidate.get("scope") != scope
            or finalization.get("scope") != scope
            or candidate.get("interaction_id")
                != finalization.get("interaction_id")
            or candidate.get("final_confirmation_request_id")
                != finalization.get("request_id")
            or not finalization.get("interaction_id")
            or not finalization.get("request_id")
        ):
            return reject("DIRECTIONAL_TRANSACTION_MISMATCH")

        if (
            self._normalize_direction(
                self.confirmed_human_direction
            ) != requested
        ):
            return reject("ORIGINAL_HUMAN_DIRECTION_MISMATCH")

        if not (
            self.interaction == "dialogue"
            and self.confirmed_human_intent == "ALLOW_PASSAGE"
            and self.dialogue_outcome == "ALLOW_CONFIRMED"
            and self._permission_applies_to_current_episode()
            and self._normalize_direction(
                self.confirmed_human_direction
            ) == requested
            and self.pending_terminal_stop is None
        ):
            return reject("PERMISSION_MISMATCH")

        scope = self._social_scope_key()

        if (
            not scope
            or len(scope) != 5
            or not all(scope)
            or scope[0] != self.active_navigation_goal_id
            or scope[4] != self.active_person_id
            or scope != getattr(
                self,
                "_directional_confirmed_scope",
                None,
            )
        ):
            return reject("SCOPE_MISMATCH")

        interaction_id = str(
            getattr(
                self,
                "_directional_confirmed_interaction_id",
                "",
            ) or ""
        ).strip()

        if not interaction_id:
            return reject("CONFIRMED_INTERACTION_MISSING")

        snapshot = getattr(
            self,
            "directional_identity_snapshot",
            None,
        )
        received_at = getattr(
            self,
            "directional_identity_received_at",
            None,
        )

        if snapshot is None or received_at is None:
            return reject("IDENTITY_SNAPSHOT_MISSING")

        max_age = float(self.social_decision_max_age_sec)

        if not math.isfinite(max_age) or max_age <= 0.0:
            return reject("INVALID_MAX_AGE")

        receipt_age = time.monotonic() - received_at

        if not 0.0 <= receipt_age <= max_age:
            return reject(
                f"IDENTITY_RECEIPT_STALE:"
                f"age={receipt_age:.3f},limit={max_age:.3f}"
            )

        if (
            str(snapshot.tracking_session_id).strip() != scope[3]
            or not str(snapshot.header.frame_id).strip()
        ):
            return reject("IDENTITY_SNAPSHOT_CONTEXT_INVALID")

        stamp = snapshot.header.stamp
        stamp_ns = (
            int(stamp.sec) * 1_000_000_000
            + int(stamp.nanosec)
        )

        source_age = (
            self.get_clock().now().nanoseconds - stamp_ns
        ) / 1e9

        if (
            stamp_ns <= 0
            or not math.isfinite(source_age)
            or not -0.1 <= source_age <= max_age
        ):
            return reject(
                f"IDENTITY_SOURCE_STALE:"
                f"age={source_age:.3f},limit={max_age:.3f}"
            )

        persons = [
            person
            for person in snapshot.persons
            if (
                str(person.id).strip() == scope[4]
                and str(person.tracking_session_id).strip()
                    == scope[3]
                and str(person.tracking_state).strip() == "TRACKED"
                and bool(person.observed_in_current_array)
                and int(person.identity_generation) > 0
            )
        ]

        if len(persons) != 1:
            return reject("IDENTITY_NOT_UNIQUELY_OBSERVED")

        request = DirectionalConstraintRequest()
        request.header.stamp = self.get_clock().now().to_msg()
        # This header identifies the robot-relative direction frame.
        # The social observation retains its own original frame.
        request.header.frame_id = self.directional_robot_frame

        request.request_id = f"DIR_{uuid.uuid4().hex}"
        request.navigation_goal_id = scope[0]
        request.interaction_id = interaction_id
        request.person_id = scope[4]
        request.tracking_session_id = scope[3]
        request.identity_generation = int(
            persons[0].identity_generation
        )

        request.action = "INSTALL"
        request.directional_constraint = direction
        request.validity_duration.sec = 30
        request.validity_duration.nanosec = 0

        self.get_logger().info(
            "[DIRECTIONAL MASK] Request prepared | "
            f"request={request.request_id} | "
            f"direction={direction} | "
            f"source_age={source_age:.3f} | "
            f"receipt_age={receipt_age:.3f} | "
            f"max_age={max_age:.3f}"
        )

        return request

    # --------------------------------------------------
    # REVOKE OPTIONAL DIRECTIONAL MASK
    # --------------------------------------------------

    def _revoke_optional_directional_mask(self, reason):
        """
        Revoke the exact directional mask.

        REVOKE is complete when:
        - no mask was ever published for this request, or
        - neutralization was observed in both Nav2 costmaps.

        Do not repeat REVOKE after a matching terminal status.
        """
        import copy

        request = getattr(
            self,
            "_directional_request",
            None,
        )

        if request is None:
            self._directional_status = None
            self._directional_revoke_pending = False
            return True

        status = getattr(
            self,
            "_directional_status",
            None,
        )

        identity_fields = (
            "request_id",
            "navigation_goal_id",
            "interaction_id",
            "person_id",
            "tracking_session_id",
            "identity_generation",
            "directional_constraint",
        )

        exact_status = bool(
            status is not None
            and all(
                getattr(status, field)
                == getattr(request, field)
                for field in identity_fields
            )
        )

        revoked = bool(
            exact_status
            and str(status.state).strip().upper()
                == "REVOKED"
            and (
                str(status.reason).strip().upper()
                    == "NO_DIRECTIONAL_MASK_WAS_PUBLISHED"
                or (
                    bool(status.global_costmap_confirmed)
                    and bool(status.local_costmap_confirmed)
                )
            )
        )

        # IMPORTANT: consume the confirmed result before
        # attempting another publication.
        #
        # This also handles the case where a matching
        # REVOKED status arrived before this method ran.
        if revoked:
            self.get_logger().info(
                "[DIRECTIONAL MASK] Revocation completed | "
                f"goal={request.navigation_goal_id} | "
                f"request={request.request_id} | "
                f"reason={status.reason}"
            )
            
            # Record consumed terminal evidence without changing revocation.
            cleanup = getattr(self, "_terminal_cleanup", None)

            if cleanup is not None:
                key = tuple(
                    getattr(request, field)
                    for field in identity_fields
                )

                if key == cleanup.get("directional_key"):
                    cleanup["directional_revoked_key"] = key

            self._directional_request = None
            self._directional_status = None
            self._directional_revoke_pending = False
            self._directional_watch_request_id = ""
            self._directional_last_renewal_at = None

            return True

        publisher = getattr(
            self,
            "directional_constraint_pub",
            None,
        )

        if publisher is None:
            self.get_logger().error(
                "[DIRECTIONAL MASK] REVOKE unavailable | "
                "publisher_missing=True"
            )
            return False

        now = time.monotonic()

        if (
            getattr(
                self,
                "_directional_revoke_pending",
                False,
            )
            and now - getattr(
                self,
                "_directional_revoke_last_sent",
                0.0,
            ) < 1.0
        ):
            return False

        try:
            revoke = copy.deepcopy(request)
            revoke.action = "REVOKE"
            revoke.header.stamp = (
                self.get_clock().now().to_msg()
            )

            publisher.publish(revoke)

        except Exception as exc:
            self.get_logger().error(
                "[DIRECTIONAL MASK] REVOKE failed | "
                f"reason={reason} | error={exc}"
            )
            return False

        self._directional_revoke_pending = True
        self._directional_revoke_last_sent = now

        return False

    # --------------------------------------------------
    # DIRECTIONAL IDENTITY CALLBACK
    # --------------------------------------------------

    def _directional_identity_callback(self, msg):
        """Retry directional release when a fresh identity arrives."""
        super()._directional_identity_callback(msg)

        if (
            getattr(self, "_directional_retry_pending", False)
            and self.fsm_state == STATE_WAITING
            and self.confirmed_human_intent == "ALLOW_PASSAGE"
            and self.dialogue_outcome == "ALLOW_CONFIRMED"
        ):
            self._release_navigation(
                self.confirmed_human_direction
            )

    # --------------------------------------------------
    # DIRECT DIRECTIONAL READY
    # --------------------------------------------------

    def _direct_directional_ready(self):
        """Check availability of the exact optional published mask.

        Publication does not prove costmap consumption.
        This predicate never grants navigation authorization.
        """
        request = getattr(self, "_directional_request", None)
        status = getattr(self, "_directional_status", None)
        scope = self._social_scope_key()
        direction = str(self._direction or "").strip().upper()

        if (
            direction not in {"LEFT", "RIGHT"}
            or request is None
            or status is None
            or not scope
            or len(scope) != 5
            or not self._permission_applies_to_current_episode()
            or self._normalize_direction(self.confirmed_human_direction)
                != direction
        ):
            return False

        try:
            request_identity = (
                str(request.request_id),
                str(request.navigation_goal_id),
                str(request.interaction_id),
                str(request.person_id),
                str(request.tracking_session_id),
                int(request.identity_generation),
                str(request.directional_constraint).strip().upper(),
            )

            status_identity = (
                str(status.request_id),
                str(status.navigation_goal_id),
                str(status.interaction_id),
                str(status.person_id),
                str(status.tracking_session_id),
                int(status.identity_generation),
                str(status.directional_constraint).strip().upper(),
            )

            return bool(
                str(request.action).strip().upper() == "INSTALL"
                and request.navigation_goal_id == scope[0]
                and request.tracking_session_id == scope[3]
                and request.person_id == scope[4]
                and request_identity == status_identity
                and request_identity[-1] == direction
                and str(status.state).strip().upper() == "PUBLISHED"
                and str(status.mask_id or "").strip()
                and self._message_is_recent(status, 1.0)
            )

        except (AttributeError, TypeError, ValueError):
            return False


    # --------------------------------------------------
    # MODE-D RELEASE PREPARATION
    # --------------------------------------------------

    def _prepare_mode_d_resolution(self, direction):
        """Prepare the existing mandatory Mode-D constraint."""

        if direction not in {"LEFT", "RIGHT"}:
            return False

        publisher = getattr(
            self,
            "directional_constraint_pub",
            None,
        )

        # Keep any matching INSTALL transaction.
        # Do not revoke it merely because a handoff
        # is being retried.
        current_request = getattr(
            self,
            "_directional_request",
            None,
        )

        current_valid = bool(
            current_request is not None
            and str(current_request.action).upper()
                == "INSTALL"
            and str(
                current_request.navigation_goal_id
            ) == str(self.active_navigation_goal_id)
            and str(
                current_request.directional_constraint
            ).upper() == direction
            and str(current_request.person_id)
                == str(self.active_person_id)
            and str(
                current_request.tracking_session_id
            ) == str(self._scope[3])
        )

        if current_request is not None and not current_valid:
            if not self._revoke_optional_directional_mask(
                "REPLACE_DIRECTIONAL_REQUEST"
            ):
                return False

            current_request = None

        request = (
            current_request
            if current_valid
            else self._prepare_directional_mask_request(
                direction
            )
        )

        if request is None or publisher is None:
            reason = (
                "DIRECTIONAL_PUBLISHER_UNAVAILABLE"
                if publisher is None
                else "DIRECTIONAL_IDENTITY_OR_MASK_UNAVAILABLE"
            )

            self.get_logger().warning(
                "[MODE D] Directional request unavailable | "
                f"goal={self.active_navigation_goal_id} | "
                f"direction={direction} | "
                f"reason={reason} | "
                "fallback_to_c=False"
            )

            # Do not change direction to NONE.
            # Retain Mode D and let its bounded
            # recovery supervisor process the failure.
            self._episode_mode = "D"
            self._direction = direction
            self._directional_retry_pending = True

            self._released = True
            self._nav_phase = "DIRECT_NAV2_WAIT_MASK"

            self._drive_directional_attempts(reason)
            return False

        if not current_valid:
            try:
                publisher.publish(request)

            except Exception as exc:
                self.get_logger().error(
                    "[MODE D] INSTALL publication failed | "
                    f"error={exc} | "
                    "fallback_to_c=False"
                )

                self._episode_mode = "D"
                self._direction = direction
                self._directional_retry_pending = True

                self._released = True
                self._nav_phase = (
                    "DIRECT_NAV2_WAIT_MASK"
                )

                self._drive_directional_attempts(
                    "OPTIONAL_MASK_INSTALL_FAILED"
                )
                return False

            self._directional_request = request
            self._directional_status = None

            self._directional_last_renewal_at = (
                time.monotonic()
            )

        self._episode_mode = "D"

        return True



class MandatoryDirectionalConstraintsMixin:
    """Preserve existing directional constraint mechanisms."""

    # --------------------------------------------------
    # DIRECT DIRECTIONAL READY
    # --------------------------------------------------

    def _direct_directional_ready(self):
        """
        Require exact directional authorization and actual
        confirmation from both Nav2 costmaps.

        The human-requested direction and robot-resolved
        direction are checked independently.
        """
        if not self._adaptation_enabled:
            return super()._direct_directional_ready()

        request = getattr(
            self,
            "_directional_request",
            None,
        )

        status = getattr(
            self,
            "_directional_status",
            None,
        )

        scope = self._social_scope_key()

        if (
            request is None
            or status is None
            or not scope
            or len(scope) != 5
        ):
            return False

        identity_fields = (
            "request_id",
            "navigation_goal_id",
            "interaction_id",
            "person_id",
            "tracking_session_id",
            "identity_generation",
            "directional_constraint",
        )

        finalization = getattr(
            self,
            "_directional_finalization",
            None,
        )

        candidate = (
            finalization.get("candidate")
            if isinstance(finalization, dict)
            else None
        )

        if not isinstance(candidate, dict):
            return False

        requested = str(
            candidate.get("direction", "")
        ).strip().upper()

        reference = str(
            candidate.get("reference", "")
        ).strip().upper()

        resolved = str(
            candidate.get(
                "resolved_robot_direction",
                "",
            )
        ).strip().upper()

        relation = str(
            candidate.get(
                "spatial_relation",
                "",
            )
        ).strip().upper()

        if (
            requested not in {"LEFT", "RIGHT"}
            or reference not in {"PERSON", "ROBOT"}
            or resolved not in {"LEFT", "RIGHT"}
        ):
            return False

        # Independently verify the spatial conversion.
        if reference == "PERSON":
            if relation != "FACE_TO_FACE_ASSUMED":
                return False

            expected = (
                "RIGHT" if requested == "LEFT"
                else "LEFT"
            )

        else:
            if relation != "ROBOT_REFERENCE":
                return False

            expected = requested

        if resolved != expected:
            return False

        return bool(
            self._direction in {"LEFT", "RIGHT"}

            # Exact directional request identity.
            and request.action == "INSTALL"
            and request.navigation_goal_id == scope[0]
            and request.tracking_session_id == scope[3]
            and request.person_id == scope[4]
            and request.directional_constraint == self._direction

            # Preserve the original human request.
            and self.confirmed_human_direction == requested

            # Match the direction actually used by the robot.
            and self._direction == resolved

            # Require complete semantic confirmation.
            and candidate.get(
                "final_confirmation_received"
            ) is True
            and finalization.get("phase") == "ANNOUNCED"
            and finalization.get("scope") == scope
            and candidate.get("scope") == scope
            and getattr(
                self,
                "_directional_announcement_complete",
                False,
            )
            and getattr(
                self,
                "_direction_semantic_ready",
                False,
            )

            # Preserve exact social permission.
            and self._permission_applies_to_current_episode()

            # Preserve the exact request/status identity.
            and all(
                getattr(request, field)
                == getattr(status, field)
                for field in identity_fields
            )

            # Require actual mask application.
            and status.state in {"PUBLISHED", "ACTIVE"}
            and bool(str(status.mask_id).strip())
            and status.global_costmap_confirmed
            and status.local_costmap_confirmed

            # Reject stale status information.
            and self._message_is_recent(status, 1.0)
        )
