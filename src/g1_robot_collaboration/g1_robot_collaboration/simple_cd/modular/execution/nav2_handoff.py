"""Shared guarded Nav2 handoff for navigation configurations N-C and N-D.

Purpose:
    Centralize navigation release, handoff preparation and
    guarded Nav2 START submission.

    Preserve the original public navigation goal and the
    confirmed social resolution context.

    Separate configuration-specific directional preparation
    from common navigation execution mechanisms.

    Nav2 remains responsible for route planning, obstacle
    avoidance and navigation execution.

Workflow:
    Validate the current navigation goal and social episode.

    Resolve applicable human permission and effective
    navigation configuration.

    Delegate configuration-specific preparation to the
    corresponding Mode-C or Mode-D policy.

    Prepare the shared Nav2 handoff.

    Preserve active adaptation ownership and bounded
    directional recovery.

    Validate existing execution conditions before submitting
    the shared Gate START command.

Flow:
    ┌──────────────────────────────────────────────────────────┐
    │                   Social resolution                    │
    │                    C or D policy                       │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                 _release_navigation()                  │
    │                                                          │
    │             ProtectedAutonomousFallbackMixin           │
    │             Apply existing adaptation context           │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                    Nav2HandoffMixin                    │
    │                 _release_navigation()                  │
    │                                                          │
    │              Validate public goal identity              │
    │              Validate social episode                    │
    │              Validate release admission                │
    │              Resolve applicable permission              │
    └────────────────────────────┬─────────────────────────────┘
                                 │
                  ┌──────────────┴───────────────┐
                  ▼                              ▼
    ┌───────────────────────────┐ ┌────────────────────────────┐
    │          Mode C           │ │          Mode D            │
    │                           │ │                            │
    │       Direction NONE      │ │       LEFT or RIGHT        │
    │                           │ │                            │
    │ _prepare_mode_c_resolution│ │ _prepare_mode_d_resolution │
    │                           │ │                            │
    │ Revoke previous D mask    │ │ Prepare exact constraint   │
    └─────────────┬─────────────┘ └──────────────┬─────────────┘
                  │                              │
                  └──────────────┬───────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │              _begin_direct_nav2_handoff()              │
    │                                                          │
    │                Adaptation ownership guard              │
    │                Shared preparation conditions           │
    │                Preserve confirmed context              │
    └────────────────────────────┬─────────────────────────────┘
                                 │
                  ┌──────────────┴───────────────┐
                  ▼                              ▼
    ┌───────────────────────────┐ ┌────────────────────────────┐
    │ DIRECT_NAV2_WAIT_STOP     │ │ DIRECT_NAV2_WAIT_MASK      │
    │                           │ │                            │
    │ Autonomous preparation    │ │ Directional preparation    │
    └─────────────┬─────────────┘ └──────────────┬─────────────┘
                  │                              │
                  └──────────────┬───────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │               _try_direct_nav2_handoff()               │
    │                                                          │
    │                 Adaptation ownership                    │
    │                 Directional recovery                    │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                   Shared execution guards               │
    │                                                          │
    │                Valid public goal                        │
    │                Gate readiness                           │
    │                Valid social context                     │
    │                Physical stop evidence                   │
    │                Exact cancellation confirmation          │
    │                Applicable HRI conditions                 │
    │                Applicable directional readiness         │
    └────────────────────────────┬─────────────────────────────┘
                                 │
                  ┌──────────────┴───────────────┐
                  ▼                              ▼
    ┌───────────────────────────┐ ┌────────────────────────────┐
    │      Guard unavailable    │ │       Guards satisfied     │
    │                           │ │                            │
    │ Existing hold or recovery │ │       _command("START")    │
    └───────────────────────────┘ └──────────────┬─────────────┘
                                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                  gate_transactions.py                  │
    │                                                          │
    │                Shared Gate command contract             │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │               DIRECT_NAV2_START_PENDING                │
    │                                                          │
    │                Await exact Gate result                 │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                  Navigation state feedback              │
    │                                                          │
    │                Actual execution confirmation            │
    └──────────────────────────────────────────────────────────┘

Components:
    Nav2HandoffMixin

        _release_navigation()
            Validate release admission and resolve the effective
            navigation configuration.

            Delegate configuration-specific preparation before
            preparing the original shared handoff.

        _begin_direct_nav2_handoff()
            Establish the existing direct navigation handoff
            context and execution phase.

        _try_direct_nav2_handoff()
            Evaluate the existing execution barriers before
            requesting the shared Gate START command.

    ProtectedNav2HandoffMixin

        _begin_direct_nav2_handoff()
            Preserve active adaptation ownership.

        _try_direct_nav2_handoff()
            Preserve adaptation ownership and bounded
            directional recovery before ordinary START admission.

Execution phases:
    DIRECT_NAV2_WAIT_MASK
        Directional enforcement preparation.

    DIRECT_NAV2_WAIT_STOP
        Autonomous handoff preparation.

    DIRECT_NAV2_START_PENDING
        START submitted to the Gate.

    Subsequent Gate and navigation-state processing remains
    owned by the existing transaction and goal-context policies.

Integration:
    fsm/resolution.py
        Provides central social resolution dispatch.

    mode_c/autonomous_resolution.py
        Provides _prepare_mode_c_resolution().

    mode_d/directional_constraints.py
        Provides _prepare_mode_d_resolution() and directional
        readiness and revocation mechanisms.

    mode_d/directional_retry.py
        Provides bounded directional recovery.

    adaptation/autonomous_fallback.py
        Preserves existing adaptation release overrides.

    execution/stop_barrier.py
        Provides shared physical stop evidence.

    execution/gate_transactions.py
        Provides command admission and exact Gate reconciliation.

    execution/nav2_retry.py
        Provides navigation failure and retry policies.

    communication/
        Provides HRI transaction management.

    supervision/
        Monitors handoff and execution transaction deadlines.

Constraints:
    - Preserve the original public navigation goal.
    - Preserve applicable confirmed human permission.
    - Preserve human and robot directional references.
    - Preserve existing adaptation ownership.
    - Preserve existing directional readiness requirements.
    - Preserve existing physical stop and Gate checks.
    - Preserve the existing HRI admission policy.
    - Do not silently replace negotiated directional execution
      with autonomous navigation.
    - Do not interpret handoff preparation as actual motion.
    - Do not interpret START submission as actual execution.
    - Do not introduce candidate-based path execution.
    - Preserve the original method override hierarchy.
"""

import time

from g1_social_common import (
    STATE_REPLANNING,
)


class Nav2HandoffMixin:
    """Provide shared guarded navigation release and handoff."""

    # --------------------------------------------------
    # SHARED NAVIGATION RELEASE
    # --------------------------------------------------

    def _release_navigation(self, direction):
        """
        Prepare the Nav2 handoff without losing directional consent.

        Mode D:
            - preserve the confirmed robot-relative direction;
            - require an exact directional mask;
            - never silently fall back to Mode C;
            - delegate mask failures to the bounded D recovery.

        Mode C:
            - require the ordinary autonomous authorization;
            - remove any previous directional mask before handoff.

        The public navigation goal is never replaced here.
        """
        if (
            self._released
            or not self._scope
            or self._denied_scope
            or self.pending_terminal_stop is not None
            or not self.active_navigation_goal_id
            or self.active_navigation_goal_pose is None
            or self._control is not None
        ):
            return False

        direction = self._normalize_direction(direction)

        mode = str(
            self._episode_mode or ""
        ).strip().upper()

        fallback = bool(
            getattr(
                self,
                "_hri_nav_fallback_active",
                False,
            )
        )

        permission = (
            self._permission_applies_to_current_episode()
        )

        # --------------------------------------------------
        # 1. HUMAN PERMISSION AND DIRECTION SEMANTICS
        # --------------------------------------------------

        if permission:
            requested = self._normalize_direction(
                self.confirmed_human_direction
            )

            if direction != requested:
                return False

            if requested in {"LEFT", "RIGHT"}:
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

                if not (
                    isinstance(candidate, dict)
                    and finalization.get("phase") == "ANNOUNCED"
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
                    and candidate.get(
                        "final_confirmation_received"
                    ) is True
                    and candidate.get("direction") == requested
                    and candidate.get("scope") == self._scope
                    and finalization.get("scope") == self._scope
                    and candidate.get("interaction_id")
                        == finalization.get("interaction_id")
                    and candidate.get(
                        "final_confirmation_request_id"
                    ) == finalization.get("request_id")
                ):
                    self.get_logger().warning(
                        "[DIRECTIONAL HANDOFF] "
                        "Semantic confirmation not finalized"
                    )
                    return False

                resolved = str(
                    candidate.get(
                        "resolved_robot_direction",
                        "",
                    )
                ).strip().upper()

                reference = str(
                    candidate.get("reference", "")
                ).strip().upper()

                relation = str(
                    candidate.get("spatial_relation", "")
                ).strip().upper()

                if reference == "PERSON":
                    if relation != "FACE_TO_FACE_ASSUMED":
                        return False

                    expected = (
                        "RIGHT"
                        if requested == "LEFT"
                        else "LEFT"
                    )

                elif reference == "ROBOT":
                    if relation != "ROBOT_REFERENCE":
                        return False

                    expected = requested

                else:
                    return False

                if resolved != expected:
                    return False

                # Convert the human instruction once.
                direction = resolved
                mode = "D"

                self.get_logger().info(
                    "[DIRECTIONAL RESOLUTION] "
                    f"human_direction={requested} | "
                    f"reference={reference} | "
                    f"robot_direction={direction} | "
                    f"relation={relation}"
                )

            else:
                direction = "NONE"
                mode = "C"

            self.authorized_episode_key = self._scope
            self._directional_confirmed_scope = self._scope

        elif (
            fallback
            or (
                mode == "C"
                and self.interaction != "dialogue"
            )
            or (
                mode == "C"
                and getattr(
                    self,
                    "_adaptation_c_scope",
                    None,
                ) == self._scope
            )
        ):
            direction = "NONE"
            mode = "C"

        else:
            return False

        # --------------------------------------------------
        # 2. MODE D — MANDATORY DIRECTIONAL MASK
        # --------------------------------------------------

        if mode == "D":
            if not self._prepare_mode_d_resolution(
                direction
            ):
                return False

        elif mode == "C":
            if not self._prepare_mode_c_resolution(
                direction
            ):
                return False

        else:
            return False

        # --------------------------------------------------
        # 4. PREPARE THE ORIGINAL NAV2 HANDOFF
        # --------------------------------------------------

        if not self._begin_direct_nav2_handoff(direction):
            return False

        self._directional_retry_pending = False

        self._handled.add(self._scope)
        self._attempts = 0
        self._assisted = False
        self._next_attempt = time.monotonic()

        self._transition_to(
            STATE_REPLANNING,
            reason="SOCIAL_EPISODE_NAV2_HANDOFF_PREPARED",
        )

        self.get_logger().info(
            "[SOCIAL RELEASE] Direct handoff prepared | "
            f"goal={self.active_navigation_goal_id} | "
            f"mode={self._episode_mode} | "
            f"human_direction="
            f"{self.confirmed_human_direction} | "
            f"effective_direction={self._direction} | "
            f"mask_required={mode == 'D'} | "
            "navigation_started=False"
        )

        return True

    # --------------------------------------------------
    # BEGIN DIRECT NAV2 HANDOFF
    # --------------------------------------------------

    def _begin_direct_nav2_handoff(self, direction):
        """Prepare a pathless handoff using robot-relative direction."""
        direction = str(direction or "").strip().upper()

        mode = str(
            getattr(self, "_episode_mode", "") or ""
        ).strip().upper()

        if mode not in {"C", "D"}:
            return False

        if direction not in {"NONE", "LEFT", "RIGHT"}:
            return False

        if (
            not self._scope
            or not self.active_navigation_goal_id
            or self.active_navigation_goal_pose is None
            or self.pending_terminal_stop is not None
            or self._denied_scope
            or self.dialogue_outcome == "DENY_CONFIRMED"
            or self._control is not None
        ):
            return False

        if mode == "C":
            if direction != "NONE":
                return False

        else:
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
                candidate.get("direction") or ""
            ).strip().upper()

            resolved = str(
                candidate.get("resolved_robot_direction") or ""
            ).strip().upper()

            if not (
                direction in {"LEFT", "RIGHT"}
                and resolved == direction
                and requested == self._normalize_direction(
                    self.confirmed_human_direction
                )
                and self.confirmed_human_intent == "ALLOW_PASSAGE"
                and self.dialogue_outcome == "ALLOW_CONFIRMED"
                and self._permission_applies_to_current_episode()
                and finalization.get("phase") == "ANNOUNCED"
                and finalization.get("scope") == self._scope
                and candidate.get("scope") == self._scope
                and candidate.get(
                    "final_confirmation_received"
                ) is True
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
            ):
                return False

        if (
            self._generation is not None
            or getattr(
                self,
                "uncertain_generation_request_id",
                "",
            )
            or getattr(
                self,
                "pending_generation_request_id",
                "",
            )
        ):
            self.get_logger().error(
                "[DIRECT NAV2] Legacy generation still owns "
                "a pending transaction"
            )
            return False

        self._direction = direction

        self._nav_phase = (
            "DIRECT_NAV2_WAIT_MASK"
            if mode == "D"
            else "DIRECT_NAV2_WAIT_STOP"
        )

        self._candidate = None
        self._validation = None
        self._candidate_direction = ""
        self._candidate_scope = None
        self._early_validations.clear()

        self._released = True

        self.get_logger().info(
            "[DIRECT NAV2] Handoff prepared | "
            f"goal={self.active_navigation_goal_id} | "
            f"mode={mode} | "
            f"robot_direction={direction}"
        )

        return True

    # --------------------------------------------------
    # TRY DIRECT NAV2 HANDOFF
    # --------------------------------------------------

    def _try_direct_nav2_handoff(self):
        """Apply shared execution guards and submit the Gate START."""

        # ==================================================
        # COMMON — EXECUTION GUARDS
        # ==================================================

        if self._nav_phase not in {
            "DIRECT_NAV2_WAIT_MASK",
            "DIRECT_NAV2_WAIT_STOP",
        }:
            return False

        if (
            not self._released
            or not self._scope
            or self._denied_scope
            or self.dialogue_outcome == "DENY_CONFIRMED"
            or not self.active_navigation_goal_id
            or self.active_navigation_goal_pose is None
            or self.pending_terminal_stop is not None
            or self._control is not None
            or self._generation is not None
            or getattr(self, "uncertain_generation_request_id", "")
            or getattr(self, "pending_generation_request_id", "")
        ):
            return False

        if self.gate_ready_goal_id != self.active_navigation_goal_id:
            return False

        autonomous_fallback = bool(
            self._episode_mode == "C"
            and getattr(self, "_hri_nav_fallback_active", False)
        )

        if not autonomous_fallback and (
            self.pending_hri_close is not None
            or self.dialogue_audio_recovery_pending
            or getattr(self, "pending_dialogue_request_id", "")
        ):
            return False

        if not self._stopped() or not self.nav2_cancel_confirmed:
            return False

        if (
            self.stop_request_stamp_sec is not None
            and (
                self.motion_state_stamp_sec is None
                or self.motion_state_stamp_sec
                < self.stop_request_stamp_sec
            )
        ):
            return False

        mode = str(self._episode_mode or "").strip().upper()
        direction = str(self._direction or "NONE").strip().upper()

        # ==================================================
        # MODE C — AUTONOMOUS NAVIGATION
        # ==================================================

        if mode == "C":

            if direction != "NONE":
                self._fail_direct_nav2_handoff(
                    "MODE_C_DIRECTION_MISMATCH"
                )
                return False

            reason = "AUTONOMOUS_MODE_C_NAV2_HANDOFF"

        # ==================================================
        # MODE D — NEGOTIATED NAVIGATION
        # ==================================================

        elif mode == "D":

            finalization = getattr(
                self, "_directional_finalization", None
            )

            candidate = (
                finalization.get("candidate")
                if isinstance(finalization, dict)
                else None
            )

            if not isinstance(candidate, dict):
                self._fail_direct_nav2_handoff(
                    "MODE_D_CONFIRMATION_MISSING"
                )
                return False

            resolved = str(
                candidate.get("resolved_robot_direction") or ""
            ).strip().upper()

            requested = str(
                candidate.get("direction") or ""
            ).strip().upper()

            if not (
                direction in {"LEFT", "RIGHT"}
                and resolved == direction
                and requested == self._normalize_direction(
                    self.confirmed_human_direction
                )
                and self.confirmed_human_intent == "ALLOW_PASSAGE"
                and self.dialogue_outcome == "ALLOW_CONFIRMED"
                and self._permission_applies_to_current_episode()
                and finalization.get("phase") == "ANNOUNCED"
                and finalization.get("scope") == self._scope
                and candidate.get("scope") == self._scope
                and candidate.get(
                    "final_confirmation_received"
                ) is True
            ):
                self._fail_direct_nav2_handoff(
                    "MODE_D_PERMISSION_MISMATCH"
                )
                return False

            if not self._direct_directional_ready():
                return False

            reason = "CONFIRMED_PASSAGE_NAV2_HANDOFF"

        else:
            return False

        # ==================================================
        # COMMON — GATE TRANSACTION
        # ==================================================

        try:
            request_id = self._command(
                "START",
                reason,
                path_id="",
            )

        except RuntimeError as exc:
            self._fail_direct_nav2_handoff(
                f"START_SUBMISSION_FAILED:{exc}"
            )
            return False

        if not request_id:
            if getattr(self, "_adaptation", None) is None:
                self._fail_direct_nav2_handoff(
                    "START_NOT_PUBLISHED"
                )
            return False

        self._nav_phase = "DIRECT_NAV2_START_PENDING"
        self._execution_sent_at = time.monotonic()

        self.get_logger().info(
            "[DIRECT NAV2] START submitted | "
            f"goal={self.active_navigation_goal_id} | "
            f"mode={mode} | "
            f"robot_direction={direction} | "
            f"request={request_id}"
        )

        return True
    
class ProtectedNav2HandoffMixin:
    """Preserve adaptation, directional recovery and coordinated N-C review."""

    # --------------------------------------------------
    # PROTECTED BEGIN DIRECT NAV2 HANDOFF
    # --------------------------------------------------

    def _begin_direct_nav2_handoff(self, direction):
        """Defer handoff preparation while adaptation owns the episode."""
        if self._adaptation_enabled and self._adaptation is not None:
            return False

        return super()._begin_direct_nav2_handoff(direction)

    # --------------------------------------------------
    # PROTECTED TRY DIRECT NAV2 HANDOFF
    # --------------------------------------------------

    def _try_direct_nav2_handoff(self):
        """Select the coordinated route and bind a submitted START to its encounter."""

        # ==================================================
        # COMMON — ADAPTATION OWNERSHIP
        # ==================================================

        if self._adaptation is not None:
            return False

        # --------------------------------------------------
        # COORDINATED MODE-C HANDOFF ADMISSION
        # --------------------------------------------------

        if (
            self._coordination_enabled
            and self._episode_mode == "C"
            and self._scope
        ):
            state = self._mode_coordination.state

            if (
                state is None
                or state.mode != "N-C"
                or not state.encounter_id
                or self._current_coordinated_encounter_id()
                    != state.encounter_id
            ):
                return False
            
        # ==================================================
        # MODE D — DIRECTIONAL RECOVERY
        # ==================================================

        if self._episode_mode == "D":
            if not self._drive_directional_attempts(
                "DIRECTIONAL_ENFORCEMENT_UNAVAILABLE"
            ):
                return False

        # ==================================================
        # MODE C — COORDINATED ROUTE REVIEW
        # ==================================================

        state = self._mode_coordination.state

        if self._episode_mode == "C" and self._scope:

            if self._mode_coordination.observation_exit_pending:
                return False

            if (
                state is None
                or state.mode in {"N-A", "N-B"}
            ):
                return False
        
        coordinated_c = (
            self._episode_mode == "C"
            and state is not None
            and state.mode == "N-C"
        )

        encounter_id = None
        if coordinated_c:
            encounter_id = self._current_coordinated_encounter_id()

        key = self._initial_resume_key
        detour = None

        if coordinated_c and key is None:
            return False

        if key is not None:
            if (
                not coordinated_c
                or self.active_navigation_goal_id != key.goal
                or encounter_id != key.encounter
                or state.supervisor_session_id != key.session
            ):
                self._initial_resume_key = None
                return False

            current_key = self._mode_c_resume_key()
            if current_key is None:
                return False

            if current_key != key:
                self._initial_resume_key = None
                return False

            if key == self._submitted_resume_key:
                return False

            # Prefer the initial route. If it is blocked again, require
            # matching social and geometric evidence for the alternative.
            if not self._initial_path_ready(key):
                detour = self._current_executable_detour()
                if detour is None:
                    return False

        # ==================================================
        # COMMON — SHARED EXECUTION GUARDS AND GATE HANDOFF
        # ==================================================

        if not super()._try_direct_nav2_handoff():
            return False

        # ==================================================
        # MODE C — START AND ENCOUNTER CORRELATION
        # ==================================================

        pending = self._control
        if (
            encounter_id
            and pending is not None
            and pending.get("action") == "START"
            and pending.get("goal") == self.active_navigation_goal_id
            and pending.get("request_id")
        ):
            pending["encounter_id"] = encounter_id

            if key is not None:
                self._path_recheck.mark_submitted(key)
                self._submitted_resume_key = key
                self._initial_resume_key = None

                route = "INITIAL" if detour is None else "DETOUR_AVAILABLE"
                path_id = "" if detour is None else detour.path_id

                self.get_logger().info(
                    "[MODE C] Coordinated START submitted | "
                    f"goal={key.goal} | encounter={key.encounter} | "
                    f"hold={key.hold} | request={pending['request_id']} | "
                    f"route={route} | reviewed_path={path_id}"
                )

        return True