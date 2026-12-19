"""Shared NavigationGoalGate transactions for configurations N-C and N-D.

Purpose:
    Centralize the command contract and result dispatch for
    autonomous and negotiated social navigation.

    Preserve exact navigation goal and command identity.

    Separate Gate communication from configuration-specific
    recovery policies and physical execution confirmation.

Workflow:
    Resolution policies submit navigation control requests
    through the shared command mechanism.

    Protected command admission preserves active adaptation
    ownership and mandatory directional readiness.

    The base command mechanism validates the command contract
    and records the pending Gate transaction.

    Gate results are dispatched according to transaction
    ownership and the existing processing priority.

Flow:
    ┌──────────────────────────────────────────────────────────┐
    │                   Social resolution                    │
    └────────────────────────────┬─────────────────────────────┘
                                 │
                  ┌──────────────┴───────────────┐
                  ▼                              ▼
    ┌───────────────────────────┐ ┌────────────────────────────┐
    │        Mode C             │ │          Mode D            │
    │        DEVIATE            │ │         NEGOTIATE          │
    └─────────────┬─────────────┘ └──────────────┬─────────────┘
                  │                              │
                  └──────────────┬───────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │              ProtectedGateTransactionsMixin            │
    │                                                          │
    │                  Command admission                     │
    │                  Adaptation ownership                  │
    │                  Directional readiness                 │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                   GateTransactionsMixin                │
    │                                                          │
    │                     _command()                          │
    │                                                          │
    │             Validate shared command contract           │
    │             Preserve intent and direction              │
    │             Record pending transaction                 │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │             _publish_collaborative_decision()          │
    │                      ROS interface                      │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                   NavigationGoalGate                    │
    │                                                          │
    │               START / WAIT / REPLAN / STOP              │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                 Gate result feedback                    │
    │                                                          │
    │                Producer and version checks              │
    │                Goal and request identity                │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                 Ordered result dispatcher               │
    └────────────────────────────┬─────────────────────────────┘
                                 │
         ┌───────────────────────┼────────────────────────┐
         ▼                       ▼                        ▼
    ┌──────────────────┐ ┌──────────────────┐ ┌──────────────────┐
    │ Initial Nav2     │ │ Directional      │ │ Existing         │
    │ abort handling   │ │ failure policy   │ │ same-goal retry  │
    │                  │ │                  │ │                  │
    │ nav2_retry.py    │ │ mode_d/recovery  │ │ nav2_retry.py    │
    └──────────────────┘ └──────────────────┘ └──────────────────┘
                                 │
                       If result not consumed
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                Negotiated adaptation                   │
    │                                                          │
    │              _on_adaptation_gate_result()              │
    └────────────────────────────┬─────────────────────────────┘
                                 │
                       If result not consumed
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                  Ordinary Gate results                  │
    │                                                          │
    │             super()._on_gate_command_result()            │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                Shared transaction reconciliation        │
    │                                                          │
    │          GOAL_READY / HOLD_CONFIRMED / ACCEPTED           │
    │                 REJECTED / EXPIRED                      │
    └──────────────────────────────────────────────────────────┘

Command contract:
    START
        Request guarded navigation execution.

        Initial navigation:
            No active social scope.
            Direction NONE.

        Mode C:
            Autonomous navigation.
            Direction NONE.

        Mode D:
            Confirmed passage permission.
            Valid LEFT or RIGHT robot-relative direction.
            Mandatory directional readiness.

    WAIT
        Request navigation hold through the Gate.

    REPLAN
        Preserve the existing Gate replanning contract.

    STOP
        Preserve the existing terminal control contract.

    Candidate-based RESUME and non-empty path identifiers
    are not supported by this C/D execution pipeline.

Components:
    GateTransactionsMixin

        _json()
            Decode versioned JSON messages from an expected
            producer.

        _command()
            Validate and publish the shared command contract.

        _on_gate_command_result()
            Reconcile ordinary Gate transactions and social
            hold acknowledgements.

    ProtectedGateTransactionsMixin

        _command()
            Preserve adaptation admission, mandatory directional
            readiness and exact START transaction identity.

        _on_gate_command_result()
            Dispatch Gate results to their existing policy
            owners in the original processing order.

Transaction ownership:
    _control
        Represents the pending shared Gate command.

        Preserves action, request identity, goal identity,
        path context and submission time.

    _nav2_last_start
        Preserves the most recent START transaction context.

        Stores the effective mode, social scope, original
        human direction and effective robot direction.

    _adaptation_start_id
        Preserves the existing adaptation START identity.

    _ready_goals
        Stores public goals reported ready by the Gate.

    gate_ready_goal_id
        Identifies the current public goal readiness.

    pending_stop_hold_request_id
        Identifies the existing social stop transaction.

    nav2_cancel_confirmed
        Represents the existing Gate cancellation confirmation.

        It does not independently establish physical stopping.

Integration:
    nav2_retry.py
        Owns initial and social same-goal retry policies.

    stop_barrier.py
        Owns physical stop evidence and stop barrier evaluation.

    nav2_handoff.py
        Owns guarded navigation handoff.

    mode_d/directional_constraints.py
        Provides mandatory directional readiness checks.

    mode_d/recovery.py
        Provides directional execution recovery decisions.

    adaptation/negotiated_adaptation.py
        Owns adaptation hold transactions.

    supervision/
        Monitors pending transaction deadlines and execution state.

    simple_collaboration_manager.py
        SimpleCDCollaborationManager

        Owns ROS subscriptions, publishers, parameter
        initialization and callback entry points.

Constraints:
    - Preserve exact command and public goal identity.
    - Preserve existing Gate producer and version validation.
    - Preserve existing command admission conditions.
    - Preserve original human and robot directional semantics.
    - Preserve mandatory directional readiness checks.
    - Preserve the original Gate result dispatch priority.
    - Do not accept candidate-based RESUME transactions.
    - Do not interpret START acceptance as physical execution.
    - Do not interpret Gate cancellation as physical stop alone.
    - Do not bypass adaptation transaction ownership.
    - Do not duplicate configuration-specific recovery policies.
    - Preserve the original method override hierarchy.
"""

import json
import time


class GateTransactionsMixin:
    """Provide shared Gate transaction mechanisms."""


    # --------------------------------------------------
    # VERSIONED JSON MESSAGE VALIDATION
    # --------------------------------------------------

    @staticmethod
    def _json(msg, producer):
        """Decode a versioned JSON message from an expected producer."""
        try:
            data = json.loads(msg.data)

            if (
                isinstance(data, dict)
                and data.get("version") == 1
                and data.get("producer") == producer
            ):
                return data

        except (ValueError, TypeError, AttributeError):
            pass

        return None

    # --------------------------------------------------
    # SHARED GATE COMMAND CONTRACT
    # --------------------------------------------------

    def _command(self, action, reason, path_id=""):
        """Build one consistent Gate command contract."""
        action = str(action or "").strip().upper()
        reason = str(reason or "").strip().upper()
        path_id = str(path_id or "").strip()

        if action == "RESUME" or path_id:
            self.get_logger().error(
                "[NAV PIPELINE] Path-based command rejected | "
                f"action={action} | path={path_id}"
            )
            return ""

        if action not in {"START", "WAIT", "REPLAN", "STOP"}:
            return ""

        mode = str(
            getattr(self, "_episode_mode", "") or ""
        ).strip().upper()

        direction = str(
            getattr(self, "_direction", "NONE") or "NONE"
        ).strip().upper()

        if direction not in {"NONE", "LEFT", "RIGHT"}:
            return ""

        gate_intent = str(
            self.confirmed_human_intent or "UNKNOWN"
        ).strip().upper()

        gate_direction = direction

        if action == "START":
            if not self._scope:
                if reason != "INITIAL_NAVIGATION_NO_SOCIAL_CONFLICT":
                    return ""

                gate_intent = "UNKNOWN"
                gate_direction = "NONE"

            elif mode == "C":
                if reason != "AUTONOMOUS_MODE_C_NAV2_HANDOFF":
                    return ""

                gate_intent = "UNKNOWN"
                gate_direction = "NONE"

            elif mode == "D":
                if reason != "CONFIRMED_PASSAGE_NAV2_HANDOFF":
                    return ""

                if direction not in {"LEFT", "RIGHT"}:
                    return ""

                if not (
                    self.confirmed_human_intent == "ALLOW_PASSAGE"
                    and self.dialogue_outcome == "ALLOW_CONFIRMED"
                    and self._permission_applies_to_current_episode()
                ):
                    return ""

                gate_intent = "ALLOW_PASSAGE"
                gate_direction = direction

            else:
                return ""

        request_id = self._publish_collaborative_decision(
            action=action,
            outcome="NAVIGATION_TRANSACTION",
            human_intent=gate_intent,
            directional_constraint=gate_direction,
            path_id="",
            reason=reason,
        )

        if request_id:
            self._control = {
                "action": action,
                "request_id": request_id,
                "goal": self.active_navigation_goal_id,
                "path": "",
                "sent": time.monotonic(),
            }

        return request_id

    def _record_confirmed_social_hold(self, goal_id, request_id):
        """Remember which Gate WAIT was confirmed for this social episode."""
        if not goal_id or not request_id or self._scope is None:
            return

        self._confirmed_social_hold = (
            goal_id,
            self._goal_epoch,
            self._scope,
            request_id,
        )

    def _current_mode_c_hold_id(self):
        """Return the confirmed WAIT ID for the current coordinated N-C stop."""
        hold = self._confirmed_social_hold
        if hold is None or self.pending_terminal_stop is not None:
            return None

        goal_id, goal_epoch, scope, request_id = hold
        if (
            goal_id != self.active_navigation_goal_id
            or goal_epoch != self._goal_epoch
            or scope != self._scope
            or not self.nav2_cancel_confirmed
            or not self.stable_stop_confirmed
        ):
            return None

        if not self._coordination_enabled:
            tx = self._refusal_transaction
            if tx and tx["scope"] == scope and tx["goal"] == goal_id and tx["hold"] == request_id:
                return request_id
            return None

        state = self._mode_coordination.state
        if state is None or state.mode != "N-C":
            return None

        encounter_id = self._current_coordinated_encounter_id()
        if not encounter_id or encounter_id != state.encounter_id:
            return None

        return request_id
    
    # --------------------------------------------------
    # ORDINARY GATE RESULT RECONCILIATION
    # --------------------------------------------------

    def _on_gate_command_result(self, msg):
        """Reconcile exact Gate commands and confirmed social holds."""
        data = self._json(msg, "navigation_goal_gate")

        if data is None:
            return

        goal_id = str(
            data.get("navigation_goal_id") or ""
        ).strip()

        action = str(
            data.get("action") or ""
        ).strip().upper()

        status = str(
            data.get("status") or ""
        ).strip().upper()

        request_id = str(
            data.get("request_id") or ""
        ).strip()

        if (
            action == "GOAL_READY"
            and status == "READY"
            and goal_id
        ):
            self._ready_goals.add(goal_id)

        if goal_id != self.active_navigation_goal_id:
            return

        
        if action == "GOAL_READY" and status == "READY":
            self.gate_ready_goal_id = goal_id
            return

        pending = self._control

        matches_pending = bool(
            pending is not None
            and pending["goal"] == goal_id
            and pending["action"] == action
            and pending["request_id"] == request_id
        )

        # The initial social STOP barrier has its own request ID.
        # A confirmed Gate hold must release the matching local
        # transaction; otherwise direct handoff stays blocked.
        social_hold_confirmed = bool(
            not self._released
            and action == "WAIT"
            and status == "HOLD_CONFIRMED"
            and request_id
            and request_id
                == self.pending_stop_hold_request_id
        )

        if social_hold_confirmed:
            self._record_confirmed_social_hold(goal_id, request_id)
            self.nav2_cancel_confirmed = True

            if matches_pending:
                self._control = None

            self._evaluate_stop_barrier()
            return
        
        if not matches_pending:
            return

        if status in {"REJECTED", "EXPIRED"}:
            self._control = None

            failure = (
                "GATE_"
                + str(
                    data.get("reason") or status
                ).strip().upper()
            )

            if self._nav_phase.startswith("DIRECT_NAV2_"):
                self._fail_direct_nav2_handoff(failure)
                return

            if action in {"WAIT", "REPLAN", "STOP"}:
                self.get_logger().error(
                    "[GOAL GATE] Control rejected | "
                    f"action={action} | reason={failure}"
                )
                return

            self._retry(failure)
            return

        if action == "WAIT":
            if status != "HOLD_CONFIRMED":
                return

            self._control = None
            self.nav2_cancel_confirmed = True

            if self._nav_phase == "DIRECT_NAV2_BLOCKED":
                return

            if self._nav_phase in {
                "DIRECT_NAV2_WAIT_MASK",
                "DIRECT_NAV2_WAIT_STOP",
            }:
                return

            if not self._released:
                self._nav_phase = "HELD"
                self._evaluate_stop_barrier()
                return

            # A released episode must not return to the
            # legacy HELD -> GENERATING pipeline.
            self._nav_phase = "DIRECT_NAV2_BLOCKED"
            return

        if action == "REPLAN":
            if status != "HOLD_CONFIRMED":
                return

            self._control = None
            self.nav2_cancel_confirmed = True

            if self._released:
                self._fail_direct_nav2_handoff(
                    "UNEXPECTED_REPLAN_TRANSACTION"
                )
            else:
                self._nav_phase = "HELD"

            return

        if action == "START":
            if status != "ACCEPTED":
                return

            self._accepted_mode_c_start = None
            encounter_id = pending.get("encounter_id")
            if (
                encounter_id
                and self._nav_phase == "DIRECT_NAV2_START_PENDING"
                and encounter_id == self._current_coordinated_encounter_id()
            ):
                self._accepted_mode_c_start = (
                    goal_id,
                    encounter_id,
                    request_id,
                    self.get_clock().now().nanoseconds,
                )

            self._control = None

            self.initial_start_authorized_goal_id = goal_id
            self._execution_sent_at = time.monotonic()

            if (
                self._nav_phase
                == "DIRECT_NAV2_START_PENDING"
            ):
                self._nav_phase = "DIRECT_NAV2_STARTING"
            else:
                self._nav_phase = "STARTING"

            self.get_logger().info(
                "[NAV2 HANDOFF] START accepted | "
                f"goal={goal_id} | "
                f"request={request_id} | "
                f"encounter={pending.get('encounter_id') or 'unbound'} | "
                "physical_execution_confirmed=False"
            )
            return

        if action == "STOP" and status == "ACCEPTED":
            self._control = None
            return


class ProtectedGateTransactionsMixin:
    """Preserve existing Gate admission and dispatch priority."""


    # --------------------------------------------------
    # PROTECTED GATE COMMAND ADMISSION
    # --------------------------------------------------

    def _command(self, action, reason, path_id=""):
        """Use the shared Gate contract and retain START identity."""
        action = str(action or "").strip().upper()
        reason = str(reason or "").strip().upper()
        path_id = str(path_id or "").strip()

        if action not in {"START", "WAIT", "REPLAN", "STOP"}:
            return ""

        if path_id:
            return ""

        if action == "START":
            if self._adaptation is not None:
                return ""

            if (
                self._scope
                and self._episode_mode == "D"
                and not self._direct_directional_ready()
            ):
                return ""

        request_id = super()._command(
            action,
            reason,
            path_id,
        )

        if request_id and action == "START":
            mode = (
                "INITIAL"
                if not self._scope
                else str(
                    self._episode_mode or ""
                ).strip().upper()
            )

            self._nav2_last_start = {
                "goal": self.active_navigation_goal_id,
                "request_id": request_id,
                "mode": mode,
                "scope": self._scope,
                "robot_direction": (
                    "NONE"
                    if mode in {"INITIAL", "C"}
                    else str(
                        self._direction or "NONE"
                    ).strip().upper()
                ),
                "human_direction": str(
                    self.confirmed_human_direction or "NONE"
                ).strip().upper(),
            }

            self._adaptation_start_id = request_id

        return request_id

    # --------------------------------------------------
    # ORDERED GATE RESULT DISPATCH
    # --------------------------------------------------

    def _on_gate_command_result(self, msg):
        """Reconcile a Gate result with its exact transaction owner."""

        data = self._json(msg, "navigation_goal_gate")

        if data is None:
            return

        goal_id = str(
            data.get("navigation_goal_id") or ""
        ).strip()

        action = str(
            data.get("action") or ""
        ).strip().upper()

        status = str(
            data.get("status") or ""
        ).strip().upper()

        request_id = str(
            data.get("request_id") or ""
        ).strip()

        # --------------------------------------------------
        # GOAL IDENTITY
        # --------------------------------------------------

        if action == "GOAL_READY" and status == "READY" and goal_id:
            self._ready_goals.add(goal_id)

        if goal_id != self.active_navigation_goal_id:
            return

        tx = self._refusal_transaction
        if (tx and tx["goal"] == goal_id and tx["scope"] == self._scope
                and action == "WAIT" and request_id == tx.get("hold") and status == "HOLD_CONFIRMED"):
            self._record_confirmed_social_hold(goal_id, request_id)
            self.nav2_cancel_confirmed = True
            return

        if tx and action == "START" and request_id and tx.get("submitted") == request_id:
            if status in {"EXPIRED", "REJECTED"}:
                self._control = None
                self._nav_phase = "SOCIAL_DENIED"
                tx["failed_path"] = tx.pop("submitted_path", "")
                tx["submitted"] = None
                if tx["recovery_until"] is None:
                    tx["recovery_until"] = time.monotonic() + self.planning_reconciliation_timeout_sec
                return
            if status == "ACCEPTED":
                tx["accepted_ns"] = self.get_clock().now().nanoseconds

        if action == "GOAL_READY" and status == "READY":
            self.gate_ready_goal_id = goal_id
            return

        # --------------------------------------------------
        # TERMINAL TRANSACTION
        # --------------------------------------------------

        terminal = self.pending_terminal_stop

        if (
            terminal is not None
            and terminal["goal_id"] == goal_id
        ):
            if (
                action == "STOP"
                and request_id
                and request_id == terminal["request_id"]
            ):
                self.get_logger().info(
                    "[TERMINAL STOP] Gate result | "
                    f"goal={goal_id} | "
                    f"request={request_id} | "
                    f"status={status}"
                )

            # Only public terminal feedback releases ownership.
            return

        # --------------------------------------------------
        # ORDINARY CONTROL TRANSACTION
        # --------------------------------------------------

        pending = self._control

        matches_pending = bool(
            pending is not None
            and pending["goal"] == goal_id
            and pending["action"] == action
            and pending["request_id"] == request_id
        )

        social_hold_confirmed = bool(
            not self._released
            and action == "WAIT"
            and status == "HOLD_CONFIRMED"
            and request_id
            and request_id == self.pending_stop_hold_request_id
            and (pending is None or matches_pending)
        )

        if social_hold_confirmed:
            self._record_confirmed_social_hold(
                goal_id,
                request_id,
            )

            self.nav2_cancel_confirmed = True

            if matches_pending:
                self._control = None

            self._evaluate_stop_barrier()
            return

        if not matches_pending:
            return

        # --------------------------------------------------
        # CONTROL FAILURE
        # --------------------------------------------------

        if status in {"REJECTED", "EXPIRED"}:
            self._control = None

            failure = "GATE_" + str(
                data.get("reason") or status
            ).strip().upper()

            if self._nav_phase.startswith("DIRECT_NAV2_"):
                self._fail_direct_nav2_handoff(failure)
                return

            if action in {"WAIT", "REPLAN", "STOP"}:
                self.get_logger().error(
                    "[GOAL GATE] Control rejected | "
                    f"action={action} | reason={failure}"
                )
                return

            self._retry(failure)
            return

        # --------------------------------------------------
        # WAIT CONFIRMATION
        # --------------------------------------------------

        if action == "WAIT":
            if status != "HOLD_CONFIRMED":
                return

            self._control = None
            self.nav2_cancel_confirmed = True

            if self._nav_phase in {
                "DIRECT_NAV2_BLOCKED",
                "DIRECT_NAV2_WAIT_MASK",
                "DIRECT_NAV2_WAIT_STOP",
            }:
                return

            if not self._released:
                self._nav_phase = "HELD"
                self._evaluate_stop_barrier()
                return

            self._nav_phase = "DIRECT_NAV2_BLOCKED"
            return

        # --------------------------------------------------
        # REPLAN CONFIRMATION
        # --------------------------------------------------

        if action == "REPLAN":
            if status != "HOLD_CONFIRMED":
                return

            self._control = None
            self.nav2_cancel_confirmed = True

            if self._released:
                self._fail_direct_nav2_handoff(
                    "UNEXPECTED_REPLAN_TRANSACTION"
                )
            else:
                self._nav_phase = "HELD"

            return

        # --------------------------------------------------
        # START CONFIRMATION
        # --------------------------------------------------

        if action == "START":
            if status != "ACCEPTED":
                return

            encounter_id = pending.get("encounter_id")

            direct_start = (
                self._nav_phase == "DIRECT_NAV2_START_PENDING"
            )

            self._accepted_mode_c_start = None

            if (
                direct_start
                and encounter_id
                and self._episode_mode == "C"
            ):
                state = self._mode_coordination.state

                if (
                    state is not None
                    and state.mode == "N-C"
                    and encounter_id
                        == self._current_coordinated_encounter_id()
                ):
                    self._accepted_mode_c_start = (
                        goal_id,
                        encounter_id,
                        request_id,
                        self.get_clock().now().nanoseconds,
                    )

            self._control = None
            self.initial_start_authorized_goal_id = goal_id
            self._execution_sent_at = time.monotonic()

            self._nav_phase = (
                "DIRECT_NAV2_STARTING"
                if direct_start
                else "STARTING"
            )

            self.get_logger().info(
                "[NAV2 HANDOFF] START accepted | "
                f"goal={goal_id} | "
                f"request={request_id} | "
                f"encounter={encounter_id or 'unbound'} | "
                "physical_execution_confirmed=False"
            )

            return

        # --------------------------------------------------
        # ORDINARY STOP ACKNOWLEDGEMENT
        # --------------------------------------------------

        if action == "STOP" and status == "ACCEPTED":
            self._control = None
            return
        