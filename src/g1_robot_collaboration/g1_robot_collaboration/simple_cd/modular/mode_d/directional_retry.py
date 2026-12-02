"""Manage bounded directional recovery policies for configuration N-D.

Purpose:
    Preserve the negotiated directional preference when a directional
    constraint cannot be installed or maintained.

    Coordinate the existing directional attempt lifecycle without
    replacing the shared navigation execution mechanisms.

Workflow:
    Directional recovery is scoped to the public navigation goal,
    social episode and negotiated robot-relative direction.

    Each installation attempt has its own transaction identity.
    Failed attempts are handled through the existing hold,
    revocation and recovery conditions.

    Exhausted directional attempts are delegated to the adaptation
    policy rather than silently selecting autonomous navigation.

Flow:
    ┌──────────────────────────────────────────────────────────┐
    │              Directional constraint unavailable          │
    │                  supervision/watchdogs.py               │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │              _drive_directional_attempts()              │
    │                                                          │
    │              Validate recovery context                   │
    │              Preserve transaction identity              │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                  Physical stop barrier                  │
    │                      execution/                         │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                        PREPARE                           │
    │               Directional request preparation            │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                        INSTALL                           │
    │                  Monitor current attempt                 │
    └────────────────────────────┬─────────────────────────────┘
                                 │
                  ┌──────────────┴───────────────┐
                  ▼                              ▼
    ┌───────────────────────────┐ ┌────────────────────────────┐
    │     Constraint ready      │ │     Installation failed    │
    │                           │ │       or timed out         │
    │     Return readiness      │ │                            │
    └─────────────┬─────────────┘ └──────────────┬─────────────┘
                  │                              ▼
                  │               ┌────────────────────────────┐
                  │               │ Evaluate remaining budget  │
                  │               └──────────────┬─────────────┘
                  │                              │
                  │              ┌───────────────┴────────────┐
                  │              ▼                            ▼
                  │   ┌─────────────────────┐    ┌─────────────────────┐
                  │   │  Budget available   │    │  Budget exhausted   │
                  │   │                     │    │                     │
                  │   │        CLEAR        │    │  AWAIT_C_DECISION   │
                  │   └──────────┬──────────┘    └──────────┬──────────┘
                  │              ▼                          ▼
                  │   ┌─────────────────────┐    ┌─────────────────────┐
                  │   │ Confirm revocation  │    │     adaptation/     │
                  │   │ of previous request │    │                     │
                  │   └──────────┬──────────┘    │ Adaptation decision │
                  │              │               └─────────────────────┘
                  │              └───────► PREPARE
                  ▼
    ┌──────────────────────────────────────────────────────────┐
    │                 Shared execution guards                 │
    │                  execution/nav2_handoff.py              │
    └──────────────────────────────────────────────────────────┘

Internal recovery phases:
    PREPARE
        Prepare the next directional installation transaction.

    INSTALL
        Monitor the currently owned installation attempt.

    CLEAR
        Confirm revocation of the previous directional constraint.

    AWAIT_C_DECISION
        Delegate the exhausted directional recovery outcome
        to the adaptation policy.

Components:
    _fresh_reinstall_request()
        Preserves the existing request reconstruction mechanism.

    _drive_directional_attempts()
        Coordinates the bounded directional recovery state machine.

Integration:
    directional_constraints.py
        Provides directional request preparation, identity checks
        and constraint readiness predicates.

    directional_confirmation.py
        Provides the confirmed directional context.

    supervision/watchdogs.py
        Detects missing or unavailable directional constraints.

    recovery.py
        Handles exhausted negotiated resolution outcomes.

    adaptation/
        Owns adaptation decisions and configuration transitions.

    execution/
        Provides shared navigation hold and execution mechanisms.

Constraints:
    - Preserve the original negotiated directional preference.
    - Preserve the existing directional attempt budget.
    - Preserve exact request identity and ownership.
    - Preserve physical stop and revocation confirmation checks.
    - Do not overwrite an unresolved constraint transaction.
    - Do not silently fall back from Mode D to Mode C.
    - Directional recovery does not authorize physical motion.
    - Preserve the original public navigation goal.
"""

import copy
import time
import uuid


class DirectionalRetryMixin:
    """Preserve the existing bounded directional recovery policy."""

    # --------------------------------------------------
    # DIRECTIONAL REQUEST RENEWAL
    # --------------------------------------------------

    def _fresh_reinstall_request(self, previous):
        """
        Create a fresh INSTALL for the same authorized person.

        A retry does not copy permission to a new identity.
        New geometry is still required by the mask node.
        """
        request = copy.deepcopy(previous)
        request.request_id = "DIR_" + uuid.uuid4().hex
        request.action = "INSTALL"
        request.header.stamp = self.get_clock().now().to_msg()
        return request

    # --------------------------------------------------
    # BOUNDED DIRECTIONAL RECOVERY POLICY
    # --------------------------------------------------

    def _drive_directional_attempts(self, reason):
        """
        Two attempts maximum to obtain a directional mask.

        An existing published INSTALL counts as attempt 1.
        Every additional INSTALL uses a new request_id.

        Preparation/publication failures are tracked separately
        and cannot create an infinite retry loop.

        No automatic Mode-C fallback:
        after two failures, start the adaptation question.

        No Nav2 START without a validated directional mask.
        """
        if self._adaptation is not None:
            return False

        if (
            str(self._episode_mode).upper() != "D"
            or not self._scope
            or not self.active_navigation_goal_id
            or self.pending_terminal_stop is not None
        ):
            return False

        direction = str(
            self._direction or "NONE"
        ).strip().upper()

        if direction not in {"LEFT", "RIGHT"}:
            return False

        now = time.monotonic()

        key = (
            self.active_navigation_goal_id,
            self._scope,
            direction,
        )

        request = getattr(
            self, "_directional_request", None
        )

        tx = self._directional_attempt_state

        if not isinstance(tx, dict) or tx.get("key") != key:
            existing_install = bool(
                request is not None
                and str(request.action).upper() == "INSTALL"
                and request.navigation_goal_id
                    == self.active_navigation_goal_id
                and str(
                    request.directional_constraint
                ).upper() == direction
            )

            tx = {
                "key": key,
                "count": 1 if existing_install else 0,
                "phase": (
                    "INSTALL"
                    if existing_install
                    else "PREPARE"
                ),
                "started": now,
                "request_id": (
                    str(request.request_id)
                    if existing_install
                    else ""
                ),
                "old": None,
                "revoke_sent": False,
                "prepare_failures": 0,
            }

            self._directional_attempt_state = tx

        if tx["phase"] == "AWAIT_C_DECISION":
            return False

        if self._direct_directional_ready():
            self._directional_attempt_state = None
            return True

        # Physical hold is mandatory before changing masks.
        if (
            not self.nav2_cancel_confirmed
            or not self._stopped()
        ):
            if self._control is None:
                self._command(
                    "WAIT",
                    "DIRECTIONAL_INSTALL_HOLD",
                )

            self._nav_phase = "DIRECT_NAV2_WAIT_MASK"
            return False

        if self._control is not None:
            return False

        def begin_adaptation():
            tx["phase"] = "AWAIT_C_DECISION"

            self.get_logger().warning(
                "[MODE D MASK] Two attempts exhausted | "
                f"goal={self.active_navigation_goal_id} | "
                f"published_installs={tx['count']} | "
                f"preparation_failures="
                f"{tx['prepare_failures']} | "
                "next=ASK_MODE_C_PERMISSION"
            )

            self._start_adaptation(
                "TWO_DIRECTIONAL_INSTALLATIONS_FAILED"
            )

            return False

        def prepare_and_publish():
            current = getattr(
                self, "_directional_request", None
            )

            if current is not None:
                # Never overwrite an unrevoked request.
                return False

            publisher = getattr(
                self, "directional_constraint_pub", None
            )

            new_request = None

            if publisher is not None:
                new_request = (
                    self._prepare_directional_mask_request(
                        direction
                    )
                )

            if new_request is None:
                tx["prepare_failures"] += 1
                tx["started"] = now

                self.get_logger().warning(
                    "[MODE D MASK] INSTALL preparation failed | "
                    f"attempt={tx['count'] + 1}/2 | "
                    f"reason={reason}"
                )

                if (
                    tx["count"] + tx["prepare_failures"]
                    >= 2
                ):
                    return begin_adaptation()

                tx["phase"] = "PREPARE"
                return False

            if str(new_request.action).upper() != "INSTALL":
                tx["prepare_failures"] += 1

                if (
                    tx["count"] + tx["prepare_failures"]
                    >= 2
                ):
                    return begin_adaptation()

                tx["started"] = now
                return False

            # Count a submission attempt exactly once.
            # A publish exception is not recorded as success.
            try:
                publisher.publish(new_request)

            except Exception as exc:
                tx["prepare_failures"] += 1
                tx["started"] = now

                self.get_logger().error(
                    "[MODE D MASK] INSTALL publish failed | "
                    f"error={exc}"
                )

                if (
                    tx["count"] + tx["prepare_failures"]
                    >= 2
                ):
                    return begin_adaptation()

                tx["phase"] = "PREPARE"
                return False

            tx["count"] += 1
            tx["phase"] = "INSTALL"
            tx["started"] = now
            tx["request_id"] = str(new_request.request_id)

            self._directional_request = new_request
            self._directional_status = None
            self._directional_last_renewal_at = now

            self.get_logger().info(
                "[MODE D MASK] INSTALL published | "
                f"attempt={tx['count']}/2 | "
                f"request={new_request.request_id}"
            )

            return False

        # ----------------------------------------------
        # PREPARE NEXT INSTALL
        # ----------------------------------------------
        if tx["phase"] == "PREPARE":
            if now - tx["started"] < 1.0:
                return False

            return prepare_and_publish()

        # ----------------------------------------------
        # REVOKE FAILED ATTEMPT 1
        # ----------------------------------------------
        if tx["phase"] == "CLEAR":
            old = tx.get("old")

            if old is not None:
                if not tx["revoke_sent"]:
                    publisher = getattr(
                        self,
                        "directional_constraint_pub",
                        None,
                    )

                    if publisher is None:
                        return False

                    revoke = copy.deepcopy(old)
                    revoke.action = "REVOKE"
                    revoke.header.stamp = (
                        self.get_clock().now().to_msg()
                    )

                    try:
                        publisher.publish(revoke)
                    except Exception as exc:
                        self.get_logger().error(
                            "[MODE D MASK] REVOKE failed | "
                            f"error={exc}"
                        )
                        return False

                    tx["revoke_sent"] = True
                    tx["started"] = now
                    return False

                status = self._directional_status

                fields = (
                    "request_id",
                    "navigation_goal_id",
                    "interaction_id",
                    "person_id",
                    "tracking_session_id",
                    "identity_generation",
                    "directional_constraint",
                )

                exact = bool(
                    status is not None
                    and all(
                        getattr(status, field) ==
                        getattr(old, field)
                        for field in fields
                    )
                )

                revoked = bool(
                    exact
                    and str(status.state).upper()
                        == "REVOKED"
                    and (
                        str(status.reason).upper()
                        == "NO_DIRECTIONAL_MASK_WAS_PUBLISHED"
                        or (
                            status.global_costmap_confirmed
                            and status.local_costmap_confirmed
                        )
                    )
                )

                if not revoked:
                    if now - tx["started"] >= 2.0:
                        tx["revoke_sent"] = False
                    return False

            self._directional_request = None
            self._directional_status = None

            tx["old"] = None
            tx["revoke_sent"] = False
            tx["phase"] = "PREPARE"
            tx["started"] = now - 1.0

            return prepare_and_publish()

        # ----------------------------------------------
        # MONITOR CURRENT INSTALL
        # ----------------------------------------------
        if tx["phase"] != "INSTALL":
            return False

        request = self._directional_request

        if request is None:
            tx["phase"] = "PREPARE"
            tx["started"] = now - 1.0
            return False

        if str(request.request_id) != tx["request_id"]:
            # Another transaction must not silently
            # consume this attempt's budget.
            return False

        status = self._directional_status

        exact_status = bool(
            status is not None
            and str(status.request_id)
                == tx["request_id"]
        )

        failed = bool(
            exact_status
            and str(status.state).upper() in {
                "FAILED",
                "REVOKED",
                "INACTIVE",
            }
        )

        timed_out = (
            now - tx["started"] >= 5.0
        )

        if not failed and not timed_out:
            return False

        if tx["count"] >= 2:
            return begin_adaptation()

        # Revoke the first failed mask before installing
        # another one with a new request_id.
        tx["old"] = copy.deepcopy(request)
        tx["phase"] = "CLEAR"
        tx["started"] = now
        tx["revoke_sent"] = False

        return False
