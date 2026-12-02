"""Shared Nav2 retry and failure policies for configurations N-C and N-D.

Purpose:
    Centralize existing same-goal navigation retry mechanisms.

    Preserve the original public navigation goal and the
    applicable social resolution context.

    Separate technical navigation recovery from negotiated
    adaptation and explicit human refusal.

    Preserve the existing retry budget and transaction
    ownership rules.

Workflow:
    Receive navigation failure feedback through the shared
    Gate result dispatcher.

    Identify the original START transaction using its goal,
    request identity and social scope.

    Delegate directional execution failures to the existing
    Mode-D recovery policy.

    Reserve an eligible same-goal retry transaction.

    Request and confirm the existing navigation hold.

    Reuse the shared physical stop and navigation admission
    conditions before continuing the existing retry policy.

Flow:
    ┌──────────────────────────────────────────────────────────┐
    │                   Navigation failure                    │
    │                                                          │
    │                 NavigationGoalGate feedback             │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                 gate_transactions.py                    │
    │                  Ordered result dispatch                │
    └────────────────────────────┬─────────────────────────────┘
                                 │
         ┌───────────────────────┼───────────────────────┐
         ▼                       ▼                       ▼
    ┌──────────────────┐ ┌──────────────────┐ ┌──────────────────┐
    │ Initial Nav2     │ │ Directional      │ │ Social Nav2      │
    │ abort            │ │ execution failure│ │ abort            │
    │                  │ │                  │ │                  │
    │ Initial retry    │ │ mode_d/recovery  │ │ Social retry     │
    └─────────┬────────┘ └──────────────────┘ └─────────┬────────┘
              │                                         │
              └────────────────────┬────────────────────┘
                                   ▼
    ┌──────────────────────────────────────────────────────────┐
    │                 Same-goal retry admission               │
    │                                                          │
    │                 Match original START                    │
    │                 Preserve goal identity                  │
    │                 Preserve retry budget                   │
    │                 Validate applicable context             │
    └────────────────────────────┬─────────────────────────────┘
                                 │
                  ┌──────────────┴───────────────┐
                  ▼                              ▼
    ┌───────────────────────────┐ ┌────────────────────────────┐
    │     Retry unavailable     │ │       Retry admitted       │
    │                           │ │                            │
    │ Preserve existing outcome │ │ Reserve retry transaction  │
    └───────────────────────────┘ └──────────────┬─────────────┘
                                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                 Existing Gate WAIT                      │
    │                                                          │
    │               Preserve exact request identity           │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │              Same-goal WAIT acknowledgment              │
    │                                                          │
    │                 Match the owned request                 │
    │                 Preserve cancellation evidence          │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                  Retry supervision                      │
    │                                                          │
    │            _watch_initial_nav2_retry()                 │
    │            _watch_social_nav2_retry()                  │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                 Existing execution guards              │
    │                                                          │
    │                 Goal and scope validation                │
    │                 Confirmed navigation hold               │
    │                 Fresh physical stop evidence            │
    │                 Applicable social permission            │
    └────────────────────────────┬─────────────────────────────┘
                                 │
                  ┌──────────────┴───────────────┐
                  ▼                              ▼
    ┌───────────────────────────┐ ┌────────────────────────────┐
    │      Guard unavailable    │ │       Guards satisfied     │
    │                           │ │                            │
    │ Defer or invalidate retry │ │   Existing retry policy    │
    └───────────────────────────┘ └──────────────┬─────────────┘
                                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │               Preserve original destination             │
    │                                                          │
    │                  Existing execution path                │
    │                  No new public goal                     │
    └──────────────────────────────────────────────────────────┘

Handoff failure flow:
    ┌──────────────────────────────────────────────────────────┐
    │                  Direct handoff failure                 │
    │                                                          │
    │              ProtectedNav2RetryMixin                     │
    └────────────────────────────┬─────────────────────────────┘
                                 │
                  ┌──────────────┴───────────────┐
                  ▼                              ▼
    ┌───────────────────────────┐ ┌────────────────────────────┐
    │          Mode D           │ │       Other contexts       │
    │                           │ │                            │
    │ Existing directional      │ │ Delegate through super()   │
    │ recovery policy           │ │                            │
    └───────────────────────────┘ └──────────────┬─────────────┘
                                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                     Nav2RetryMixin                     │
    │                                                          │
    │               Existing blocked handoff policy          │
    │               Preserve human preference                │
    │               Preserve navigation hold                 │
    └──────────────────────────────────────────────────────────┘

Components:
    Nav2RetryMixin

        _retry()
            Apply the existing direct navigation retry entry
            policy without restoring legacy candidate execution.

        _fail_direct_nav2_handoff()
            Apply the original blocked handoff policy.

        _block_direct_handoff()
            Preserve the existing explicit hold mechanism.

        _on_initial_nav2_abort_result()
            Process the existing initial-navigation retry
            admission policy.

        _on_social_nav2_retry_result()
            Reconcile existing same-goal WAIT results and
            process eligible social navigation aborts.

        _watch_initial_nav2_retry()
            Supervise the existing initial-navigation retry.

        _watch_social_nav2_retry()
            Supervise the existing social same-goal retry.

    ProtectedNav2RetryMixin

        _fail_direct_nav2_handoff()
            Preserve adaptation ownership and the existing
            directional recovery override.

        _block_direct_handoff()
            Preserve directional recovery instead of replacing
            it with an unrelated autonomous policy.

Transaction ownership:
    _nav2_same_goal_retry
        Represents the current same-goal retry transaction.

    _nav2_retried_goals
        Preserves the existing per-goal retry budget.

    _nav2_last_start
        Identifies the original START transaction.

    _control
        Represents the pending Gate command.

    _nav_phase
        Represents the existing navigation execution phase.

    The retry transaction does not replace the canonical
    collaboration FSM or the effective navigation mode.

Integration:
    gate_transactions.py
        Provides command publication and ordered Gate result
        dispatch.

    stop_barrier.py
        Provides shared physical stop evidence.

    nav2_handoff.py
        Provides guarded navigation release and handoff.

    mode_d/recovery.py
        Owns directional execution failure decisions.

    mode_d/directional_retry.py
        Owns bounded directional constraint recovery.

    adaptation/
        Owns configuration adaptation decisions.

    supervision/
        Owns timer scheduling and transaction dispatch priority.

    simple_collaboration_manager.py
        SimpleCDCollaborationManager

        Owns ROS interfaces and the integration of the ordered
        policy mixins.

Constraints:
    - Preserve the original public navigation goal.
    - Preserve exact START and WAIT transaction identity.
    - Preserve existing retry admission conditions.
    - Preserve the original per-goal retry budget.
    - Preserve applicable directional permission.
    - Do not create human consent from navigation failure.
    - Do not replace explicit refusal with a retry.
    - Preserve physical stop and Gate confirmation conditions.
    - Preserve active adaptation ownership.
    - Preserve the original result and timer dispatch priority.
    - Do not restore legacy candidate trajectory execution.
    - Preserve the original method override hierarchy.
"""

import time


class Nav2RetryMixin:
    """Provide shared Nav2 failure and retry policies."""


    # --------------------------------------------------
    # RETRY
    # --------------------------------------------------

    def _retry(self, reason):
        """Keep direct-navigation failures held without entering BACKOFF."""
        self._candidate = None
        self._validation = None
        self._candidate_direction = ""
        self._candidate_scope = None
        self._early_validations.clear()

        if (
            self.pending_terminal_stop is not None
            or not self.active_navigation_goal_id
        ):
            return False

        if not self._released:
            # An unresolved social interaction retains
            # the navigation hold.
            self.get_logger().warning(
                "[NAV PIPELINE] Retry deferred | "
                f"reason={reason} | released=False"
            )
            return False

        self._fail_direct_nav2_handoff(
            "RETRY_REQUESTED_" + str(reason or "UNKNOWN")
        )

        return False

    # --------------------------------------------------
    # FAIL DIRECT NAV2 HANDOFF
    # --------------------------------------------------

    def _fail_direct_nav2_handoff(self, reason):
        """Block direct navigation without changing human permission."""
        reason = str(
            reason or "UNKNOWN_HANDOFF_FAILURE"
        ).strip().upper()

        previous_phase = str(
            self._nav_phase or ""
        )

        self._nav_phase = "DIRECT_NAV2_BLOCKED"

        self.get_logger().error(
            "[DIRECT NAV2] Handoff blocked | "
            f"goal={self.active_navigation_goal_id} | "
            f"direction={self._direction} | "
            f"reason={reason} | "
            "automatic_direction_fallback=False | "
            "legacy_path_fallback=False"
        )

        # A previously submitted START may still have reached
        # the Gate. Issue WAIT rather than assuming it failed.
        #
        # Preserve a currently outstanding WAIT transaction:
        # it is already the request that should stop Nav2.
        pending = self._control

        if (
            pending is not None
            and pending.get("action") == "WAIT"
        ):
            return

        if (
            not self.active_navigation_goal_id
            or self.pending_terminal_stop is not None
        ):
            return

        # Replace a pending START transaction with a newer
        # WAIT command. The Gate owns internal cancellation.
        if previous_phase in {
            "DIRECT_NAV2_START_PENDING",
            "DIRECT_NAV2_STARTING",
            "NAVIGATING",
        }:
            try:
                self._command(
                    "WAIT",
                    "DIRECT_NAV2_HANDOFF_BLOCKED_" + reason,
                    path_id="",
                )

            except RuntimeError as exc:
                self.get_logger().error(
                    "[DIRECT NAV2] WAIT publication failed | "
                    f"error={exc}"
                )

    # --------------------------------------------------
    # BLOCK DIRECT HANDOFF
    # --------------------------------------------------

    def _block_direct_handoff(self, reason):
        """Request a Gate hold without changing the authorized direction."""
        if self._nav_phase == "DIRECT_NAV2_BLOCKED":
            return

        self.get_logger().error(
            "[DIRECT NAV2] Hold required | "
            f"reason={reason} | "
            f"direction={self._direction}"
        )

        self._nav_phase = "DIRECT_NAV2_BLOCKED"

        # A pending START may already have reached the Gate.
        # Request WAIT instead of assuming that navigation stopped.
        self._control = None

        if (
            self.active_navigation_goal_id
            and self.pending_terminal_stop is None
        ):
            self._command(
                "WAIT",
                reason,
                path_id="",
            )

    # --------------------------------------------------
    # INITIAL NAV2 ABORT RESULT
    # --------------------------------------------------

    def _on_initial_nav2_abort_result(self, data):
        """Process the existing initial Nav2 abort policy."""
        goal_id = str(data.get('navigation_goal_id') or '').strip()
        request_id = str(data.get('request_id') or '').strip()
        last_start = getattr(self, '_nav2_last_start', None)
        initial_abort = bool(str(data.get('action') or '').upper() == 'START' and str(data.get('status') or '').upper() == 'EXECUTION_FAILED' and (str(data.get('reason') or '').upper() == 'NAV2_ABORT_RETRY_AVAILABLE') and isinstance(last_start, dict) and (last_start.get('mode') == 'INITIAL') and (last_start.get('goal') == goal_id) and (last_start.get('request_id') == request_id) and (last_start.get('scope') is None) and (self._scope is None) and goal_id and (goal_id == self.active_navigation_goal_id) and (self.active_navigation_goal_pose is not None) and (self.pending_terminal_stop is None))
        if not initial_abort:
            return False
        used = getattr(self, '_nav2_retried_goals', None)
        if used is None:
            self._nav2_retried_goals = set()
            used = self._nav2_retried_goals
        if goal_id in used:
            return True
        if getattr(self, '_nav2_same_goal_retry', None) is not None:
            return True
        used.add(goal_id)
        now = time.monotonic()
        self._nav2_same_goal_retry = {'goal': goal_id, 'scope': None, 'mode': 'INITIAL', 'human_direction': 'NONE', 'robot_direction': 'NONE', 'wait_id': '', 'held': False, 'last_sent_at': now, 'started_at': now}
        self._control = None
        hold_id = self._command('WAIT', 'NAV2_SAME_GOAL_RETRY_HOLD')
        self._nav2_same_goal_retry['wait_id'] = hold_id or ''
        self.get_logger().warning(f'[NAV2 INITIAL RETRY] First internal abort | goal={goal_id} | public_goal_retained=True | new_dialogue=False | speech=False')
        return True


    # --------------------------------------------------
    # SOCIAL SAME-GOAL RETRY RESULTS
    # --------------------------------------------------

    def _on_social_nav2_retry_result(self, goal_id, action, status, reason, request_id):
        """Process existing same-goal retry results and eligible social aborts."""
        retry = getattr(self, '_nav2_same_goal_retry', None)
        if retry is not None:
            if retry['goal'] != goal_id or retry['scope'] != self._scope or self.pending_terminal_stop is not None:
                self._nav2_same_goal_retry = None
                retry = None
        if retry is not None and action == 'WAIT' and (request_id == retry['wait_id']):
            if status == 'HOLD_CONFIRMED':
                retry['held'] = True
                self.nav2_cancel_confirmed = True
                pending = self._control
                if pending is not None and pending['action'] == 'WAIT' and (pending['request_id'] == request_id):
                    self._control = None
                self.get_logger().info(f'[NAV2 SAME-GOAL RETRY] Hold confirmed | goal={goal_id} | new_dialogue=False')
            elif status in {'REJECTED', 'EXPIRED'}:
                retry['wait_id'] = ''
                retry['held'] = False
                pending = self._control
                if pending is not None and pending['request_id'] == request_id:
                    self._control = None
                self.get_logger().warning(f'[NAV2 SAME-GOAL RETRY] Hold rejected | goal={goal_id} | status={status}')
            return True
        last_start = getattr(self, '_nav2_last_start', None)
        exact_start = bool(isinstance(last_start, dict) and last_start['goal'] == goal_id and (last_start['request_id'] == request_id) and (last_start['scope'] == self._scope))
        if action == 'START' and status == 'EXECUTION_FAILED' and (reason == 'NAV2_ABORT_RETRY_AVAILABLE') and exact_start:
            if retry is not None:
                return True
            if not self._scope or self.pending_terminal_stop is not None or (not self.active_navigation_goal_id) or (self.active_navigation_goal_pose is None) or self._denied_scope or (self.dialogue_outcome == 'DENY_CONFIRMED'):
                return True
            mode = last_start['mode']
            if mode not in {'C', 'D'}:
                return True
            human_direction = last_start['human_direction']
            if mode == 'D':
                if human_direction not in {'LEFT', 'RIGHT'} or not self._permission_applies_to_current_episode():
                    self.get_logger().warning('[NAV2 SAME-GOAL RETRY] Directional permission no longer valid.')
                    return True
            retried_goals = getattr(self, '_nav2_retried_goals', None)
            if retried_goals is None:
                self._nav2_retried_goals = set()
                retried_goals = self._nav2_retried_goals
            if goal_id in retried_goals:
                return True
            retried_goals.add(goal_id)
            now = time.monotonic()
            self._nav2_same_goal_retry = {'goal': goal_id, 'scope': self._scope, 'mode': mode, 'human_direction': human_direction, 'robot_direction': last_start['robot_direction'], 'wait_id': '', 'held': False, 'last_sent_at': 0.0, 'started_at': now}
            self._control = None
            self.get_logger().warning(f'[NAV2 SAME-GOAL RETRY] First Nav2 abort | goal={goal_id} | mode={mode} | original_destination_retained=True | new_dialogue=False | retry_budget=1')
            wait_id = self._command('WAIT', 'NAV2_SAME_GOAL_RETRY_HOLD')
            retry = self._nav2_same_goal_retry
            retry['wait_id'] = wait_id or ''
            retry['last_sent_at'] = time.monotonic()
            return True
        return False


    # --------------------------------------------------
    # INITIAL NAV2 RETRY SUPERVISION
    # --------------------------------------------------

    def _watch_initial_nav2_retry(self):
        """Supervise the existing initial-navigation retry transaction."""
        retry = getattr(self, '_nav2_same_goal_retry', None)
        if retry is None or retry.get('mode') != 'INITIAL':
            return False
        now = time.monotonic()
        goal_id = retry['goal']
        if goal_id != self.active_navigation_goal_id or self._scope is not None or self.pending_terminal_stop is not None or (self.active_navigation_goal_pose is None):
            self._nav2_same_goal_retry = None
            return True
        if not retry['held']:
            if self._control is not None:
                return True
            if now - retry['last_sent_at'] >= 5.0:
                retry['wait_id'] = self._command('WAIT', 'NAV2_SAME_GOAL_RETRY_HOLD') or ''
                retry['last_sent_at'] = now
            return True
        if not self.nav2_cancel_confirmed or not self._stopped() or self._control is not None or (self.gate_ready_goal_id != goal_id):
            return True
        request_id = self._publish_collaborative_decision(action='START', outcome='NAVIGATION_TRANSACTION', human_intent='UNKNOWN', directional_constraint='NONE', path_id='', reason='AUTONOMOUS_MODE_C_NAV2_HANDOFF')
        if not request_id:
            return True
        self._control = {'action': 'START', 'request_id': request_id, 'goal': goal_id, 'path': '', 'sent': now}
        self._nav2_last_start = {'goal': goal_id, 'request_id': request_id, 'mode': 'C', 'scope': None, 'robot_direction': 'NONE', 'human_direction': 'NONE'}
        self._adaptation_start_id = request_id
        self._nav_phase = 'DIRECT_NAV2_START_PENDING'
        self._execution_sent_at = now
        self._nav2_same_goal_retry = None
        self.get_logger().info(f'[NAV2 INITIAL RETRY] Fresh internal START requested | goal={goal_id} | public_goal_unchanged=True | human_dialogue=False')
        return True


    # --------------------------------------------------
    # SOCIAL NAV2 RETRY SUPERVISION
    # --------------------------------------------------

    def _watch_social_nav2_retry(self, now):
        """Supervise the existing social same-goal retry transaction."""
        retry = getattr(self, '_nav2_same_goal_retry', None)
        if retry is not None:
            goal_id = retry['goal']
            if goal_id != self.active_navigation_goal_id or retry['scope'] != self._scope or self.pending_terminal_stop is not None:
                self._nav2_same_goal_retry = None
                return True
            if self._denied_scope or self.dialogue_outcome == 'DENY_CONFIRMED':
                self._nav2_same_goal_retry = None
                return True
            if not retry['held']:
                if self._control is not None:
                    return True
                if now - retry['last_sent_at'] >= 5.0:
                    retry['wait_id'] = self._command('WAIT', 'NAV2_SAME_GOAL_RETRY_HOLD') or ''
                    retry['last_sent_at'] = now
                return True
            if not self.nav2_cancel_confirmed or not self._stopped() or self._control is not None:
                return True
            mode = str(retry['mode'] or '').strip().upper()
            if mode == 'C':
                release_direction = 'NONE'
            elif mode == 'D':
                if not self._permission_applies_to_current_episode():
                    self._nav2_same_goal_retry = None
                    return True
                release_direction = retry['human_direction']
                if release_direction not in {'LEFT', 'RIGHT'}:
                    self._nav2_same_goal_retry = None
                    return True
            else:
                self._nav2_same_goal_retry = None
                return True
            self._released = False
            self._nav_phase = 'HELD'
            if mode == 'D':
                self._released = True
                self._nav_phase = 'DIRECT_NAV2_WAIT_MASK'
                released = self._try_direct_nav2_handoff()
            else:
                released = self._release_navigation(release_direction)
            if released or self._adaptation is not None:
                self._nav2_same_goal_retry = None
            return True
        return False



class ProtectedNav2RetryMixin:
    """Preserve adaptation and directional recovery overrides."""


    # --------------------------------------------------
    # PROTECTED FAIL DIRECT NAV2 HANDOFF
    # --------------------------------------------------

    def _fail_direct_nav2_handoff(self, reason):
        """Route a D handoff failure through bounded recovery."""
        if self._adaptation is not None:
            return

        if self._episode_mode == "D":
            self._drive_directional_attempts(reason)
            return

        return super()._fail_direct_nav2_handoff(reason)

    # --------------------------------------------------
    # PROTECTED BLOCK DIRECT HANDOFF
    # --------------------------------------------------

    def _block_direct_handoff(self, reason):
        """Preserve D recovery instead of an indefinite blocked phase."""
        if self._episode_mode == "D":
            self._drive_directional_attempts(reason)
            return

        return super()._block_direct_handoff(reason)
