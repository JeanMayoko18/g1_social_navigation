"""Disabled legacy trajectory interfaces for configurations N-C and N-D.

Purpose:
    Preserve compatibility with inherited collaboration interfaces
    without restoring the legacy candidate trajectory pipeline.

    Keep direct Nav2 navigation independent from external
    candidate generation, trajectory validation and FollowPath
    execution transactions.

    Centralize intentionally disabled interfaces instead of
    duplicating them across configuration-specific policies.

Workflow:
    Legacy trajectory requests and callbacks may still originate
    from inherited collaboration interfaces.

    Generation and execution requests are rejected.

    Candidate trajectories, generation results and validation
    results are ignored by the current direct-navigation policy.

    The inherited social replanning entry point remains disabled.

Flow:
    ┌──────────────────────────────────────────────────────────┐
    │              Inherited collaboration interfaces         │
    │                                                          │
    │              Legacy trajectory-related events           │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                 LegacyInterfacesMixin                   │
    │                  Compatibility layer                    │
    └────────────────────────────┬─────────────────────────────┘
                                 │
         ┌───────────────────────┼───────────────────────┐
         ▼                       ▼                       ▼
    ┌──────────────────┐ ┌──────────────────┐ ┌──────────────────┐
    │    Generation    │ │    Validation    │ │    Execution     │
    │                  │ │                  │ │                  │
    │ _generate()      │ │ Candidate events │ │ Legacy RESUME    │
    │                  │ │ Validation events│ │ FollowPath       │
    └─────────┬────────┘ └─────────┬────────┘ └─────────┬────────┘
              ▼                    ▼                    ▼
    ┌──────────────────┐ ┌──────────────────┐ ┌──────────────────┐
    │     Rejected     │ │     Ignored      │ │     Rejected     │
    │                  │ │                  │ │                  │
    │   Return False   │ │      Return      │ │   Return False   │
    └─────────┬────────┘ └─────────┬────────┘ └─────────┬────────┘
              │                    │                    │
              └────────────────────┼────────────────────┘
                                   ▼
    ┌──────────────────────────────────────────────────────────┐
    │                No legacy execution authorization        │
    │                                                          │
    │                No candidate-based navigation           │
    │                No external FollowPath handoff           │
    └──────────────────────────────────────────────────────────┘

Direct-navigation architecture:
    ┌──────────────────────────────────────────────────────────┐
    │                  Social resolution                    │
    └────────────────────────────┬─────────────────────────────┘
                                 │
                  ┌──────────────┴───────────────┐
                  ▼                              ▼
    ┌───────────────────────────┐ ┌────────────────────────────┐
    │          Mode C           │ │          Mode D            │
    │          DEVIATE          │ │         NEGOTIATE          │
    └─────────────┬─────────────┘ └──────────────┬─────────────┘
                  │                              │
                  └──────────────┬───────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                    nav2_handoff.py                      │
    │                                                          │
    │                 Shared execution guards                │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                 gate_transactions.py                    │
    │                                                          │
    │                Shared Gate command contract             │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                         Nav2                             │
    │                                                          │
    │               Existing navigation action               │
    │               Route planning and execution             │
    └──────────────────────────────────────────────────────────┘

Components:
    LegacyInterfacesMixin

        _generate()
            Reject legacy candidate generation.

        _on_candidate_trajectory()
            Ignore externally generated candidate trajectories.

        _on_trajectory_generation_result()
            Ignore legacy generation results.

        _consume_generation()
            Prevent legacy generation from producing an
            execution authorization.

        _on_trajectory_validation()
            Ignore validation results belonging to the
            disabled candidate pipeline.

        _trajectory_execution_allowed()
            Reject execution of externally supplied candidates.

        _try_resume()
            Reject candidate-based RESUME and FollowPath
            transactions.

        _enter_replanning()
            Disable the inherited social replanning entry point.

Integration:
    collaboration_manager_node.py
        Provides inherited collaboration interfaces.

    simple_collaboration_manager.py
        SimpleCDCollaborationManager

        Owns ROS callback entry points and delegates legacy
        trajectory events to the compatibility layer.

    nav2_handoff.py
        Owns direct navigation handoff preparation.

    gate_transactions.py
        Owns the current shared Gate command contract.

    nav2_retry.py
        Owns direct navigation retry and failure handling.

    mode_c/
        Provides autonomous social resolution without using
        the legacy candidate execution pipeline.

    mode_d/
        Provides negotiated directional resolution without
        using the legacy candidate execution pipeline.

    supervision/
        Preserves existing transaction monitoring and
        legacy transaction reconciliation requirements.

Constraints:
    - Do not restore legacy candidate generation.
    - Do not authorize external candidate execution.
    - Do not restore candidate-based RESUME transactions.
    - Do not restore legacy FollowPath execution.
    - Do not activate inherited social replanning.
    - Do not modify the public navigation goal.
    - Do not modify confirmed human permission.
    - Do not introduce autonomous fallback decisions.
    - Do not bypass physical stop or Gate requirements.
    - Do not disable Nav2 internal obstacle avoidance.
    - Do not disable Nav2 internal route planning.
    - Preserve existing method signatures and return values.
    - Preserve the original method override hierarchy.
"""


class LegacyInterfacesMixin:
    """Preserve intentionally disabled legacy trajectory interfaces."""

    # --------------------------------------------------
    # LEGACY CANDIDATE GENERATION
    # --------------------------------------------------

    def _generate(self):
        """Disable candidate generation in direct-navigation Modes C/D."""
        self.get_logger().warning(
            "[NAV PIPELINE] Legacy candidate generation disabled",
            throttle_duration_sec=5.0,
        )
        return False

    # --------------------------------------------------
    # LEGACY CANDIDATE RECEPTION
    # --------------------------------------------------

    def _on_candidate_trajectory(self, msg):
        """Ignore candidate paths: Nav2 independently plans its routes."""
        return

    # --------------------------------------------------
    # LEGACY GENERATION RESULTS
    # --------------------------------------------------

    def _on_trajectory_generation_result(self, msg):
        """Ignore legacy planner results without granting execution."""
        return

    def _consume_generation(self):
        """Never convert a candidate into an executable authorization."""
        return False

    # --------------------------------------------------
    # LEGACY TRAJECTORY VALIDATION
    # --------------------------------------------------

    def _on_trajectory_validation(self, msg):
        """Ignore validations for the disabled candidate pipeline."""
        return

    # --------------------------------------------------
    # LEGACY EXECUTION AUTHORIZATION
    # --------------------------------------------------

    def _trajectory_execution_allowed(self, path_id):
        """Never authorize execution of an external candidate path."""
        return False

    # --------------------------------------------------
    # LEGACY RESUME TRANSACTION
    # --------------------------------------------------

    def _try_resume(self):
        """Disable RESUME(path_id) and FollowPath transactions."""
        return False

    # --------------------------------------------------
    # LEGACY SOCIAL REPLANNING
    # --------------------------------------------------

    def _enter_replanning(
        self,
        reason,
        directional_constraint=None,
    ):
        """Disable the inherited social replanning entry point."""
        return