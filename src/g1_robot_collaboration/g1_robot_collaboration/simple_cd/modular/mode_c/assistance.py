"""Define the optional passage assistance policy for configuration N-C.

Workflow:
    Mode C may request optional human assistance when autonomous
    navigation cannot find an executable route.

    The common assistance dispatcher validates the episode and
    delegates configuration-specific decisions to this module.

    Speech publication and navigation retry mechanisms remain shared
    between configurations C and D.

Flow:
    ┌──────────────────────────────────────────────────────────┐
    │                     _assistance()                        │
    │               Common admission and dispatch              │
    │                communication/announcements.py           │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │                 _mode_c_assistance()                     │
    │              Assistance already requested?              │
    └────────────────────────────┬─────────────────────────────┘
                                 │
                  ┌──────────────┴───────────────┐
                  ▼                              ▼
    ┌───────────────────────────┐ ┌────────────────────────────┐
    │            YES            │ │             NO             │
    │                           │ │                            │
    │    Bounded reevaluation   │ │ Initialize shared speech   │
    │    No repeated request    │ │        transaction         │
    └─────────────┬─────────────┘ └──────────────┬─────────────┘
                  │                              ▼
                  │               ┌────────────────────────────┐
                  │               │   Mode-C-specific content  │
                  │               │   Optional assistance      │
                  │               └──────────────┬─────────────┘
                  │                              ▼
                  │               ┌────────────────────────────┐
                  │               │     Shared _explain()      │
                  │               └──────────────┬─────────────┘
                  │                              │
                  │                 ┌────────────┴───────────┐
                  │                 ▼                        ▼
                  │           Speech available       Publication failure
                  │                 │                        │
                  │                 ▼                        │
                  │          Wait for matching               │
                  │          terminal speech status          │
                  │                 │                        │
                  │                 ▼                        │
                  │          Mode-C completion               │
                  │                 │                        │
                  └─────────────┬───┴────────────────────────┘
                                ▼
    ┌──────────────────────────────────────────────────────────┐
    │                    Shared _retry()                       │
    │                 execution/nav2_retry.py                  │
    │                                                          │
    │                 Same public goal retained               │
    └──────────────────────────────────────────────────────────┘

Integration:
    communication/announcements.py
        Owns assistance admission, transaction initialization,
        explanation publication and speech status dispatch.

    autonomous_resolution.py
        Implements the normal autonomous resolution policy.

    recovery.py
        Implements Mode-C recovery decisions.

    execution/nav2_retry.py
        Owns the shared navigation retry mechanism.

Constraints:
    - Assistance does not constitute negotiation.
    - No human response or directional consent is required.
    - Do not repeat assistance within the same recovery cycle.
    - Do not duplicate shared communication mechanisms.
    - Speech completion does not establish geometric clearance.
    - Preserve existing execution guards and the public goal.
"""


class ModeCAssistanceMixin:
    """Provide configuration-specific autonomous assistance policies."""

    # --------------------------------------------------
    # OPTIONAL PASSAGE ASSISTANCE
    # --------------------------------------------------

    def _mode_c_assistance(self):
        """Apply the Mode-C assistance policy."""

        if self._assisted:
            # Request reevaluation without repeating assistance.
            self._attempts = 0
            self._retry("MODE_C_BOUNDED_REEVALUATION")
            return True

        # Initialize the shared assistance transaction.
        self._initialize_assistance_transaction()

        # Define and publish the Mode-C-specific explanation.
        try:
            self._assistance_id = self._explain(
                "WAIT",
                "PASSAGE_ASSISTANCE_MODE_C",
                self.active_person_id,
                "No executable route has been found yet.",
                "Politely ask the person to move slightly if "
                "convenient, without requesting an answer or "
                "directional authorization. Remain stopped.",
            )

        except Exception as exc:
            self._assistance_id = ""

            self.get_logger().warning(
                "[MODE C] Assistance announcement unavailable | "
                f"error={exc}"
            )

        # Apply the existing Mode-C publication failure policy.
        if not self._assistance_id:
            self._attempts = 0
            self._retry("MODE_C_ASSISTANCE_UNAVAILABLE")
            return False

        return True

    # --------------------------------------------------
    # ASSISTANCE COMPLETION POLICY
    # --------------------------------------------------

    def _complete_mode_c_assistance(self):
        """Handle a terminal assistance speech outcome in Mode C."""

        self._attempts = 0

        # Request reevaluation through the existing retry mechanism.
        # Speech completion does not authorize physical motion.
        self._retry(
            "MODE_C_REPLAN_AFTER_ASSISTANCE"
        )