"""Architecture selection for collaboration managers.

Purpose:
    Validate the configured architecture independently
    of ROS initialization and navigation execution.

Constraints:
    - Preserve historical configuration values.
    - Reject unsupported architecture names.
    - Never silently substitute another architecture.
    - Do not instantiate collaboration managers.
"""


VALID_MANAGER_TYPES = frozenset({
    "original",
    "simple_cd",
    "modular_cd",
})


MANAGER_CLASS_NAMES = {
    "original": "CollaborationManager",
    "simple_cd": "SimpleCDCollaborationManager",
    "modular_cd": "ModularCDCollaborationManager",
}


def normalize_manager_type(value):
    """Normalize and validate an architecture identifier."""

    manager_type = str(value).strip().lower()

    if manager_type not in VALID_MANAGER_TYPES:
        raise ValueError(
            f"Unsupported collaboration manager: "
            f"{manager_type!r}. "
            f"Expected one of: "
            f"{', '.join(sorted(VALID_MANAGER_TYPES))}"
        )

    return manager_type


def resolve_manager_class_name(value):
    """Return the expected class name without creating a node."""

    return MANAGER_CLASS_NAMES[
        normalize_manager_type(value)
    ]