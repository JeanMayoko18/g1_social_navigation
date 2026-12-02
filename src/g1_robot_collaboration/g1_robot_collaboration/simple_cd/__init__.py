"""C/D collaboration architecture.

Purpose:
    Organize shared interfaces, historical policies,
    and modular collaboration policies.

Components:
    common:
        Shared initialization, callbacks and ROS interfaces.

    legacy:
        Historical C/D collaboration implementation.

    modular:
        Modular C/D collaboration implementation.

Constraints:
    Preserve independence between both architectures.
    Avoid implicit loading of architecture-specific modules.
"""

__all__ = [
    "common",
    "legacy",
    "modular",
]