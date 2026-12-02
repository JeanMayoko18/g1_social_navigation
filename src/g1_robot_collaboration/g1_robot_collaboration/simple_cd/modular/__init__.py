"""Modular C/D collaboration architecture.

Purpose:
    Organize collaboration policies into independent
    functional packages.

Integration:
    Selected by the modular C/D collaboration manager.

Components:
    fsm:
        Collaboration state and episode coordination.

    mode_c:
        Autonomous social resolution.

    mode_d:
        Dialogue-based social resolution.

    adaptation:
        Negotiated configuration adaptation.

    execution:
        Navigation transaction interfaces.

    communication:
        Speech and HRI transaction interfaces.

    supervision:
        Watchdogs and waiting supervision.

Constraints:
    Preserve functional ownership boundaries.
    Avoid implicit dependencies on legacy implementations.
"""
__all__ = [
    "fsm",
    "mode_c",
    "mode_d",
    "adaptation",
    "execution",
    "communication",
    "supervision",
]