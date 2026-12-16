"""Assess uncertainty in evidence used for coordination decisions.

For obstacle verification, assess whether a visual observation matches
the LiDAR target. For social passage, assess whether unresolved information
could change the action and whether a human response could resolve it.
"""
from .obstacle_association import (
    AssociationPolicy,
    ObstacleAssociation,
    PersonObservation,
)

__all__ = [
    "AssociationPolicy",
    "ObstacleAssociation",
    "PersonObservation",
]