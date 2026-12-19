"""Define the behavior and transition criteria of each navigation configuration.

N-A monitors the intended path using LiDAR and selects obstacles to verify.
N-B requests visual identification of the selected obstacle within a deadline.
N-C uses human tracking and encounter context to wait or choose a social detour.
N-D requests dialogue when a human response could resolve a passage decision.
"""
from .verification import VerificationMode, VerificationOutcome
from .lidar import LidarMode

__all__ = [
    "LidarMode",
    "VerificationMode",
    "VerificationOutcome",
]