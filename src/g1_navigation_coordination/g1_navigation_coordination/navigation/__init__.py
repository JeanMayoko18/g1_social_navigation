"""Define the navigation configurations used by the shared supervisor.

Group the rules for LiDAR navigation, obstacle verification, social
passage, and dialogue-assisted passage. The existing navigation and
collaboration components execute the selected behavior.
"""
from .obstacle_verification import (
    LidarTarget,
    ObstacleClass,
    VerificationAttempt,
)
from .modes import LidarMode, VerificationMode, VerificationOutcome
from .route_progress import RouteProgress, classify_route_progress
from .attempts import VerificationAttemptManager
from .path_obstacle import LidarCluster,BlockedPathObservation, has_measured_path_obstacle, select_path_obstacle
from .lidar_tracking import LidarTracker, LidarTrackingUpdate
from .resumption import Corridor, ResumeCheck, classify_cells, ResumeKey
from .path_clearance import corridor_cells, required_path_cells

__all__ = [
    "LidarTarget",
    "ObstacleClass",
    "VerificationAttempt",
    "VerificationAttemptManager",
    "LidarCluster",
    "BlockedPathObservation",
    "has_measured_path_obstacle",
    "select_path_obstacle",
    "LidarTracker",
    "LidarTrackingUpdate",
    "RouteProgress",
    "corridor_cells",
    "classify_route_progress",
    "Corridor",
    "ResumeCheck",
    "required_path_cells",
    "classify_cells",
    "ResumeKey",
    "LidarMode",
    "VerificationMode",
    "VerificationOutcome",
]
