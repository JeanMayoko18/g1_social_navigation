"""Connect ROS interfaces to the coordination logic.

Translate incoming observations and service responses into supervisor inputs.
Send perception activation requests and publish coordination decisions.
Keep ROS message types and asynchronous service handling in this layer.
"""
"""Connect ROS interfaces to the coordination logic."""

from .lidar_scan import LidarScanFrame, ScanBeams, convert_lidar_scan
from .mode_coordination import ModeCoordination
from .detour_geometry import DetourGeometryMixin
from .scan_clearance import classify_path_scan
from .navigation_path import (
    NavigationPathHistory,
    NavigationPathObservation,
    observe_path_at_scan,
    remaining_path_at_scan,
)
from .person_observations import (
    PersonObservationFrame,
    convert_person_observations,
)
from .yolo_client import (
    YoloCommand,
    YoloInferenceClient,
    YoloServiceResult,
)

__all__ = [
    "LidarScanFrame",
    "ModeCoordination",
    "NavigationPathHistory",
    "NavigationPathObservation",
    "PersonObservationFrame",
    "YoloCommand",
    "ScanBeams",
    "classify_path_scan",
    "YoloInferenceClient",
    "YoloServiceResult",
    "convert_lidar_scan",
    "convert_person_observations",
    "observe_path_at_scan",
    "remaining_path_at_scan",
    "DetourGeometryMixin",
]