"""Interfaces shared by legacy and modular C/D managers.

Components:
    initialization:
        Shared state and ROS interface initialization.

    callbacks:
        Shared ROS event routing.

    ros_interfaces:
        Shared ROS communication adapters.

Constraints:
    Do not select or implement functional policies here.
"""

from .initialization import CDInitializationMixin
from .callbacks import CDCallbacksMixin
from .ros_interfaces import CDROSInterfacesMixin

__all__ = [
    "CDInitializationMixin",
    "CDCallbacksMixin",
    "CDROSInterfacesMixin",
]
