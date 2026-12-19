#!/usr/bin/env python3

"""
Launch the G1 locomotion command compensation node.

Command pipeline
----------------
The compensation stage operates after command arbitration
and before QoS adaptation.

    Nav2
    Teleoperation
    UMBmark
        |
        v
    twist_mux
        |
        | /cmd_vel_mux
        v
    locomotion_calibration_node
        |
        | /cmd_vel_nav_scaled
        v
    cmd_vel_qos_adapter
        |
        | /cmd_vel_rlsar
        v
    Locomotion bridge

Operating modes
---------------
passthrough:

    enable_calibration = false

    Calibration profiles are not loaded.
    The original velocity command is forwarded unchanged.

        u_out = u_in

calibrated:

    enable_calibration = true

    Two independent compensation profiles are loaded:

        1. Forward lateral compensation.
        2. Forward heading compensation.

    The calibration node applies the selected compensation
    models according to their runtime activation conditions.

Parameter precedence
--------------------
Passthrough mode:

    1. base.yaml
    2. Launch overrides.

Calibrated mode:

    1. base.yaml
    2. profiles/lateral/<selected_profile>.yaml
    3. profiles/heading/<selected_profile>.yaml
    4. Launch overrides.

Later parameter sources override earlier sources.

Platform integration
--------------------
This launch implements the G1 locomotion compensation stage.

Platform selection and command routing are managed by
robot_bringup.launch.py.
"""

from __future__ import annotations

import re
from pathlib import Path
from typing import Any

from ament_index_python.packages import (
    get_package_share_directory,
)
from launch import LaunchContext
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    LogInfo,
    OpaqueFunction,
)
from launch.substitutions import (
    LaunchConfiguration,
)
from launch_ros.actions import Node


# =============================================================================
# LAUNCH VALUE PROCESSING
# =============================================================================


def _parse_boolean(
    value: str,
    *,
    argument_name: str,
) -> bool:
    """Convert one launch argument to a strict boolean."""

    normalized = value.strip().lower()

    if normalized == "true":
        return True

    if normalized == "false":
        return False

    raise RuntimeError(
        f"{argument_name} must be true or false, "
        f"received {value!r}."
    )


def _validate_profile_name(
    profile_name: str,
    *,
    argument_name: str,
) -> str:
    """
    Validate one profile identifier.

    Only letters, digits, underscores, and hyphens are accepted. This prevents
    a launch argument from resolving a path outside its profile directory.
    """

    normalized = profile_name.strip()

    if not normalized:
        raise RuntimeError(
            f"{argument_name} must not be empty when "
            "calibration is enabled."
        )

    if re.fullmatch(
        r"[A-Za-z0-9_-]+",
        normalized,
    ) is None:
        raise RuntimeError(
            f"Invalid {argument_name}: {profile_name!r}."
        )

    return normalized


def _require_file(
    path: Path,
    *,
    description: str,
) -> Path:
    """Require one launch parameter file."""

    if not path.is_file():
        raise RuntimeError(
            f"{description} not found: {path}"
        )

    return path


# =============================================================================
# NODE CONSTRUCTION
# =============================================================================


def _launch_locomotion_calibration(
    context: LaunchContext,
) -> list[Any]:
    """
    Resolve the operating mode and create the calibration node.

    In passthrough mode, model profiles are intentionally not loaded.
    """

    enable_calibration = _parse_boolean(
        LaunchConfiguration(
            "enable_calibration"
        ).perform(context),
        argument_name="enable_calibration",
    )

    use_sim_time = _parse_boolean(
        LaunchConfiguration(
            "use_sim_time"
        ).perform(context),
        argument_name="use_sim_time",
    )

    input_topic = (
        LaunchConfiguration(
            "input_topic"
        )
        .perform(context)
        .strip()
    )

    output_topic = (
        LaunchConfiguration(
            "output_topic"
        )
        .perform(context)
        .strip()
    )

    if not input_topic:
        raise RuntimeError(
            "input_topic must not be empty."
        )

    if not output_topic:
        raise RuntimeError(
            "output_topic must not be empty."
        )

    if input_topic == output_topic:
        raise RuntimeError(
            "input_topic and output_topic must be different "
            "to prevent a command feedback loop."
        )

    package_share = Path(
        get_package_share_directory(
            "social_nav2"
        )
    )

    parameter_directory = (
        package_share
        / "config"
        / "locomotion_calibration"
    )

    base_path = _require_file(
        parameter_directory
        / "base.yaml",
        description=(
            "Locomotion calibration base parameters"
        ),
    )

    # Base parameters are always required because they also contain topics,
    # diagnostics, and inactive calibration defaults.
    parameter_sources: list[Any] = [
        str(
            base_path
        )
    ]

    lateral_profile_description = "not_applied"
    heading_profile_description = "not_applied"

    # Model profiles are meaningful only when global calibration is enabled.
    if enable_calibration:
        lateral_profile_name = _validate_profile_name(
            LaunchConfiguration(
                "forward_lateral_compensation_profile"
            ).perform(context),
            argument_name=(
                "forward_lateral_compensation_profile"
            ),
        )

        heading_profile_name = _validate_profile_name(
            LaunchConfiguration(
                "forward_heading_compensation_profile"
            ).perform(context),
            argument_name=(
                "forward_heading_compensation_profile"
            ),
        )

        lateral_profile_path = _require_file(
            parameter_directory
            / "profiles"
            / "lateral"
            / f"{lateral_profile_name}.yaml",
            description=(
                "Forward lateral compensation profile"
            ),
        )

        heading_profile_path = _require_file(
            parameter_directory
            / "profiles"
            / "heading"
            / f"{heading_profile_name}.yaml",
            description=(
                "Forward heading compensation profile"
            ),
        )

        parameter_sources.extend(
            [
                str(
                    lateral_profile_path
                ),
                str(
                    heading_profile_path
                ),
            ]
        )

        operating_mode = "calibrated"
        lateral_profile_description = (
            lateral_profile_name
        )
        heading_profile_description = (
            heading_profile_name
        )

    else:
        operating_mode = "passthrough"

    # Launch arguments have final authority. In particular,
    # enable_calibration is not defined in base.yaml.
    launch_overrides = {
        "use_sim_time": use_sim_time,
        "enable_calibration": enable_calibration,
        "input_topic": input_topic,
        "output_topic": output_topic,
    }

    parameter_sources.append(
        launch_overrides
    )

    locomotion_calibration_node = Node(
        package="cmd_vel_qos_adapter",
        executable="locomotion_calibration_node",
        name="locomotion_calibration_node",
        output="screen",
        parameters=parameter_sources,
    )

    return [
        LogInfo(
            msg=(
                "[G1 LOCOMOTION CALIBRATION] "
                f"mode={operating_mode} | "
                f"lateral_profile="
                f"{lateral_profile_description} | "
                f"heading_profile="
                f"{heading_profile_description} | "
                f"input={input_topic} | "
                f"output={output_topic}"
            )
        ),
        locomotion_calibration_node,
    ]

# =============================================================================
# ORCHESTRATION
# =============================================================================

def generate_launch_description() -> LaunchDescription:
    """
    Build the G1 locomotion command compensation launch.

    The node receives the command selected by twist_mux
    and forwards the resulting velocity command to the
    QoS adapter.
    """

    return LaunchDescription(
        [
            # --------------------------------------------------------------
            # ROS clock
            # --------------------------------------------------------------

            DeclareLaunchArgument(
                "use_sim_time",
                default_value="false",
                description=(
                    "Use the ROS simulation clock."
                ),
            ),

            # --------------------------------------------------------------
            # Global command compensation control
            # --------------------------------------------------------------

            DeclareLaunchArgument(
                "enable_calibration",
                default_value="false",
                choices=["true", "false"],
                description=(
                    "Enable locomotion command compensation. "
                    "When disabled, the original Twist command "
                    "is forwarded without modification."
                ),
            ),

            # --------------------------------------------------------------
            # Command interfaces
            # --------------------------------------------------------------

            DeclareLaunchArgument(
                "input_topic",
                default_value="/cmd_vel_mux",
                description=(
                    "Velocity command selected by twist_mux "
                    "before locomotion command compensation."
                ),
            ),

            DeclareLaunchArgument(
                "output_topic",
                default_value="/cmd_vel_nav_scaled",
                description=(
                    "Passthrough or compensated velocity command "
                    "forwarded to the QoS adapter."
                ),
            ),

            # --------------------------------------------------------------
            # Forward lateral compensation
            # --------------------------------------------------------------

            DeclareLaunchArgument(
                "forward_lateral_compensation_profile",
                default_value="previous_reference_scaled",
                description=(
                    "Forward lateral compensation profile. "
                    "Ignored in passthrough mode."
                ),
            ),

            # --------------------------------------------------------------
            # Forward heading compensation
            # --------------------------------------------------------------

            DeclareLaunchArgument(
                "forward_heading_compensation_profile",
                default_value="previous_reference_scaled",
                description=(
                    "Forward heading compensation profile. "
                    "Ignored in passthrough mode."
                ),
            ),

            # --------------------------------------------------------------
            # Runtime parameter resolution and node construction
            # --------------------------------------------------------------

            OpaqueFunction(
                function=_launch_locomotion_calibration,
            ),
        ]
    )
