#!/usr/bin/env python3

"""
HRI manager launch.

Flow
----

    CollaborationManager
            |
            | DialogueRequest
            v
       HRIManager
            |
            | HumanIntent
            v
    CollaborationManager

Responsibilities
----------------

This launch owns only the project-level HRI manager.

Configuration precedence:

    Explicit launch override
              |
              v
    Shared social_system.yaml
              |
              v
    Internal node defaults

Turn cue configuration:

    turn_cue_enabled=auto
        -> preserve the YAML configuration

    turn_cue_enabled=true
        -> explicitly enable turn cues

    turn_cue_enabled=false
        -> explicitly disable turn cues

Constraints:
    - Preserve existing HRI parameters.
    - Apply only explicitly requested overrides.
    - Preserve boolean parameter types.
    - Do not own navigation commands.
    - Do not modify dialogue authorization policies.
    - Do not launch ROS4HRI or speech synthesis.
"""

import os

from ament_index_python.packages import (
    get_package_share_directory,
)

from launch import LaunchDescription

from launch.actions import (
    DeclareLaunchArgument,
    OpaqueFunction,
    LogInfo,
)

from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _launch_hri_manager(context):
    """Resolve HRI configuration and construct the manager node."""

    hri_enabled = LaunchConfiguration("hri_enabled")

    params_file = LaunchConfiguration(
        "params_file"
    ).perform(context)

    turn_cue_enabled = LaunchConfiguration(
        "turn_cue_enabled"
    ).perform(context).strip().lower()

    # ---------------------------------------------------------
    # VALIDATE OPTIONAL OVERRIDE
    # ---------------------------------------------------------

    if turn_cue_enabled not in ("auto", "true", "false"):
        raise ValueError(
            f"Unsupported turn_cue_enabled value: "
            f"{turn_cue_enabled!r}"
        )

    # ---------------------------------------------------------
    # EXPLICIT PARAMETER OVERRIDES
    # ---------------------------------------------------------

    overrides = {
        "enabled": ParameterValue(
            hri_enabled,
            value_type=bool,
        ),
    }

    # Do not override the YAML value in automatic mode.
    if turn_cue_enabled != "auto":
        overrides["turn_cue_enabled"] = (
            turn_cue_enabled == "true"
        )

    # ---------------------------------------------------------
    # PARAMETER PRECEDENCE
    # ---------------------------------------------------------

    parameters = [
        params_file,
        overrides,
    ]

    # ---------------------------------------------------------
    # HRI MANAGER
    # ---------------------------------------------------------

    hri_manager = Node(
        package="g1_hri",
        executable="hri_manager_node",
        name="hri_manager",
        output="screen",
        parameters=parameters,
    )

    configuration_source = (
        "YAML configuration"
        if turn_cue_enabled == "auto"
        else "explicit launch override"
    )

    return [
        LogInfo(
            msg=(
                "[HRI CONFIGURATION] "
                f"turn_cue_enabled={turn_cue_enabled} | "
                f"source={configuration_source}"
            )
        ),
        hri_manager,
    ]


def generate_launch_description():
    """Declare arguments and defer HRI configuration resolution."""

    default_params_file = os.path.join(
        get_package_share_directory("g1_social_bringup"),
        "config",
        "social_system.yaml",
    )

    return LaunchDescription([

        DeclareLaunchArgument(
            "hri_enabled",
            default_value="true",
            choices=["true", "false"],
            description="Enable project-level HRI processing.",
        ),

        DeclareLaunchArgument(
            "turn_cue_enabled",
            default_value="auto",
            choices=["auto", "true", "false"],
            description=(
                "Override HRI turn cues or preserve "
                "the YAML configuration."
            ),
        ),

        DeclareLaunchArgument(
            "params_file",
            default_value=default_params_file,
            description="Path to the shared ROS parameter YAML file.",
        ),

        OpaqueFunction(function=_launch_hri_manager),

    ])