#!/usr/bin/env python3

"""
Launch the ROS 2 velocity command QoS adapter.

Purpose
-------
Provide a communication interface between the locomotion
command compensation stage and the locomotion bridge.

The adapter preserves the numerical values of the incoming
velocity commands while handling DDS reliability differences.

Command pipeline
----------------
The default G1 command execution pipeline is:

    Nav2 / Teleoperation / UMBmark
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
                |
                v
        Unitree LOCO / RL

QoS handling
------------
The adapter supports two input subscriptions:

    1. RELIABLE
    2. BEST_EFFORT

The RELIABLE input is preferred when recently available.
The BEST_EFFORT input provides a fallback.

The output publisher reliability is defined by the
qos_adapter_node implementation.

Command preservation
--------------------
All command correction mechanisms internal to the QoS
adapter are explicitly disabled.

The following operations belong to the upstream locomotion
calibration stage:

    - Forward lateral compensation.
    - Forward heading compensation.
    - Command scaling and bias correction.
    - Locomotion-specific feedback corrections.

For every forwarded command:

    u_out = u_in

Platform integration
--------------------
The adapter is launched by robot_bringup.launch.py when
required by the selected robot platform.

The input and output topics remain configurable to support
independent deployment and alternative locomotion bridges.
"""

from launch import LaunchDescription

from launch.actions import (
    DeclareLaunchArgument,
)

from launch.substitutions import (
    LaunchConfiguration,
)

from launch_ros.actions import Node


# =============================================================================
# LAUNCH DESCRIPTION
# =============================================================================

def generate_launch_description() -> LaunchDescription:
    """
    Create the velocity command QoS adapter.

    Command compensation is performed upstream by the
    locomotion calibration node.
    """

    # -------------------------------------------------------------------------
    # Launch configurations
    # -------------------------------------------------------------------------

    use_sim_time = LaunchConfiguration(
        "use_sim_time"
    )

    input_topic = LaunchConfiguration(
        "input_topic"
    )

    output_topic = LaunchConfiguration(
        "output_topic"
    )

    yaw_feedback_odom_topic = LaunchConfiguration(
        "yaw_feedback_odom_topic"
    )

    # -------------------------------------------------------------------------
    # QoS adapter node
    # -------------------------------------------------------------------------

    qos_adapter_node = Node(
        package="cmd_vel_qos_adapter",
        executable="qos_adapter_node",
        name="cmd_vel_qos_adapter",
        output="screen",

        parameters=[
            {
                # -------------------------------------------------------------
                # ROS clock
                # -------------------------------------------------------------

                "use_sim_time": use_sim_time,

                # -------------------------------------------------------------
                # Command interfaces
                # -------------------------------------------------------------
                #
                # Input:
                #   Selected velocity command after optional
                #   locomotion compensation.
                #
                # Output:
                #   Velocity command forwarded to the
                #   locomotion bridge.
                # -------------------------------------------------------------

                "in_topic": input_topic,

                "out_topic": output_topic,

                # -------------------------------------------------------------
                # QoS source selection
                # -------------------------------------------------------------
                #
                # Prefer RELIABLE messages while that subscription
                # remains active.
                #
                # BEST_EFFORT provides a fallback when no recent
                # RELIABLE message is available.
                # -------------------------------------------------------------

                "prefer_reliable_window_sec": 0.10,

                # -------------------------------------------------------------
                # Duplicate suppression
                # -------------------------------------------------------------
                #
                # Keep numerical duplicate suppression disabled.
                #
                # Repeated identical velocity commands may represent
                # valid periodic command updates.
                # -------------------------------------------------------------

                "dedup_window_sec": 0.0,

                # -------------------------------------------------------------
                # Disable internal command compensation
                # -------------------------------------------------------------
                #
                # The locomotion calibration node is the only stage
                # responsible for command-level motion correction.
                # -------------------------------------------------------------

                "enable_straight_bias_correction": False,

                # -------------------------------------------------------------
                # Disable odometry-based yaw feedback
                # -------------------------------------------------------------
                #
                # Retained for compatibility with the current
                # qos_adapter_node implementation.
                # -------------------------------------------------------------

                "use_yaw_feedback": False,

                "yaw_feedback_odom_topic": (
                    yaw_feedback_odom_topic
                ),

                "yaw_feedback_kp": 0.0,

                "yaw_feedback_max_correction": 0.0,

                # -------------------------------------------------------------
                # Identity command scaling
                # -------------------------------------------------------------

                "cmd_vx_scale": 1.0,

                "cmd_vy_scale": 1.0,

                "cmd_wz_scale": 1.0,

                # -------------------------------------------------------------
                # Zero command biases
                # -------------------------------------------------------------

                "cmd_vx_bias": 0.0,

                "cmd_vy_bias": 0.0,

                "cmd_wz_bias": 0.0,

                "straight_wz_bias": 0.0,
            }
        ],
    )

    # -------------------------------------------------------------------------
    # Launch orchestration
    # -------------------------------------------------------------------------

    return LaunchDescription(
        [
            # -----------------------------------------------------------------
            # ROS clock
            # -----------------------------------------------------------------

            DeclareLaunchArgument(
                "use_sim_time",
                default_value="false",
                choices=["true", "false"],
                description=(
                    "Use the ROS simulation clock."
                ),
            ),

            # -----------------------------------------------------------------
            # Command input
            # -----------------------------------------------------------------

            DeclareLaunchArgument(
                "input_topic",
                default_value="/cmd_vel_nav_scaled",
                description=(
                    "Velocity command received from the upstream "
                    "locomotion calibration stage."
                ),
            ),

            # -----------------------------------------------------------------
            # Command output
            # -----------------------------------------------------------------

            DeclareLaunchArgument(
                "output_topic",
                default_value="/cmd_vel_rlsar",
                description=(
                    "QoS-adapted velocity command forwarded "
                    "to the locomotion bridge."
                ),
            ),

            # -----------------------------------------------------------------
            # Legacy odometry interface
            # -----------------------------------------------------------------

            DeclareLaunchArgument(
                "yaw_feedback_odom_topic",
                default_value="/dog_odom_filtered",
                description=(
                    "Legacy odometry topic retained for compatibility "
                    "with the current adapter implementation. "
                    "Yaw feedback is disabled."
                ),
            ),

            # -----------------------------------------------------------------
            # Start the adapter
            # -----------------------------------------------------------------

            qos_adapter_node,
        ]
    )