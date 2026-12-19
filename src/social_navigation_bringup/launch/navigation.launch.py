"""Launch navigation execution for the selected robot platform.

The navigation bringup starts either map-based navigation or SLAM.
For social navigation, NavigationGoalGate owns the public NavigateToPose
action and forwards accepted goals to /navigate_to_pose_internal.

The common velocity output is /cmd_vel_mux. The selected platform
determines how this command reaches the robot base.

Robot hardware is started separately using the platform's own bringup.
"""
from g1_social_common import DEFAULT_DIALOGUE_LANGUAGE, supported_languages

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


# These names must match the installed ROS packages.
NAVIGATION_PACKAGE = "social_nav2"
BRINGUP_PACKAGE = "social_navigation_bringup"


def generate_launch_description():
    """Start the navigation branch and its optional social interfaces."""
    navigation_share = get_package_share_directory(NAVIGATION_PACKAGE)
    bringup_share = get_package_share_directory(BRINGUP_PACKAGE)

    robot_bringup_path = os.path.join(
        navigation_share, "launch", "robot_bringup.launch.py"
    )
    social_config = os.path.join(
        bringup_share, "config", "social_system.yaml"
    )
    mode_d_behavior_tree = os.path.join(
        navigation_share,
        "behavior_trees",
        "g1_d_plan_follow_no_recovery.xml",
    )

    # ------------------------------------------------------------------
    # Arguments shared with robot_bringup.launch.py
    # ------------------------------------------------------------------

    arguments = [
        DeclareLaunchArgument(
            "platform",
            default_value="g1",
            choices=["g1", "generic"],
            description="Robot platform used for command routing.",
        ),
        DeclareLaunchArgument("robot_model", default_value=""),
        DeclareLaunchArgument("odom_topic", default_value=""),
        DeclareLaunchArgument("original_scan_topic", default_value=""),
        DeclareLaunchArgument(
            "profile",
            default_value="A",
            choices=["A", "B", "C", "D"],
            description="Navigation and perception profile.",
        ),
        DeclareLaunchArgument(
            "interaction",
            default_value="none",
            choices=["none", "dialogue"],
            description="Social interaction policy.",
        ),
        DeclareLaunchArgument(
            "navigation_mode",
            default_value="nav2",
            choices=["nav2", "slam"],
            description="Run map-based navigation or online mapping.",
        ),
        DeclareLaunchArgument(
            "map",
            default_value=os.path.expanduser("~/g1_ws/maps/mic.yaml"),
            description="Occupancy map YAML used for map-based navigation.",
        ),
        DeclareLaunchArgument(
            "controller",
            default_value="dwb",
            description="Controller configuration used to reconstruct Nav2 parameters.",
        ),
        DeclareLaunchArgument(
            "navigation_speed",
            default_value="0.20",
            description="Requested experimental navigation speed in m/s.",
        ),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument(
            "ros_distro",
            default_value="auto",
            choices=["auto", "foxy", "humble"],
        ),

        # A combined YAML can contain both the Nav2 and AMCL sections.
        # A dedicated AMCL file overrides the AMCL values it specifies.
        DeclareLaunchArgument("nav2_params_file", default_value=""),
        DeclareLaunchArgument("amcl_params_file", default_value=""),

        # Empty values allow the SLAM YAML or repository defaults to apply.
        DeclareLaunchArgument("slam_params_file", default_value=""),
        DeclareLaunchArgument("scan_topic", default_value=""),
        DeclareLaunchArgument("slam_base_frame", default_value=""),
        DeclareLaunchArgument("slam_odom_frame", default_value=""),
        DeclareLaunchArgument("slam_map_frame", default_value=""),

        DeclareLaunchArgument(
            "start_rviz",
            default_value="false",
            choices=["true", "false"],
        ),
        DeclareLaunchArgument(
            "start_visual_odometry",
            default_value="true",
            choices=["true", "false"],
        ),
        DeclareLaunchArgument(
            "enable_locomotion_calibration",
            default_value="false",
            choices=["true", "false"],
        ),
        DeclareLaunchArgument(
            "locomotion_calibration_profile",
            default_value="previous_reference_scaled",
        ),
        DeclareLaunchArgument(
            "forward_lateral_compensation_profile",
            default_value="previous_reference_scaled",
        ),
        DeclareLaunchArgument(
            "forward_heading_compensation_profile",
            default_value="previous_reference_scaled",
        ),
        DeclareLaunchArgument(
            "enable_navigation_goal_gate",
            default_value="false",
            choices=["true", "false"],
            description="Start the public goal gate and route Nav2 internally.",
        ),

        # These arguments configure the local navigation speech node.
        DeclareLaunchArgument(
            "enable_navigation_announcements",
            default_value="false",
            choices=["true", "false"],
        ),
        DeclareLaunchArgument(
            "enable_direct_goal_speech",
            default_value="false",
            choices=["true", "false"],
            description="Enable goal reception speech when the gate does not own it.",
        ),
        DeclareLaunchArgument(
            "language",
            default_value=DEFAULT_DIALOGUE_LANGUAGE,
            choices=supported_languages(),
            description="Language supported by the navigation speech node.",
        ),
    ]

    # ------------------------------------------------------------------
    # Robot navigation bringup
    # ------------------------------------------------------------------

    # Forward arguments with identical names in both launch files.
    # The public argument "profile" is named "perception_profile" downstream.
    forwarded_names = (
        "platform",
        "robot_model",
        "odom_topic",
        "original_scan_topic",
        "interaction",
        "navigation_mode",
        "map",
        "controller",
        "navigation_speed",
        "use_sim_time",
        "ros_distro",
        "nav2_params_file",
        "amcl_params_file",
        "slam_params_file",
        "scan_topic",
        "slam_base_frame",
        "slam_odom_frame",
        "slam_map_frame",
        "start_rviz",
        "start_visual_odometry",
        "enable_locomotion_calibration",
        "locomotion_calibration_profile",
        "forward_lateral_compensation_profile",
        "forward_heading_compensation_profile",
        "enable_navigation_goal_gate",
    )

    bringup_arguments = {
        name: LaunchConfiguration(name) for name in forwarded_names
    }
    bringup_arguments["perception_profile"] = LaunchConfiguration("profile")

    robot_bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(robot_bringup_path),
        launch_arguments=bringup_arguments.items(),
    )

    # ------------------------------------------------------------------
    # Social navigation interfaces
    # ------------------------------------------------------------------

    navigation_goal_gate = Node(
        package=NAVIGATION_PACKAGE,
        executable="navigation_goal_gate",
        name="navigation_goal_gate",
        output="screen",
        parameters=[
            social_config,
            {
                "mode_d_behavior_tree_xml": mode_d_behavior_tree,
                "language": LaunchConfiguration("language"),
            },
        ],

        condition=IfCondition(LaunchConfiguration("enable_navigation_goal_gate")),
    )

    navigation_interaction_speech = Node(
        package=NAVIGATION_PACKAGE,
        executable="navigation_interaction_speech",
        name="navigation_interaction_speech",
        output="screen",
        parameters=[
            social_config,
            {
                "enabled": LaunchConfiguration("enable_navigation_announcements"),
                "interaction": LaunchConfiguration("interaction"),
                "language": LaunchConfiguration("language"),
                "enable_goal_speech": LaunchConfiguration("enable_direct_goal_speech"),
            },
        ],
        condition=IfCondition(
            LaunchConfiguration("enable_navigation_announcements")
        ),
    )

    return LaunchDescription([
        *arguments,
        robot_bringup,
        navigation_goal_gate,
        navigation_interaction_speech,
    ])