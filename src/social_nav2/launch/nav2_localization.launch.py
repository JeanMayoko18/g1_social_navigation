"""Launch map localization and Nav2 for the selected robot platform.

The launch owns the map server, AMCL, localization lifecycle management
and the navigation startup sequence. The shared helper reconstructs the
effective AMCL and Nav2 configurations from repository and robot YAMLs.
"""

import importlib.util
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


# Load the helper installed alongside this launch file.
_HELPER_PATH = os.path.join(
    os.path.dirname(os.path.realpath(__file__)),
    "nav2_launch_helpers.py",
)
_HELPER_SPEC = importlib.util.spec_from_file_location(
    "g1_nav2_launch_helpers",
    _HELPER_PATH,
)

if _HELPER_SPEC is None or _HELPER_SPEC.loader is None:
    raise RuntimeError(f"Unable to load Nav2 launch helpers: {_HELPER_PATH}")

_HELPERS = importlib.util.module_from_spec(_HELPER_SPEC)
_HELPER_SPEC.loader.exec_module(_HELPERS)


def generate_launch_description():
    """Create the map localization and navigation launch actions."""
    nav2_share = get_package_share_directory("social_nav2")
    use_sim_time = LaunchConfiguration("use_sim_time")

    def launch_amcl(context):
        """Select the repository baseline, then merge optional robot settings."""
        platform = LaunchConfiguration("platform").perform(context)
        calibration = LaunchConfiguration(
            "enable_locomotion_calibration"
        ).perform(context).strip().lower()

        # Only the calibrated G1 uses the calibrated AMCL baseline.
        # Generic platforms start from the standard repository baseline.
        use_g1_calibration = platform == "g1" and calibration == "true"
        filename = "amcl.yaml" if use_g1_calibration else "nav_amcl.yaml"
        baseline_path = os.path.join(nav2_share, "params", filename)

        # The helper reads the optional AMCL section of nav2_params_file,
        # followed by any overrides from the dedicated amcl_params_file.
        return _HELPERS.launch_amcl_for_distro(context, baseline_path)

    # Map and localization nodes.
    map_server = Node(
        package="nav2_map_server",
        executable="map_server",
        name="map_server",
        output="screen",
        parameters=[{
            "use_sim_time": use_sim_time,
            "yaml_filename": LaunchConfiguration("map"),
        }],
    )

    amcl = OpaqueFunction(function=launch_amcl)

    localization_lifecycle_manager = Node(
        package="nav2_lifecycle_manager",
        executable="lifecycle_manager",
        name="lifecycle_manager_localization",
        output="screen",
        parameters=[{
            "use_sim_time": use_sim_time,
            "autostart": True,
            "node_names": ["map_server", "amcl"],
        }],
    )

    amcl_supervisor = Node(
        package="social_nav2",
        executable="amcl_lifecycle_supervisor",
        name="amcl_lifecycle_supervisor",
        output="screen",
    )

    # The helper builds the effective navigation YAML, applies the social
    # profile and configures the internal NavigateToPose action when needed.
    nav2 = OpaqueFunction(
        function=_HELPERS.launch_nav2_with_runtime_profile,
        args=[nav2_share],
    )

    return LaunchDescription([
        DeclareLaunchArgument("map", description="Occupancy map YAML file."),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("ros_distro", default_value="auto"),
        DeclareLaunchArgument(
            "platform",
            default_value="g1",
            choices=["g1", "generic"],
        ),

        # Default AMCL frames. The robot's AMCL YAML may override them.
        DeclareLaunchArgument("base_frame", default_value="base_footprint"),
        DeclareLaunchArgument("odom_frame", default_value="odom"),

        # Both files are optional. A combined file is passed via
        # nav2_params_file and may contain both navigation and AMCL sections.
        DeclareLaunchArgument(
            "nav2_params_file",
            default_value="",
            description="Optional robot Nav2 YAML, optionally including AMCL.",
        ),
        DeclareLaunchArgument(
            "amcl_params_file",
            default_value="",
            description="Optional dedicated AMCL parameter overrides.",
        ),

        DeclareLaunchArgument("controller", default_value="dwb"),
        DeclareLaunchArgument("navigation_speed", default_value="0.20"),
        DeclareLaunchArgument("perception_profile", default_value="A"),
        DeclareLaunchArgument(
            "interaction",
            default_value="none",
            choices=["none", "dialogue"],
            description="Social interaction policy for navigation.",
        ),
        DeclareLaunchArgument(
            "enable_navigation_goal_gate",
            default_value="false",
            choices=["true", "false"],
            description="Route Nav2 through the internal NavigateToPose action.",
        ),
        DeclareLaunchArgument(
            "enable_locomotion_calibration",
            default_value="false",
            choices=["true", "false"],
            description="Select the calibrated AMCL baseline for the G1.",
        ),

        # Preserve the existing startup order.
        TimerAction(period=1.0, actions=[map_server]),
        TimerAction(period=3.0, actions=[amcl]),
        TimerAction(period=4.0, actions=[localization_lifecycle_manager]),
        TimerAction(period=6.0, actions=[amcl_supervisor]),
        TimerAction(period=10.0, actions=[nav2]),
    ])