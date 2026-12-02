"""Launch SLAM Toolbox in asynchronous mapping mode.

The repository supplies the default mapping configuration. A robot may
override individual parameters through an optional slam_params_file.

For scan_topic and TF frames, precedence is:
    explicit launch argument -> robot YAML -> repository default.
"""

import os

import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


# Default mapping parameters used by the existing G1 deployment.
# Robots can override individual values without copying the entire file.
DEFAULT_SLAM_PARAMS = {
    # ROS interfaces and mapping mode.
    "odom_frame": "odom",
    "base_frame": "base_footprint",
    "map_frame": "map",
    "scan_topic": "/scan",
    "mode": "mapping",

    # Optimization solver.
    "solver_plugin": "solver_plugins::CeresSolver",
    "ceres_linear_solver": "SPARSE_NORMAL_CHOLESKY",
    "ceres_preconditioner": "SCHUR_JACOBI",
    "ceres_trust_strategy": "LEVENBERG_MARQUARDT",
    "ceres_dogleg_type": "TRADITIONAL_DOGLEG",
    "ceres_loss_function": "None",

    # Map resolution, laser range and timing.
    "resolution": 0.05,
    "min_laser_range": 0.3,
    "max_laser_range": 20.0,
    "minimum_time_interval": 0.5,
    "transform_publish_period": 0.05,
    "map_update_interval": 1.0,
    "transform_timeout": 0.2,
    "tf_buffer_duration": 30.0,

    # Loop closure.
    "do_loop_closing": True,
    "loop_search_maximum_distance": 3.0,
    "loop_match_minimum_chain_size": 10,
    "loop_match_maximum_variance_coarse": 3.0,
    "loop_match_minimum_response_coarse": 0.35,
    "loop_match_minimum_response_fine": 0.45,

    # Scan matching and scan buffer.
    "use_scan_matching": True,
    "use_scan_barycenter": True,
    "minimum_travel_distance": 0.3,
    "minimum_travel_heading": 0.3,
    "scan_buffer_size": 10,
    "scan_buffer_maximum_scan_distance": 10.0,
    "link_match_minimum_response_fine": 0.1,
    "link_scan_maximum_distance": 1.5,

    # Correlation and loop search spaces.
    "correlation_search_space_dimension": 0.5,
    "correlation_search_space_resolution": 0.01,
    "correlation_search_space_smear_deviation": 0.1,
    "loop_search_space_dimension": 8.0,
    "loop_search_space_resolution": 0.05,
    "loop_search_space_smear_deviation": 0.03,

    # Scan matching penalties and angular search.
    "distance_variance_penalty": 0.5,
    "angle_variance_penalty": 1.0,
    "fine_search_angle_offset": 0.00349,
    "coarse_search_angle_offset": 0.349,
    "coarse_angle_resolution": 0.0349,
    "minimum_angle_penalty": 0.9,
    "minimum_distance_penalty": 0.5,
    "use_response_expansion": True,
}


def _load_slam_overrides(filename):
    """Read the slam_toolbox section of a dedicated or combined ROS YAML."""
    if not filename:
        return {}

    path = os.path.abspath(os.path.expanduser(filename))

    try:
        with open(path, "r", encoding="utf-8") as stream:
            document = yaml.safe_load(stream)
    except (OSError, yaml.YAMLError) as exc:
        raise RuntimeError(f"Unable to read slam_params_file {path!r}: {exc}") from exc

    if not isinstance(document, dict):
        raise RuntimeError(f"Expected a YAML mapping in {path!r}.")

    section = document.get("slam_toolbox")
    if section is None:
        section = document.get("/slam_toolbox")

    if not isinstance(section, dict):
        raise RuntimeError(f"Missing slam_toolbox section in {path!r}.")

    params = section.get("ros__parameters")
    if not isinstance(params, dict):
        raise RuntimeError(f"Missing slam_toolbox.ros__parameters in {path!r}.")

    return params


def _launch_slam(context):
    """Resolve the effective mapping configuration and start one SLAM node."""
    filename = LaunchConfiguration("slam_params_file").perform(context).strip()

    # Start with repository defaults, then apply only the robot's overrides.
    params = DEFAULT_SLAM_PARAMS.copy()
    params.update(_load_slam_overrides(filename))

    # Empty launch arguments preserve the YAML or repository value.
    for name in ("odom_frame", "base_frame", "map_frame", "scan_topic"):
        value = LaunchConfiguration(name).perform(context).strip()
        if value:
            params[name] = value

    # This launch owns the asynchronous mapping branch and its clock.
    params["mode"] = "mapping"
    params["use_sim_time"] = (
        LaunchConfiguration("use_sim_time").perform(context).strip().lower()
        == "true"
    )

    return [
        Node(
            package="slam_toolbox",
            executable="async_slam_toolbox_node",
            name="slam_toolbox",
            output="screen",
            parameters=[params],
        )
    ]


def generate_launch_description():
    """Declare the SLAM inputs and resolve them in the launch context."""
    return LaunchDescription([
        DeclareLaunchArgument(
            "use_sim_time",
            default_value="false",
            choices=["true", "false"],
        ),
        DeclareLaunchArgument(
            "slam_params_file",
            default_value="",
            description="Optional YAML containing slam_toolbox.ros__parameters.",
        ),
        DeclareLaunchArgument(
            "odom_frame",
            default_value="",
            description="Odometry TF frame. Repository default: odom.",
        ),
        DeclareLaunchArgument(
            "base_frame",
            default_value="",
            description="Robot base TF frame. Repository default: base_footprint.",
        ),
        DeclareLaunchArgument(
            "map_frame",
            default_value="",
            description="Map TF frame. Repository default: map.",
        ),
        DeclareLaunchArgument(
            "scan_topic",
            default_value="",
            description="LaserScan input topic. Repository default: /scan.",
        ),
        OpaqueFunction(function=_launch_slam),
    ])