"""Runtime configuration helpers for the real-robot Nav2 launch files.

This module does not define generate_launch_description(). Importing it
does not start another launch description or another navigation stack.

AMCL configuration:
    repository AMCL
    -> ROS distribution
    -> default launch frames
    -> AMCL section from the optional combined file
    -> optional dedicated AMCL file

Nav2 configuration:
    repository controller configuration
    -> ROS distribution
    -> experimental speed defaults
    -> optional robot parameters
    -> perception profile and directional keepout policy
"""

import copy
import math
import os
import tempfile

import yaml
from ament_index_python.packages import get_package_share_directory
from launch.actions import GroupAction, IncludeLaunchDescription, LogInfo
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetRemap


SUPPORTED_NAVIGATION_SPEEDS = (0.11, 0.12, 0.16, 0.20, 0.25, 0.30, 0.35)

FILTER_INFO_TOPIC = "/social_navigation/directional_filter_info"
FILTER_MASK_TOPIC = "/social_navigation/directional_keepout_mask"
FILTER_SERVER_NAME = "directional_costmap_filter_info_server"


# ============================================================================
# Launch arguments and YAML files
# ============================================================================

def resolve_ros_distro(context):
    """Resolve auto, foxy or humble from the launch argument and environment."""
    distro = LaunchConfiguration("ros_distro").perform(context).strip().lower()

    if distro == "auto":
        distro = os.environ.get("ROS_DISTRO", "").strip().lower()

    if distro not in {"foxy", "humble"}:
        raise RuntimeError(
            f"Unsupported ROS distribution {distro!r}. Expected foxy or humble."
        )

    return distro


def resolve_navigation_speed(context):
    """Validate the experimental navigation speed used by the repository."""
    value = LaunchConfiguration("navigation_speed").perform(context).strip()

    try:
        requested = float(value)
    except ValueError as exc:
        raise RuntimeError(f"Invalid navigation_speed: {value!r}.") from exc

    for speed in SUPPORTED_NAVIGATION_SPEEDS:
        if math.isclose(requested, speed, rel_tol=0.0, abs_tol=1.0e-9):
            return speed

    allowed = ", ".join(f"{speed:.2f}" for speed in SUPPORTED_NAVIGATION_SPEEDS)
    raise RuntimeError(
        f"Unsupported navigation_speed {requested!r}. Expected one of: {allowed}."
    )


def validate_navigation_mode(context):
    """Reject invalid bringup modes before starting navigation."""
    mode = LaunchConfiguration("navigation_mode").perform(context).strip().lower()

    if mode not in {"nav2", "slam"}:
        raise RuntimeError(f"Unsupported navigation_mode {mode!r}. Expected nav2 or slam.")

    return [LogInfo(msg=f"[NAVIGATION] navigation_mode={mode}")]


def _load_yaml(path, label):
    """Read one mapping-style YAML file and report its path on failure."""
    try:
        with open(path, "r", encoding="utf-8") as stream:
            document = yaml.safe_load(stream)
    except (OSError, yaml.YAMLError) as exc:
        raise RuntimeError(f"Unable to read {label} YAML {path!r}: {exc}") from exc

    if not isinstance(document, dict):
        raise RuntimeError(f"Expected a YAML mapping in {label}: {path}")

    return document


def _optional_yaml(context, argument):
    """An omitted filename contributes no overrides."""
    filename = LaunchConfiguration(argument, default="").perform(context).strip()

    if not filename:
        return {}

    path = os.path.abspath(os.path.expanduser(filename))
    return _load_yaml(path, argument)


def _write_runtime_yaml(prefix, document):
    """Write a separate file for each launch, including concurrent launches."""
    directory = os.path.join(tempfile.gettempdir(), "social_nav2")
    os.makedirs(directory, exist_ok=True)

    # ROS processes open this file after the launch callback returns.
    with tempfile.NamedTemporaryFile(
        mode="w",
        encoding="utf-8",
        dir=directory,
        prefix=prefix + "_",
        suffix=".yaml",
        delete=False,
    ) as stream:
        yaml.safe_dump(document, stream, sort_keys=False)
        return stream.name


def yaml_has_twist_mux_config(path):
    """Check both supported roots used by twist_mux configuration files."""
    try:
        document = _load_yaml(path, "twist_mux")
    except RuntimeError:
        return False

    for name in ("twist_mux", "/**"):
        section = document.get(name)
        if isinstance(section, dict):
            params = section.get("ros__parameters")
            if isinstance(params, dict) and (
                "topics" in params or "output_topic" in params
            ):
                return True

    return False


def deep_merge(base, override):
    """Merge mappings recursively. Replace scalar values and ordinary lists."""
    for key, value in override.items():
        if isinstance(base.get(key), dict) and isinstance(value, dict):
            deep_merge(base[key], value)
        else:
            base[key] = copy.deepcopy(value)

    return base


# ============================================================================
# AMCL
# ============================================================================

def launch_amcl_for_distro(context, amcl_params_path):
    """Build the effective AMCL configuration and start one AMCL node."""
    distro = resolve_ros_distro(context)
    use_sim_time = LaunchConfiguration("use_sim_time").perform(context).lower() == "true"

    overlay_path = os.path.join(
        os.path.dirname(amcl_params_path),
        "distro_overlays",
        f"amcl_{distro}.yaml",
    )

    effective = _load_yaml(amcl_params_path, "repository AMCL")
    deep_merge(effective, _load_yaml(overlay_path, "AMCL distribution overlay"))

    params = effective["amcl"]["ros__parameters"]

    # Preserve the existing G1 launch defaults. A robot YAML may override
    # these frames, for example when its base frame is base_link.
    params.update({
        "base_frame_id": LaunchConfiguration("base_frame").perform(context),
        "odom_frame_id": LaunchConfiguration("odom_frame").perform(context),
        "global_frame_id": "map",
    })

    # A combined YAML can contain both AMCL and navigation nodes.
    # A dedicated AMCL file has the final say on its own parameters.
    for argument in ("nav2_params_file", "amcl_params_file"):
        document = _optional_yaml(context, argument)

        if "amcl" not in document:
            if document and argument == "amcl_params_file":
                raise RuntimeError("amcl_params_file must contain an 'amcl' section.")
            continue

        section = document["amcl"]
        if not isinstance(section, dict) or not isinstance(
            section.get("ros__parameters"), dict
        ):
            raise RuntimeError(f"Expected amcl.ros__parameters in {argument}.")

        deep_merge(params, section["ros__parameters"])

    # Simulation time belongs to the running deployment.
    params["use_sim_time"] = use_sim_time

    scan = LaunchConfiguration("scan_topic", default="").perform(context).strip()
    if scan:
        params["scan_topic"] = scan
    runtime_path = _write_runtime_yaml(f"amcl_{distro}", effective)

    return [
        LogInfo(
            msg=(
                f"[AMCL] distro={distro} | "
                f"base_frame={params['base_frame_id']} | "
                f"odom_frame={params['odom_frame_id']} | "
                f"model={params.get('robot_model_type', '<undefined>')} | "
                f"params={runtime_path}"
            )
        ),
        Node(
            package="nav2_amcl",
            executable="amcl",
            name="amcl",
            output="screen",
            parameters=[runtime_path],
            respawn=True,
            respawn_delay=2.0,
        ),
    ]


# ============================================================================
# Controller and velocity smoother
# ============================================================================

def _controller_parameters(effective_params):
    """Return controller_server.ros__parameters."""
    section = effective_params.get("controller_server", {})
    params = section.get("ros__parameters") if isinstance(section, dict) else None

    if not isinstance(params, dict):
        raise RuntimeError("Missing controller_server.ros__parameters.")

    return params


def apply_navigation_speed(effective_params, controller, speed):
    """Apply the experiment defaults before merging the robot's own limits."""
    follow_path = _controller_parameters(effective_params).get("FollowPath")

    if not isinstance(follow_path, dict):
        raise RuntimeError("Missing controller_server.ros__parameters.FollowPath.")

    if controller == "rpp":
        follow_path["desired_linear_vel"] = speed
        return ["FollowPath.desired_linear_vel"]

    if controller != "dwb":
        raise RuntimeError(f"Unsupported controller: {controller!r}.")

    follow_path["max_vel_x"] = speed
    follow_path["max_speed_xy"] = speed
    changed = ["FollowPath.max_vel_x", "FollowPath.max_speed_xy"]

    # Only update the smoother when the selected distribution configures it.
    if "velocity_smoother" in effective_params:
        smoother = effective_params["velocity_smoother"].get("ros__parameters")

        if not isinstance(smoother, dict):
            raise RuntimeError("Missing velocity_smoother.ros__parameters.")

        for key in ("max_velocity", "min_velocity"):
            values = smoother.get(key)
            if not isinstance(values, list) or len(values) != 3:
                raise RuntimeError(f"velocity_smoother.{key} must contain [vx, vy, wz].")

        smoother["max_velocity"][0] = speed

        # Preserve a configuration that prohibits reverse motion.
        if smoother["min_velocity"][0] < 0.0:
            smoother["min_velocity"][0] = -speed

        changed.extend([
            "velocity_smoother.max_velocity",
            "velocity_smoother.min_velocity",
        ])

    return changed


# ============================================================================
# Costmap layers and perception profiles
# ============================================================================

def _costmap_parameters(document, name):
    """Read parameters from the standard nested Nav2 costmap namespace."""
    section = document.get(name, {})
    if isinstance(section, dict):
        section = section.get(name, {})
    if isinstance(section, dict):
        section = section.get("ros__parameters", {})
    if not isinstance(section, dict):
        raise RuntimeError(f"Invalid {name}.{name}.ros__parameters.")
    return section


def _merge_plugin_order(robot_plugins, profile_plugins):
    """Preserve robot layer order and insert missing profile layers."""
    for plugins in (robot_plugins, profile_plugins):
        if not isinstance(plugins, list) or not all(
            isinstance(name, str) for name in plugins
        ):
            raise RuntimeError("Costmap plugins must be a list of layer names.")

    result = list(robot_plugins)

    # Insert each missing layer before its next known profile layer.
    # For example, an existing inflation_layer remains after a new voxel_layer.
    for index, name in enumerate(profile_plugins):
        if name in result:
            continue

        insertion = len(result)
        for following in profile_plugins[index + 1:]:
            if following in result:
                insertion = result.index(following)
                break

        result.insert(insertion, name)

    return result


def _merge_robot_and_profile(effective, robot_yaml, profile_yaml):
    """Merge robot navigation settings, then apply repository profile policy."""
    robot = copy.deepcopy(robot_yaml)
    profile = copy.deepcopy(profile_yaml)

    # Localization is reconstructed separately from the same combined file.
    robot.pop("amcl", None)

    for name in ("local_costmap", "global_costmap"):
        robot_params = _costmap_parameters(robot, name)
        profile_params = _costmap_parameters(profile, name)

        if "plugins" in robot_params and "plugins" in profile_params:
            profile_params["plugins"] = _merge_plugin_order(
                robot_params["plugins"],
                profile_params["plugins"],
            )

    # Ordinary lists, including footprints and velocity vectors, use normal
    # replacement. Only ordered costmap plugin lists receive special handling.
    deep_merge(effective, robot)
    deep_merge(effective, profile)


# ============================================================================
# Directional keepout: Humble, social profile C/D and active dialogue
# ============================================================================

def configure_directional_keepout(
    effective_params, *, ros_distro, perception, interaction
):
    """Configure the repository's directional filter on both costmaps."""
    if interaction not in {"none", "dialogue"}:
        raise RuntimeError(f"Unsupported interaction: {interaction!r}.")

    enabled = (
        ros_distro == "humble"
        and perception in {"C", "D"}
        and interaction == "dialogue"
    )

    name = "directional_keepout"

    for costmap in ("global_costmap", "local_costmap"):
        params = _costmap_parameters(effective_params, costmap)
        if not params:
            raise RuntimeError(f"Missing {costmap} parameters.")

        # Keep filters supplied by the robot. Rebuild only our own filter.
        filters = [item for item in params.get("filters", []) if item != name]

        if enabled:
            filters.append(name)
            params[name] = {
                "plugin": "nav2_costmap_2d::KeepoutFilter",
                "enabled": True,
                "filter_info_topic": FILTER_INFO_TOPIC,
                "transform_tolerance": 0.2,
            }
        else:
            params.pop(name, None)

        if filters:
            params["filters"] = filters
        else:
            params.pop("filters", None)

    return enabled


def _directional_filter_actions(use_sim_time):
    """Start the filter information server and its lifecycle manager."""
    return [
        Node(
            package="nav2_map_server",
            executable="costmap_filter_info_server",
            name=FILTER_SERVER_NAME,
            output="screen",
            parameters=[{
                "use_sim_time": use_sim_time,
                "type": 0,
                "filter_info_topic": FILTER_INFO_TOPIC,
                "mask_topic": FILTER_MASK_TOPIC,
                "base": 0.0,
                "multiplier": 1.0,
            }],
        ),
        Node(
            package="nav2_lifecycle_manager",
            executable="lifecycle_manager",
            name="lifecycle_manager_directional_filter",
            output="screen",
            parameters=[{
                "use_sim_time": use_sim_time,
                "autostart": True,
                "node_names": [FILTER_SERVER_NAME],
            }],
        ),
    ]


# ============================================================================
# Nav2 and public/internal NavigateToPose action routing
# ============================================================================

def launch_nav2_with_runtime_profile(context, g1_nav2_share):
    """Build one effective Nav2 YAML and start exactly one navigation stack."""
    controller = LaunchConfiguration("controller").perform(context).strip().lower()
    perception = LaunchConfiguration("perception_profile").perform(context).strip().upper()
    interaction = LaunchConfiguration("interaction").perform(context).strip().lower()
    use_sim_time = LaunchConfiguration("use_sim_time").perform(context)
    gate_value = LaunchConfiguration("enable_navigation_goal_gate").perform(context)
    gate_value = gate_value.strip().lower()

    if controller not in {"dwb", "rpp"}:
        raise RuntimeError(f"Unsupported controller {controller!r}. Expected dwb or rpp.")
    if perception not in {"A", "B", "C", "D"}:
        raise RuntimeError(f"Unsupported perception profile: {perception!r}.")
    if gate_value not in {"true", "false"}:
        raise RuntimeError(f"Invalid enable_navigation_goal_gate: {gate_value!r}.")

    distro = resolve_ros_distro(context)
    speed = resolve_navigation_speed(context)
    params_dir = os.path.join(g1_nav2_share, "params")

    # 1. Start from the repository controller and distribution configuration.
    base_path = os.path.join(params_dir, f"nav2_g1_amcl_{controller}.yaml")
    distro_path = os.path.join(params_dir, "distro_overlays", f"nav2_{distro}.yaml")
    profile_path = os.path.join(
        params_dir, "perception_profiles", f"perception_{perception.lower()}.yaml"
    )

    effective = _load_yaml(base_path, "repository Nav2")
    deep_merge(effective, _load_yaml(distro_path, "Nav2 distribution overlay"))

    # 2. Establish experimental defaults. Explicit robot limits take priority.
    apply_navigation_speed(effective, controller, speed)

    # 3. Preserve robot geometry and layers, then restore social profile policy.
    _merge_robot_and_profile(
        effective,
        _optional_yaml(context, "nav2_params_file"),
        _load_yaml(profile_path, "perception profile"),
    )

    # 4. Configure directional navigation after both costmaps are complete.
    keepout = configure_directional_keepout(
        effective,
        ros_distro=distro,
        perception=perception,
        interaction=interaction,
    )

    odom = LaunchConfiguration("odom_topic", default="").perform(context).strip()
    scan = LaunchConfiguration("scan_topic", default="").perform(context).strip()
    original_scan = LaunchConfiguration(
        "original_scan_topic", default=""
    ).perform(context).strip()

    if odom:
        for node_name in ("controller_server", "bt_navigator", "velocity_smoother"):
            section = effective.get(node_name, {})
            params = section.get("ros__parameters", {})
            if "odom_topic" in params:
                params["odom_topic"] = odom

    if scan:
        primary_names = {"/scan"}
        if original_scan:
            primary_names.add("/" + original_scan.lstrip("/"))

        for costmap_name in ("local_costmap", "global_costmap"):
            costmap = _costmap_parameters(effective, costmap_name)

            for layer in costmap.values():
                if not isinstance(layer, dict):
                    continue

                sources = layer.get("observation_sources", [])
                if isinstance(sources, str):
                    sources = sources.split()
                if not isinstance(sources, list):
                    continue

                for name in sources:
                    source = layer.get(name)
                    if not isinstance(source, dict):
                        continue
                    if source.get("data_type", "LaserScan").rsplit("/", 1)[-1] != "LaserScan":
                        continue

                    current = source.get("topic", "")
                    if current and "/" + current.lstrip("/") in primary_names:
                        source["topic"] = scan

    runtime_path = _write_runtime_yaml(
        f"nav2_{controller}_{distro}_{perception.lower()}_{interaction}",
        effective,
    )

    nav2_action = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("nav2_bringup"),
                "launch",
                "navigation_launch.py",
            )
        ),
        launch_arguments={
            "use_sim_time": use_sim_time,
            "autostart": "true",
            "params_file": runtime_path,
            "namespace": "",
            "map_subscribe_transient_local": "true",
        }.items(),
    )

    if gate_value == "true":
        # The social goal gate owns the public action. Remap the Nav2 action
        # and its service/topic endpoints to the internal action name.
        public = "/navigate_to_pose"
        internal = "/navigate_to_pose_internal"
        suffixes = (
            "",
            "/_action/send_goal",
            "/_action/get_result",
            "/_action/cancel_goal",
            "/_action/feedback",
            "/_action/status",
        )
        remaps = [
            SetRemap(src=public + suffix, dst=internal + suffix)
            for suffix in suffixes
        ]
        nav2_action = GroupAction(actions=[*remaps, nav2_action])

    follow_path = _controller_parameters(effective).get("FollowPath", {})
    speed_key = "max_vel_x" if controller == "dwb" else "desired_linear_vel"

    actions = [
        LogInfo(
            msg=(
                f"[NAV2] distro={distro} | controller={controller} | "
                f"profile={perception} | interaction={interaction} | "
                f"requested_navigation_speed={speed:.2f} m/s | "
                f"FollowPath.{speed_key}={follow_path.get(speed_key)} | "
                f"directional_keepout={keepout} | goal_gate={gate_value} | "
                f"params={runtime_path}"
            )
        )
    ]

    if keepout:
        actions.extend(_directional_filter_actions(use_sim_time.lower() == "true"))

    actions.append(nav2_action)
    return actions