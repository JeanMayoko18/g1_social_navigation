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


def _amcl_document(document):
    """Copy the AMCL section without importing unrelated ROS nodes."""

    section = document.get("amcl")

    if (
        not isinstance(section, dict)
        or not isinstance(section.get("ros__parameters"), dict)
        or not section["ros__parameters"]
    ):

        raise RuntimeError(
            "Expected non-empty amcl.ros__parameters"
        )

    return {
        "amcl": copy.deepcopy(section)
    }


def _compose_internal_amcl(
    params_dir,
    model_document,
    *,
    robot_model,
    ros_distro=None,
):
    """Compose shared defaults, model parameters and distribution schema."""

    # Shared localization defaults.

    effective = _load_yaml(
        os.path.join(
            params_dir,
            "common",
            "amcl_common.yaml",
        ),
        "common AMCL",
    )

    # Shared algorithm reference.

    deep_merge(
        effective,
        _load_yaml(
            os.path.join(
                params_dir,
                "robots",
                "generic",
                "amcl.yaml",
            ),
            "generic AMCL",
        ),
    )

    # Generic distribution compatibility.

    if ros_distro is not None:

        if ros_distro not in {"foxy", "humble"}:

            raise ValueError(
                "Unsupported ROS distribution"
            )

        deep_merge(
            effective,
            _load_yaml(
                os.path.join(
                    params_dir,
                    "distro_overlays",
                    f"amcl_{ros_distro}_generic.yaml",
                ),
                "generic AMCL distribution",
            ),
        )

    # Registered robot parameters take precedence.

    deep_merge(
        effective,
        model_document,
    )

    # G1 motion model compatibility remains specific
    # to the selected ROS distribution.

    if ros_distro is not None and robot_model == "g1":

        deep_merge(
            effective,
            _load_yaml(
                os.path.join(
                    params_dir,
                    "distro_overlays",
                    f"amcl_{ros_distro}.yaml",
                ),
                "G1 AMCL distribution",
            ),
        )

    return _amcl_document(effective)


def _load_amcl_baseline(
    params_dir,
    filename,
    *,
    robot_model,
    ros_distro=None,
):
    """Load a registered or generic AMCL baseline."""

    selected = _load_yaml(
        filename,
        "selected AMCL",
    )

    # Calibrated G1 parameters extend the standard
    # configuration instead of duplicating it.

    if (
        robot_model == "g1"
        and os.path.basename(filename)
        == "amcl_calibrated.yaml"
    ):

        standard = _load_yaml(
            os.path.join(
                params_dir,
                "robots",
                "g1",
                "amcl.yaml",
            ),
            "standard G1 AMCL",
        )

        deep_merge(
            standard,
            selected,
        )

        selected = standard

    return _compose_internal_amcl(
        params_dir,
        selected,
        robot_model=robot_model,
        ros_distro=ros_distro,
    )


def _selected_amcl_document(
    selection,
    ros_distro=None,
):
    """Load localization without cross-model inheritance."""

    filename = selection.get(
        "amcl_params_file",
        "",
    )

    # External localization is authoritative.

    if selection.get("amcl_external", False):

        return _amcl_document(
            _load_yaml(
                filename or selection["nav2_params_file"],
                "external AMCL",
            )
        )

    if not filename:

        raise RuntimeError(
            "No internal AMCL file selected"
        )

    # A missing external complement must never inherit
    # the registered robot motion model.

    model = (
        "generic"
        if selection.get("amcl_source") == "generic"
        else selection["robot_model"]
    )

    return _load_amcl_baseline(
        os.path.dirname(
            os.path.dirname(
                selection["interfaces_file"]
            )
        ),
        filename,
        robot_model=model,
        ros_distro=ros_distro,
    )


def _build_amcl_configuration(
    context,
    amcl_params_path,
    selection=None,
):
    """Build the selected AMCL configuration."""

    distro = resolve_ros_distro(context)

    params_dir = os.path.join(
        get_package_share_directory("social_nav2"),
        "params",
    )

    # Shared navigation and localization selection.

    if selection is not None:

        effective = _selected_amcl_document(
            selection,
            distro,
        )

        if selection.get("amcl_external", False) or selection.get("amcl_source") == "generic":

            return effective, {"distro": distro}

        model = selection["robot_model"]

    else:

        # Preserve standalone entry points.
        # Dedicated external AMCL has priority.

        external = _optional_yaml(
            context,
            "amcl_params_file",
        )

        if external:

            return (
                _amcl_document(external),
                {"distro": distro},
            )

        combined = _optional_yaml(
            context,
            "nav2_params_file",
        )

        if "amcl" in combined:

            return (
                _amcl_document(combined),
                {"distro": distro},
            )

        if not amcl_params_path:

            raise RuntimeError(
                "Missing AMCL configuration"
            )

        model = "g1"

        effective = _load_amcl_baseline(
            params_dir,
            amcl_params_path,
            robot_model=model,
            ros_distro=distro,
        )

    # Preserve existing deployment overrides for
    # internal localization configurations only.

    params = effective["amcl"]["ros__parameters"]

    for key, argument in (
        ("base_frame_id", "base_frame"),
        ("odom_frame_id", "odom_frame"),
    ):

        value = LaunchConfiguration(
            argument
        ).perform(context)

        if model == "g1":

            params[key] = value

        else:

            params.setdefault(
                key,
                value,
            )

    if model == "g1":

        params["global_frame_id"] = "map"

    else:

        params.setdefault(
            "global_frame_id",
            "map",
        )

    params["use_sim_time"] = (
        LaunchConfiguration(
            "use_sim_time"
        ).perform(context).lower() == "true"
    )

    scan = LaunchConfiguration(
        "scan_topic",
        default="",
    ).perform(context).strip()

    if selection is not None:

        scan = selection.get("scan_topic") or scan

    if scan:

        params["scan_topic"] = scan

    return effective, {"distro": distro}



def _launch_amcl_from_shared_configuration(prepared):
    """Consume the shared navigation and localization YAML."""

    effective = prepared["effective"]
    runtime_path = prepared["runtime_path"]

    distro = prepared["amcl"]["distro"]
    params = effective["amcl"]["ros__parameters"]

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


def _load_common_costmap_configuration():
    """Load robot-independent costmap definitions."""

    config_dir = os.path.join(
        get_package_share_directory("social_costmap"),
        "config",
    )

    common = {}

    for filename in (
        "camera_obstacle_layer.yaml",
        "social_layer.yaml",
        "directional_keepout.yaml",
    ):

        deep_merge(
            common,
            _load_yaml(
                os.path.join(config_dir, filename),
                "common costmap configuration",
            ),
        )

    return common


def _merge_robot_and_profile(effective, robot_yaml, profile_yaml, *, social_only=False):
    """Merge robot navigation settings, then apply repository profile policy."""
    if social_only:

        # External native parameters remain authoritative.

        deep_merge(
            effective,
            robot_yaml,
        )

        effective.pop("amcl", None)

        common = _load_common_costmap_configuration()

        owned = {
            "camera_obstacle_layer",
            "social_layer",
        }

        for name in (
            "local_costmap",
            "global_costmap",
        ):

            current = _costmap_parameters(
                effective,
                name,
            )

            profile = _costmap_parameters(
                profile_yaml,
                name,
            )

            definitions = _costmap_parameters(
                common,
                name,
            )

            if not current or "plugins" not in profile:

                continue

            plugins = current.get("plugins")

            if (
                not isinstance(plugins, list)
                or not all(
                    isinstance(x, str)
                    for x in plugins
                )
            ):

                continue

            # Preserve native layer order.

            native = [
                x
                for x in plugins
                if x not in owned
            ]

            insertion = next(
                (
                    i
                    for i, x in enumerate(native)
                    if isinstance(current.get(x), dict)
                    and str(
                        current[x].get("plugin", "")
                    ).endswith("InflationLayer")
                ),
                len(native),
            )

            # Add only repository-owned perception layers.

            additions = [
                x
                for x in profile["plugins"]
                if x in owned
            ]

            current["plugins"] = (
                native[:insertion]
                + additions
                + native[insertion:]
            )

            for layer in sorted(owned):

                if (
                    layer not in definitions
                    and layer not in profile
                ):

                    continue

                settings = copy.deepcopy(
                    definitions.get(layer, {})
                )

                deep_merge(
                    settings,
                    current.get(layer, {}),
                )

                deep_merge(
                    settings,
                    profile.get(layer, {}),
                )

                current[layer] = settings

        return

    # Common layer definitions are the shared baseline.
    # Preserve robot-specific overrides and profile policy.
    common = _load_common_costmap_configuration()

    deep_merge(common, effective)

    effective.clear()
    effective.update(common)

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
            params[name] = copy.deepcopy(
                _costmap_parameters(
                    _load_common_costmap_configuration(),
                    costmap,
                )[name]
            )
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

def _build_nav2_configuration(
    context,
    g1_nav2_share,
    selection=None,
):
    """Build the existing effective Nav2 configuration."""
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

    params_dir = os.path.join(
        g1_nav2_share,
        "params",
    )

    # External documents use the shared selection mechanism.

    if selection is None and any(
        _optional_yaml(context, key)
        for key in (
            "nav2_params_file",
            "amcl_params_file",
        )
    ):

        report = _select_shared_configuration(
            context,
            g1_nav2_share,
        )

        if report["status"] != "CONFIGURATION_SELECTED":

            raise RuntimeError(
                "Generic complement requires preparation"
            )

        selection = report["configuration"]

    if selection is None:

        model = "g1"

        nav_source = "registered"

        robot_yaml = _load_canonical_g1_navigation(
            params_dir,
            controller,
            historical=True,
        )

    else:

        model = selection["robot_model"]

        nav_source = selection["nav2_source"]

        robot_yaml, _ = _load_selected_robot_documents(
            selection
        )

    # Preserve the existing experimental speed policy
    # for the registered G1 configuration only.

    speed = (
        resolve_navigation_speed(context)
        if nav_source == "registered"
        and model == "g1"
        else None
    )

    profile_yaml = _load_yaml(
        os.path.join(
            params_dir,
            "perception_profiles",
            f"perception_{perception.lower()}.yaml",
        ),
        "perception profile",
    )

    composition = compose_robot_configuration_for_review(
        robot_yaml,
        {},
        profile_yaml,
        ros_distro=distro,
        robot_model=model,
        nav2_source=nav_source,
        controller=controller,
        navigation_speed=speed,
        include_amcl=False,
    )

    effective = composition["navigation"]

    # Reuse the existing directional policy.

    keepout = False

    if all(
        _costmap_parameters(effective, name)
        for name in (
            "local_costmap",
            "global_costmap",
        )
    ):

        keepout = configure_directional_keepout(
            effective,
            ros_distro=distro,
            perception=perception,
            interaction=interaction,
        )

        # Preserve explicitly empty native filter lists.

        if nav_source == "external" and not keepout:

            for name in (
                "local_costmap",
                "global_costmap",
            ):

                if (
                    _costmap_parameters(
                        robot_yaml,
                        name,
                    ).get("filters") == []
                ):

                    _costmap_parameters(
                        effective,
                        name,
                    )["filters"] = []

    odom = LaunchConfiguration("odom_topic", default="").perform(context).strip()
    scan = LaunchConfiguration("scan_topic", default="").perform(context).strip()
    original_scan = LaunchConfiguration(
        "original_scan_topic", default=""
    ).perform(context).strip()

    if selection is not None:

        odom = selection.get("odom_topic") or odom
        scan = selection.get("scan_topic") or scan

        original_scan = (
            selection.get("original_scan_topic")
            or original_scan
        )

    if odom and nav_source == "registered":
        for node_name in ("controller_server", "bt_navigator", "velocity_smoother"):
            section = effective.get(node_name, {})
            params = section.get("ros__parameters", {})
            if "odom_topic" in params:
                params["odom_topic"] = odom

    if scan and nav_source == "registered":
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


    return effective, {
        "controller": controller,
        "perception": perception,
        "interaction": interaction,
        "use_sim_time": use_sim_time,
        "gate_value": gate_value,
        "distro": distro,
        "speed": speed,
        "keepout": keepout,
        "issues": composition["issues"],
    }






def launch_amcl_for_distro(context, amcl_params_path):
    """Preserve the historical AMCL entry point."""

    effective, metadata = _build_amcl_configuration(
        context,
        amcl_params_path,
    )

    prepared = {
        "effective": effective,
        "runtime_path": _write_runtime_yaml(
            f"amcl_{metadata['distro']}",
            effective,
        ),
        "amcl": metadata,
    }

    return _launch_amcl_from_shared_configuration(
        prepared
    )


def launch_nav2_with_runtime_profile(
    context,
    g1_nav2_share,
):
    """Preserve the historical Nav2 entry point."""

    effective, metadata = _build_nav2_configuration(
        context,
        g1_nav2_share,
    )

    if metadata["issues"]:

        raise RuntimeError(
            "Unresolved configuration dependencies: "
            + "; ".join(metadata["issues"])
        )

    prefix = (
        f"nav2_{metadata['controller']}_"
        f"{metadata['distro']}_"
        f"{metadata['perception'].lower()}_"
        f"{metadata['interaction']}"
    )

    prepared = {
        "effective": effective,
        "runtime_path": _write_runtime_yaml(
            prefix,
            effective,
        ),
        "navigation": metadata,
    }

    return _launch_nav2_from_shared_configuration(
        prepared
    )




def _select_shared_configuration(context, nav2_share):
    """Reuse the existing robot configuration selection."""

    import runpy

    def value(name, default=""):

        return LaunchConfiguration(
            name,
            default=default,
        ).perform(context).strip()

    resolver_path = os.path.join(
        get_package_share_directory(
            "social_navigation_bringup"
        ),
        "launch",
        "robot_interfaces.py",
    )

    resolver = runpy.run_path(resolver_path)

    report = resolver["prepare_robot_configuration"](
        params_dir=os.path.join(nav2_share, "params"),
        platform=value("platform", "g1"),
        robot_model=value("robot_model"),
        controller=value("controller", "dwb"),
        navigation_mode="nav2",
        calibrated=(
            value(
                "enable_locomotion_calibration",
                "false",
            ).lower() == "true"
        ),
        nav2_params_file=value("nav2_params_file"),
        amcl_params_file=value("amcl_params_file"),
        odom_topic=value("odom_topic"),
        scan_topic=value("scan_topic"),
    )

    return report


def _load_canonical_g1_navigation(params_dir, controller, *, historical=False):
    """Compose the canonical G1 configuration documents."""

    effective = _load_yaml(
        os.path.join(
            params_dir,
            "common",
            "nav2_common.yaml",
        ),
        "common Nav2 configuration",
    )

    deep_merge(
        effective,
        _load_yaml(
            os.path.join(
                params_dir,
                "robots",
                "generic",
                f"nav2_{controller}.yaml",
            ),
            "shared controller configuration",
        ),
    )

    robot_dir = os.path.join(
        params_dir,
        "robots",
        "g1",
    )

    deep_merge(
        effective,
        _load_yaml(
            os.path.join(
                robot_dir,
                "g1_common.yaml",
            ),
            "G1 common configuration",
        ),
    )

    deep_merge(
        effective,
        _load_yaml(
            os.path.join(
                robot_dir,
                "controllers",
                f"{controller}.yaml",
            ),
            "G1 controller configuration",
        ),
    )

    if historical:
        # Preserve standalone historical settings.
        differences = {'dwb': {'global_costmap': {'global_costmap': {'ros__parameters': {'filters': ['directional_keepout']}}},
                 'local_costmap': {'local_costmap': {'ros__parameters': {'filters': ['directional_keepout']}}}},
         'rpp': {'global_costmap': {'global_costmap': {'ros__parameters': {'inflation_layer': {'cost_scaling_factor': 2.5,
                                                                                               'inflation_radius': 0.8},
                                                                           'static_layer': {'map_topic': '/map_runtime'}}}},
                 'local_costmap': {'local_costmap': {'ros__parameters': {'inflation_layer': {'cost_scaling_factor': 8.0,
                                                                                             'inflation_radius': 0.35}}}},
                 'planner_server': {'ros__parameters': {'expected_planner_frequency': 5.0}}}}
        deep_merge(effective, differences[controller])

    return effective


def _load_g1_distribution_overlay(params_dir, distro):
    """Compose shared ROS schema and G1-specific differences."""

    directory = os.path.join(
        params_dir,
        "distro_overlays",
    )

    base = _load_yaml(
        os.path.join(
            directory,
            f"nav2_{distro}_generic.yaml",
        ),
        "shared distribution schema",
    )

    # Preserve intentional historical parameter absences.

    exclusions = {'foxy': [],
     'humble': [('bt_navigator', 'ros__parameters', 'wait_for_service_timeout')]}

    for path in exclusions[distro]:

        section = base

        for key in path[:-1]:
            section = section[key]

        section.pop(path[-1], None)

    deep_merge(
        base,
        _load_yaml(
            os.path.join(
                directory,
                f"nav2_{distro}.yaml",
            ),
            "G1 distribution differences",
        ),
    )

    return base


def _load_selected_robot_documents(configuration):
    """Load independent navigation and localization sources."""

    params_dir = os.path.dirname(
        os.path.dirname(
            configuration["interfaces_file"]
        )
    )

    source = configuration["nav2_source"]

    model = configuration["robot_model"]

    # Reuse the canonical G1 composition.

    if source == "registered" and model == "g1":

        navigation = _load_canonical_g1_navigation(
            params_dir,
            configuration["controller"],
        )

    else:

        navigation = _load_yaml(
            configuration["nav2_params_file"],
            "selected Nav2",
        )

        # Registered Tiago supplies DWB parameters.

        if source == "registered" and model == "tiago":

            base = _load_yaml(
                os.path.join(
                    params_dir,
                    "robots/generic/nav2_dwb.yaml",
                ),
                "shared DWB",
            )

            deep_merge(
                base,
                navigation,
            )

            navigation = base

    localization = _selected_amcl_document(
        configuration
    )

    navigation.pop("amcl", None)

    return navigation, localization



def prepare_shared_configuration(
    context,
    amcl_params_path,
    nav2_share,
    *,
    review=False,
    report=None,
):
    """Prepare a shared configuration without bypassing existing guards."""

    if report is None:

        report = _select_shared_configuration(
            context,
            nav2_share,
        )

    if (
        not review
        and report["status"] != "CONFIGURATION_SELECTED"
    ):

        raise RuntimeError(
            "Robot configuration requires preparation: "
            + str(report["required_information"])
        )

    selection = report["configuration"]

    navigation, nav_metadata = _build_nav2_configuration(
        context,
        nav2_share,
        selection=selection,
    )

    localization, amcl_metadata = _build_amcl_configuration(
        context,
        amcl_params_path,
        selection=selection,
    )

    issues = list(
        nav_metadata["issues"]
    )

    amcl = localization["amcl"]["ros__parameters"]

    for key in (
        "robot_model_type",
        "scan_topic",
        "base_frame_id",
        "odom_frame_id",
        "global_frame_id",
    ):

        if not amcl.get(key):

            issues.append(
                f"AMCL: missing {key}"
            )

    # Preserve the external document and report
    # incompatible deployment clock settings.

    if (
        selection["amcl_external"]
        and "use_sim_time" in amcl
    ):

        if amcl["use_sim_time"] != (
            nav_metadata["use_sim_time"].lower() == "true"
        ):

            issues.append(
                "External AMCL clock differs from deployment clock"
            )

    issues = list(
        dict.fromkeys(issues)
    )

    complete = (
        report["status"] == "CONFIGURATION_SELECTED"
        and not issues
    )

    if not review and not complete:

        raise RuntimeError(
            "Unresolved configuration dependencies: "
            + "; ".join(issues)
        )

    # AMCL owns its final localization parameters.

    effective = copy.deepcopy(
        navigation
    )

    effective.pop("amcl", None)

    deep_merge(
        effective,
        localization,
    )

    return {
        "effective": effective,

        "runtime_path": _write_runtime_yaml(
            "nav2_amcl",
            effective,
        ),

        "navigation": nav_metadata,
        "amcl": amcl_metadata,
        "selection": selection,
        "report": report,
        "issues": issues,

        # Static completeness is not physical validation.

        "static_complete": complete,
    }


def _launch_nav2_from_shared_configuration(
    prepared,
    *,
    navigation_command_topic="/cmd_vel",
):
    """Consume the shared navigation and localization YAML."""

    effective = prepared["effective"]
    runtime_path = prepared["runtime_path"]

    metadata = prepared["navigation"]

    controller = metadata["controller"]
    perception = metadata["perception"]
    interaction = metadata["interaction"]
    use_sim_time = metadata["use_sim_time"]
    gate_value = metadata["gate_value"]
    distro = metadata["distro"]
    speed = metadata["speed"]
    keepout = metadata["keepout"]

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

    # --------------------------------------------------
    # Navigation interface remappings
    # --------------------------------------------------

    remaps = []

    # Velocity command routing.
    if navigation_command_topic != "/cmd_vel":

        if distro == "humble":
            remaps.extend([
                SetRemap(
                    src="cmd_vel_smoothed",
                    dst=navigation_command_topic,
                ),
                SetRemap(
                    src="behavior_server:cmd_vel",
                    dst=navigation_command_topic,
                ),
            ])

        elif distro == "foxy":
            remaps.append(
                SetRemap(
                    src="cmd_vel",
                    dst=navigation_command_topic,
                )
            )

    # Social navigation action routing.
    if gate_value == "true":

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

        remaps.extend([
            SetRemap(
                src=public + suffix,
                dst=internal + suffix,
            )
            for suffix in suffixes
        ])

    # Apply remappings only to the Nav2 stack.
    if remaps:
        nav2_action = GroupAction(
            scoped=True,
            actions=[
                *remaps,
                nav2_action,
            ],
        )

    follow_path = _controller_parameters(effective).get("FollowPath", {})
    speed_key = "max_vel_x" if controller == "dwb" else "desired_linear_vel"

    actions = [
        LogInfo(
            msg=(
                f"[NAV2] distro={distro} | controller={controller} | "
                f"profile={perception} | interaction={interaction} | "
                f"requested_navigation_speed={speed if speed is not None else 'not applied'} | "
                f"FollowPath.{speed_key}={follow_path.get(speed_key)} | "
                f"cmd_vel_output={navigation_command_topic} | "
                f"directional_keepout={keepout} | goal_gate={gate_value} | "
                f"params={runtime_path}"
            )
        )
    ]

    if keepout:
        actions.extend(_directional_filter_actions(use_sim_time.lower() == "true"))

    actions.append(nav2_action)
    return actions

# ============================================================================
# Independent robot configuration composition
# ============================================================================

def compose_robot_configuration_for_review(
    robot_yaml,
    amcl_yaml,
    profile_yaml,
    *,
    ros_distro,
    robot_model=None,
    amcl_external=False,
    nav2_source="registered",
    amcl_source="registered",
    controller="dwb",
    navigation_speed=None,
    include_amcl=True,
):
    """Compose independent navigation and localization documents."""

    if ros_distro not in {"foxy", "humble"}:

        raise ValueError(
            "Unsupported ROS distribution"
        )

    params_dir = os.path.join(
        get_package_share_directory("social_nav2"),
        "params",
    )

    robot = copy.deepcopy(robot_yaml)

    embedded = robot.pop("amcl", None)

    issues = []

    # --------------------------------------------------
    # EXTERNAL NAVIGATION
    # --------------------------------------------------

    if nav2_source == "external":

        navigation = robot

        _merge_robot_and_profile(
            navigation,
            {},
            profile_yaml,
            social_only=True,
        )

    # --------------------------------------------------
    # INTERNAL NAVIGATION
    # --------------------------------------------------

    else:

        navigation = _load_yaml(
            os.path.join(
                params_dir,
                "common/nav2_common.yaml",
            ),
            "common Nav2",
        )

        if (
            nav2_source == "registered"
            and robot_model == "g1"
        ):

            deep_merge(
                navigation,
                robot,
            )

            deep_merge(
                navigation,
                _load_g1_distribution_overlay(
                    params_dir,
                    ros_distro,
                ),
            )

            if navigation_speed is not None:

                apply_navigation_speed(
                    navigation,
                    controller,
                    navigation_speed,
                )

            # Preserve the existing registered G1 policy.

            _merge_robot_and_profile(
                navigation,
                {},
                profile_yaml,
            )

        else:

            defaults = _load_yaml(
                os.path.join(
                    params_dir,
                    "distro_overlays",
                    f"nav2_{ros_distro}_generic.yaml",
                ),
                "generic Nav2 distribution",
            )

            # Do not introduce an incompatible recovery server.

            if (
                "behavior_server" in robot
                and ros_distro == "foxy"
            ):

                defaults.pop(
                    "recoveries_server",
                    None,
                )

            if (
                "recoveries_server" in robot
                and ros_distro == "humble"
            ):

                defaults.pop(
                    "behavior_server",
                    None,
                )

            robot_controller = robot.get(
                "controller_server", {}
            ).get("ros__parameters", {})

            # Preserve the registered goal checker.

            if any(
                key in robot_controller
                for key in (
                    "goal_checker_plugin",
                    "goal_checker_plugins",
                )
            ):

                defaults.pop(
                    "controller_server",
                    None,
                )

            deep_merge(
                navigation,
                defaults,
            )

            deep_merge(
                navigation,
                robot,
            )

            _merge_robot_and_profile(
                navigation,
                {},
                profile_yaml,
                social_only=True,
            )

    # --------------------------------------------------
    # STATIC CONFIGURATION INSPECTION
    # --------------------------------------------------

    for name in (
        "controller_server",
        "planner_server",
        "bt_navigator",
    ):

        if not navigation.get(
            name, {}
        ).get("ros__parameters"):

            issues.append(
                f"Missing {name}.ros__parameters"
            )

    for name in (
        "local_costmap",
        "global_costmap",
    ):

        values = _costmap_parameters(
            navigation,
            name,
        )

        plugins = values.get("plugins")

        if not isinstance(plugins, list) or not plugins:

            issues.append(
                f"{name}: missing plugin list"
            )

            continue

        if (
            not values.get("robot_radius")
            and not values.get("footprint")
        ):

            issues.append(
                f"{name}: missing robot geometry"
            )

        for layer in plugins:

            if (
                not isinstance(values.get(layer), dict)
                or not values[layer].get("plugin")
            ):

                issues.append(
                    f"{name}.{layer}: missing plugin definition"
                )

    controller_params = navigation.get(
        "controller_server", {}
    ).get("ros__parameters", {})

    if (
        (
            ros_distro == "foxy"
            and "goal_checker_plugins" in controller_params
        )
        or (
            ros_distro == "humble"
            and "goal_checker_plugin" in controller_params
        )
    ):

        issues.append(
            "Goal checker schema requires distribution review"
        )

    if (
        ros_distro == "foxy"
        and "behavior_server" in navigation
    ):

        issues.append(
            "behavior_server requires Foxy compatibility review"
        )

    if (
        ros_distro == "humble"
        and "recoveries_server" in navigation
    ):

        issues.append(
            "recoveries_server requires Humble compatibility review"
        )

    if (
        nav2_source == "registered"
        and robot_model == "tiago"
        and controller != "dwb"
    ):

        issues.append(
            "Registered Tiago supplies DWB only"
        )



    # Preserve the existing review requirement for
    # the previously incomplete G1 RPP profile B.
    # A shared definition is not hardware qualification.

    if (
        nav2_source == "registered"
        and robot_model == "g1"
        and controller == "rpp"
        and "obstacle_layer" in _costmap_parameters(
            profile_yaml,
            "local_costmap",
        ).get("plugins", [])
    ):

        issues.append(
            "G1 RPP profile B: shared obstacle_layer "
            "requires sensor and distribution validation"
        )

    # --------------------------------------------------
    # INDEPENDENT LOCALIZATION COMPOSITION
    # --------------------------------------------------

    localization = {}

    if include_amcl:

        selected = amcl_yaml or (
            {"amcl": embedded}
            if embedded
            else {}
        )

        if amcl_external:

            localization = _amcl_document(
                selected
            )

        else:

            localization = _compose_internal_amcl(
                params_dir,
                selected,
                robot_model=(
                    "generic"
                    if amcl_source == "generic"
                    else robot_model
                ),
                ros_distro=ros_distro,
            )

    effective = copy.deepcopy(
        navigation
    )

    deep_merge(
        effective,
        localization,
    )

    return {
        "purpose": "offline_review",
        "ros_distro": ros_distro,
        "navigation": navigation,
        "localization": localization,
        "effective": effective,
        "issues": issues,
    }
