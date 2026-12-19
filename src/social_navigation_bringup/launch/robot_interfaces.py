"""Resolve the primary robot interfaces shared by navigation and social roles."""

import os

import yaml


def _read_yaml(filename):
    """An omitted file contributes no interface settings."""
    if not filename:
        return {}

    path = os.path.abspath(os.path.expanduser(filename))
    try:
        with open(path, encoding="utf-8") as stream:
            document = yaml.safe_load(stream)
    except (OSError, yaml.YAMLError) as exc:
        raise RuntimeError(f"Unable to read robot parameters {path!r}: {exc}") from exc

    if not isinstance(document, dict):
        raise RuntimeError(f"Expected a YAML mapping in {path!r}.")

    return document


def _params(document, *keys):
    section = document
    for key in (*keys, "ros__parameters"):
        if not isinstance(section, dict):
            return {}
        section = section.get(key, {})
    return section if isinstance(section, dict) else {}


def _topic(value):
    """Use absolute names for the repository's root-namespace deployment."""
    if value is None or value == "":
        return ""
    if not isinstance(value, str):
        raise RuntimeError(f"Expected a ROS topic name, received {value!r}.")

    value = value.strip()
    if not value:
        return ""
    if value.startswith("~"):
        raise RuntimeError(f"A shared robot interface needs a public topic: {value!r}")

    return "/" + value.lstrip("/")


def _unique(values):
    return list(dict.fromkeys(value for value in values if value))


def _laser_topics(document):
    """Read LaserScan observation sources, excluding depth point clouds."""
    named_scan = []
    other_scans = []

    for costmap in ("local_costmap", "global_costmap"):
        params = _params(document, costmap, costmap)

        for layer in params.values():
            if not isinstance(layer, dict):
                continue

            sources = layer.get("observation_sources", [])
            if isinstance(sources, str):
                sources = sources.split()
            if not isinstance(sources, list):
                continue

            for source in sources:
                entry = layer.get(source, {})
                if not isinstance(entry, dict):
                    continue

                data_type = entry.get("data_type", "LaserScan")
                if data_type.rsplit("/", 1)[-1] != "LaserScan":
                    continue

                topic = _topic(entry.get("topic"))
                if topic:
                    target = named_scan if source == "scan" else other_scans
                    target.append(topic)

    return _unique(named_scan), _unique(other_scans)


def _select(explicit, candidates, default, argument):
    if explicit:
        return explicit

    candidates = _unique(candidates)
    if len(candidates) > 1:
        raise RuntimeError(
            f"Multiple candidates for {argument}: {', '.join(candidates)}. "
            f"Select the primary interface with {argument}:=..."
        )

    return candidates[0] if candidates else default


def resolve_robot_interfaces(
    *,
    navigation_mode,
    odom_topic="",
    scan_topic="",
    nav2_params_file="",
    amcl_params_file="",
    slam_params_file="",
    interfaces_file="",
):
    """Return shared topics and the original primary scan used by the YAML."""
    defaults = (
        _read_yaml(interfaces_file)
        .get("interfaces", {})
        .get("topics", {})
    )

    default_odom = _topic(
        defaults.get("odom", "/odom")
    )

    default_scan = _topic(
        defaults.get("scan", "/scan")
    )

    if not default_odom or not default_scan:
        raise RuntimeError(
            "Invalid common interface defaults"
        )

    explicit_odom = _topic(odom_topic)
    explicit_scan = _topic(scan_topic)

    nav = _read_yaml(nav2_params_file) if nav2_params_file else {}

    odom_candidates = [
        _topic(_params(nav, node).get("odom_topic"))
        for node in ("controller_server", "bt_navigator", "velocity_smoother")
    ]
    odom = _select(explicit_odom, odom_candidates, default_odom, "odom_topic")

    if navigation_mode == "slam":
        slam = _read_yaml(slam_params_file)
        original = _topic(_params(slam, "slam_toolbox").get("scan_topic"))
        return odom, explicit_scan or original or default_scan, original or default_scan

    amcl = _read_yaml(amcl_params_file)
    original = (
        _topic(_params(amcl, "amcl").get("scan_topic"))
        or (_topic(_params(nav, "amcl").get("scan_topic")) if not amcl_params_file else "")
    )

    if not original:
        named, others = _laser_topics(nav)
        candidates = named or others
        if len(candidates) == 1:
            original = candidates[0]
        elif len(candidates) > 1 and not explicit_scan:
            raise RuntimeError(
                f"Multiple laser topics: {', '.join(candidates)}. "
                "Set scan_topic or specify amcl.ros__parameters.scan_topic."
            )

    return odom, explicit_scan or original or default_scan, original or default_scan

# --------------------------------------------------
# ROBOT CONFIGURATION SELECTION
# --------------------------------------------------

def resolve_robot_configuration(
    *,
    params_dir,
    platform="g1",
    robot_model="",
    controller="dwb",
    navigation_mode="nav2",
    calibrated=False,
    nav2_params_file="",
    amcl_params_file="",
    slam_params_file="",
    odom_topic="",
    scan_topic="",
):
    """Select robot YAMLs and resolve shared interfaces."""

    import re
    from pathlib import Path

    params = Path(params_dir).resolve()

    model = robot_model or (
        "g1" if platform == "g1" else "generic"
    )

    # --------------------------------------------------
    # CONFIGURATION VALIDATION
    # --------------------------------------------------

    if platform not in {"g1", "generic"}:
        raise ValueError("Invalid platform")

    if not re.fullmatch(r"[A-Za-z0-9_-]+", model):
        raise ValueError("Invalid robot model")

    if (platform == "g1") != (model == "g1"):
        raise ValueError(
            "Inconsistent platform and model"
        )

    if navigation_mode not in {"nav2", "slam"}:
        raise ValueError("Unsupported navigation mode")

    if controller not in {"dwb", "rpp"}:
        raise ValueError("Unsupported controller")


    # --------------------------------------------------
    # INDEPENDENT COMPONENT SELECTION
    # --------------------------------------------------

    folder = params / "robots" / model

    generic = params / "robots/generic"

    registered = (
        model != "generic"
        and folder.is_dir()
    )

    def select(path):

        path = Path(path).expanduser().resolve()

        if not path.is_file():

            raise FileNotFoundError(path)

        return str(path)

    nav = amcl = slam = ""

    nav_source = amcl_source = slam_source = ""

    if navigation_mode == "nav2":

        supplied = bool(
            nav2_params_file or amcl_params_file
        )

        # --------------------------------------------------
        # NAVIGATION SOURCE
        # --------------------------------------------------

        if nav2_params_file:

            nav = select(nav2_params_file)

            nav_document = _read_yaml(nav)

            if not any(
                _params(nav_document, name)
                for name in (
                    "controller_server",
                    "planner_server",
                    "bt_navigator",
                )
            ):

                raise ValueError(
                    "Missing Nav2 sections"
                )

            nav_source = "external"

        elif registered and not supplied:

            nav = select(
                folder / "controllers" / f"{controller}.yaml"
                if model == "g1"
                else folder / "nav2.yaml"
            )

            nav_source = "registered"

        else:

            nav = select(
                generic / f"nav2_{controller}.yaml"
            )

            nav_source = "generic"

        # --------------------------------------------------
        # LOCALIZATION SOURCE
        # --------------------------------------------------

        # Dedicated AMCL has priority over embedded AMCL.

        if amcl_params_file:

            amcl = select(amcl_params_file)

            if not _params(_read_yaml(amcl), "amcl"):

                raise ValueError(
                    "Missing dedicated AMCL parameters"
                )

            amcl_source = "external"

        elif (
            nav_source == "external"
            and "amcl" in _read_yaml(nav)
        ):

            if not _params(_read_yaml(nav), "amcl"):

                raise ValueError(
                    "Invalid embedded AMCL parameters"
                )

            amcl_source = "external_combined"

        elif registered and not supplied:

            filename = (
                "amcl_calibrated.yaml"
                if model == "g1" and calibrated
                else "amcl.yaml"
            )

            amcl = select(
                folder / filename
            )

            amcl_source = "registered"

        else:

            amcl = select(
                generic / "amcl.yaml"
            )

            amcl_source = "generic"

    else:

        # Preserve the independent mapping selection.

        if nav2_params_file:

            nav = select(nav2_params_file)

            nav_source = "external"

        if slam_params_file:

            slam = select(slam_params_file)

            slam_source = "external"

        elif registered:

            slam = select(
                folder / "slam.yaml"
            )

            slam_source = "registered"

        else:

            slam = select(
                generic / "slam.yaml"
            )

            slam_source = "generic"

    # --------------------------------------------------
    # SHARED ROBOT INTERFACES
    # --------------------------------------------------

    interfaces = select(
        params / "common/interfaces.yaml"
    )

    nav_interfaces = (
        str(folder / "g1_common.yaml")
        if nav_source == "registered"
        and model == "g1"
        else nav
    )

    amcl_interfaces = (
        str(folder / "amcl.yaml")
        if amcl_source == "registered"
        and model == "g1"
        and calibrated
        else amcl
    )

    odom, scan, original_scan = resolve_robot_interfaces(
        navigation_mode=navigation_mode,
        odom_topic=odom_topic,
        scan_topic=scan_topic,
        nav2_params_file=nav_interfaces,
        amcl_params_file=amcl_interfaces,
        slam_params_file=slam,
        interfaces_file=interfaces,
    )

    return {
        "platform": platform,
        "robot_model": model,
        "controller": controller,
        "navigation_mode": navigation_mode,
        "calibrated": calibrated,

        "nav2_params_file": nav,
        "amcl_params_file": amcl,
        "slam_params_file": slam,

        "nav2_source": nav_source,
        "amcl_source": amcl_source,
        "slam_source": slam_source,

        "nav2_external": nav_source == "external",

        "amcl_external": amcl_source in {
            "external",
            "external_combined",
        },

        "interfaces_file": interfaces,
        "odom_topic": odom,
        "scan_topic": scan,
        "original_scan_topic": original_scan,
    }


# ==================================================
# GENERIC CONFIGURATION PREPARATION
# ==================================================

def prepare_robot_configuration(
    *,
    params_dir,
    platform="g1",
    robot_model="",
    controller="dwb",
    navigation_mode="nav2",
    calibrated=False,
    nav2_params_file="",
    amcl_params_file="",
    slam_params_file="",
    odom_topic="",
    scan_topic="",
):
    """Select independent components and report missing dependencies."""

    import os

    configuration = resolve_robot_configuration(
        params_dir=params_dir,
        platform=platform,
        robot_model=robot_model,
        controller=controller,
        navigation_mode=navigation_mode,
        calibrated=calibrated,
        nav2_params_file=nav2_params_file,
        amcl_params_file=amcl_params_file,
        slam_params_file=slam_params_file,
        odom_topic=odom_topic,
        scan_topic=scan_topic,
    )

    # Reuse the existing hardware requirement metadata.

    requirements = {'amcl.yaml': ['localization_motion_model',
                   'odometry_characteristics',
                   'laser_characteristics',
                   'tf_frames',
                   'map_configuration'],
     'nav2_dwb.yaml': ['robot_geometry',
                       'kinematic_model',
                       'controller_compatibility',
                       'motion_limits',
                       'costmap_configuration',
                       'sensor_interfaces',
                       'perception_layer_parameters',
                       'recovery_behavior_compatibility',
                       'velocity_smoother_configuration'],
     'nav2_rpp.yaml': ['robot_geometry',
                       'kinematic_model',
                       'controller_compatibility',
                       'motion_limits',
                       'costmap_configuration',
                       'sensor_interfaces',
                       'perception_layer_parameters',
                       'recovery_behavior_compatibility',
                       'velocity_smoother_configuration'],
     'slam.yaml': ['mapping_backend',
                   'laser_characteristics',
                   'odometry_characteristics',
                   'tf_frames',
                   'mapping_configuration']}

    references = []

    missing = []

    sources = set()

    for component in ("nav2", "amcl", "slam"):

        source = configuration[
            component + "_source"
        ]

        if not source:

            continue

        sources.add(source)

        if source == "generic":

            path = configuration[
                component + "_params_file"
            ]

            references.append(path)

            missing.extend(
                requirements[
                    os.path.basename(path)
                ]
            )

    return {
        "status": (
            "PREPARATION_REQUIRED"
            if missing
            else "CONFIGURATION_SELECTED"
        ),

        "source": (
            next(iter(sources))
            if len(sources) == 1
            else "mixed"
        ),

        "robot_model": configuration["robot_model"],
        "controller": controller,
        "navigation_mode": navigation_mode,
        "configuration": configuration,
        "reference_files": references,

        "required_information": list(
            dict.fromkeys(missing)
        ),

        "interface_defaults": {
            key: configuration[key]
            for key in (
                "odom_topic",
                "scan_topic",
                "original_scan_topic",
            )
        },

        "runtime_parameters": not bool(missing),
    }


# --------------------------------------------------
# MOTION INTERFACE REVIEW
# --------------------------------------------------

def describe_motion_interfaces(
    *,
    params_dir,
    platform,
    robot_model="",
    review_cmd_vel_topic="",
):
    """Describe motion interfaces without configuring publishers."""

    import copy

    from pathlib import Path

    filename = (
        Path(params_dir)
        / "common/interfaces.yaml"
    )

    interfaces = _read_yaml(filename)["interfaces"]

    motion = interfaces["motion"]

    model = robot_model or (
        "g1" if platform == "g1" else "generic"
    )

    registered = model in motion["robots"]

    selected = copy.deepcopy(
        motion["robots"].get(
            model,
            motion["robots"]["generic"],
        )
    )

    requested = _topic(review_cmd_vel_topic)

    if requested:

        selected["native_cmd_vel_topic"] = requested

        selected["native_message_type"] = None

        selected["status"] = "REVIEW_REQUIRED"

    missing = []

    for key in (
        "native_cmd_vel_topic",
        "motion_monitor_topic",
        "native_message_type",
    ):

        if not selected.get(key):

            missing.append(key)

    return {
        "platform": platform,
        "robot_model": model,
        "registered_motion_reference": registered,
        "common": copy.deepcopy(motion["common"]),
        "native": selected,
        "required_information": missing,
        "requested_topic": requested or None,
        "operational_compatibility_validated": False,
        "runtime_routing_modified": False,
    }
