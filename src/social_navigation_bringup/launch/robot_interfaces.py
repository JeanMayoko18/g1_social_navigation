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
):
    """Return shared topics and the original primary scan used by the YAML."""
    explicit_odom = _topic(odom_topic)
    explicit_scan = _topic(scan_topic)

    nav = _read_yaml(nav2_params_file) if nav2_params_file else {}

    odom_candidates = [
        _topic(_params(nav, node).get("odom_topic"))
        for node in ("controller_server", "bt_navigator", "velocity_smoother")
    ]
    odom = _select(explicit_odom, odom_candidates, "/odom", "odom_topic")

    if navigation_mode == "slam":
        slam = _read_yaml(slam_params_file)
        original = _topic(_params(slam, "slam_toolbox").get("scan_topic"))
        return odom, explicit_scan or original or "/scan", original or "/scan"

    amcl = _read_yaml(amcl_params_file)
    original = (
        _topic(_params(amcl, "amcl").get("scan_topic"))
        or _topic(_params(nav, "amcl").get("scan_topic"))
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

    return odom, explicit_scan or original or "/scan", original or "/scan"