import importlib.util
import os
import yaml
from launch import LaunchDescription

from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
    SetLaunchConfiguration,
    TimerAction,
)
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch.actions import GroupAction
from launch_ros.actions import SetRemap
from ament_index_python.packages import get_package_share_directory


# =============================================================================
# SHARED NAV2 LAUNCH HELPERS
# =============================================================================

_HELPER_PATH = os.path.join(
    os.path.dirname(os.path.realpath(__file__)),
    "nav2_launch_helpers.py",
)

_HELPER_SPEC = importlib.util.spec_from_file_location(
    "nav2_launch_helpers",
    _HELPER_PATH,
)

if _HELPER_SPEC is None or _HELPER_SPEC.loader is None:
    raise RuntimeError(
        f"Unable to load Nav2 launch helpers: {_HELPER_PATH}"
    )

_NAV2_HELPERS = importlib.util.module_from_spec(
    _HELPER_SPEC
)

_HELPER_SPEC.loader.exec_module(
    _NAV2_HELPERS
)

_yaml_has_twist_mux_config = (
    _NAV2_HELPERS.yaml_has_twist_mux_config
)

_validate_navigation_mode = (
    _NAV2_HELPERS.validate_navigation_mode
)

def _resolve_calibration_flag(context):
    """
    Resolve command compensation independently of odometry
    correction and localization configuration.
    """

    requested = (
        LaunchConfiguration("enable_locomotion_calibration")
        .perform(context)
        .strip()
        .lower()
    )

    if requested not in {"true", "false"}:
        raise RuntimeError(
            "enable_locomotion_calibration must be true or false, "
            f"received {requested!r}."
        )

    #_value = "false" if requested == "true" else "true"

    platform = (
        LaunchConfiguration("platform")
        .perform(context)
        .strip()
        .lower()
    )

    if platform != "g1":
        return "false"

    return requested

def resolve_navigation_goal_gate(context):
    """
    Resolve the Nav2 action-remapping gate flag.

    This launch does not decide whether social navigation requires the gate.
    That policy belongs to social_navigation_bringup/system.launch.py.

    The resolved value is used only to keep the Nav2 action remapping atomic
    with NavigationGoalGate ownership in the higher-level navigation launch.
    """

    requested = (
        LaunchConfiguration("enable_navigation_goal_gate")
        .perform(context)
        .strip()
        .lower()
    )

    if requested not in {"true", "false"}:
        raise RuntimeError(
            "enable_navigation_goal_gate must be true or false, "
            f"received {requested!r}."
        )

    return [
        SetLaunchConfiguration(
            "resolved_navigation_goal_gate",
            requested,
        ),
        LogInfo(
            msg=(
                "[G1 GOAL GATE] "
                f"enabled={requested}"
            )
        ),
    ]

def generate_launch_description():

    # -------------------------
    # Core args
    # -------------------------
    use_sim_time = LaunchConfiguration("use_sim_time")
    start_rviz = LaunchConfiguration("start_rviz")
    navigation_mode = LaunchConfiguration("navigation_mode")
    controller = LaunchConfiguration("controller")
    ros_distro_arg = DeclareLaunchArgument(
        "ros_distro",
        default_value="auto",
        description=(
            "Nav2 API compatibility: auto, foxy or humble. "
            "auto reads the ROS_DISTRO environment variable."
        ),
    )
    
    map_yaml = LaunchConfiguration("map")
    navigation_speed = LaunchConfiguration("navigation_speed")

    resolved_navigation_goal_gate = (
        LaunchConfiguration(
            "resolved_navigation_goal_gate"
        )
    )

    # -------------------------
    # Platform and command routing
    # -------------------------

    platform = LaunchConfiguration("platform")

    navigation_command_topic = LaunchConfiguration(
        "navigation_command_topic"
    )

    mux_output_topic = LaunchConfiguration(
        "mux_output_topic"
    )

    # -------------------------
    # Visual pipeline args
    # -------------------------
    start_visual_odometry = LaunchConfiguration("start_visual_odometry")

    # -------------------------
    # Bridge args
    # -------------------------
    input_odom_topic = LaunchConfiguration("input_odom_topic")
    cloud_topic = LaunchConfiguration("cloud_topic")

    odom_frame = LaunchConfiguration("odom_frame")
    base_frame = LaunchConfiguration("base_frame")
    body_frame = LaunchConfiguration("body_frame")
    frame = LaunchConfiguration("base")
    lidar_frame = LaunchConfiguration("lidar_frame")
    lidar_frame2d = LaunchConfiguration("lidar_frame2d")

    x = LaunchConfiguration("x")
    y = LaunchConfiguration("y")
    z = LaunchConfiguration("z")
    roll = LaunchConfiguration("roll")
    pitch = LaunchConfiguration("pitch")
    yaw_mode = LaunchConfiguration("yaw_mode")

    min_height = LaunchConfiguration("min_height")
    max_height = LaunchConfiguration("max_height")
    range_min = LaunchConfiguration("range_min")
    range_max = LaunchConfiguration("range_max")
    transform_tolerance = LaunchConfiguration("transform_tolerance")
    pc2scan_params_file = LaunchConfiguration("pc2scan_params_file")
    odommodestate_type = LaunchConfiguration("odommodestate_type")

    # -------------------------
    # Locomotion calibration
    # -------------------------

    enable_locomotion_calibration = LaunchConfiguration(
        "enable_locomotion_calibration"
    )
    forward_lateral_compensation_profile = LaunchConfiguration(
        "forward_lateral_compensation_profile"
    )
    forward_heading_compensation_profile = LaunchConfiguration(
        "forward_heading_compensation_profile"
    )

    
    # -------------------------
    # Social navigation args
    # -------------------------
    perception_profile = LaunchConfiguration(
        "perception_profile"
    )


    # -------------------------
    # Paths
    # -------------------------
    
    #humanoid_nav_bridge_share = get_package_share_directory("humanoid_nav_bridge")
    #g1_visual_odometry_share = get_package_share_directory("g1_visual_odometry")

    pc2scan_params_path_nav2 = os.path.join(nav2_share, "params", "unused", "pc2scan.yaml")
    pc2scan_params_path_default = pc2scan_params_path_nav2

    # =============================================================================
    # SHARED NAVIGATION PATHS
    # =============================================================================

    nav2_share = get_package_share_directory(
        "social_nav2"
    )

    common_params_dir = os.path.join(
        nav2_share,
        "params",
        "common",
    )

    twist_mux_params_path = os.path.join(
        common_params_dir,
        "twist_mux.yaml",
    )

    nav2_localization_launch = os.path.join(
        nav2_share,
        "launch",
        "nav2_localization.launch.py",
    )
    slam_launch = os.path.join(
        nav2_share,
        "launch",
        "slam.launch.py",
    )

    # -------------------------
    # yaw_mode -> radians
    # -------------------------
    yaw_rad = PythonExpression([
        "(0.0 if '", yaw_mode, "' == '0' else "
        "1.57079632679 if '", yaw_mode, "' == '90p' else "
        "-1.57079632679 if '", yaw_mode, "' == '90m' else "
        "3.14159265359 if '", yaw_mode, "' == '180' else "
        "(float('", yaw_mode, "') * 3.14159265359 / 180.0))"
    ])

    # -------------------------
    # (1) Bridge launch
    # -------------------------
    bridge_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [
                    FindPackageShare("humanoid_nav_bridge"),
                    "launch",
                    "real_robot_bridge.launch.py",
                ]
            )
        ),
        launch_arguments={
            "use_sim_time": use_sim_time,

            "pc2scan_params_file": pc2scan_params_file,

            "input_odom_topic": input_odom_topic,
            "cloud_topic": cloud_topic,

            "odom_frame": odom_frame,
            "base_frame": base_frame,
            "body_frame": body_frame,
            "lidar_frame": lidar_frame,
            "lidar_frame2d": lidar_frame2d,
            "odommodestate_type": odommodestate_type,

            "x": x,
            "y": y,
            "z": z,
            "roll": roll,
            "pitch": pitch,
            "yaw": yaw_rad,

            "min_height": min_height,
            "max_height": max_height,
            "range_min": range_min,
            "range_max": range_max,
            "transform_tolerance": transform_tolerance,
        }.items(),
    )
    
    # ------------------------------------------------------------------
    # Exclusive navigation branches
    # ------------------------------------------------------------------
    nav2_mode_condition = IfCondition(
        PythonExpression(
            ["'", navigation_mode, "'.lower() == 'nav2'"]
        )
    )
    slam_mode_condition = IfCondition(
        PythonExpression(
            ["'", navigation_mode, "'.lower() == 'slam'"]
        )
    )

    navigation_mode_validation = OpaqueFunction(
        function=_validate_navigation_mode,
    )

    navigation_goal_gate_resolution = (
        OpaqueFunction(
            function=(
                resolve_navigation_goal_gate
            ),
        )
    )

    nav2_stack = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            nav2_localization_launch
        ),
        launch_arguments={
            "use_sim_time": use_sim_time,
            "ros_distro": LaunchConfiguration(
                "ros_distro"
            ),
            "map": map_yaml,
            "base_frame": base_frame,
            "odom_frame": odom_frame,
            "controller": controller,
            "perception_profile": (
                perception_profile
            ),
            "interaction": LaunchConfiguration("interaction"),
            "platform": LaunchConfiguration("platform"),
            "original_scan_topic": LaunchConfiguration("original_scan_topic"),
            "scan_topic": LaunchConfiguration("scan_topic"),
            "odom_topic": LaunchConfiguration("odom_topic"),
            "robot_model": LaunchConfiguration("robot_model"),
            "nav2_params_file": LaunchConfiguration("nav2_params_file"),
            "amcl_params_file": LaunchConfiguration("amcl_params_file"),
            "navigation_command_topic": LaunchConfiguration(
                "navigation_command_topic"
            ),
            "navigation_speed": (
                navigation_speed
            ),
            "enable_navigation_goal_gate": (
                resolved_navigation_goal_gate
            ),
            "enable_locomotion_calibration": (
                enable_locomotion_calibration
            ),
        }.items(),
        condition=nav2_mode_condition,
    )

    def launch_slam_stack(context):
        """Forward robot mapping settings to the SLAM Toolbox launch."""
        params_file = LaunchConfiguration("slam_params_file").perform(context).strip()
        scan_topic = LaunchConfiguration("scan_topic").perform(context).strip()

        slam_base_frame = LaunchConfiguration("slam_base_frame").perform(context).strip()
        slam_odom_frame = LaunchConfiguration("slam_odom_frame").perform(context).strip()
        slam_map_frame = LaunchConfiguration("slam_map_frame").perform(context).strip()

        # Preserve the original frame arguments for launches without a YAML.
        # With a YAML, empty values let the child resolve the robot's frames.
        if not params_file:
            slam_base_frame = slam_base_frame or base_frame.perform(context)
            slam_odom_frame = slam_odom_frame or odom_frame.perform(context)

        return [
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(slam_launch),
                launch_arguments={
                    "use_sim_time": use_sim_time,
                    "slam_params_file": params_file,
                    "scan_topic": scan_topic,
                    "base_frame": slam_base_frame,
                    "odom_frame": slam_odom_frame,
                    "map_frame": slam_map_frame,
                }.items(),
            )
        ]

    slam_stack = OpaqueFunction(
        function=launch_slam_stack,
        condition=slam_mode_condition,
    )

    scan_timing_monitor_wifi = Node(
        package="humanoid_nav_bridge",
        executable="scan_timing_monitor",
        name="scan_timing_monitor_wifi",
        output="screen",
        parameters=[{
            "enable_cloud": False,
            "enable_scan_robot": False,
            "enable_scan": True,
            "enable_amcl": True,

            "enable_tf_check": True,

            # Check the same temporal chain required by AMCL.
            "enable_odom_scan_tf_check": True,

            # Check the complete localization chain.
            "enable_map_scan_tf_check": True,

            # Check the latest AMCL localization transform.
            "enable_map_odom_tf_check": True,

            "scan_frame": "nav_laser_fixed",
            "odom_frame": "odom",
            "map_frame": "map",

            # Do not block the executor.
            "tf_lookup_timeout_sec": 0.0,

            "sample_every_n": 10,
            "report_period_sec": 5.0,
            "immediate_tf_sample_every_n": 5,

            "age_change_threshold": 0.20,
            "hz_change_threshold": 1.00,
            "stale_timeout_sec": 3.0,
        }],
    )

    # =====================================================================
    # Command selection
    # =====================================================================
    #
    # G1:
    #   Nav2     -> /cmd_vel
    #   Teleop   -> /cmd_vel_teleop
    #   UMBmark  -> /cmd_vel_umbmark
    #
    #   twist_mux -> /cmd_vel_mux
    #
    # Generic platforms:
    #   Nav2     -> /cmd_vel_nav_raw
    #   Teleop   -> /cmd_vel_teleop
    #
    #   twist_mux -> /cmd_vel
    #
    # Command compensation is performed downstream of twist_mux.
    # =====================================================================

    def launch_twist_mux(context):

        robot_platform = (
            platform.perform(context)
            .strip()
            .lower()
        )

        nav_topic = (
            navigation_command_topic
            .perform(context)
            .strip()
        )

        output_topic = (
            mux_output_topic
            .perform(context)
            .strip()
        )

        if not nav_topic or not output_topic:
            raise RuntimeError(
                "Navigation and mux output topics must not be empty."
            )

        if _yaml_has_twist_mux_config(twist_mux_params_path):

            with open(
                twist_mux_params_path,
                "r",
                encoding="utf-8",
            ) as stream:
                config = yaml.safe_load(stream)

            root = config.get("twist_mux") or config.get("/**")

            mux_params = root["ros__parameters"]

        else:

            mux_params = {
                "topics": {
                    "nav": {
                        "topic": nav_topic,
                        "timeout": 0.3,
                        "priority": 50,
                    },
                    "teleop": {
                        "topic": "/cmd_vel_teleop",
                        "timeout": 0.3,
                        "priority": 100,
                    },
                }
            }

        # Preserve the configured priorities, timeouts and locks.
        topics = mux_params["topics"]

        # Always connect Nav2 directly to the multiplexer.
        topics["nav"]["topic"] = nav_topic

        # UMBmark is specific to the current G1 calibration setup.
        if robot_platform == "g1":

            topics.setdefault(
                "umbmark",
                {
                    "topic": "/cmd_vel_umbmark",
                    "timeout": 0.3,
                    "priority": 90,
                },
            )

        else:
            topics.pop("umbmark", None)

        # twist_mux publishes on cmd_vel_out.
        # The output is controlled through ROS remapping.
        mux_params.pop("output_topic", None)

        # Prevent command feedback loops.
        input_topics = [
            entry["topic"].lstrip("/")
            for entry in topics.values()
        ]

        reserved_topics = [output_topic.lstrip("/")]

        if robot_platform == "g1":
            reserved_topics.extend([
                "cmd_vel_nav_scaled",
                "cmd_vel_rlsar",
            ])

        all_topics = input_topics + reserved_topics

        if len(set(all_topics)) != len(all_topics):
            raise RuntimeError(
                f"Command topic collision detected: {all_topics}"
            )

        return [
            LogInfo(
                msg=(
                    f"[COMMAND MUX] "
                    f"platform={robot_platform} | "
                    f"nav={nav_topic} | "
                    f"output={output_topic}"
                )
            ),

            Node(
                package="twist_mux",
                executable="twist_mux",
                name="social_twist_mux",
                output="screen",

                parameters=[
                    mux_params,
                    {
                        "use_sim_time": use_sim_time,
                    },
                ],

                remappings=[
                    ("cmd_vel_out", output_topic),
                ],
            ),
        ]

    twist_mux_node = OpaqueFunction(
        function=launch_twist_mux,
    )
    
    # =====================================================================
    # Command compensation
    # =====================================================================
    #
    # The selected velocity command is processed after arbitration.
    #
    # G1:
    #   /cmd_vel_mux -> calibration -> /cmd_vel_nav_scaled
    #
    #   enable_calibration = true:
    #       Apply the selected compensation profiles.
    #
    #   enable_calibration = false:
    #       Forward the original Twist without modification.
    #
    # Generic platforms:
    #   The G1-specific calibration stage is not launched.
    # =====================================================================

    def launch_locomotion_calibration(context):

        robot_platform = (
            platform.perform(context)
            .strip()
            .lower()
        )

        if robot_platform != "g1":
            return []

        enable_calibration = _resolve_calibration_flag(
            context
        )

        return [

            LogInfo(
                msg=[
                    "[COMMAND COMPENSATION] ",
                    "enabled=", enable_calibration,
                    " | input=", mux_output_topic,
                    " | output=/cmd_vel_nav_scaled",
                ]
            ),

            GroupAction(
                scoped=True,
                actions=[

                    IncludeLaunchDescription(

                        PythonLaunchDescriptionSource(
                            os.path.join(
                                nav2_share,
                                "launch",
                                "locomotion_calibration.launch.py",
                            )
                        ),

                        launch_arguments={

                            "use_sim_time": use_sim_time,

                            "enable_calibration": (
                                enable_calibration
                            ),

                            "forward_lateral_compensation_profile": (
                                forward_lateral_compensation_profile
                            ),

                            "forward_heading_compensation_profile": (
                                forward_heading_compensation_profile
                            ),

                            "input_topic": mux_output_topic,

                            "output_topic": "/cmd_vel_nav_scaled",

                        }.items(),
                    ),
                ],
            ),
        ]

    locomotion_calibration = OpaqueFunction(
        function=launch_locomotion_calibration,
    )

    # =====================================================================
    # QoS adaptation
    # =====================================================================
    #
    # G1:
    #   /cmd_vel_nav_scaled -> QoS adapter -> /cmd_vel_rlsar
    #
    # Generic platforms:
    #   The robot receives the selected command directly
    #   from twist_mux.
    # =====================================================================

    def launch_qos_adapter(context):

        robot_platform = (
            platform.perform(context)
            .strip()
            .lower()
        )

        if robot_platform != "g1":
            return []

        return [

            GroupAction(
                scoped=True,
                actions=[

                    IncludeLaunchDescription(

                        PythonLaunchDescriptionSource(
                            os.path.join(
                                get_package_share_directory(
                                    "cmd_vel_qos_adapter"
                                ),
                                "launch",
                                "cmd_vel_qos_adapter.launch.py",
                            )
                        ),

                        launch_arguments={

                            "use_sim_time": use_sim_time,

                            "input_topic": "/cmd_vel_nav_scaled",

                            "output_topic": "/cmd_vel_rlsar",

                        }.items(),
                    ),
                ],
            ),
        ]

    qos_adapter = OpaqueFunction(
        function=launch_qos_adapter,
    )

    # -------------------------
    # RViz
    # -------------------------
    rviz__ = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("nav2_bringup"),
                "launch",
                "rviz_launch.py",
            )
        ),
        launch_arguments={"use_sim_time": use_sim_time}.items(),
        condition=IfCondition(start_rviz),
    )
    rviz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("nav2_bringup"),
                "launch",
                "rviz_launch.py",
            )
        ),
        launch_arguments={
            "use_sim_time": use_sim_time,
            "rviz_config": os.path.join(
                nav2_share,
                "rviz",
                "nav2_view.rviz",
            ),
        }.items(),
        condition=IfCondition(start_rviz),
    )

    log_params = LogInfo(
        msg=[
            "G1 REAL ROBOT BRINGUP | mode = ", navigation_mode,
            " | map = ", map_yaml,
            " | controller = ", controller,
            " | navigation speed = ", navigation_speed, " m/s",
        ]
    )

    # 3. map_republisher
    map_republisher = Node(
        package="social_nav2",
        executable="map_republisher",
        name="map_republisher",
        output="screen",
        condition=nav2_mode_condition,
    )

    # -------------------------
    # Startup order
    # -------------------------
    
    scan_timing_monitor_wifi_delayed = TimerAction(
        period=49.0,
        actions=[scan_timing_monitor_wifi]
    )
    

    bridge_delayed = TimerAction(
        period=2.0,
        actions=[bridge_launch],
    )

    map_republisher_delayed = TimerAction(
        period=2.0,
        actions=[map_republisher],
    )

    #nav_scaler_delayed = TimerAction(period=12.0, actions=[cmd_vel_nav_scalers])
    locomotion_calibration_delayed = TimerAction(period=12.0, actions=[locomotion_calibration])
    twist_mux_delayed = TimerAction(period=13.0, actions=[twist_mux_node])
    qos_adapter_delayed = TimerAction(period=14.0, actions=[qos_adapter])

    rviz_delayed = TimerAction(period=15.0, actions=[rviz])

    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="false", description="Real robot: keep false unless /clock exists",),
        DeclareLaunchArgument("start_rviz", default_value="false", description="Start RViz (true/false).", ),
        DeclareLaunchArgument("start_visual_odometry", default_value="true", description="Start visual odometry pipeline.", ),
        DeclareLaunchArgument(
            "navigation_mode",
            default_value="nav2",
            description=(
                "Exclusive navigation branch: nav2 for map localization "
                "and navigation, or slam for online mapping."
            ),
        ),
        DeclareLaunchArgument(
            "map",
            default_value=os.path.join(
                os.path.expanduser("~"),
                "g1_ws",
                "maps",
                "mic.yaml",
            ),
            description="Existing map YAML used only when navigation_mode=nav2.",
        ),

        DeclareLaunchArgument("input_odom_topic", default_value="/dog_odom"),
        DeclareLaunchArgument("cloud_topic", default_value="/utlidar/cloud_livox_mid360"),
        DeclareLaunchArgument("odom_frame", default_value="odom"),
        DeclareLaunchArgument("base_frame", default_value="base_footprint"),
        DeclareLaunchArgument("body_frame", default_value="robot_center"),
        DeclareLaunchArgument("base", default_value="base"),
        DeclareLaunchArgument("lidar_frame", default_value="livox_frame"),
        DeclareLaunchArgument("lidar_frame2d", default_value="livox_2d"),

        DeclareLaunchArgument(
            "pc2scan_params_file",
            default_value=pc2scan_params_path_default,
            description="YAML params for pointcloud_to_laserscan",
        ),

        DeclareLaunchArgument("x", default_value="0.0"),
        DeclareLaunchArgument("y", default_value="0.0"),
        DeclareLaunchArgument("z", default_value="0.0"),
        DeclareLaunchArgument("roll", default_value="0.0"),
        DeclareLaunchArgument("pitch", default_value="0.0"),
        DeclareLaunchArgument(
            "yaw_mode",
            default_value="0",
            description="Yaw LiDAR: '0','90p','90m','180' OR numeric degrees like '45'",
        ),

        DeclareLaunchArgument(
            "controller",
            default_value="dwb",
            description=(
                "Nav2 path controller: dwb or rpp. "
                "Ignored when navigation_mode=slam."
            ),
        ),

        DeclareLaunchArgument(
            "perception_profile",
            default_value="A",
            description=(
                "Navigation perception profile: "
                "A=LiDAR, "
                "B=LiDAR+camera, "
                "C=LiDAR+social, "
                "D=LiDAR+camera+social"
            ),
        ),

        DeclareLaunchArgument(
            "navigation_speed",
            default_value="0.20",
            description=(
                "Experimental Nav2 maximum linear speed in m/s. "
                "Supported values: 0.11, 0.12, 0.16, 0.20, 0.25, 0.30, 0.35. "
                "Applied to DWB max_vel_x/max_speed_xy or to RPP "
                "desired_linear_vel."
            ),
        ),
        
        DeclareLaunchArgument(
            "interaction",
            default_value="none",
            choices=["none", "dialogue"],
            description="Social interaction policy.",
        ),
        # Optional robot configuration files.
        DeclareLaunchArgument("nav2_params_file", default_value=""),
        DeclareLaunchArgument("amcl_params_file", default_value=""),
        DeclareLaunchArgument("slam_params_file", default_value=""),

        # An empty value lets SLAM Toolbox use the robot YAML or its
        # repository default. An explicit scan topic takes priority.
        DeclareLaunchArgument("scan_topic", default_value=""),

        # Optional frame overrides for mapping.
        DeclareLaunchArgument("slam_base_frame", default_value=""),
        DeclareLaunchArgument("slam_odom_frame", default_value=""),
        DeclareLaunchArgument("slam_map_frame", default_value=""),

        DeclareLaunchArgument(
            "platform",
            default_value="g1",
            choices=["g1", "generic"],
            description="Select the robot platform for velocity command routing.",
        ),
        DeclareLaunchArgument("robot_model", default_value=""),
        DeclareLaunchArgument("odom_topic", default_value=""),
        DeclareLaunchArgument("original_scan_topic", default_value=""),
        DeclareLaunchArgument(
            "mux_output_topic",
            default_value=PythonExpression([
                "'/cmd_vel_mux' if '",
                LaunchConfiguration("platform"),
                "' == 'g1' else '/cmd_vel'"
            ]),
            description="Velocity command selected by twist_mux.",
        ),
        DeclareLaunchArgument(
            "navigation_command_topic",
            default_value=PythonExpression([
                "'/cmd_vel' if '",
                LaunchConfiguration("platform"),
                "' == 'g1' else '/cmd_vel_nav_raw'"
            ]),
        ),
        DeclareLaunchArgument(
            "enable_navigation_goal_gate",
            default_value="false",
            choices=["true", "false"],
            description=(
                "Enable Nav2 action remapping for the external "
                "NavigationGoalGate. The higher-level system launch "
                "owns the activation policy."
            ),
        ),


        DeclareLaunchArgument("min_height", default_value="0.05"),
        DeclareLaunchArgument("max_height", default_value="0.25"),
        DeclareLaunchArgument("range_min", default_value="0.45"),
        DeclareLaunchArgument("range_max", default_value="8.0"),
        DeclareLaunchArgument("transform_tolerance", default_value="0.1"),

        DeclareLaunchArgument(
            "odommodestate_type",
            default_value="unitree_go/msg/SportModeState",
            description="Exact ROS 2 type for /odommodestate",
        ),

        DeclareLaunchArgument(
            "forward_lateral_compensation_profile",
            default_value="previous_reference_scaled",
            description=(
                "Forward lateral compensation profile."
            ),
        ),

        DeclareLaunchArgument(
            "forward_heading_compensation_profile",
            default_value="previous_reference_scaled",
            description=(
                "Forward heading compensation profile."
            ),
        ),

        DeclareLaunchArgument(
            "enable_locomotion_calibration",
            default_value="false",
            description=(
                "Enable command-level locomotion calibration."
            ),
        ),

        DeclareLaunchArgument(
            "locomotion_calibration_profile",
            default_value="previous_reference_scaled",
            description=(
                "Locomotion calibration profile loaded by the "
                "G1 locomotion calibration sub-launch."
            ),
        ),


        ros_distro_arg,

        navigation_mode_validation,
        navigation_goal_gate_resolution,

        log_params,

        # --------------------------------------------------
        # Command execution pipeline
        # --------------------------------------------------

        twist_mux_node,
        locomotion_calibration,
        qos_adapter,

        # --------------------------------------------------
        # Navigation or mapping
        # --------------------------------------------------

        nav2_stack,
        slam_stack,

        # --------------------------------------------------
        # Supporting services
        # --------------------------------------------------

        map_republisher_delayed,

        rviz_delayed,
    ])
