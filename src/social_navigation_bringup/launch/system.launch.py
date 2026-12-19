"""
G1 navigation and social system entry point.

FLOW
====


                    system.launch.py
                           |
                           v
                    system_resolver
                           |
          +----------------+----------------+
          |                |                |
       profile         deployment       interaction
       A/B/C/D         role placement   none/dialogue
          |                |                |
          +----------------+----------------+
                           |
                           v
                      local roles
                           |
          +----------------+----------------+
          |                |                |
      perception       navigation         speech
      social decision  explanation        dialogue
      visualization
                           |
                           v
                    role launch files


                    TEXT PRODUCERS

ExplanationNode --------------------------+
                                          |
NavigationInteractionSpeech --------------+---> /explainability/text
                                          |
NavigationGoalGate -----------------------+
                                          |
future ROS4HRI adapter -------------------+
                                                   |
                                                   v
                                      +-------------------------+
                                      | speech.launch.py        |
                                      |                         |
                                      | PiperTTSNode            |
                                      |   ONE queue             |
                                      |   Piper synthesis       |
                                      |   audio backend         |
                                      +------------+------------+
                                                   |
                                                   v
                                  /explainability/speech_status

Matrix

                    pc_all   robot_all   robot_perception   pc_perception
vision_inference       PC       Robot           PC                PC
social_perception      PC       Robot          Robot               PC
social_decision        PC       Robot           PC                PC
navigation             PC       Robot           PC                PC
explanation / LLM      PC       Robot           PC                PC
speech                 PC       Robot          Robot              Robot
visualization          PC        PC             PC                PC

                   SYSTEM CONFIGURATION
                         │
       ┌─────────────────┼─────────────────┐
       ▼                 ▼                 ▼
    PROFILE          INTERACTION       DEPLOYMENT
    A/B/C/D         none/dialogue      role → host
                                           │
                            ┌──────────────┴──────────────┐
                            ▼                             ▼
                         host=pc                      host=robot
                            │                             │
                     local active roles            local active roles
                            │                             │
                            └──────── ROS 2 ─────────────┘

                                     +
                              rl_sar separately
                              on the G1 robot
IMPORTANT
=========
rl_sar is NOT launched here.

The robot hardware stack must be started independently.

This launch consumes the interfaces provided by the hardware stack
but never owns:
    - LiDAR hardware
    - RealSense hardware
    - IMU hardware
    - canonical odometry
    - hardware TF
    - low-level G1 control
"""
from g1_social_common import DEFAULT_DIALOGUE_LANGUAGE, supported_languages

import importlib.util
import os

from ament_index_python.packages import (
    get_package_share_directory,
)

from launch import LaunchDescription
from launch.actions import GroupAction
from launch_ros.actions import SetRemap
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
    RegisterEventHandler,
    TimerAction,
)
from launch.event_handlers import OnProcessExit
from launch_ros.actions import Node
from launch.conditions import IfCondition

from launch.launch_description_sources import (
    PythonLaunchDescriptionSource,
)

from launch.substitutions import LaunchConfiguration


def _load_system_resolver():
    package_share = get_package_share_directory("social_navigation_bringup")

    resolver_path = os.path.join(
        package_share,
        "launch",
        "system_resolver.py",
    )

    spec = importlib.util.spec_from_file_location(
        "g1_social_bringup_system_resolver",
        resolver_path,
    )

    if spec is None or spec.loader is None:
        raise RuntimeError(
            f"Unable to load system resolver: {resolver_path}"
        )

    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)

    return module

def _start_after_readiness(
    event,
    context,
    actions,
    label,
    start_on_failure=False,
):
    """
    Start dependent launch actions after the readiness process exits.

    Normal path:
        readiness succeeds -> start dependent subsystem.

    Optional fallback:
        readiness fails -> start dependent subsystem anyway when
        start_on_failure=True.
    """
    del context

    if event.returncode == 0:
        return [
            LogInfo(
                msg=(
                    f"[IMAGE INGRESS READY] {label} readiness passed. "
                    "Starting dependent subsystem."
                )
            ),
            *actions,
        ]

    if start_on_failure:
        return [
            LogInfo(
                msg=(
                    f"[IMAGE INGRESS FALLBACK] {label} readiness FAILED "
                    f"(returncode={event.returncode}). "
                    "Starting dependent subsystem without readiness dependency."
                )
            ),
            *actions,
        ]

    return [
        LogInfo(
            msg=(
                f"[IMAGE INGRESS READY] {label} readiness FAILED "
                f"(returncode={event.returncode}). "
                "Dependent subsystem will NOT be started."
            )
        )
    ]


# ==================================================
# ROBOT CONFIGURATION REVIEW
# ==================================================

def _camera_config(model, transport, remote, config_file=""):
    """Resolve the hardware inputs and the shared YOLO, fusion and RViz topics."""
    from pathlib import Path
    import yaml
    from rclpy.validate_full_topic_name import validate_full_topic_name

    path = Path(get_package_share_directory("social_nav2")) / "params/common/interfaces.yaml"
    registry = yaml.safe_load(path.read_text())["interfaces"]["perception"]
    key = model.lower().replace("-", "_")
    default = "unitree" if key.startswith("unitree") else registry["default"]
    overrides = {}
    if config_file:
        overrides = yaml.safe_load(Path(config_file).expanduser().read_text())
        if not isinstance(overrides, dict):
            raise ValueError("camera_config_file must contain a YAML mapping")
    profile = overrides.pop("profile", registry["models"].get(key, default))
    if not isinstance(profile, str) or profile not in registry["profiles"]:
        raise ValueError(f"Unknown camera profile: {profile}")
    inputs = dict(registry["profiles"][profile])
    allowed = {"rgb_topic", "depth_topic", "camera_info_topic", "rgb_camera_info_topic",
               "camera_optical_frame", "register_depth", "transport"}
    unknown = set(overrides) - allowed
    if unknown:
        raise ValueError(f"Unknown camera settings: {unknown}")
    inputs.update(overrides)
    if not isinstance(inputs.get("register_depth"), bool):
        raise ValueError("register_depth must be true or false")
    register = inputs["register_depth"]
    topics = ["rgb_topic", "depth_topic", "camera_info_topic"]
    if register:
        topics.append("rgb_camera_info_topic")
    for name in topics:
        if not isinstance(inputs.get(name), str) or not inputs[name]:
            raise ValueError(f"Missing camera setting: {name}")
        validate_full_topic_name(inputs[name])
    frame = inputs.get("camera_optical_frame")
    if not isinstance(frame, str) or not frame or frame.startswith("/") or any(ch.isspace() for ch in frame):
        raise ValueError("Invalid camera_optical_frame")
    if transport == "auto":
        transport = inputs["transport"]
    if transport not in ("raw", "compressed"):
        raise ValueError(f"Invalid camera transport: {transport}")
    rgb_topic = inputs["rgb_topic"]
    if remote:
        rgb_topic = (
            "/perception/transport/color" if transport == "compressed"
            else "/perception/ingress/color/image_raw"
        )
    # Unaligned depth needs registration even on the camera host.
    ingress = remote or register
    return {
        "model": model,
        "profile": profile,
        "transport": transport,
        "register_depth": register,
        "rgb_input": inputs["rgb_topic"],
        "depth_input": inputs["depth_topic"],
        "camera_info_input": inputs["camera_info_topic"],
        "rgb_camera_info_input": inputs.get("rgb_camera_info_topic", inputs["camera_info_topic"]),
        "rgb_topic": rgb_topic,
        "depth_topic": "/perception/ingress/aligned_depth/image_raw" if ingress else inputs["depth_topic"],
        "camera_info_topic": "/perception/ingress/aligned_depth/camera_info" if ingress else inputs["camera_info_topic"],
        "camera_optical_frame": frame,
    }


def _load_review_functions(path):
    """Load configuration functions without starting a launch."""
    import runpy
    return runpy.run_path(str(path))


def _review_robot_configuration(context):
    """Resolve and inspect a robot configuration without starting nodes."""

    import json
    import yaml

    from pathlib import Path

    def value(name, default=""):
        return LaunchConfiguration(
            name,
            default=default,
        ).perform(context).strip()

    bringup_share = Path(
        get_package_share_directory(
            "social_navigation_bringup"
        )
    )

    nav2_share = Path(
        get_package_share_directory("social_nav2")
    )

    params = nav2_share / "params"

    resolver = _load_review_functions(
        bringup_share / "launch/robot_interfaces.py"
    )

    report = resolver["prepare_robot_configuration"](
        params_dir=params,
        platform=value("platform", "g1"),
        robot_model=value("robot_model"),
        controller=value("controller", "dwb"),
        navigation_mode=value("navigation_mode", "nav2"),
        calibrated=(
            value("enable_locomotion_calibration", "false")
            == "true"
        ),
        nav2_params_file=value("nav2_params_file"),
        amcl_params_file=value("amcl_params_file"),
        slam_params_file=value("slam_params_file"),
        odom_topic=value("odom_topic"),
        scan_topic=value("scan_topic"),
    )

    messages = [
        "[CONFIGURATION REVIEW]",
        json.dumps(report, indent=2),
        "[CAMERA INTERFACE REVIEW] " + json.dumps(_camera_config(
            report["configuration"]["robot_model"],
            value("camera_transport", "auto"),
            value("host") != value("camera_host", "robot"),
            value("camera_config_file"),
        ), indent=2),
    ]

    motion = resolver["describe_motion_interfaces"](
        params_dir=params,
        platform=report["configuration"]["platform"],
        robot_model=report["configuration"]["robot_model"],
        review_cmd_vel_topic=value("review_cmd_vel_topic"),
    )

    messages.append(
        "[MOTION INTERFACE REVIEW] "
        + json.dumps(motion, indent=2)
    )

    if value("navigation_mode", "nav2") == "nav2":

        from launch import LaunchContext

        helpers = _load_review_functions(
            nav2_share / "launch/nav2_launch_helpers.py"
        )

        profile = value("profile", "A").upper()

        review_context = LaunchContext()

        review_context.launch_configurations.update({

            "controller": value("controller", "dwb"),

            "perception_profile": profile,

            "interaction": value("interaction", "none"),

            "ros_distro": value("ros_distro", "auto"),

            "navigation_speed": value(
                "navigation_speed",
                "0.20",
            ),

            "use_sim_time": value(
                "use_sim_time",
                "false",
            ),

            "base_frame": value(
                "base_frame",
                "base_footprint",
            ),

            "odom_frame": value(
                "odom_frame",
                "odom",
            ),

            "enable_navigation_goal_gate": (
                "true"
                if profile in {"C", "D"}
                else "false"
            ),
        })

        result = helpers["prepare_shared_configuration"](
            review_context,
            None,
            str(nav2_share),
            review=True,
            report=report,
        )

        messages.append(
            f"[CONFIGURATION] {result['runtime_path']}"
        )

        messages.append(
            f"[STATIC COMPLETE] {result['static_complete']}"
        )

        for issue in result["issues"]:

            messages.append(
                f"[REVIEW REQUIRED] {issue}"
            )

    messages.append(
        "[OK] Configuration review only"
    )

    messages.append(
        "[OK] No robot nodes requested"
    )

    return [LogInfo(msg=message) for message in messages]


def _resolve_and_launch(context):

    # Configuration inspection must precede all node creation.
    review = LaunchConfiguration(
        "configuration_review",
        default="false",
    ).perform(context).strip().lower()

    if review == "true":
        return _review_robot_configuration(context)

    resolver = _load_system_resolver()

    profile = LaunchConfiguration("profile").perform(context)
    interaction = LaunchConfiguration("interaction").perform(context)
    deployment = LaunchConfiguration("deployment").perform(context)
    host = LaunchConfiguration("host").perform(context)
    ros_distro = LaunchConfiguration("ros_distro").perform(context)
    map_yaml = LaunchConfiguration("map").perform(context)
    language = LaunchConfiguration("language").perform(context).strip().lower()
    anticipatory_planning_enabled = LaunchConfiguration(
        "anticipatory_planning_enabled"
    ).perform(context).strip().lower()

    platform = LaunchConfiguration("platform").perform(context)
    motion_cmd_vel_topic = (
    "/cmd_vel_rlsar" if platform == "g1" else "/cmd_vel"
)

    demo_robot_only_single_yes = LaunchConfiguration(
        "demo_robot_only_single_yes"
    ).perform(context).strip().lower()

    turn_cue_enabled = LaunchConfiguration(
        "turn_cue_enabled"
    ).perform(context).strip().lower()

    manager_type = LaunchConfiguration(
        "collaboration_manager_type"
    ).perform(context)
    identity_backend = LaunchConfiguration(
        "identity_backend"
    ).perform(context)

    if language not in supported_languages():
        raise RuntimeError(
            f"Unsupported language='{language}'. "
            "Expected 'en', 'es' or 'fr'."
        )
    
    if identity_backend not in ("yolo_track", "multimodal"):
        raise RuntimeError(
            f"Unsupported identity_backend={identity_backend!r}"
        )

    # Dialogue-specific options are inactive without HRI.
    if interaction == "none":
        demo_robot_only_single_yes = "false"

    if demo_robot_only_single_yes == "true" and not (
        interaction == "dialogue"
        and manager_type in ("simple_cd", "modular_cd")
    ):
        raise RuntimeError(
            "demo_robot_only_single_yes requires "
            "interaction=dialogue and "
            "collaboration_manager_type=simple_cd or modular_cd."
        )
    
    navigation_mode = LaunchConfiguration(
        "navigation_mode"
    ).perform(context)

    controller = LaunchConfiguration(
        "controller"
    ).perform(context)

    navigation_speed = LaunchConfiguration(
        "navigation_speed"
    ).perform(context)

    start_visual_odometry = LaunchConfiguration(
        "start_visual_odometry"
    ).perform(context)

    enable_locomotion_calibration = LaunchConfiguration(
        "enable_locomotion_calibration"
    ).perform(context)

    locomotion_calibration_profile = LaunchConfiguration(
        "locomotion_calibration_profile"
    ).perform(context)

    forward_lateral_compensation_profile = LaunchConfiguration(
        "forward_lateral_compensation_profile"
    ).perform(context)

    forward_heading_compensation_profile = LaunchConfiguration(
        "forward_heading_compensation_profile"
    ).perform(context)

    plan = resolver.resolve_system(
        profile=profile,
        interaction=interaction,
        deployment=deployment,
        host=host,
        ros_distro=ros_distro,
    )
    
    bringup_share = get_package_share_directory(
        "social_navigation_bringup"
    )

    vision_is_local = plan.owns("vision_inference")
    social_perception_is_local = plan.owns(
        "social_perception"
    )

    enable_yolo = (
        LaunchConfiguration("enable_yolo")
        .perform(context)
        .strip()
        .lower()
        == "true"
    )

    enable_ros4hri_visualization = (
        LaunchConfiguration(
            "enable_ros4hri_visualization"
        ).perform(context).strip().lower()
        == "true"
    )

    enable_visualization = (
        LaunchConfiguration(
            "enable_visualization"
        ).perform(context).strip().lower()
        == "true"
    )

    enable_social_rviz = (
        LaunchConfiguration("enable_social_rviz")
        .perform(context)
        .strip()
        .lower() == "true"
    )

    enable_raw_image_visualization = (
        LaunchConfiguration(
            "enable_raw_image_visualization"
        ).perform(context).strip().lower()
        == "true"
    )

    camera_host = LaunchConfiguration("camera_host").perform(context)
    model = LaunchConfiguration("robot_model").perform(context).strip() or platform
    pc_all = plan.deployment == "pc_all"
    enable_visualization = (
        enable_visualization and plan.host == "pc" and plan.deployment != "robot_all"
    )
    enable_raw_image_visualization = (
        enable_visualization and enable_social_rviz and enable_raw_image_visualization
    )
    show_yolo = enable_raw_image_visualization and enable_yolo
    native_tts = LaunchConfiguration("native_tts_action").perform(context).strip()
    if pc_all:
        native_tts = "disabled"
    elif native_tts in ("", "auto"):
        native_tts = "/tts_engine/tts" if model == "tiago" else "disabled"
    robot_mic = LaunchConfiguration("robot_mic_topic").perform(context).strip()
    if robot_mic == "auto":
        robot_mic = "/audio_in/raw" if pc_all or model == "tiago" else "disabled"
    speaker = LaunchConfiguration("robot_speaker").perform(context).strip()
    if not pc_all:
        speaker = "disabled"
    elif speaker == "auto":
        speaker = "unitree" if model == "g1" else "/audio_out/raw"
    speaker_rate = LaunchConfiguration("robot_speaker_rate").perform(context)
    if speaker_rate == "auto":
        speaker_rate = "22000" if model == "tiago" else "16000"
    camera = _camera_config(
        model, LaunchConfiguration("camera_transport").perform(context), plan.host != camera_host,
        LaunchConfiguration("camera_config_file").perform(context).strip(),
    )
    camera_transport = camera["transport"]

    # Profile B uses camera obstacles. Profiles C and D use social perception.
    # Profile A uses LiDAR only.
    image_roles_enabled = plan.camera_obstacles or plan.social_navigation

    # Request remote RGB only when this host runs an image consumer.
    remote_rgb_required = (
        image_roles_enabled
        and plan.host != camera_host
        and (vision_is_local or social_perception_is_local)
    )

    depth_ingress_required = (
        image_roles_enabled
        and (plan.host != camera_host or camera["register_depth"])
        and social_perception_is_local
    )

    visualization_is_local = plan.owns(
        "visualization"
    )

    visualization_rgb_topic = (
        "/visualization/raw_images_disabled/rgb"
    )

    visualization_depth_topic = (
        "/visualization/raw_images_disabled/depth"
    )

    if (
        visualization_is_local
        and pc_all
        and enable_raw_image_visualization
    ):
        if remote_rgb_required or plan.host == camera_host:
            visualization_rgb_topic = camera["rgb_topic"]
        if depth_ingress_required or plan.host == camera_host:
            visualization_depth_topic = camera["depth_topic"]

    role_map = ", ".join(
        f"{role}={role_host}"
        for role, role_host in plan.role_hosts.items()
    )

    local_roles = ", ".join(plan.local_roles)

    if not local_roles:
        local_roles = "none"

    pc_audio_fallback_required_old = (
        plan.host == "pc"
        and plan.ros_distro == "humble"
        and not plan.owns("speech")
        and plan.speech_required
    )
    pc_audio_fallback_required = (
        not plan.owns("speech")
    )

    actions = [
        LogInfo(msg="=" * 72),
        LogInfo(msg=f"{model.upper()} SYSTEM PLAN"),
        LogInfo(msg=f"Camera            : {camera if image_roles_enabled else 'disabled'}"),
        LogInfo(msg="=" * 72),
        LogInfo(msg=f"Host              : {plan.host}"),
        LogInfo(msg=f"ROS distribution  : {plan.ros_distro}"),
        LogInfo(msg=f"Profile           : {plan.profile}"),
        LogInfo(msg=f"Interaction       : {plan.interaction}"),
        LogInfo(msg=f"Identity backend  : {identity_backend}"),
        LogInfo(msg=f"Deployment        : {plan.deployment}"),
        LogInfo(msg=f"Collaboration FSM : {manager_type}"),
        LogInfo(
            msg=f"HRI demo mode     : {demo_robot_only_single_yes}"
        ),
        LogInfo(
            msg=(
                f"HRI turn cue      : "
                f"{turn_cue_enabled}"
                + (
                    " (YAML configuration)"
                    if turn_cue_enabled == "auto"
                    else " (explicit override)"
                )
            )
        ),
        LogInfo(
            msg=f"Camera obstacles  : {plan.camera_obstacles}"
        ),
        LogInfo(
            msg=f"Social navigation : {plan.social_navigation}"
        ),
        LogInfo(msg=f"Explanation       : {plan.explanation}"),
        LogInfo(msg=f"Speech required   : {plan.speech_required}"),
        LogInfo(msg=f"Dialogue          : {plan.dialogue}"),
        LogInfo(msg=f"Role placement    : {role_map}"),
        LogInfo(msg=f"Local roles       : {local_roles}"),
        LogInfo(msg="Hardware owner    : rl_sar package"),
        LogInfo(msg="=" * 72),
    ]

    # ---------------------------------------------------------
    # IMAGE TRANSPORT
    # ---------------------------------------------------------
    # Remote RViz requests JPEG previews only. Depth always stays raw.
    remote_view = image_roles_enabled and plan.deployment == "robot_all" and plan.host == "robot"
    if remote_view:
        actions.append(Node(
            package="g1_social_perception", executable="rviz_image_link",
            arguments=["send", "--rgb", camera["rgb_topic"]], output="screen",
        ))

    if image_roles_enabled and camera_transport == "compressed":

        # The peer may enable YOLO independently of this host.
        remote_rgb_role = any(
            plan.role_hosts[role] != camera_host
            for role in ("vision_inference", "social_perception")
        )

        if plan.host == camera_host and remote_rgb_role:
            actions.append(
                Node(
                    package="image_transport",
                    executable="republish",
                    name="rgb_network_transport_sender",
                    arguments=[
                        "raw",
                        "compressed",
                    ],
                    remappings=[
                        ("in", camera["rgb_input"]),
                        ("out/compressed", "/social_navigation/camera/color/compressed"),
                    ],
                    output="screen",
                )
            )

        elif remote_rgb_required:
            actions.append(
                Node(
                    package="image_transport",
                    executable="republish",
                    name="rgb_network_transport_receiver",
                    arguments=[
                        "compressed",
                        "raw",
                    ],
                    remappings=[
                        ("in/compressed", "/social_navigation/camera/color/compressed"),
                        ("out", "/perception/transport/color"),
                    ],
                    output="screen",
                )
            )

    # ---------------------------------------------------------
    # IMAGE INGRESS
    # ---------------------------------------------------------
    if remote_rgb_required or depth_ingress_required:

        image_ingress_launch = os.path.join(
            bringup_share,
            "launch",
            "image_ingress.launch.py",
        )

        actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    image_ingress_launch
                ),

                launch_arguments={
                    "enable_rgb": (
                        "true"
                        if remote_rgb_required and camera_transport != "compressed"
                        else "false"
                    ),
                    "enable_depth": (
                        "true"
                        if depth_ingress_required
                        else "false"
                    ),
                    "enable_camera_info": (
                        "true"
                        if depth_ingress_required
                        else "false"
                    ),
                    "register_depth": "true" if camera["register_depth"] else "false",
                    "depth_input_topic": camera["depth_input"],
                    "camera_info_input_topic": camera["camera_info_input"],
                    "rgb_camera_info_input_topic": camera["rgb_camera_info_input"],
                    "rgb_input_topic": (
                        "/perception/transport/color"
                        if camera_transport == "compressed"
                        else camera["rgb_input"]
                    ),
                }.items(),


            )
        )


    # ---------------------------------------------------------
    # IMAGE INGRESS READINESS BARRIERS
    # ---------------------------------------------------------
    #
    # Remote image consumers must not start merely because an ingress
    # process exists. They start only after at least one valid message
    # has actually been received on every stream they require.
    #
    # RGB_READY:
    #     valid RGB -> VisionInference may start
    #
    # DEPTH_READY:
    #     valid depth + valid CameraInfo -> SocialPerception may start
    #
    # Local camera consumers do not use these barriers.

    rgb_readiness = None
    depth_readiness = None

    if remote_rgb_required:
        rgb_readiness = Node(
            package="social_navigation_bringup",
            executable="wait_for_image_ingress",
            name="wait_for_rgb_ingress",
            output="screen",
            remappings=[
                (
                    "/perception/ingress/color/image_raw",
                    "/perception/transport/color",
                )
            ] if camera_transport == "compressed" else [],
            parameters=[
                {
                    "require_rgb": True,
                    "require_depth": False,
                    "require_camera_info": False,
                    "timeout_sec": 60.0,
                }
            ],
        )

    if depth_ingress_required:
        depth_readiness = Node(
            package="social_navigation_bringup",
            executable="wait_for_image_ingress",
            name="wait_for_depth_ingress",
            output="screen",
            parameters=[
                {
                    "require_rgb": False,
                    "require_depth": True,
                    "require_camera_info": True,
                    "timeout_sec": 15.0,
                }
            ],
        )

    # ---------------------------------------------------------
    # VISION INFERENCE ROLE
    # ---------------------------------------------------------
    #
    # YOLO placement is independent from downstream social
    # perception placement.
    #
    # In robot_perception, YOLO intentionally remains on the PC
    # while fusion/tracking/zones run on the robot.
    #
    # Step 8D will insert ImageIngress when the RGB producer and
    # YOLO are on different hosts.


    if (
        image_roles_enabled
        and plan.owns("vision_inference")
        and enable_yolo
    ):
        vision_inference_launch = os.path.join(
            bringup_share,
            "launch",
            "vision_inference.launch.py",
        )

        if identity_backend == "yolo_track":

            vision_inference_action = Node(
                package="g1_social_perception",
                executable="person_yolo_track_source",
                name="person_yolo_track_source",
                output="screen",
                parameters=[{
                    "image_topic": camera["rgb_topic"],

                    "publish_debug_image": remote_view or (show_yolo and visualization_is_local),

                    "debug_image_topic": "/yolo/dbg_image",
                    "output_topic": "/yolo/detections",
                    "confidence": 0.20,
                    "image_size": 640,
                    "maximum_processing_hz": 10.0,
                    "start_inference_enabled": (
                        LaunchConfiguration("start_inference_enabled")
                        .perform(context) == "true"
                    ),
                }],
            )

        else:

            vision_inference_action = IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    vision_inference_launch
                ),
                launch_arguments={
                    "enable_yolo": "true",
                    "input_image_topic": camera["rgb_topic"],
                }.items(),
            )


        vision_log_action = LogInfo(
            msg=(
                "Starting local vision inference role "
                f"on host '{plan.host}'."
            )
        )

        if remote_rgb_required:
            actions.append(
                RegisterEventHandler(
                    OnProcessExit(
                        target_action=rgb_readiness,
                        on_exit=lambda event, context: (
                            _start_after_readiness(
                                event,
                                context,
                                [
                                    vision_inference_action,
                                    vision_log_action,
                                ],
                                "RGB",
                                start_on_failure=False,
                                #start_on_failure=True,
                            )
                        ),
                    )
                )
            )

            actions.append(rgb_readiness)
        else:
            actions.extend(
                [
                    vision_inference_action,
                    vision_log_action,
                ]
            )

    # ---------------------------------------------------------
    # SOCIAL PERCEPTION ROLE
    # ---------------------------------------------------------
    #
    # This role contains the downstream processing chain only:
    # fusion, tracking, transforms, and social zones.
    #
    # YOLO is not owned by this role.

    if (
        image_roles_enabled
        and plan.owns("social_perception")
    ):
        social_perception_launch = os.path.join(
            bringup_share,
            "launch",
            "social_perception.launch.py",
        )

        social_perception_action = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                social_perception_launch
            ),
            launch_arguments={
                "camera_optical_frame": camera["camera_optical_frame"],
                "rgb_topic": camera["rgb_topic"],
                "depth_topic": camera["depth_topic"],
                "camera_info_topic": camera["camera_info_topic"],

                "language": language,
                "identity_backend": identity_backend,
                "enable_social_zones": "true" if plan.social_navigation else "false",
            }.items(),
        )
        
        social_perception_log_action = LogInfo(
            msg=(
                "Starting local social perception role "
                f"on host '{plan.host}'."
            )
        )

        # Start social perception directly.
        #
        # ImageIngress owns the network boundary when depth is remote.
        # The real consumer subscribes directly to the ingress topics;
        # no temporary readiness subscriber is inserted in the data path.
        actions.extend(
            [
                social_perception_action,
                social_perception_log_action,
            ]
        )

    # ---------------------------------------------------------
    # SOCIAL DECISION ROLE
    # ---------------------------------------------------------
    #
    # Profiles C and D use the social decision chain.
    #
    # interaction=none:
    #     deterministic social decision
    #         -> CollaborationManager(hri_enabled=false)
    #         -> CollaborativeDecision
    #
    # interaction=dialogue:
    #     deterministic social decision
    #         -> CollaborationManager(hri_enabled=true)
    #         -> CollaborativeDecision
    #
    # Dialogue-specific HRI/ROS4HRI processes are launched
    # separately and are not owned by this role.

    if (
        plan.social_navigation
        and plan.owns("social_decision")
    ):
        social_decision_launch = os.path.join(
            bringup_share,
            "launch",
            "social_decision.launch.py",
        )

        actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    social_decision_launch
                ),
                launch_arguments={
                    "interaction": plan.interaction,
                    "host": plan.host,
                    "motion_cmd_vel_topic": motion_cmd_vel_topic,
                    "anticipatory_planning_enabled": anticipatory_planning_enabled,
                    "collaboration_manager_type": manager_type,
                    "language": language,
                    "demo_robot_only_single_yes": demo_robot_only_single_yes,
                }.items(),
            )
        )

        actions.append(
            LogInfo(
                msg=(
                    "Starting local social decision role "
                    f"on host '{plan.host}' "
                    f"with interaction='{plan.interaction}'."
                )
            )
        )


    # ---------------------------------------------------------
    # DIALOGUE ROLE
    # ---------------------------------------------------------
    #
    # Dialogue is an independent interaction capability.
    #
    # interaction=none:
    #     no HRI manager
    #     no ROS4HRI
    #
    # interaction=dialogue:
    #
    #     CollaborationManager
    #             |
    #             | DialogueRequest
    #             v
    #         HRIManager
    #             |
    #             | HumanIntent
    #             v
    #     CollaborationManager
    #
    # ROS4HRI is a compatibility boundary around the dialogue
    # subsystem. It does not own navigation or final speech.
    #
    # The resolver guarantees that a local dialogue role is
    # started only on a compatible ROS 2 Humble host.

    if (
        plan.dialogue
        and plan.owns("dialogue")
    ):
        hri_share = get_package_share_directory(
            "g1_hri"
        )

        hri_launch = os.path.join(
            hri_share,
            "launch",
            "hri.launch.py",
        )

        ros4hri_adapter_launch = os.path.join(
            hri_share,
            "launch",
            "ros4hri_adapter.launch.py",
        )

        # HRI manager.
        # The child launch must load this file into the HRI node.
        hri = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(hri_launch),
            launch_arguments={
                "hri_enabled": "true",
                "params_file": os.path.join(bringup_share, "config", "social_system.yaml"),
                "turn_cue_enabled": turn_cue_enabled,
            }.items(),
        )

        # Keep the dialogue adapter off the robot's native TTS action.
        dialogue = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(ros4hri_adapter_launch)
        )
        if pc_all or model == "tiago" or native_tts != "disabled":
            # Humble resolves each action service/topic independently.
            remaps = [
                SetRemap(
                    src=f"/tts_engine/tts/_action/{endpoint}",
                    dst=f"/social_navigation/dialogue_tts/_action/{endpoint}",
                )
                for endpoint in ("send_goal", "get_result", "cancel_goal", "feedback", "status")
            ]
            dialogue = GroupAction(actions=[*remaps, dialogue])


        actions.append(
            LogInfo(
                msg=(
                    "Starting local dialogue role "
                    f"on host '{plan.host}' "
                    "with HRI, ROS4HRI and PC ASR."
                )
            )
        )

        actions.append(
            LogInfo(
                msg=(
                    "Starting local dialogue role "
                    f"on host '{plan.host}' "
                    "with HRI and ROS4HRI compatibility."
                )
            )
        )

        # ---------------------------------------------------------
        # PC MICROPHONE ASR
        # ---------------------------------------------------------
        #
        # The dialogue role is owned by the Humble-compatible PC.
        # ASR publishes ROS4HRI LiveSpeech consumed by the existing
        # dialogue pipeline.
        #
        # It is intentionally not part of the collaboration role:
        # collaboration consumes HumanIntent and does not own
        # speech recognition.

        pc_asr_node = Node(
            package="g1_pc_asr",
            executable="pc_asr",
            name="g1_pc_asr",
            output="screen",
            parameters=[
                {
                    "voice_id": "pc_user",
                    "robot_mic_topic": robot_mic,
                    "language": language,
                    "model": "small",
                    "device": "cpu",
                    "compute_type": "int8",

                    "sample_rate": 16000,
                    "audio_device": -1,

                    "vad_filter": True,

                    "chunk_ms": 30,
                    "speech_start_rms": 180.0,
                    "speech_end_rms": 100.0,
                    "end_silence_sec": 0.55,
                    "min_speech_sec": 0.20,
                    "max_speech_sec": 8.0,
                    "pre_roll_sec": 0.20,
                }
            ],
        )

        # PAL Vosk also publishes tracked IDs. Keep this dialogue subscribed
        # to the validated turn stream instead of alternating between lists.
        dialogue_nodes = [hri, dialogue, pc_asr_node]
        if pc_all or model == "tiago":
            dialogue_nodes.insert(0, SetRemap(
                src="/humans/voices/tracked", dst="/social_navigation/voices/tracked",
            ))
            actions.append(GroupAction(actions=dialogue_nodes))
        else:
            actions.extend(dialogue_nodes)

    # ---------------------------------------------------------
    # NAVIGATION ROLE
    # ---------------------------------------------------------
    #
    # All profiles use Nav2.
    #
    # Profiles A and B:
    #     client -> Nav2
    #
    # Profiles C and D:
    #     client -> NavigationGoalGate -> Nav2
    #
    # system.launch.py owns the profile-to-gate policy.
    # navigation.launch.py only receives the resolved boolean.

    interfaces_path = os.path.join(
        get_package_share_directory("social_navigation_bringup"),
        "launch",
        "robot_interfaces.py",
    )
    spec = importlib.util.spec_from_file_location("robot_interfaces", interfaces_path)
    if spec is None or spec.loader is None:
        raise RuntimeError(f"Unable to load robot interfaces: {interfaces_path}")

    interfaces = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(interfaces)

    def launch_value(name):
        return LaunchConfiguration(name).perform(context).strip()

    if navigation_mode == "nav2":

        configuration_report = interfaces.prepare_robot_configuration(
            params_dir=os.path.join(
                get_package_share_directory("social_nav2"),
                "params",
            ),
            platform=platform,
            robot_model=launch_value("robot_model"),
            controller=controller,
            calibrated=(
                enable_locomotion_calibration.strip().lower()
                == "true"
            ),
            nav2_params_file=launch_value("nav2_params_file"),
            amcl_params_file=launch_value("amcl_params_file"),
            odom_topic=launch_value("odom_topic"),
            scan_topic=launch_value("scan_topic"),
        )

        if (
            plan.owns("navigation")
            and configuration_report["status"]
            != "CONFIGURATION_SELECTED"
        ):

            raise RuntimeError(
                "Robot configuration requires preparation: "
                + str(
                    configuration_report["required_information"]
                )
            )

        selected = configuration_report["configuration"]

        resolved_odom, resolved_scan, original_scan = (
            selected[key]
            for key in (
                "odom_topic",
                "scan_topic",
                "original_scan_topic",
            )
        )

    else:
        resolved_odom, resolved_scan, original_scan = interfaces.resolve_robot_interfaces(
            navigation_mode=navigation_mode,
            odom_topic=launch_value("odom_topic"),
            scan_topic=launch_value("scan_topic"),
            nav2_params_file=launch_value("nav2_params_file"),
            amcl_params_file=launch_value("amcl_params_file"),
            slam_params_file=launch_value("slam_params_file"),
        )

    if plan.owns("navigation"):
        navigation_launch = os.path.join(
            bringup_share,
            "launch",
            "navigation.launch.py",
        )

        enable_navigation_goal_gate = (
            "true"
            if plan.social_navigation
            else "false"
        )

        actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    navigation_launch
                ),
                launch_arguments={
                    "profile": plan.profile,
                    "interaction": plan.interaction,
                    "ros_distro": plan.ros_distro,
                    "enable_navigation_goal_gate": (
                        enable_navigation_goal_gate
                    ),
                    "platform": platform,
                    "original_scan_topic": original_scan,
                    "odom_topic": resolved_odom,
                    "robot_model": LaunchConfiguration("robot_model"),
                    "nav2_params_file": LaunchConfiguration("nav2_params_file"),
                    "amcl_params_file": LaunchConfiguration("amcl_params_file"),
                    "slam_params_file": LaunchConfiguration("slam_params_file"),
                    "scan_topic": resolved_scan,
                    "slam_base_frame": LaunchConfiguration("slam_base_frame"),
                    "slam_odom_frame": LaunchConfiguration("slam_odom_frame"),
                    "slam_map_frame": LaunchConfiguration("slam_map_frame"),
                    "map": map_yaml,
                    # Profiles C and D require speech.
                    # Navigation only produces speech requests;
                    # speech.launch.py owns Piper and audio.
                    "enable_navigation_announcements": (
                        "true"
                        if plan.speech_required
                        else "false"
                    ),

                    "navigation_mode": navigation_mode,
                    "controller": controller,
                    "navigation_speed": navigation_speed,
                    "start_visual_odometry": start_visual_odometry,

                    "enable_locomotion_calibration": (
                        enable_locomotion_calibration
                    ),
                    "locomotion_calibration_profile": (
                        locomotion_calibration_profile
                    ),
                    "forward_lateral_compensation_profile": (
                        forward_lateral_compensation_profile
                    ),
                    "forward_heading_compensation_profile": (
                        forward_heading_compensation_profile
                    ),
                    "language": language,

                    # The gate owns goal-reception speech in C/D,
                    # therefore the generic navigation announcer
                    # must not duplicate it.
                    "enable_direct_goal_speech": "false",

                    # Nav2 RViz is the primary navigation visualization
                    # for every profile.
                    #
                    # Profiles C/D additionally start the Social RViz
                    # through the visualization role below.
                    "start_rviz": (
                        "true"
                        if (
                            enable_visualization
                            and plan.owns("visualization")
                        )
                        else "false"
                    ),
                    

                }.items(),
            )
        )

        actions.append(
            LogInfo(
                msg=(
                    "Starting local navigation role "
                    f"on host '{plan.host}' | "
                    "navigation_goal_gate="
                    f"{enable_navigation_goal_gate}."
                )
            )
        )

    # ---------------------------------------------------------
    # EXPLANATION ROLE
    # ---------------------------------------------------------
    #
    # Explanation is intrinsic to social profiles C and D.
    #
    # NOTE:
    # Explanation role: LLM/context/explanation generation only.
    # Speech and navigation execution are owned by separate launch roles.

    if (
        plan.explanation
        and plan.owns("explanation")
    ):
        explanation_share = get_package_share_directory(
            "g1_robot_explainability"
        )

        explainability_launch = os.path.join(
            explanation_share,
            "launch",
            "explainability.launch.py",
        )

        actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    explainability_launch
                ),
                launch_arguments={
                    "runtime_host": plan.host,
                    "ros_distro": plan.ros_distro,
                    "language": language,
                    "enable_explanation_node": "true",
                }.items(),
            )
        )

        actions.append(
            LogInfo(
                msg=(
                    "Starting local explanation role "
                    f"on host '{plan.host}'."
                )
            )
        )

    # ---------------------------------------------------------
    # PC AUDIO FALLBACK EXECUTOR
    # ---------------------------------------------------------
    #
    # The PC fallback executor is NOT a speech authority.
    #
    # It is started only when:
    #
    #   - this machine is the Humble PC;
    #   - speech is required by the active profile;
    #   - another host owns the real speech role.
    #
    # Therefore:
    #
    #   PC with local PiperTTS
    #       -> no fallback executor
    #
    #   PC while robot owns PiperTTS
    #       -> fallback executor available
    #
    #   Robot
    #       -> never launch PC fallback executor
    #
    # The executor subscribes ONLY to:
    #
    #   /explainability/pc_audio_fallback/request
    #
    # and never to:
    #
    #   /explainability/text
    #
    # so there remains exactly one speech authority.

    if pc_audio_fallback_required:

        actions.append(
            Node(
                package="g1_robot_explainability",
                executable="pc_audio_fallback",
                name="pc_audio_fallback",
                output="screen",
                parameters=[
                    {
                        "enabled": True,
                        "request_topic": (
                            "/explainability/"
                            "pc_audio_fallback/request"
                        ),
                        "status_topic": (
                            "/explainability/"
                            "pc_audio_fallback/status"
                        ),
                        "audio_player": "aplay",
                    }
                ],
            )
        )

        actions.append(
            LogInfo(
                msg=(
                    "Starting passive PC audio fallback executor | "
                    f"host='{plan.host}' | "
                    f"ros_distro='{plan.ros_distro}' | "
                    "local_speech_owner=false."
                )
            )
        )
        
    # ---------------------------------------------------------
    # SPEECH ROLE
    # ---------------------------------------------------------
    #
    # Profiles C and D always require speech.
    #
    # Exactly one host owns the final speech engine.
    # All text producers publish to the common speech API.
    #
    # This role owns:
    #     - one speech queue
    #     - Piper synthesis
    #     - final audio output
    #
    # It does not own explanation generation.

    if (
        plan.speech_required
        and plan.owns("speech")
    ):
        speech_launch = os.path.join(
            bringup_share,
            "launch",
            "speech.launch.py",
        )

        actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    speech_launch
                ),
                launch_arguments={
                    "runtime_host": plan.host,
                    "audio_backend": "auto" if platform == "g1" else "aplay",
                    "native_tts_action": native_tts,
                    "robot_speaker": speaker,
                    "robot_speaker_rate": speaker_rate,
                    "robot_player_node": LaunchConfiguration("robot_player_node"),
                    "unitree_network_interface": LaunchConfiguration("unitree_network_interface"),
                    "ros_distro": plan.ros_distro,
                }.items(),
            )
        )

        actions.append(
            LogInfo(
                msg=(
                    "Starting local speech role "
                    f"on host '{plan.host}'."
                )
            )
        )

    # ---------------------------------------------------------
    # VISUALIZATION ROLE
    # ---------------------------------------------------------
    #
    # Visualization is independent from perception execution.
    #
    # Stopping RViz must never stop perception.
    #
    #    | Deployment PC | RGB RViz | Depth RViz |
    #    |---------------|----------|------------|
    #    | `pc_all`      | ingress  | ingress    |
    #    | `pc_perception`| disabled | disabled  |
    #    | `robot_perception` | disabled | disabled |
    #    | `robot_all`   | disabled |   disabled |

    # Hybrid deployments show only the annotated YOLO image on the PC.

    if (
        enable_visualization
        and enable_social_rviz
        and plan.owns("visualization")
        and profile in ("C", "D")
    ):
        visualization_launch = os.path.join(
            bringup_share,
            "launch",
            "visualization.launch.py",
        )

        visualization_action = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                visualization_launch
            ),
            launch_arguments={
                "enable_visualization": "true",
                "rgb_topic": visualization_rgb_topic,
                "yolo_image_topic": (
                    "/yolo/dbg_image" if show_yolo
                    else "/visualization/raw_images_disabled/yolo"
                ),
                "camera_optical_frame": camera["camera_optical_frame"],
                "aligned_depth_topic": visualization_depth_topic,
                "enable_ros4hri_visualization": (
                    "true"
                    if enable_ros4hri_visualization
                    else "false"
                ),
            }.items(),
        )

        actions.append(
            TimerAction(
                period=8.0,
                actions=[visualization_action],
            )
        )

        actions.append(
            LogInfo(
                msg=(
                    "Starting visualization role "
                    f"on host '{plan.host}' | "
                    "raw_images="
                    f"{enable_raw_image_visualization} | "
                    f"rgb='{visualization_rgb_topic}' | "
                    f"depth='{visualization_depth_topic}'."
                )
            )
        )

    # Apply explicit topic overrides to the roles running on this host.
    odom_topic = LaunchConfiguration("odom_topic").perform(context).strip()
    scan_topic = LaunchConfiguration("scan_topic").perform(context).strip()

    remaps = []

    if odom_topic and odom_topic != "/odom":
        remaps.append(SetRemap(src="/odom", dst=odom_topic))

    if scan_topic and scan_topic != "/scan":
        remaps.append(SetRemap(src="/scan", dst=scan_topic))

    if remaps:
        return [GroupAction(actions=[*remaps, *actions])]

    return actions

def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "profile",
                default_value="A",
                description=(
                    "Navigation/perception profile: "
                    "A | B | C | D"
                ),
            ),

            DeclareLaunchArgument(
                "interaction",
                default_value="none",
                description=(
                    "Human interaction capability: "
                    "none | dialogue"
                ),
            ),

            DeclareLaunchArgument(
                "anticipatory_planning_enabled",
                default_value="false",
                choices=["true", "false"],
                description="Enable anticipatory planning in dialogue mode D.",
            ),

            DeclareLaunchArgument(
                "map",
                default_value=os.path.join(
                    os.path.expanduser("~"),
                    "g1_ws",
                    "maps",
                    "mic.yaml",
                ),
                description="Nav2 map YAML.",
            ),

            DeclareLaunchArgument(
                "deployment",
                default_value="pc_perception",
                description=(
                    "Software role placement: "
                    "pc_all | robot_all | "
                    "robot_perception | pc_perception"
                ),
            ),

            DeclareLaunchArgument(
                "camera_host",
                default_value="robot",
                choices=["robot", "pc"],
                description="Host running the robot camera driver.",
            ),

            DeclareLaunchArgument(
                "native_tts_action", default_value="auto",
                description="Optional robot tts_msgs/action/TTS endpoint; disabled uses host audio.",
            ),
            DeclareLaunchArgument(
                "robot_mic_topic", default_value="auto",
                description="Mono S16LE 16 kHz AudioData topic; disabled uses the host microphone.",
            ),
            DeclareLaunchArgument(
                "robot_speaker", default_value="auto",
                description="pc_all: auto, disabled, unitree or a raw AudioData output topic.",
            ),
            DeclareLaunchArgument("robot_speaker_rate", default_value="auto"),
            DeclareLaunchArgument("robot_player_node", default_value="audio_play"),
            DeclareLaunchArgument("unitree_network_interface", default_value="eth0"),
            DeclareLaunchArgument(
                "camera_config_file", default_value="",
                description="YAML overrides for the model's camera profile.",
            ),
            DeclareLaunchArgument(
                "camera_transport",
                default_value="auto",
                choices=["auto", "raw", "compressed"],
                description=(
                    "Transport used for remote RGB images. 'auto' uses the camera profile. "
                    "'raw' transports sensor_msgs/Image directly; "
                    "'compressed' uses image_transport compressed transport. "
                    "Depth always remains raw."
                ),
            ),

            DeclareLaunchArgument(
                "host",
                description=(
                    "Current machine: pc | robot"
                ),
            ),

            DeclareLaunchArgument(
                "enable_social_rviz",
                default_value="true",
                choices=["true", "false"],
                description="Enable Social RViz independently of navigation RViz.",
            ),

            DeclareLaunchArgument(
                "ros_distro",
                default_value="auto",
                description=(
                    "ROS distribution: auto | foxy | humble"
                ),
            ),
            DeclareLaunchArgument(
                "demo_robot_only_single_yes",
                default_value="false",
                choices=["true", "false"],
                description=(
                    "Short robot-initiated HRI demo: "
                    "one response with optional direction, "
                    "without the final confirmation turn."
                ),
            ),

            DeclareLaunchArgument(
                "identity_backend",
                default_value="yolo_track",
                choices=["yolo_track", "multimodal"],
                description=(
                    "Select the social perception identity backend. "
                    "yolo_track disables legacy multimodal identity scoring."
                ),
            ),

            DeclareLaunchArgument(
                "enable_visualization",
                default_value="true",
                description=(
                    "Enable visualization on the host owning the "
                    "visualization role."
                ),
            ),

            DeclareLaunchArgument(
                "enable_raw_image_visualization",
                default_value="true",
                description="Social RViz: YOLO only in hybrid; RGB, depth and YOLO in pc_all.",
            ),

            DeclareLaunchArgument(
                "platform",
                default_value="g1",
                choices=["g1", "generic"],
                description="Select the robot platform for velocity command routing.",
            ),
            DeclareLaunchArgument(
                "review_cmd_vel_topic",
                default_value="",
                description=(
                    "Native motion topic for offline review only."
                ),
            ),
            DeclareLaunchArgument(
                "robot_model",
                default_value="",
                description=(
                    "Robot model used to resolve platform-specific "
                    "navigation and localization configurations."
                ),
            ),
            DeclareLaunchArgument(
                "configuration_review",
                default_value="false",
                choices=["true", "false"],
                description="Inspect configuration without starting nodes.",
            ),
            # Optional sensor overrides. Empty values preserve the settings
            # supplied by the robot YAML or the repository defaults.
            DeclareLaunchArgument("odom_topic", default_value=""),
            DeclareLaunchArgument("scan_topic", default_value=""),

            # A combined file may contain both Nav2 and AMCL sections.
            DeclareLaunchArgument("nav2_params_file", default_value=""),
            DeclareLaunchArgument("amcl_params_file", default_value=""),
            DeclareLaunchArgument("slam_params_file", default_value=""),

            # Optional mapping frame overrides.
            DeclareLaunchArgument("slam_base_frame", default_value=""),
            DeclareLaunchArgument("slam_odom_frame", default_value=""),
            DeclareLaunchArgument("slam_map_frame", default_value=""),

            DeclareLaunchArgument(
                "navigation_mode",
                default_value="nav2",
                choices=["nav2", "slam"],
                description="Navigation mode.",
            ),

            DeclareLaunchArgument(
                "language",
                default_value=DEFAULT_DIALOGUE_LANGUAGE,
                choices=supported_languages(),
                description=(
                    "System-wide spoken language. "
                    "Propagated to all speech-producing subsystems."
                ),
            ),

            DeclareLaunchArgument(
                "controller",
                default_value="dwb",
                choices=["dwb", "rpp"],
                description="Nav2 controller.",
            ),

            DeclareLaunchArgument(
                "navigation_speed",
                default_value="0.20",
                description="Maximum navigation speed in m/s.",
            ),

            DeclareLaunchArgument(
                "start_visual_odometry",
                default_value="true",
                choices=["true", "false"],
                description="Start visual odometry.",
            ),

            DeclareLaunchArgument(
                "enable_locomotion_calibration",
                default_value="false",
                choices=["true", "false"],
                description="Enable locomotion calibration.",
            ),

            DeclareLaunchArgument(
                "enable_yolo",
                default_value="true",
                choices=["true", "false"],
                description=(
                    "Enable YOLO vision inference when the current host "
                    "owns the vision_inference role."
                ),
            ),
            
            DeclareLaunchArgument(
                "start_inference_enabled",
                default_value="true",
                choices=["true", "false"],
                description=(
                    "Start the YOLO tracking source with inference enabled. "
                    "Set to false to preload the worker in standby."
                ),
            ),
            DeclareLaunchArgument(
                "turn_cue_enabled",
                default_value="auto",
                choices=["auto", "true", "false"],
                description=(
                    "Enable or disable HRI turn cues. "
                    "'auto' preserves the value configured "
                    "in social_system.yaml."
                ),
            ),
            DeclareLaunchArgument(
                "collaboration_manager_type",
                default_value="original",
                choices=[
                    "original",
                    "simple_cd",
                    "modular_cd",
                ],
                description=(
                    "Collaboration FSM implementation: "
                    "original, legacy C/D or modular C/D."
                ),
            ),

            DeclareLaunchArgument(
                "locomotion_calibration_profile",
                default_value="previous_reference_scaled",
                description="Locomotion calibration profile.",
            ),

            DeclareLaunchArgument(
                "forward_lateral_compensation_profile",
                default_value="previous_reference_scaled",
                description="Forward lateral compensation profile.",
            ),

            DeclareLaunchArgument(
                "forward_heading_compensation_profile",
                default_value="previous_reference_scaled",
                description="Forward heading compensation profile.",
            ),

            DeclareLaunchArgument(
                "enable_ros4hri_visualization",
                default_value="false",
                choices=["true", "false"],
                description=(
                    "Enable ROS4HRI visualization in Social RViz. "
                    "This does not enable dialogue or HRI arbitration."
                ),
            ),

            OpaqueFunction(function=_resolve_and_launch),
        ]
    )
