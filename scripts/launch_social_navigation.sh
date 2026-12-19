#!/usr/bin/env bash
set -eo pipefail

# Launch the G1 social navigation stack for robot, PC or hybrid deployment.
# Start the robot's locomotion backend separately.

# ============================================================
# EXECUTION MODE AND DEPLOYMENT SELECTION
# ============================================================

usage() {
    cat <<EOF
Usage:
  bash "$0" [--show-args | --review | --run] [hybrid pc | hybrid robot | pc | robot]

Defaults:
  Execution mode : --show-args
  Deployment     : hybrid pc

Examples:
  bash "$0" --show-args hybrid robot
  bash "$0" --run hybrid robot
  bash "$0" --run hybrid pc
  bash "$0" --run robot
  bash "$0" --run pc

Robot terminal:
  bash ~/g1_ws/scripts/launch_social_navigation.sh --run hybrid robot

   PC terminal:
   bash ~/g1_ws/scripts/launch_social_navigation.sh --run hybrid pc

    MAP="$HOME/g1_ws/maps/apartamento_leon/apartamento_leon_gimp_con_mesa_tv.yaml"

    PLATFORM=generic \
    ROBOT_MODEL=tiago \
    MAP="$MAP" \
    bash ~/g1_ws/scripts/launch_social_navigation.sh --run pc

    *******************************************************************
    cd "$HOME/g1_ws"
    export CYCLONEDDS_URI=~/g1_ws/cyclone_dds.xml
    source /opt/ros/humble/setup.bash
    source install/setup.bash

    MAP="$HOME/g1_ws/maps/apartamento_leon/apartamento_leon_gimp_con_mesa_tv.yaml"

    PLATFORM=generic \
    ROBOT_MODEL=tiago \
    PROFILE=C \
    INTERACTION=dialogue \
    COLLABORATION_MANAGER_TYPE=simple_cd \
    MAP="$MAP" \
    bash scripts/launch_social_navigation.sh --run pc
    **************************************************************************
    ros2 topic pub --once /cmd_vel_nav_raw geometry_msgs/msg/Twist \
    "{linear: {x: 0.20, y: 0.0, z: 0.0},
        angular: {x: 0.0, y: 0.0, z: 0.0}}"

    ros2 topic pub /cmd_vel_nav_raw geometry_msgs/msg/Twist \
    "{linear: {x: 0.20, y: 0.0, z: 0.0},
        angular: {x: 0.0, y: 0.0, z: 0.0}}"

    ros2 topic pub --once /mobile_base_controller/cmd_vel \
    geometry_msgs/msg/TwistStamped \
    "{header: {stamp: auto, frame_id: base_footprint},
        twist: {
        linear: {x: 0.0, y: 0.0, z: 0.0},
        angular: {x: 0.0, y: 0.0, z: 0.0}
        }}"
    *****************************************************************************
    ros2 topic echo /mobile_base_controller/cmd_vel
    rviz2 -d "$HOME/g1_ws/src/social_nav2/rviz/nav2_view.rviz"
    ros2 param set /volume playback 40

    cd ~/g1_ws
    source /opt/ros/humble/setup.bash
    source install/setup.bash

    export PLATFORM=generic
    export ROBOT_MODEL=tiago
    export PROFILE=C
    export INTERACTION=none
    export ENABLE_YOLO=true
    export MAP="$HOME/g1_ws/maps/apartamento_leon/apartamento_leon_gimp_con_mesa_tv.yaml"

    bash scripts/launch_social_navigation.sh --run robot

EOF
}

EXECUTION_MODE="--show-args"

case "${1:-}" in
    --show-args|--review|--run)
        EXECUTION_MODE="$1"
        shift
        ;;
    -h|--help)
        usage
        exit 0
        ;;
esac

TOPOLOGY="${1:-hybrid}"

case "$TOPOLOGY" in
    hybrid)
        if (( $# > 2 )); then
            usage >&2
            exit 1
        fi

        HOST="${2:-pc}"
        case "$HOST" in
            pc|robot) ;;
            *)
                echo "Hybrid host must be 'pc' or 'robot'." >&2
                usage >&2
                exit 1
                ;;
        esac
        ;;
    pc|robot)
        if (( $# != 1 )); then
            usage >&2
            exit 1
        fi

        HOST="$TOPOLOGY"
        ;;
    *)
        echo "Unsupported deployment selection: $TOPOLOGY" >&2
        usage >&2
        exit 1
        ;;
esac

# ============================================================
# PLATFORM AND WORKSPACE
# ============================================================

PLATFORM="${PLATFORM:-g1}"
WORKSPACE="${WORKSPACE:-$HOME/g1_ws}"
cd "$WORKSPACE"

case "$PLATFORM" in
    g1|generic) ;;
    *)
        echo "Unsupported platform: $PLATFORM" >&2
        exit 2
        ;;
esac

# ============================================================
# EXPERIMENT CONFIGURATION
# ============================================================

EXPERIMENT_ID="R02"

COLLABORATION_MANAGER_TYPE="modular_cd"
if [[ "$PLATFORM" == g1 ]]; then
    # Navigation profile: A | B | C | D
    PROFILE="${PROFILE:-C}"
    # Interaction: none | dialogue
    INTERACTION="${INTERACTION:-dialogue}"
    START_VISUAL_ODOMETRY="${START_VISUAL_ODOMETRY:-true}"
else
    PROFILE="${PROFILE:-A}"
    INTERACTION="${INTERACTION:-none}"
    START_VISUAL_ODOMETRY="${START_VISUAL_ODOMETRY:-false}"
fi

# Robot model and independent configuration sources.
ROBOT_MODEL="${ROBOT_MODEL:-}"

if [[ "$PLATFORM" == g1 ]]; then
    ODOM_TOPIC="${ODOM_TOPIC:-/odom}"
    SCAN_TOPIC="${SCAN_TOPIC:-/scan}"
else
    ODOM_TOPIC="${ODOM_TOPIC:-}"
    SCAN_TOPIC="${SCAN_TOPIC:-}"
fi

NAV2_PARAMS_FILE="${NAV2_PARAMS_FILE:-}"
AMCL_PARAMS_FILE="${AMCL_PARAMS_FILE:-}"
SLAM_PARAMS_FILE="${SLAM_PARAMS_FILE:-}"

MAP="${MAP:-$WORKSPACE/maps/mic.yaml}"

# ============================================================
# HRI CONFIGURATION
# ============================================================

# auto | true | false
# auto preserves the launch/YAML configuration.
TURN_CUE_ENABLED="auto"
DEMO_ROBOT_ONLY_SINGLE_YES="true"
ANTICIPATORY_PLANNING_ENABLED="false"

# ============================================================
# DEPLOYMENT CONFIGURATION
# ============================================================
#
# Script arguments | deployment    | host  | ROS    | YOLO
# -----------------|---------------|-------|--------|----------------------
# robot            | robot_all     | robot | Foxy   | Enabled on the robot
# pc               | pc_all        | pc    | Humble | Enabled on the PC
# hybrid robot     | pc_perception | robot | Foxy   | Disabled on the robot
# hybrid pc        | pc_perception | pc    | Humble | Enabled on the PC
#

# TOPOLOGY selects the software placement defined in system_resolver.py.
# HOST selects which part of that deployment runs on this machine.
case "$TOPOLOGY" in
    robot)
        DEPLOYMENT="robot_all"
        ;;
    pc)
        DEPLOYMENT="pc_all"
        ;;
    hybrid)
        DEPLOYMENT="pc_perception"
        ;;
esac

# Use the ROS distribution installed on the selected host.
case "$HOST" in
    robot)
        if [[ "$PLATFORM" == g1 ]]; then
            if [[ "$HOST" == robot ]]; then
                ROS_DISTRO=foxy
            else
                ROS_DISTRO=humble
            fi
        else
            ROS_DISTRO="${ROS_DISTRO:-humble}"
        fi
        ;;
    pc)
        ROS_DISTRO="humble"
        ;;
esac

# Only the robot side of the hybrid deployment uses the minimal
# launch arguments. YOLO runs on the PC in this configuration.
HYBRID_ROBOT=false
if [[ "$TOPOLOGY" == "hybrid" && "$HOST" == "robot" ]]; then
    HYBRID_ROBOT=true
fi

# ============================================================
# PERCEPTION CONFIGURATION
# ============================================================

if [[ "$TOPOLOGY" == hybrid ]]; then
    CAMERA_TRANSPORT="${CAMERA_TRANSPORT:-compressed}"
else
    CAMERA_TRANSPORT="${CAMERA_TRANSPORT:-auto}"
fi
LANGUAGE="${LANGUAGE:-en}"
ENABLE_YOLO="${ENABLE_YOLO:-true}"
if [[ "$PROFILE" == A || "$HYBRID_ROBOT" == true ]]; then
    ENABLE_YOLO=false
fi

if [[ "$HYBRID_ROBOT" == true ]]; then
    ENABLE_YOLO="false"
fi

# ============================================================
# NAVIGATION CONFIGURATION
# ============================================================

NAVIGATION_MODE="${NAVIGATION_MODE:-nav2}"
CONTROLLER="${CONTROLLER:-dwb}"
NAVIGATION_SPEED="${NAVIGATION_SPEED:-0.30}"

# ============================================================
# LOCOMOTION CONFIGURATION
# ============================================================

if [[ "$PLATFORM" == g1 ]]; then
    ENABLE_LOCOMOTION_CALIBRATION="${ENABLE_LOCOMOTION_CALIBRATION:-true}"
else
    ENABLE_LOCOMOTION_CALIBRATION="false"
fi
FORWARD_LATERAL_COMPENSATION_PROFILE="affine"
FORWARD_HEADING_COMPENSATION_PROFILE="zero"

# ============================================================
# VISUALIZATION CONFIGURATION
# ============================================================

ENABLE_VISUALIZATION="false"
ENABLE_ROS4HRI_VISUALIZATION="false"
ENABLE_SOCIAL_RVIZ="false"
ENABLE_RAW_IMAGE_VISUALIZATION="false"

if [[ "$HOST" == pc ]]; then
    ENABLE_VISUALIZATION="true"
    ENABLE_SOCIAL_RVIZ="true"
    ENABLE_RAW_IMAGE_VISUALIZATION="${SHOW_SOCIAL_IMAGES:-true}"
fi

# ============================================================
# LOGGING
# ============================================================

LOG_DIR="$WORKSPACE/logs/experiments"
mkdir -p "$LOG_DIR"

LOG_PREFIX="$LOG_DIR/${PROFILE}_${INTERACTION}_${EXPERIMENT_ID}_${TOPOLOGY}_${HOST}"
LOG_FILE="${LOG_PREFIX}.log"
ARGS_LOG_FILE="${LOG_PREFIX}_args.log"

# ============================================================
# ROS ENVIRONMENT
# ============================================================
if [[ "$PLATFORM" == g1 ]]; then
    export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
    export ROS_DOMAIN_ID=0
    export ROS_LOCALHOST_ONLY=0
fi

source "/opt/ros/${ROS_DISTRO}/setup.bash"
source "$WORKSPACE/install/setup.bash"

if [[ "$PLATFORM" == g1 ]]; then
    if [[ "$HOST" == robot ]]; then
        export CYCLONEDDS_URI="file:///home/unitree/cyclonedds_ws/cyclonedds_g1_optimized.xml"
    else
        source "$WORKSPACE/tools/source_g1_env.sh"
        unset CYCLONEDDS_URI
    fi
fi

# ============================================================
# EXPERIMENT ARGUMENTS
# ============================================================

LAUNCH_ARGS=(
    # Experiment
    "profile:=${PROFILE}"
    "interaction:=${INTERACTION}"

    # Deployment
    "deployment:=${DEPLOYMENT}"
    "host:=${HOST}"
    "ros_distro:=${ROS_DISTRO}"

    # Perception
    "camera_transport:=${CAMERA_TRANSPORT}"
    "robot_mic_topic:=${ROBOT_MIC_TOPIC:-auto}"
    "robot_speaker:=${ROBOT_SPEAKER:-auto}"
    "robot_speaker_rate:=${ROBOT_SPEAKER_RATE:-auto}"
    "robot_player_node:=${ROBOT_PLAYER_NODE:-audio_play}"
    "unitree_network_interface:=${UNITREE_NETWORK_INTERFACE:-eth0}"
    "enable_yolo:=${ENABLE_YOLO}"
    "language:=${LANGUAGE}"

    # Navigation
    "navigation_mode:=${NAVIGATION_MODE}"

    "platform:=${PLATFORM}"

    # Visualization
    "enable_visualization:=${ENABLE_VISUALIZATION}"
)

# Forward explicitly configured topics only.

if [[ -n "$ODOM_TOPIC" ]]; then
    LAUNCH_ARGS+=("odom_topic:=${ODOM_TOPIC}")
fi

if [[ -n "$SCAN_TOPIC" ]]; then
    LAUNCH_ARGS+=("scan_topic:=${SCAN_TOPIC}")
fi

if [[ -n "$ROBOT_MODEL" ]]; then
    LAUNCH_ARGS+=("robot_model:=${ROBOT_MODEL}")
fi

if [[ -n "${CAMERA_CONFIG_FILE:-}" ]]; then
    LAUNCH_ARGS+=("camera_config_file:=${CAMERA_CONFIG_FILE}")
fi

if [[ -n "$NAV2_PARAMS_FILE" ]]; then
    LAUNCH_ARGS+=("nav2_params_file:=${NAV2_PARAMS_FILE}")
fi

if [[ -n "$AMCL_PARAMS_FILE" ]]; then
    LAUNCH_ARGS+=("amcl_params_file:=${AMCL_PARAMS_FILE}")
fi

if [[ -n "$SLAM_PARAMS_FILE" ]]; then
    LAUNCH_ARGS+=("slam_params_file:=${SLAM_PARAMS_FILE}")
fi

if [[ "$EXECUTION_MODE" == --review ]]; then
    LAUNCH_ARGS+=("configuration_review:=true")

    if [[ -n "$REVIEW_CMD_VEL_TOPIC" ]]; then
        LAUNCH_ARGS+=(
            "review_cmd_vel_topic:=${REVIEW_CMD_VEL_TOPIC}"
        )
    fi
fi

# Resolve the Tiago DDS configuration for static review.
# Do not change the active DDS environment or network settings.

if [[ "$PLATFORM" == generic &&
      "$ROBOT_MODEL" == tiago &&
      "$EXECUTION_MODE" == --review ]]; then

    python3 - "$WORKSPACE" "${TIAGO_CYCLONEDDS_FILE:-}" <<'PY_DDS'
import os
import sys
import xml.etree.ElementTree as ET

from pathlib import Path

workspace = Path(sys.argv[1]).resolve()

explicit = sys.argv[2]

if explicit:

    path = Path(explicit).expanduser()

    if not path.is_absolute():
        path = workspace / path

    candidates = [path.resolve()]

else:

    candidates = []

    excluded = {
        ".git", "build", "install",
        "log", "logs", "__pycache__", ".venv",
    }

    for directory, folders, files in os.walk(workspace):

        folders[:] = [
            name for name in folders
            if name not in excluded
        ]

        if "cyclone_dds.xml" in files:

            candidates.append(
                (Path(directory) / "cyclone_dds.xml").resolve()
            )

    candidates = sorted(set(candidates))

if len(candidates) != 1:

    print("[DDS REVIEW] Unique Tiago XML not identified.")

    for path in candidates:
        print(f"[DDS CANDIDATE] {path}")

    print("[DDS REVIEW] Use TIAGO_CYCLONEDDS_FILE if needed.")

    sys.exit(0)

path = candidates[0]

try:

    root = ET.parse(path).getroot()

except (OSError, ET.ParseError) as error:

    print(f"[DDS REVIEW] Invalid XML: {error}")

    sys.exit(0)

if root.tag != "CycloneDDS":

    print("[DDS REVIEW] Unexpected XML root.")

    sys.exit(0)

domain = root.find("Domain")

if domain is None:

    print("[DDS REVIEW] Missing domain configuration.")

    sys.exit(0)

interface = domain.find(
    "General/Interfaces/NetworkInterface"
)

print(f"[DDS FILE] {path}")
print(f"[DDS URI] {path.as_uri()}")
print(f"[DDS DOMAIN] {domain.get('id')}")

if interface is not None:

    print(f"[DDS INTERFACE] {interface.get('name')}")

print("[DDS REVIEW] Configuration inspected without network activation.")

PY_DDS

fi



if [[ "$HYBRID_ROBOT" == true &&
      "$EXECUTION_MODE" != --review ]]; then
    # Match the robot-side command used with pc_perception.
    LAUNCH_ARGS+=(
        "identity_backend:=yolo_track"
    )
else
    LAUNCH_ARGS+=(
        # Experiment
        "collaboration_manager_type:=${COLLABORATION_MANAGER_TYPE}"

        # HRI
        "demo_robot_only_single_yes:=${DEMO_ROBOT_ONLY_SINGLE_YES}"
        "anticipatory_planning_enabled:=${ANTICIPATORY_PLANNING_ENABLED}"

        # Navigation
        "map:=${MAP}"
        "controller:=${CONTROLLER}"
        "navigation_speed:=${NAVIGATION_SPEED}"
        "start_visual_odometry:=${START_VISUAL_ODOMETRY}"

        # Locomotion
        "enable_locomotion_calibration:=${ENABLE_LOCOMOTION_CALIBRATION}"

        # Visualization
        "enable_ros4hri_visualization:=${ENABLE_ROS4HRI_VISUALIZATION}"
        "enable_social_rviz:=${ENABLE_SOCIAL_RVIZ}"
        "enable_raw_image_visualization:=${ENABLE_RAW_IMAGE_VISUALIZATION}"
    )

    if [[ "$PLATFORM" == g1 ]]; then
        LAUNCH_ARGS+=(
            "forward_lateral_compensation_profile:=${FORWARD_LATERAL_COMPENSATION_PROFILE}"
            "forward_heading_compensation_profile:=${FORWARD_HEADING_COMPENSATION_PROFILE}"
        )
    fi

    # Keep the launch/YAML default in auto mode.
    if [[ "$TURN_CUE_ENABLED" != auto ]]; then
        LAUNCH_ARGS+=("turn_cue_enabled:=${TURN_CUE_ENABLED}")
    fi
fi

# ============================================================
# CONFIGURATION SUMMARY
# ============================================================

echo "SOCIAL NAVIGATION EXPERIMENT CONFIGURATION"
echo "Execution mode    : $EXECUTION_MODE"
echo "Experiment        : $EXPERIMENT_ID"
echo "Platform          : $PLATFORM"
echo "Robot model       : ${ROBOT_MODEL:-automatic}"
echo "Controller        : $CONTROLLER"
echo "Map               : $MAP"
echo "Odometry topic    : ${ODOM_TOPIC:-automatic}"
echo "Scan topic        : ${SCAN_TOPIC:-automatic}"
echo "Nav2 YAML         : ${NAV2_PARAMS_FILE:-automatic}"
echo "AMCL YAML         : ${AMCL_PARAMS_FILE:-automatic}"
echo "SLAM YAML         : ${SLAM_PARAMS_FILE:-automatic}"
echo "Visual odometry   : $START_VISUAL_ODOMETRY"
echo "Calibration       : $ENABLE_LOCOMOTION_CALIBRATION"
echo "Review motion ref : ${REVIEW_CMD_VEL_TOPIC:-automatic}"
echo "Topology          : $TOPOLOGY"
echo "Deployment        : $DEPLOYMENT"
echo "Host              : $HOST"
echo "ROS distribution  : $ROS_DISTRO"
echo "Profile           : $PROFILE"
echo "Interaction       : $INTERACTION"
echo "YOLO enabled      : $ENABLE_YOLO"
echo "Visualization     : $ENABLE_VISUALIZATION"
echo "CycloneDDS URI    : ${CYCLONEDDS_URI:-<unset>}"
echo "Runtime log       : $LOG_FILE"
echo "Arguments log     : $ARGS_LOG_FILE"

# ============================================================
# RESOLVED EXPERIMENT ARGUMENTS
# ============================================================

echo "RESOLVED EXPERIMENT ARGUMENTS"
printf '  %s\n' "${LAUNCH_ARGS[@]}"

# ============================================================
# EXECUTION MODE DISPATCH
# ============================================================

case "$EXECUTION_MODE" in
    --show-args)
        # The selected experiment values are printed above.
        # Ask ROS to list the arguments declared by the launch file.
        ros2 launch social_navigation_bringup system.launch.py \
            --show-args 2>&1 | tee "$ARGS_LOG_FILE"
        ;;

    --review)
        # Configuration review does not start robot nodes.
        ros2 launch social_navigation_bringup system.launch.py \
            "${LAUNCH_ARGS[@]}" 2>&1 | tee "$ARGS_LOG_FILE"
        ;;

    --run)
        # Start the selected deployment with its experiment arguments.
        ros2 launch social_navigation_bringup system.launch.py \
            "${LAUNCH_ARGS[@]}" 2>&1 | tee "$LOG_FILE"
        ;;
esac

# ============================================================
# LAUNCH EXAMPLES
# ============================================================
#
# Robot-only deployment: run on the G1.
# bash ~/g1_ws/scripts/launch_social_navigation.sh --run robot
#
# PC-only deployment: run on the PC.
# bash ~/g1_ws/scripts/launch_social_navigation.sh --run pc
#
# Hybrid deployment: run one command on each host.
#   G1 terminal:
# bash ~/g1_ws/scripts/launch_social_navigation.sh --run hybrid robot
#
#   PC terminal:
# bash ~/g1_ws/scripts/launch_social_navigation.sh --run hybrid pc
#
# To inspect the launch arguments, replace --run with --show-args.
