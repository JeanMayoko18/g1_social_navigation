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
  bash "$0" [--show-args | --run] [hybrid pc | hybrid robot | pc | robot]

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


EOF
}

EXECUTION_MODE="--show-args"

case "${1:-}" in
    --show-args|--run)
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

ODOM_TOPIC="${ODOM_TOPIC:-/odom}"
SCAN_TOPIC="${SCAN_TOPIC:-/scan}"
NAV2_PARAMS_FILE="${NAV2_PARAMS_FILE:-}"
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

CAMERA_TRANSPORT="compressed"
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

NAVIGATION_MODE="nav2"
MAP="$WORKSPACE/maps/mic.yaml"
CONTROLLER="dwb"
NAVIGATION_SPEED="0.30"
START_VISUAL_ODOMETRY="true"

# ============================================================
# LOCOMOTION CONFIGURATION
# ============================================================

ENABLE_LOCOMOTION_CALIBRATION="true"
#ENABLE_LOCOMOTION_CALIBRATION="false"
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
    "enable_yolo:=${ENABLE_YOLO}"
    "language:=${LANGUAGE}"

    # Navigation
    "navigation_mode:=${NAVIGATION_MODE}"

    "platform:=${PLATFORM}"
    "odom_topic:=${ODOM_TOPIC}"
    "scan_topic:=${SCAN_TOPIC}"

    # Visualization
    "enable_visualization:=${ENABLE_VISUALIZATION}"
)

if [[ -n "$NAV2_PARAMS_FILE" ]]; then
    LAUNCH_ARGS+=("nav2_params_file:=${NAV2_PARAMS_FILE}")
fi

if [[ "$HYBRID_ROBOT" == true ]]; then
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
        "forward_lateral_compensation_profile:=${FORWARD_LATERAL_COMPENSATION_PROFILE}"
        "forward_heading_compensation_profile:=${FORWARD_HEADING_COMPENSATION_PROFILE}"

        # Visualization
        "enable_ros4hri_visualization:=${ENABLE_ROS4HRI_VISUALIZATION}"
        "enable_social_rviz:=${ENABLE_SOCIAL_RVIZ}"
        "enable_raw_image_visualization:=${ENABLE_RAW_IMAGE_VISUALIZATION}"
    )

    # Keep the launch/YAML default in auto mode.
    if [[ "$TURN_CUE_ENABLED" != auto ]]; then
        LAUNCH_ARGS+=("turn_cue_enabled:=${TURN_CUE_ENABLED}")
    fi
fi

# ============================================================
# CONFIGURATION SUMMARY
# ============================================================

echo "G1 EXPERIMENT CONFIGURATION"
echo "Execution mode    : $EXECUTION_MODE"
echo "Experiment        : $EXPERIMENT_ID"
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