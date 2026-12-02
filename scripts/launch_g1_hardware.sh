#!/usr/bin/env bash
set -eo pipefail

usage() {
    cat <<'EOF'
Usage:
  launch_g1_hardware.sh locomotion loco|custom
  launch_g1_hardware.sh hardware [livox|unitree] [dogc|dog|unitree|dogekf|aocf|mola]

Examples:
  bash ~/g1_ws/scripts/launch_g1_hardware.sh locomotion loco
  bash ~/g1_ws/scripts/launch_g1_hardware.sh locomotion custom
  bash ~/g1_ws/scripts/launch_g1_hardware.sh hardware
  bash ~/g1_ws/scripts/launch_g1_hardware.sh hardware livox dogc
  bash ~/g1_ws/scripts/launch_g1_hardware.sh hardware unitree dog
EOF
}

load_robot_environment() {
    # A non-interactive shell may inherit an active Conda environment
    # without inheriting the shell function required by "conda deactivate".
    if [[ ${CONDA_SHLVL:-0} -gt 0 ]]; then
        if ! declare -F conda >/dev/null; then
            local conda_base
            conda_base="$(conda info --base)"
            source "$conda_base/etc/profile.d/conda.sh"
        fi
        while [[ ${CONDA_SHLVL:-0} -gt 0 ]]; do
            conda deactivate
        done
    fi

    cd "$HOME/g1_ws"

    export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
    export CYCLONEDDS_URI="file:///home/unitree/cyclonedds_ws/cyclonedds_g1_optimized.xml"
    export ROS_DOMAIN_ID=0
    export ROS_LOCALHOST_ONLY=0

    source /opt/ros/foxy/setup.bash

    if [[ "$1" == hardware ]]; then
        source "$HOME/ros2_ws/install/setup.bash"
    fi

    source "$HOME/g1_ws/install/setup.bash"
}

run_locomotion() {
    local backend="$1"

    case "$backend" in
        loco)
            exec ros2 run rl_sar rl_real_g1_edu23_unitree_loco \
                eth0 --real \
                --control-backend=unitree_loco \
                --max-motion-duration=0.0
            ;;
        custom)
            exec ros2 run rl_sar rl_real_g1_edu23_unitree \
                eth0 --real
            ;;
    esac
}

run_hardware() {
    local lidar_source="$1"
    local odom_source="$2"

    local enable_livox_driver=false
    local imu_topic="/utlidar/imu_livox_mid360"
    local enable_dog_calibration=true
    local run_mola=true

    if [[ "$lidar_source" == livox ]]; then
        enable_livox_driver=true
        imu_topic="/livox/imu"
    fi

    if [[ "$odom_source" == dogc ]]; then
        enable_dog_calibration=true
    fi

    if [[ "$odom_source" == mola ]]; then
        run_mola=true
    fi

    local launch_args=(
        "network_interface:=eth0"

        "run_robot_core:=true"
        "odom_source:=$odom_source"
        "enable_dog_odom_calibration:=$enable_dog_calibration"
        "imu_input_topic:=$imu_topic"

        "run_lidar_pipeline:=true"
        "lidar_source:=$lidar_source"
        "enable_livox_driver:=$enable_livox_driver"
        "run_mola_lidar_odometry:=$run_mola"
        "scan_target_frame:=base_footprint"
        "scan_min_height:=-0.53"
        "scan_max_height:=0.72"

        "run_realsense_pipeline:=true"
        "enable_realsense:=true"
        "enable_realsense_tf:=true"
        "realsense_launch_profile:=manual_aligned"
    )

    printf 'LiDAR source: %s\n' "$lidar_source"
    printf 'Odometry source: %s\n' "$odom_source"
    printf 'IMU input: %s\n' "$imu_topic"
    printf 'Start Livox driver: %s\n' "$enable_livox_driver"
    printf 'Start MOLA: %s\n' "$run_mola"

    exec ros2 launch rl_sar hardware.launch.py "${launch_args[@]}"
}

case "${1:-}" in
    locomotion)
        if [[ $# -ne 2 || ( "$2" != loco && "$2" != custom ) ]]; then
            usage >&2
            exit 2
        fi
        load_robot_environment locomotion
        run_locomotion "$2"
        ;;

    hardware)
        if [[ $# -gt 3 ]]; then
            usage >&2
            exit 2
        fi

        lidar_source="${2:-livox}"
        odom_source="${3:-dogc}"

        case "$lidar_source" in
            livox|unitree) ;;
            *) echo "Unsupported LiDAR source: $lidar_source" >&2; exit 2 ;;
        esac

        case "$odom_source" in
            unitree|dog|dogc|dogekf|aocf|mola) ;;
            *) echo "Unsupported odometry source: $odom_source" >&2; exit 2 ;;
        esac

        load_robot_environment hardware
        run_hardware "$lidar_source" "$odom_source"
        ;;

    -h|--help)
        usage
        ;;

    *)
        usage >&2
        exit 2
        ;;
esac
