#!/usr/bin/env bash

# Build the navigation stack, the real-robot locomotion stack, or both.
# Run this script with Bash. Source install/setup.bash in the calling
# terminal after a successful build to activate the updated workspace.

set -eo pipefail

usage() {
    cat <<'EOF'
Usage:
  build_packages.sh navigation|locomotion|both [--clean] [--ros DISTRO]

Options:
  --clean       Remove selected package build and install directories first.
  --ros DISTRO  Use the specified ROS distribution, e.g. foxy or humble.
  -h, --help    Show this help.

Examples:
  build_packages.sh navigation --ros humble
  build_packages.sh navigation --clean --ros foxy
  build_packages.sh locomotion --clean --ros foxy
  build_packages.sh both --clean --ros foxy

  bash scripts/build_packages.sh navigation --clean --ros humble &&
  source install/setup.bash
EOF
}

fail() {
    echo "[ERROR] $*" >&2
    exit 1
}

case "${1:-}" in
    navigation|locomotion|both)
        mode="$1"
        shift
        ;;
    -h|--help)
        usage
        exit 0
        ;;
    *)
        usage >&2
        exit 2
        ;;
esac

clean=false
requested_distro=""

while (( $# > 0 )); do
    case "$1" in
        --clean)
            clean=true
            shift
            ;;
        --ros)
            [[ $# -ge 2 && -n "$2" && "$2" != -* ]] ||
                fail "--ros requires a distribution name."
            requested_distro="$2"
            shift 2
            ;;
        -h|--help)
            usage
            exit 0
            ;;
        *)
            fail "Unknown option: $1"
            ;;
    esac
done

# Locate the workspace from this script, including when called elsewhere.
script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
workspace="$(cd -- "$script_dir/.." && pwd -P)"
[[ -d "$workspace/src" ]] || fail "No src directory in $workspace"
cd "$workspace"

# Keep the distribution consistent with an already active ROS environment.
# In a fresh terminal, use the only installed supported distribution.
active_distro="${ROS_DISTRO:-}"

if [[ -n "$requested_distro" && -n "$active_distro" &&
      "$requested_distro" != "$active_distro" ]]; then
    fail "ROS $active_distro is already active. Open a fresh terminal for ROS $requested_distro."
fi

distro="${requested_distro:-$active_distro}"

if [[ -z "$distro" ]]; then
    installed=()
    for candidate in foxy humble; do
        if [[ -f "/opt/ros/$candidate/setup.bash" ]]; then
            installed+=("$candidate")
        fi
    done

    case "${#installed[@]}" in
        0) fail "No Foxy or Humble installation found under /opt/ros." ;;
        1) distro="${installed[0]}" ;;
        *) fail "Both Foxy and Humble are installed. Select one with --ros." ;;
    esac
fi

ros_setup="/opt/ros/$distro/setup.bash"
[[ -r "$ros_setup" ]] || fail "ROS setup file not found: $ros_setup"
source "$ros_setup"

command -v colcon >/dev/null || fail "colcon is unavailable in this environment."

navigation_packages=(
    g1_pc_asr
    g1_social_common
    g1_robot_explainability
    social_navigation_bringup
    g1_social_perception
    g1_social_msgs
    social_nav2
    g1_robot_collaboration
    g1_hri
    #g1_speaker_association
)

locomotion_packages=(
    robot_msgs
    unitree_hg
    robot_joint_controller
    rl_sar
)

selected_packages=()

if [[ "$mode" == navigation || "$mode" == both ]]; then
    selected_packages+=("${navigation_packages[@]}")
fi

if [[ "$mode" == locomotion || "$mode" == both ]]; then
    selected_packages+=("${locomotion_packages[@]}")
fi

echo "[BUILD] Workspace: $workspace"
echo "[BUILD] ROS distribution: $distro"
echo "[BUILD] Mode: $mode"
echo "[BUILD] Clean: $clean"

# Detect a missing or renamed package before cleaning any existing build.
available_packages="$(colcon list --base-paths src --names-only)"
for package in "${selected_packages[@]}"; do
    grep -Fxq -- "$package" <<< "$available_packages" ||
        fail "Package '$package' was not found under $workspace/src."
done

# This workflow uses colcon's isolated install layout: install/<package>.
layout_file="install/.colcon_install_layout"
if [[ -f "$layout_file" && "$(< "$layout_file")" != isolated ]]; then
    fail "This script expects an isolated install layout in $workspace/install."
fi

if [[ "$clean" == true ]]; then
    for package in "${selected_packages[@]}"; do
        echo "[CLEAN] $package"
        rm -rf -- "$workspace/build/$package" "$workspace/install/$package"
    done
fi

# Load surviving workspace packages as dependencies for a selective build.
# local_setup preserves the ROS underlay selected above.
if [[ -r "$workspace/install/local_setup.bash" ]]; then
    source "$workspace/install/local_setup.bash"
fi

build_locomotion() {
    echo "[BUILD] Real-robot locomotion"
    colcon build \
        --base-paths src \
        --symlink-install \
        --packages-up-to rl_sar \
        --cmake-args \
            -DUSE_MUJOCO=OFF \
            -DENABLE_REAL_ROBOT=ON
}

build_navigation() {
    echo "[BUILD] Navigation and interaction"
    colcon build \
        --base-paths src \
        --symlink-install \
        --packages-select "${navigation_packages[@]}"
}

case "$mode" in
    navigation)
        build_navigation
        ;;
    locomotion)
        build_locomotion
        ;;
    both)
        build_locomotion
        source "$workspace/install/local_setup.bash"
        build_navigation
        ;;
esac

echo "[DONE] $mode build completed."
printf '[NEXT] Activate the workspace with: source %q\n' \
    "$workspace/install/setup.bash"

source install/setup.bash
