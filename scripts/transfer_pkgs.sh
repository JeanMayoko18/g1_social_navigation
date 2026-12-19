#!/usr/bin/env bash
# TIAGo: preview, transfer, then check the remote directory.
# bash ~/g1_ws/scripts/transfer_pkgs.sh tiago --preview
# bash ~/g1_ws/scripts/transfer_pkgs.sh tiago
# ssh pal@10.68.0.1 'ls -1 ~/g1_ws/src/'
#
# Unitree G1: preview, transfer, then check the remote directory.
# bash ~/g1_ws/scripts/transfer_pkgs.sh g1 --preview
# bash ~/g1_ws/scripts/transfer_pkgs.sh g1
# ssh unitree@192.168.123.164 'ls -1 ~/g1_ws/src/'
#
# First installation: include local ROS dependencies.
# bash ~/g1_ws/scripts/transfer_pkgs.sh tiago --deps --preview
# bash ~/g1_ws/scripts/transfer_pkgs.sh tiago --deps
# bash ~/g1_ws/scripts/transfer_pkgs.sh g1 --deps
# After transferring the 12 packages: send only dependencies and build scripts.
# bash ~/g1_ws/scripts/transfer_pkgs.sh tiago --deps-only --preview
# bash ~/g1_ws/scripts/transfer_pkgs.sh tiago --deps-only
# Update the launcher without transferring packages:
# bash ~/g1_ws/scripts/transfer_pkgs.sh tiago --launch-only --preview
# bash ~/g1_ws/scripts/transfer_pkgs.sh tiago --launch-only
# bash ~/g1_ws/scripts/transfer_pkgs.sh g1 --launch-only
# Transfer the complete maps directory, including subdirectories:
# bash ~/g1_ws/scripts/transfer_pkgs.sh tiago --maps-only --preview
# bash ~/g1_ws/scripts/transfer_pkgs.sh tiago --maps-only
# bash ~/g1_ws/scripts/transfer_pkgs.sh g1 --maps-only

set -euo pipefail

source "$(dirname "$0")/robot_hosts.bash"

usage() {
    echo "Usage: bash \"$0\" ROBOT [--preview] [--deps | --deps-only | --launch-only | --maps-only]"
    echo "Standard transfers include scripts/launch_social_navigation.sh and maps/."
    echo "Use --maps-only to transfer the complete maps directory."
    echo "Use --launch-only to update just the navigation launcher."
    echo "Use --deps to include local ROS dependencies on a fresh robot."
    echo "Use --deps-only to send just the local dependencies and build scripts."
    echo "Preview locally without SSH, then run the transfer:"
    local name
    for name in "${!hosts[@]}"; do
        echo
        echo "  bash \"$0\" $name --preview"
        echo "  bash \"$0\" $name"
    done
}

robot="${1:-}"
case "$robot" in
    -h|--help) usage; exit 0 ;;
    unitree) robot=g1 ;;
esac
if [[ -z "$robot" || -z "${hosts[$robot]:-}" ]]; then
    usage >&2
    exit 2
fi
ROBOT_HOST="${hosts[$robot]}"
ROBOT_WORKSPACE="${workspaces[$robot]}"

cd "$(dirname "$0")/.."
source scripts/robot_packages.bash
shift
preview=false
mode=standard
for option in "$@"; do
    case "$option" in
        --preview) preview=true ;;
        --deps|--deps-only|--launch-only|--maps-only)
            if [[ "$mode" != standard ]]; then usage >&2; exit 2; fi
            mode="$option" ;;
        *) usage >&2; exit 2 ;;
    esac
done
case "$mode" in
    --deps) packages+=("${local_dependencies[@]}") ;;
    --deps-only) packages=("${local_dependencies[@]}") ;;
    --launch-only|--maps-only) packages=() ;;
esac

echo "[CONFIG] Robot:     $ROBOT_HOST"
echo "[CONFIG] Workspace: $ROBOT_WORKSPACE"

sources=()
if [[ "$mode" == standard || "$mode" == --deps || "$mode" == --maps-only ]]; then
    [[ -d maps ]] || { echo "[ERROR] Missing $PWD/maps" >&2; exit 1; }
    sources+=(maps/)
fi
if [[ "$mode" != --launch-only && "$mode" != --maps-only ]]; then
    sources+=(scripts/build_robot.sh scripts/robot_packages.bash)
fi
if [[ "$mode" != --deps-only && "$mode" != --maps-only ]]; then
    bash -n scripts/launch_social_navigation.sh
    sources+=(scripts/launch_social_navigation.sh)
fi
for package_name in "${packages[@]}"; do
    if [[ ! -f "src/$package_name/package.xml" ]]; then
        echo "[ERROR] Missing src/$package_name/package.xml" >&2
        exit 1
    fi
    sources+=("src/$package_name/")
done

echo "[CONFIG] Packages:  ${#packages[@]}"
printf '  %s\n' "${sources[@]}"
if $preview; then
    exit 0
fi

rsync -ahR --mkpath --stats \
    --include='/maps/***' \
    --exclude='.git' --exclude='__pycache__/' --exclude='*.pyc' \
    --exclude='*.bak' --exclude='build/' --exclude='install/' --exclude='log/' \
    "${sources[@]}" "$ROBOT_HOST:$ROBOT_WORKSPACE/"
echo "===== ALL TRANSFERS FINISHED ====="
