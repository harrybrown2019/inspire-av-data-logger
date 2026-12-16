#!/usr/bin/env bash
# Launch the live three-camera fused BEV dashboard.
#
# Usage:
#   ./run_bev.sh                     camera views + fused BEV
#   ./run_bev.sh --display-bev       fused BEV only
#   ./run_bev.sh --save              also record images to runs/three_camera_bev_live/
#   ./run_bev.sh --no-trajectory      no steering trajectory
#   ./run_bev.sh --no-publish-cameras   don't publish /bev/camera/<name>/compressed
# The raw camera frames are published as /bev/camera/{left,middle,right}/compressed (JPEG,
# encoded only while something subscribes) so ~/Downloads/PS5_Serial/record_bag.sh can record them.
# Any other arguments are passed to bev_depth.multicam_infer (e.g. --max-frames 500).
# Press q or Esc in the window to stop.
set -euo pipefail

cd "$(dirname "$(readlink -f "$0")")"

if pgrep -f "bev_depth.multicam_infer" >/dev/null; then
    echo "The BEV is already running and is using the cameras." >&2
    echo "Close its window (q / Esc) or run: pkill -f bev_depth.multicam_infer" >&2
    exit 1
fi

display_flag="--display"
save_flag="--no-save-images"
extra_args=()
for arg in "$@"; do
    case "$arg" in
        --display-bev) display_flag="--display-bev" ;;
        --save) save_flag="" ;;
        *) extra_args+=("$arg") ;;
    esac
done

export DISPLAY="${DISPLAY:-:1}"

# ROS 2 for the steering-angle trajectory (same discovery settings as road_test.sh).
# ROS setup scripts reference unset variables, so relax `set -u` while sourcing.
set +u
source /opt/ros/jazzy/setup.bash
[ -f ~/ros2_ws/install/setup.bash ] && source ~/ros2_ws/install/setup.bash
set -u
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export PYTHONPATH="$PWD:${PYTHONPATH:-}"

exec .venv/bin/python -m bev_depth.multicam_infer \
    --config configs/three_camera_bev_local.yaml \
    --save-dir runs/three_camera_bev_live \
    $save_flag "$display_flag" --profile "${extra_args[@]}"
