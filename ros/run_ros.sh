#!/usr/bin/env bash
# Replay a run's rosbag and log it at 20 Hz.
#
#   ./run_ros.sh <run> [bag_folder] [--rate R]
#
#   <run>        run name under $DRIVE_DATA (default ~/data_acquisition/data) or a run folder path
#   bag_folder   default: the one <run>/ros/rosbag2_* folder
#   --rate R     playback speed (default 1.0; faster may drop camera frames)
#
# Output: <run>/ros/ros_data_20hz.csv and <run>/ros/camera_{left,middle,right}/
#
# The replay runs on an isolated ROS domain (ROS_DOMAIN_ID=77, localhost only)
# so the replayed /dbw/* topics never reach a live car_serial.py / speed_pid.py
# on this PC (the live DBW stack uses the default domain 0).
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
DATA_ROOT="${DRIVE_DATA:-$HOME/data_acquisition/data}"

[ $# -ge 1 ] || { sed -n '2,14p' "$0"; exit 1; }
RUN="$1"; shift
if [[ "$RUN" != */* && ! -d "$RUN" ]]; then RUN="$DATA_ROOT/$RUN"; fi
ABS="$(cd "$RUN" 2>/dev/null && pwd)" || { echo "run folder not found: $RUN"; exit 1; }
RUN="$ABS"

BAG=""; RATE=1.0
while [ $# -gt 0 ]; do
  case "$1" in
    --rate) RATE="${2:?--rate needs a value}"; shift 2 ;;
    -*) echo "unknown option: $1"; exit 1 ;;
    *) BAG="$1"; shift ;;
  esac
done
if [ -z "$BAG" ]; then
  mapfile -t BAGS < <(ls -d "$RUN"/ros/rosbag2_* 2>/dev/null)
  [ "${#BAGS[@]}" -eq 1 ] || { echo "found ${#BAGS[@]} rosbag2_* folders in $RUN/ros; pass one"; exit 1; }
  BAG="${BAGS[0]}"
fi

set +u; source /opt/ros/jazzy/setup.bash; set -u
export ROS_DOMAIN_ID=77 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST

echo "== logging $BAG -> $RUN/ros/  (ROS_DOMAIN_ID=$ROS_DOMAIN_ID, rate $RATE)"
python3 "$HERE/ros_20hz_logger.py" --run "$RUN" --stop-after-idle 3 &
LOGGER=$!
trap 'kill $LOGGER 2>/dev/null || true' INT TERM
sleep 3   # let the logger subscribe before the bag starts
ros2 bag play "$BAG" --clock 100 --rate "$RATE"
wait $LOGGER
