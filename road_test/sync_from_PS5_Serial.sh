#!/usr/bin/env bash
# Refresh this folder from the live road test copy in ~/Downloads/PS5_Serial (the GUI runs that copy).
# Run before committing road test changes:  road_test/sync_from_PS5_Serial.sh && git status
set -euo pipefail
SRC="${PS5_SERIAL:-$HOME/Downloads/PS5_Serial}"
DST="$(cd "$(dirname "$0")" && pwd)"
FILES=(
  road_test.sh ROAD_TEST_INSTRUCTIONS.md
  car_serial.py speed_pid.py route_speed.py dbw_console.py dbw_cmds.sh dbw_gui_bridge.py
  PS5_Serial.ino record_bag.sh ros_test_client.py export_route_csv.py
  accel_test.py staircase_test.py brake_cal.py brake_full_cal.py brake_pedal_from_bag.py
  check_speed_units.py dump.py plot_run.py plot3d.py
  DBW_speed_control_debug_2026-10-31.md
)
for f in "${FILES[@]}"; do
  if [ -f "$SRC/$f" ]; then cp -p "$SRC/$f" "$DST/$f"; else echo "missing: $SRC/$f" >&2; fi
done
echo "copied ${#FILES[@]} files from $SRC"
