#!/usr/bin/env bash
# Open a tmux session "dbw" for the road test. Everything runs in the background and is driven
# from the data logger GUI (Collect data > Road test): no command-line input is needed.
#
#   one window, 8 panes:
#     left  = xsens | ouster | bev cameras (run_bev.sh) | car_serial | speed_pid | ESP32 status (/dbw/status)
#     right = route_speed | gui bridge (dbw_gui_bridge.py: the GUI's console; no input)
#
# Starts automatically: Xsens driver, Ouster lidar driver, speed_pid.py (target 0 mph), monitors.
# The Ouster pane waits until the lidar answers on the network (os-<serial>.local), then
# launches ouster_ros with ~/ros2_ws/config/ouster/os2_128u_driver_params.yaml; /ouster/points
# appears about 20 s later. NO_OUSTER=1 ./road_test.sh leaves the pane as a plain shell.
# The BEV (~/data_acquisition/code/CamBEV/run_bev.sh: 3 cameras, fused BEV window, /bev/path_obstacle, camera
# topics for the bag) starts in its own pane too; its steering box follows /dbw/steering_meas once
# car_serial connects (straight ahead until then). BEV_OPTS=--display-bev ./road_test.sh = fused BEV
# window only; NO_BEV=1 ./road_test.sh leaves the pane as a plain shell. q / Esc in the BEV window or
# the GUI's Stop BEV stops it (not restarted by itself); the GUI's Start BEV runs it in this pane again.
# car_serial.py starts automatically (left column, middle). If the ESP32 is not reporting yet
# (ignition off), it exits with an error and is retried every 5 s until it connects; Ctrl-C
# stops it (Ctrl-C again during the 5 s wait if it doesn't stop). It never engages by itself.
# route_speed.py is also TYPED BUT NOT RUN (top right): press Enter to let
# the recorded route set the target speed; Ctrl-C there = target 0, back to manual `s`.
# With ~/data_acquisition/code/CamBEV/run_bev.sh running, a person/car in the BEV's purple path box caps
# the route target at 10 mph (/bev/path_obstacle; route_speed.py --bev-cap-mph / --no-bev).
#
#   ./road_test.sh start            start the session in the background (what the GUI runs)
#   ./road_test.sh                  start (or re-attach to) the session in this terminal (debug view)
#   ROUTE_CSV=route_x.csv ./road_test.sh   use another route (default: newest route_*.csv)
#   ./road_test.sh help     print the command cheat sheet
#   ./road_test.sh kill     close the whole session (Ctrl-C the nodes first!)

SESSION=dbw
DIR="$(cd "$(dirname "$0")" && pwd)"
ROUTE_CSV="${ROUTE_CSV:-$(cd "$DIR" && ls -t route_*.csv 2>/dev/null | head -1)}"
BEV_SH="${BEV_SH:-$HOME/data_acquisition/code/CamBEV/run_bev.sh}"
BEV_OPTS="${BEV_OPTS:-}"
ROUTE_OPTS="${ROUTE_OPTS:---scale 1.0 --lookahead-s 4}"   # 100 % of recorded speed, 4 s lookahead (11-03; was 0.7 / 2)
# LOCALHOST: every node runs on this PC, so keep DDS discovery off the network.
# With the Jazzy default (SUBNET), new ros2 commands (e, d, s, F12) can't find
# the running nodes once the car drives out of Wi-Fi range.
OUSTER_PARAMS="${OUSTER_PARAMS:-$HOME/ros2_ws/config/ouster/os2_128u_driver_params.yaml}"
OUSTER_HOST="$(sed -n "s/^[[:space:]]*sensor_hostname:[[:space:]]*['\"]\{0,1\}\([^'\"]*\).*/\1/p" "$OUSTER_PARAMS" 2>/dev/null | head -1)"
ENV="source /opt/ros/jazzy/setup.bash && source ~/ros2_ws/install/setup.bash && export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST && cd '$DIR'"

cheat() {
cat <<'EOF'
=================== DBW road test ===================
Use the data logger GUI (Collect data > Road test): Engage / Disengage, control
mode, target, route, pedals and PID settings are all there. The commands below
still work in a terminal: python3 dbw_console.py  (same ROS env as road_test.sh)
  e          ENGAGE  (foot off brake, hands still ~1 s)
  d          DISENGAGE
  mode pid   PID speed control (default)   mode manual   constant pedals
             (changing mode sets target 0 and manual pedals 0)
  s 5        PID mode: target speed 5 mph
  ap 10      manual: accelerator 10 %   bp 15   manual: brake 15 %   p0   both 0
  bmax 20    PID brake cap %  (default 30)
  amax 15    PID accel cap %  (default 20)
Route: GUI > PID speed control > Start route / Stop route (runs in the
  route_speed pane; Ctrl-C there = target 0 and back to manual s).
  (run_bev.sh running: person/car in the purple box -> target capped at 10 mph)
DISENGAGE: GUI button or F12 (GUI or any pane)  -- or press the BRAKE PEDAL
After an override/trip: e again.
Switch pane: click it (or Ctrl-b arrows).  Ctrl-b z = zoom pane in/out
Lidar: ouster pane (left, under xsens); check: ros2 topic hz /ouster/imu
BEV: bev cameras pane (left, under ouster); its window shows in the GUI (View BEV)
Shutdown: disengage, GUI > Stop road test (or Ctrl-C speed_pid, car_serial,
          xsens, ouster); ignition OFF before unplugging the ESP32 USB.
=====================================================
EOF
}

case "$1" in
  help) cheat; exit 0 ;;
  kill) tmux kill-session -t "$SESSION"; exit $? ;;
esac

command -v tmux >/dev/null || { echo "tmux not installed"; exit 1; }

if ! tmux has-session -t "$SESSION" 2>/dev/null; then
  bash -c "$ENV && ros2 daemon stop" >/dev/null 2>&1     # old daemon may still use SUBNET
  # One window, 8 panes. Left: 6 equal rows. Right: route_speed, gui bridge.
  #   +----------------+----------------+
  #   | xsens          |                |
  #   +----------------+ route_speed    |
  #   | ouster         |                |
  #   +----------------+                |
  #   | bev cameras    |                |
  #   +----------------+                |
  #   | car_serial     +----------------+
  #   +----------------+                |
  #   | speed_pid      | gui bridge     |
  #   +----------------+                |
  #   | ESP32 status   |                |
  #   +----------------+----------------+
  XS=$(tmux new-session -d -s "$SESSION" -n dbw -x 200 -y 50 -P -F '#{pane_id}')
  tmux set -t "$SESSION" mouse on
  tmux set -t "$SESSION" pane-border-status top
  RT=$(tmux split-window -h -t "$XS" -l 50% -P -F '#{pane_id}')
  CMD=$(tmux split-window -v -t "$RT" -l 50% -P -F '#{pane_id}')
  OS=$(tmux split-window -v -t "$XS" -l 83% -P -F '#{pane_id}')
  BV=$(tmux split-window -v -t "$OS" -l 80% -P -F '#{pane_id}')
  CS=$(tmux split-window -v -t "$BV" -l 75% -P -F '#{pane_id}')
  PID=$(tmux split-window -v -t "$CS" -l 67% -P -F '#{pane_id}')
  STAT=$(tmux split-window -v -t "$PID" -l 50% -P -F '#{pane_id}')

  tmux select-pane -t "$XS" -T "xsens"
  tmux send-keys   -t "$XS" "$ENV && ros2 launch xsens_mti_ros2_driver xsens_mti_node.launch.py" Enter
  tmux select-pane -t "$OS" -T "ouster lidar (auto-start)"
  tmux send-keys   -t "$OS" "$ENV && clear" Enter
  if [ -n "$NO_OUSTER" ]; then
    tmux send-keys -t "$OS" "# NO_OUSTER set -- start the lidar by hand: ros2 launch ouster_ros driver.launch.py params_file:=$OUSTER_PARAMS viz:=false" Enter
  elif [ ! -f "$OUSTER_PARAMS" ]; then
    tmux send-keys -t "$OS" "# Ouster params file not found: $OUSTER_PARAMS" Enter
  else
    # Wait for the sensor on the network (it gets a new link-local IP each boot), then launch.
    tmux send-keys -t "$OS" "until getent hosts $OUSTER_HOST >/dev/null; do echo '[road_test] waiting for lidar $OUSTER_HOST (powered? ethernet plugged?) -- retry in 5 s, Ctrl-C = skip'; sleep 5; done && ros2 launch ouster_ros driver.launch.py params_file:=$OUSTER_PARAMS viz:=false" Enter
  fi
  tmux select-pane -t "$BV" -T "bev cameras (run_bev.sh, auto-start)"
  if [ -n "$NO_BEV" ]; then
    tmux send-keys -t "$BV" "# NO_BEV set -- start the BEV from the GUI (Controls > Start BEV) or: $BEV_SH" Enter
  elif [ ! -x "$BEV_SH" ]; then
    tmux send-keys -t "$BV" "# BEV script not found: $BEV_SH" Enter
  else
    # run_bev.sh sources ROS itself and refuses to start a second copy (cameras in use)
    tmux send-keys -t "$BV" "export DISPLAY=\${DISPLAY:-:1} XAUTHORITY=\${XAUTHORITY:-/run/user/\$(id -u)/gdm/Xauthority} && '$BEV_SH' $BEV_OPTS; echo '[road_test] BEV stopped -- GUI: Controls > Start BEV runs it here again'" Enter
  fi
  tmux select-pane -t "$CS" -T "car_serial (auto-start, retries until the ESP32 answers)"
  tmux send-keys   -t "$CS" "$ENV && clear" Enter
  # Retry on an error exit (ESP32 silent / port missing); a clean exit (Ctrl-C) ends the loop.
  tmux send-keys   -t "$CS" "until python3 car_serial.py --ros; do echo '[road_test] car_serial exited -- ignition ON? retry in 5 s (Ctrl-C = stop)'; sleep 5; done" Enter
  tmux select-pane -t "$PID" -T "speed_pid"
  tmux send-keys   -t "$PID" "$ENV && python3 speed_pid.py --ros-args -p v_target:=0" Enter
  tmux select-pane -t "$RT" -T "route_speed (press Enter to follow route)"
  tmux send-keys   -t "$RT" "$ENV && clear" Enter
  if [ -n "$ROUTE_CSV" ]; then
    tmux send-keys -t "$RT" "python3 route_speed.py $ROUTE_CSV $ROUTE_OPTS"   # no Enter on purpose
  else
    tmux send-keys -t "$RT" "# no route_*.csv found -- make one: python3 -P export_route_csv.py <bag> route_x.csv" Enter
  fi
  tmux select-pane -t "$STAT" -T "ESP32 status (2 Hz)"
  tmux send-keys   -t "$STAT" "$ENV && ros2 topic echo /dbw/status std_msgs/msg/String --field data" Enter
  tmux select-pane -t "$CMD" -T "gui bridge (background: the GUI's console, no input)"
  # The GUI's console: heartbeat, engage/disengage, speed_pid parameters, monitor file.
  # Restarted if it ever exits with an error (the PID's own 20 Hz commands keep DBW alive meanwhile).
  tmux send-keys   -t "$CMD" "$ENV && clear && until python3 dbw_gui_bridge.py; do echo '[road_test] gui bridge exited -- restart in 2 s'; sleep 2; done" Enter
  # F12 in any pane = DISENGAGE through the bridge (key bindings apply to every tmux session)
  tmux bind-key -n F12 run-shell -b "python3 '$DIR/dbw_gui_bridge.py' --send d" '\;' display-message 'F12: DISENGAGE sent'

  tmux select-pane -t "$CS"
fi

[ "$1" = start ] && exit 0                # background start (GUI): don't attach

if [ -n "$TMUX" ]; then
  tmux switch-client -t "$SESSION"
else
  tmux attach -t "$SESSION"
fi
