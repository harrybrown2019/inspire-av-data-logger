# Short DBW commands for the road test. Source it:  source dbw_cmds.sh
#   e        engage (foot off brake, hands still ~1 s)
#   d        disengage
#   s 5      target speed 5 mph
#   bmax 20  PID brake cap, % pedal (default 30)
#   amax 15  PID accel cap, % pedal (default 20)
#   mode pid|manual   control mode (changing it sets target 0 and manual pedals 0)
#   ap 10 / bp 15     manual mode: accelerator / brake pedal %, one at a time

_pub() {   # waits up to 5 s for car_serial.py to be subscribed
  ros2 topic pub --once --max-wait-time-secs 5 "$@" >/dev/null && echo "sent" || echo "FAILED -- is car_serial.py running?"
}
e()    { _pub /dbw/engage std_msgs/msg/Bool "{data: true}"; }
d()    { _pub /dbw/engage std_msgs/msg/Bool "{data: false}"; }
s()    { ros2 param set /speed_pid v_target "${1:?usage: s <mph>}"; }
bmax() { ros2 param set /speed_pid brake_max_pct "${1:?usage: bmax <pct>}"; }
amax() { ros2 param set /speed_pid accel_max_pct "${1:?usage: amax <pct>}"; }
mode() { ros2 param set /speed_pid control_mode "${1:?usage: mode pid|manual}"; }
ap()   { ros2 param set /speed_pid manual_accel_pct "${1:?usage: ap <pct>}"; }
bp()   { ros2 param set /speed_pid manual_brake_pct "${1:?usage: bp <pct>}"; }
