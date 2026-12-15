#!/usr/bin/env python3
"""Persistent command console for the road test (runs in the tmux commands pane).

One long-lived ROS node, started with the session, so commands go out
instantly and keep working when Wi-Fi drops (a fresh `ros2 topic pub` per
command can fail to discover the other nodes once the Wi-Fi address goes away).

Commands (type, then Enter):
    e          engage            d (or empty x)  disengage
    s 15       target 15 mph     bmax 20 / amax 15   PID pedal caps, %
    arate 0.06 throttle rise limit, pedal/s      kp / ki   PID gains
    mode pid / mode manual       speed PID, or constant pedal positions
    ap 10 / bp 15 / p0           manual mode: accelerator %, brake %, both 0
    h          help              q                   quit console (nodes keep running)
"""

import threading
import time

import rclpy
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import Bool, String

HELP = """\
  e          ENGAGE  (foot off brake, hands still ~1 s)
  d          DISENGAGE          (F12 from any pane does the same)
  mode pid   PID speed control (target from s, or route_speed pane 6)   [default]
  mode manual  constant pedal positions; changing mode sets target 0 and pedals 0
  s 15       PID mode: target speed 15 mph
  ap 10      manual mode: accelerator 10 %  (brake -> 0; capped by amax, rises in steps)
  bp 15      manual mode: brake 15 %        (accelerator -> 0; capped by bmax)
  p0         manual mode: both pedals 0 (coast)
  bmax 20    PID brake cap %    (default 30)
  amax 15    PID accel cap %    (default 20)
  arate 0.06 throttle rise limit, pedal/s (default 0.06)
  astep 0.03 throttle jump size (default 0.03; 0 = smooth, old behaviour)
  ahold 1.0  min s between throttle jumps (default 1.0)
  kp 0.02 / ki 0.02   PID gains (defaults)
  h          this help          q   quit console (nodes keep running)
  BRAKE PEDAL always disengages instantly."""

PARAMS = {"s": "v_target", "bmax": "brake_max_pct", "amax": "accel_max_pct",
          "arate": "accel_rate", "kp": "p_gain", "ki": "i_gain",
          "astep": "accel_step", "ahold": "accel_hold_s",
          "ap": "manual_accel_pct", "bp": "manual_brake_pct"}


class Console(Node):
    def __init__(self):
        super().__init__("dbw_console")
        self.pub_engage = self.create_publisher(Bool, "/dbw/engage", 10)
        # Heartbeat: keeps car_serial's 0.5 s cmd_timeout satisfied while this console runs,
        # so manual tests no longer need a separate `ros2 topic pub -r 20 /dbw/steering_cmd`.
        # If the console dies or is quit, the heartbeat stops and the car disengages in 0.5 s
        # (unless speed_pid / another node is still publishing commands).
        self.pub_hb = self.create_publisher(Bool, "/dbw/heartbeat", 10)
        self.create_timer(0.05, lambda: self.pub_hb.publish(Bool(data=True)))
        self.state = None
        self.create_subscription(String, "/dbw/state", self.on_state, 10)
        self.set_params = self.create_client(SetParameters, "/speed_pid/set_parameters")

    def on_state(self, msg):
        if msg.data != self.state:
            if self.state is not None:
                print(f"\n  [state] {self.state} -> {msg.data}", flush=True)
            self.state = msg.data

    def engage(self, on):
        if self.pub_engage.get_subscription_count() == 0:
            print("  WARNING: car_serial.py not seen on /dbw/engage -- sending anyway")
        for _ in range(3):                       # a few copies; the bridge treats repeats as no-ops
            self.pub_engage.publish(Bool(data=on))
            time.sleep(0.02)
        want = "DBW" if on else "SAFE"
        t_end = time.monotonic() + 1.5
        while time.monotonic() < t_end and self.state != want:
            time.sleep(0.05)
        print(f"  {'ENGAGE' if on else 'DISENGAGE'} sent -- state now {self.state}"
              + ("" if self.state == want else f"  (expected {want}; check car_serial / speed_pid panes)"))

    def set_param(self, name, value):
        if not self.set_params.service_is_ready():
            print("  speed_pid not reachable (is it running?)")
            return
        if isinstance(value, str):
            pv = ParameterValue(type=ParameterType.PARAMETER_STRING, string_value=value)
        else:
            pv = ParameterValue(type=ParameterType.PARAMETER_DOUBLE, double_value=value)
        p = Parameter(name=name, value=pv)
        fut = self.set_params.call_async(SetParameters.Request(parameters=[p]))
        t_end = time.monotonic() + 2.0
        while time.monotonic() < t_end and not fut.done():
            time.sleep(0.02)
        if not fut.done():
            print("  no reply from speed_pid")
            return
        r = fut.result().results[0]
        shown = value if isinstance(value, str) else f"{value:g}"
        print(f"  {name} = {shown}" if r.successful else f"  REFUSED: {r.reason}")


def main():
    rclpy.init()
    node = Console()
    ex = SingleThreadedExecutor()
    ex.add_node(node)
    threading.Thread(target=ex.spin, daemon=True).start()
    print("DBW console ready.\n" + HELP)
    try:
        while True:
            parts = input("dbw> ").split()
            if not parts:
                continue
            cmd, args = parts[0].lower(), parts[1:]
            if cmd == "e":
                node.engage(True)
            elif cmd == "d":
                node.engage(False)
            elif cmd == "mode":
                if args and args[0].lower() in ("pid", "manual"):
                    node.set_param("control_mode", args[0].lower())
                else:
                    print("  usage: mode pid | mode manual")
            elif cmd == "p0":
                node.set_param("manual_accel_pct", 0.0)
                node.set_param("manual_brake_pct", 0.0)
            elif cmd in PARAMS:
                try:
                    node.set_param(PARAMS[cmd], float(args[0]))
                except (IndexError, ValueError):
                    print(f"  usage: {cmd} <number>")
            elif cmd in ("h", "help", "?"):
                print(HELP)
            elif cmd == "q":
                break
            else:
                print(f"  unknown command '{cmd}' (h for help)")
    except (KeyboardInterrupt, EOFError):
        pass
    print("console closed -- heartbeat stopped (DBW drops in 0.5 s unless speed_pid is publishing); "
          "nodes are still running; restart with: python3 dbw_console.py")
    ex.shutdown()
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
