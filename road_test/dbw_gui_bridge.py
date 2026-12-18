#!/usr/bin/env python3
"""Background DBW console for the data logger GUI (replaces the tmux commands pane).

Runs in road_test.sh's session, in the background. It does what dbw_console.py did, without a
command line:
  * one long-lived ROS node, so commands keep working when Wi-Fi drops
  * /dbw/heartbeat at 20 Hz (keeps car_serial's cmd_timeout satisfied, as the console did)
  * engage / disengage on /dbw/engage, speed_pid parameters through its set_parameters service
  * a monitor file for the GUI: ESP32 state and status (abbreviated), topic rates, events

The GUI sends one command per connection on a Unix socket and gets one reply line. Commands use
the console's syntax:
    e | d | s 15 | mode pid | mode manual | ap 10 | bp 15 | p0 | amax 20 | bmax 30 | arate 0.06
    astep 0.03 | ahold 1.0 | kp 0.02 | ki 0.02 | ping
Each connection is handled in its own thread, so a `d` never waits behind another command.

    python3 dbw_gui_bridge.py              # the bridge (road_test.sh starts it)
    python3 dbw_gui_bridge.py --send d     # send one command (no ROS needed; tmux F12 uses this)

Paths (environment overrides): DBW_BRIDGE_SOCK (/tmp/dbw_bridge.sock),
DBW_BRIDGE_STATE (/tmp/dbw_bridge_state.json).
"""
import argparse
import json
import os
import re
import socket
import sys
import threading
import time
from collections import deque

SOCK = os.environ.get("DBW_BRIDGE_SOCK", "/tmp/dbw_bridge.sock")
STATE = os.environ.get("DBW_BRIDGE_STATE", "/tmp/dbw_bridge_state.json")

PARAMS = {"s": "v_target", "bmax": "brake_max_pct", "amax": "accel_max_pct",
          "arate": "accel_rate", "kp": "p_gain", "ki": "i_gain",
          "astep": "accel_step", "ahold": "accel_hold_s",
          "ap": "manual_accel_pct", "bp": "manual_brake_pct"}

# "[SAFE] host OK (123 ok 0 bad)  resp 1.00  tgt +0.0/0.0  ang -2.3 (456 fr, age 12ms)  err +0.0  u +0.0
#  acc 0.00 brk 0.00  relays off"
_STATUS = re.compile(r"^\[(?P<st>SAFE|DBW |TRIP)\]\s+host (?P<host>\S+) \((?P<ok>\d+) ok (?P<bad>\d+) bad\).*?"
                     r"ang (?P<ang>-?[\d.]+) \(\d+ fr, age (?P<age>\d+)ms\).*?acc (?P<acc>[\d.]+) brk (?P<brk>[\d.]+)"
                     r"\s+relays (?P<rel>ON|off)")


def abbreviate_status(line):
    """ESP32 status line -> 'SAFE · host OK · ang -2.3° · acc 0.00 brk 0.00 · relays off · CAN 12 ms'."""
    m = _STATUS.match(line or "")
    if not m:
        return (line or "").strip()[:120]
    bad = int(m["bad"])
    return (f"{m['st'].strip()} · host {m['host']} · ang {float(m['ang']):+.1f}° · acc {m['acc']} brk {m['brk']}"
            f" · relays {m['rel']} · CAN {m['age']} ms" + (f" · {bad} bad frames" if bad else ""))


def send(cmd, timeout=5.0):
    """Client: one command -> reply line (raises OSError if the bridge is not running)."""
    with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as s:
        s.settimeout(timeout)
        s.connect(SOCK)
        s.sendall(cmd.strip().encode() + b"\n")
        data = b""
        while not data.endswith(b"\n"):
            chunk = s.recv(4096)
            if not chunk:
                break
            data += chunk
    return data.decode(errors="replace").strip()


def run_bridge():
    import rclpy
    from geometry_msgs.msg import Vector3Stamped
    from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
    from rcl_interfaces.srv import SetParameters
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Imu
    from std_msgs.msg import Bool, Float32, String

    class Bridge(Node):
        def __init__(self):
            super().__init__("dbw_gui_bridge")
            self.lock = threading.Lock()
            self.pub_engage = self.create_publisher(Bool, "/dbw/engage", 10)
            self.pub_hb = self.create_publisher(Bool, "/dbw/heartbeat", 10)
            self.create_timer(0.05, lambda: self.pub_hb.publish(Bool(data=True)))
            self.set_params = self.create_client(SetParameters, "/speed_pid/set_parameters")
            self.state = None
            self.engaged = None
            self.status_raw = ""
            self.brake_pedal = None
            self.speed_mph = None
            self.route_target = None
            self.route_raw = None                 # route target before the BEV cap (route_speed)
            # (time, mph) at 10 Hz for the GUI's Speed view: 12 s, so a GUI busy for a few seconds loses nothing
            self.speed_hist = deque(maxlen=120)
            self.tgt_hist = deque(maxlen=48)      # (time, raw target, route target) at 4 Hz, 12 s, same reason
            self.bev_obstacle = None
            self.events = deque(maxlen=200)          # (seq, unix time, text)
            self.seq = 0
            self.stamps = {k: deque(maxlen=400) for k in
                           ("xsens", "gps", "ouster", "esp_telem", "esp_status", "speed_pid", "route", "route_raw",
                            "bev")}
            self.create_subscription(String, "/dbw/state", self.on_state, 10)
            self.create_subscription(Bool, "/dbw/engaged", self.on_engaged, 10)
            self.create_subscription(String, "/dbw/status", self.on_status, 10)
            self.create_subscription(Float32, "/dbw/brake_meas", self.on_brake, 10)
            # depth 300 (3 s at 100 Hz): if this process is starved of CPU for a moment the queued speeds are
            # kept, and on_vel files them by their own stamp, so the Speed view has no gap
            self.create_subscription(Vector3Stamped, "/filter/velocity", self.on_vel, 300)
            self.vel_lag_max = 0.0                # worst delay (s) from a speed's stamp to on_vel, since last write
            self.create_subscription(Vector3Stamped, "/filter/positionlla", lambda m: self.tick("gps"), 10)
            self.create_subscription(Imu, "/ouster/imu", lambda m: self.tick("ouster"), qos_profile_sensor_data)
            self.create_subscription(Float32, "/speed_pid/u", lambda m: self.tick("speed_pid"), 10)
            self.create_subscription(Float32, "/speed_pid/target_mph", self.on_route, 10)
            self.create_subscription(Float32, "/route_speed/raw_target_mph", self.on_route_raw, 10)
            self.create_subscription(Bool, "/bev/path_obstacle", self.on_bev, 10)
            self.create_timer(0.25, self.write_state)
            self.event("bridge up: GUI commands enabled, heartbeat 20 Hz")

        # ---- monitor ----
        def tick(self, key):
            self.stamps.setdefault(key, deque(maxlen=400)).append(time.monotonic())   # never KeyError

        def rate(self, key, window=2.0):
            now = time.monotonic()
            return round(sum(1 for t in self.stamps[key] if now - t <= window) / window, 1)

        def age(self, key):
            return round(time.monotonic() - self.stamps[key][-1], 1) if self.stamps[key] else None

        def event(self, text):
            with self.lock:
                self.seq += 1
                self.events.append((self.seq, time.time(), text))
            self.get_logger().info(text)

        def on_state(self, msg):
            self.tick("esp_telem")
            if msg.data != self.state:
                if self.state is not None:
                    self.event(f"ESP32 state {self.state} -> {msg.data}")
                self.state = msg.data

        def on_engaged(self, msg):
            self.engaged = msg.data

        def on_status(self, msg):
            self.tick("esp_status")
            self.status_raw = msg.data

        def on_brake(self, msg):
            self.brake_pedal = msg.data

        def on_vel(self, msg):
            self.tick("xsens")
            v = msg.vector
            self.speed_mph = (v.x ** 2 + v.y ** 2) ** 0.5 / 0.44704
            now = time.time()
            st = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            t = st if st > 0 and -0.05 < now - st < 3.0 else now  # its own time, if it is on this clock
            self.vel_lag_max = max(self.vel_lag_max, now - t)
            if not self.speed_hist or t - self.speed_hist[-1][0] >= 0.095:
                self.speed_hist.append((round(t, 3), round(self.speed_mph, 3)))

        def on_route_raw(self, msg):
            self.tick("route_raw")
            self.route_raw = msg.data

        def on_route(self, msg):
            self.tick("route")
            self.route_target = msg.data

        def on_bev(self, msg):
            self.tick("bev")
            if msg.data != self.bev_obstacle and self.bev_obstacle is not None:
                self.event("BEV: object in path" if msg.data else "BEV: path clear")
            self.bev_obstacle = msg.data

        def write_state(self):
            with self.lock:
                events = list(self.events)
            now = time.time()
            if self.route_target is not None and self.age("route") is not None and self.age("route") < 2.5:
                raw = self.route_raw if self.age("route_raw") is not None and self.age("route_raw") < 1.0 \
                    else self.route_target
                self.tgt_hist.append((round(now, 3), raw, self.route_target))
            st = {"t": time.time(), "pid": os.getpid(), "state": self.state, "engaged": self.engaged,
                  "esp_status": abbreviate_status(self.status_raw), "esp_status_raw": self.status_raw,
                  "brake_pedal": self.brake_pedal, "speed_mph": self.speed_mph, "route_target": self.route_target,
                  "route_raw_target": self.route_raw, "speed_hist": list(self.speed_hist),
                  "tgt_hist": list(self.tgt_hist), "vel_lag_max": round(self.vel_lag_max, 3),
                  "bev_obstacle": self.bev_obstacle,
                  "rates": {k: self.rate(k) for k in self.stamps}, "ages": {k: self.age(k) for k in self.stamps},
                  "speed_pid_reachable": self.set_params.service_is_ready(),
                  "car_serial_seen": self.pub_engage.get_subscription_count() > 0,
                  "events": events[-60:]}
            self.vel_lag_max = 0.0
            try:
                tmp = STATE + ".tmp"
                with open(tmp, "w") as f:
                    json.dump(st, f)
                os.replace(tmp, STATE)
            except OSError:
                pass

        # ---- commands ----
        def engage(self, on):
            if self.pub_engage.get_subscription_count() == 0:
                note = "  (car_serial not seen on /dbw/engage -- sent anyway)"
            else:
                note = ""
            for _ in range(3):                       # a few copies; car_serial treats repeats as no-ops
                self.pub_engage.publish(Bool(data=on))
                time.sleep(0.02)
            want = "DBW" if on else "SAFE"
            t_end = time.monotonic() + 1.5
            while time.monotonic() < t_end and self.state != want:
                time.sleep(0.05)
            ok = self.state == want
            return (f"{'ENGAGE' if on else 'DISENGAGE'} sent -- state {self.state}"
                    + ("" if ok else f" (expected {want}; check car_serial / speed_pid)") + note)

        def set_param(self, name, value):
            if not self.set_params.service_is_ready():
                return "speed_pid not reachable (is it running?)"
            if isinstance(value, str):
                pv = ParameterValue(type=ParameterType.PARAMETER_STRING, string_value=value)
            else:
                pv = ParameterValue(type=ParameterType.PARAMETER_DOUBLE, double_value=value)
            fut = self.set_params.call_async(SetParameters.Request(parameters=[Parameter(name=name, value=pv)]))
            t_end = time.monotonic() + 2.0
            while time.monotonic() < t_end and not fut.done():
                time.sleep(0.02)
            if not fut.done():
                return f"{name}: no reply from speed_pid"
            r = fut.result().results[0]
            shown = value if isinstance(value, str) else f"{value:g}"
            return f"{name} = {shown}" if r.successful else f"{name} REFUSED: {r.reason}"

        def run_command(self, line):
            parts = line.split()
            if not parts:
                return "empty command"
            cmd, args = parts[0].lower(), parts[1:]
            if cmd == "ping":
                return "pong"
            if cmd == "e":
                return self.engage(True)
            if cmd == "d":
                return self.engage(False)
            if cmd == "mode":
                if args and args[0].lower() in ("pid", "manual"):
                    return self.set_param("control_mode", args[0].lower())
                return "usage: mode pid | mode manual"
            if cmd == "p0":
                return self.set_param("manual_accel_pct", 0.0) + "; " + self.set_param("manual_brake_pct", 0.0)
            if cmd in PARAMS:
                try:
                    return self.set_param(PARAMS[cmd], float(args[0]))
                except (IndexError, ValueError):
                    return f"usage: {cmd} <number>"
            return f"unknown command '{cmd}'"

    def serve(node):
        try:
            os.unlink(SOCK)
        except FileNotFoundError:
            pass
        srv = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        srv.bind(SOCK)
        os.chmod(SOCK, 0o600)                        # this user only
        srv.listen(8)

        def one(conn):
            with conn:
                try:
                    conn.settimeout(5.0)
                    data = b""
                    while not data.endswith(b"\n") and len(data) < 4096:
                        chunk = conn.recv(1024)
                        if not chunk:
                            break
                        data += chunk
                    line = data.decode(errors="replace").strip()
                    reply = node.run_command(line)
                    if line != "ping":                 # pings (GUI liveness checks) are not logged
                        node.event(f"> {line}   {reply}")
                    conn.sendall(reply.encode() + b"\n")
                except Exception as e:  # never let one bad client stop the server
                    node.get_logger().warn(f"command failed: {e}")
        while rclpy.ok():
            conn, _ = srv.accept()
            threading.Thread(target=one, args=(conn,), daemon=True).start()

    rclpy.init()
    node = Bridge()
    # Single-threaded: rclpy's MultiThreadedExecutor could not keep up with ~390 msg/s here (Xsens velocity
    # and position, Ouster IMU at 100 Hz each): ~90 % CPU, falling 3 s behind, so the Speed view had gaps.
    # SingleThreadedExecutor: ~20 % CPU, no lag. GUI commands run in the socket thread and only wait for
    # replies, which this executor delivers.
    ex = SingleThreadedExecutor()
    ex.add_node(node)
    threading.Thread(target=serve, args=(node,), daemon=True).start()
    print(f"DBW GUI bridge: socket {SOCK}, monitor {STATE}. No input here -- use the data logger GUI.",
          flush=True)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    finally:
        try:
            os.unlink(SOCK)
        except OSError:
            pass
        ex.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--send", metavar="CMD", help="send one command to the running bridge and print the reply")
    a = ap.parse_args()
    if a.send:
        try:
            print(send(a.send))
        except OSError as e:
            print(f"bridge not reachable ({e})", file=sys.stderr)
            sys.exit(1)
        return
    run_bridge()


if __name__ == "__main__":
    main()
