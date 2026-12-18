#!/usr/bin/env python3
"""Route-based target speed for speed_pid: drive the recorded speed profile at each location.

1. Loads a route CSV (t_s, lat, lon, speed_mph) made by export_route_csv.py.
2. Subscribes to the Xsens position /filter/positionlla (x = lat, y = lon).
3. Finds the nearest route point and publishes its recorded speed on /speed_pid/target_mph,
   which speed_pid.py already listens to (same as the console's `s 15`).

  python3 route_speed.py route_2026_11_03-13_40_36.csv
  python3 route_speed.py route.csv --scale 0.8 --max-mph 15      # slower copy of the route
  python3 route_speed.py route.csv --lookahead-s 2               # use the speed 2 s further along
  python3 route_speed.py route.csv --dry-run                     # print only, publish nothing

Run it in its own terminal with the same ROS env as road_test.sh. Ctrl-C publishes target 0.
While it runs, it overrides console `s` commands at the next target change.

Nearest-point search: the route can overlap itself (several laps, start = end), so after the
first fix the search follows the route forward from the last match (a window of --window-s
seconds ahead, 1 s behind). It falls back to a search of the whole route if the windowed match
is further than --relock-m. If even the nearest point is further than --max-off-m, the
car is off the recorded route and the target becomes --off-route-mph (default 0 = PID brakes;
you still have the brake pedal / d / F12).

BEV obstacle cap: run_bev.sh (CamBEV) publishes /bev/path_obstacle (Bool, ~5 Hz) = a
person, vehicle or stop sign is inside the purple predicted-path box. While True (and for --bev-hold-s after the
last True), a route target above --bev-cap-mph is capped to it. If the BEV was seen and then goes
silent for --bev-timeout s, the cap is also applied (fail-safe) until it comes back. If the BEV
never started, there is no cap (a warning is logged). --no-bev disables all of this.

/route_speed/raw_target_mph (Float32, every step, also with --dry-run): the route target BEFORE the
BEV cap, for the data logger's Speed view. Nothing controls the car from it.
"""
import argparse
import csv
import math
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from geometry_msgs.msg import Vector3Stamped
from rclpy.node import Node
from std_msgs.msg import Bool, Float32

R_EARTH = 6371000.0


class Route:
    def __init__(self, path):
        lat, lon, mph, t = [], [], [], []
        with open(path) as f:
            for row in csv.DictReader(f):
                lat.append(float(row["lat"])); lon.append(float(row["lon"]))
                mph.append(float(row["speed_mph"])); t.append(float(row.get("t_s", len(t))))
        if len(lat) < 2:
            raise SystemExit(f"{path}: need at least 2 points")
        self.lat0, self.lon0 = lat[0], lon[0]
        self.k_lon = math.cos(math.radians(self.lat0))
        self.xy = [self.to_xy(a, b) for a, b in zip(lat, lon)]
        self.mph, self.t = mph, t
        self.rate = (len(t) - 1) / max(t[-1] - t[0], 1e-3)          # points per second

    def to_xy(self, lat, lon):                                       # local metres (equirectangular)
        return (math.radians(lon - self.lon0) * R_EARTH * self.k_lon,
                math.radians(lat - self.lat0) * R_EARTH)

    def nearest(self, x, y, lo=0, hi=None):
        hi = len(self.xy) if hi is None else hi
        best, bi = float("inf"), lo
        for i in range(max(lo, 0), min(hi, len(self.xy))):
            px, py = self.xy[i]
            d = (px - x) ** 2 + (py - y) ** 2
            if d < best:
                best, bi = d, i
        return bi, math.sqrt(best)


class RouteSpeed(Node):
    def __init__(self, a):
        super().__init__("route_speed")
        self.a = a
        self.route = Route(a.csv)
        self.pub = self.create_publisher(Float32, "/speed_pid/target_mph", 10)
        self.pub_raw = self.create_publisher(Float32, "/route_speed/raw_target_mph", 10)   # display only
        self.create_subscription(Vector3Stamped, "/filter/positionlla", self.on_pos, 10)
        self.create_subscription(Bool, "/dbw/engaged", lambda m: setattr(self, "engaged", m.data), 10)
        self.bev_seen = None                  # monotonic time of the last /bev/path_obstacle message
        self.bev_true = None                  # monotonic time of the last True
        self.bev_state = None                 # last logged cap reason, for change-only logging
        if not a.no_bev:
            self.create_subscription(Bool, a.bev_topic, self.on_bev, 10)
        self.engaged = None
        self.fix, self.t_fix = None, 0.0
        self.idx = None                       # last matched route index
        self.sent = None                      # last published target (mph)
        self.t_sent = 0.0
        self.t_log = 0.0
        self.create_timer(1.0 / a.hz, self.step)
        r = self.route
        self.get_logger().info(f"route {a.csv}: {len(r.xy)} points, {r.t[-1] - r.t[0]:.0f} s, "
                               f"max {max(r.mph):.1f} mph; scale {a.scale}, cap {a.max_mph} mph, "
                               f"lookahead {a.lookahead_s} s; "
                               + ("BEV cap off" if a.no_bev else f"BEV cap {a.bev_cap_mph:g} mph on {a.bev_topic}")
                               + ("  [DRY RUN]" if a.dry_run else ""))

    def on_pos(self, m):
        if abs(m.vector.x) > 1e-6 and abs(m.vector.y) > 1e-6:    # 0/0 = no fix
            self.fix, self.t_fix = (m.vector.x, m.vector.y), time.monotonic()

    def on_bev(self, m):
        now = time.monotonic()
        self.bev_seen = now
        if m.data:
            self.bev_true = now

    def bev_cap_reason(self, now):
        """Why the BEV cap applies now ("" = no cap)."""
        if self.a.no_bev:
            return ""
        if self.bev_seen is None:
            return ""                                    # BEV never started: no cap (warned in step)
        if now - self.bev_seen > self.a.bev_timeout:
            return "BEV silent"
        if self.bev_true is not None and now - self.bev_true <= self.a.bev_hold_s:
            return "object in path"
        return ""

    def step(self):
        now = time.monotonic()
        if self.fix is None or now - self.t_fix > self.a.gps_timeout:
            if now - self.t_log > 2.0:
                self.t_log = now
                self.get_logger().warn("no /filter/positionlla fix -- target not updated")
            return
        r = self.route
        x, y = r.to_xy(*self.fix)
        if self.idx is None:
            i, d = r.nearest(x, y)
        else:
            back, ahead = int(r.rate * 1.0), int(r.rate * self.a.window_s)
            i, d = r.nearest(x, y, self.idx - back, self.idx + ahead + 1)
            if d > self.a.relock_m:
                i, d = r.nearest(x, y)
        self.idx = i
        if d > self.a.max_off_m:
            target, why = self.a.off_route_mph, f"OFF ROUTE ({d:.1f} m)"
        else:
            j = min(i + int(round(self.a.lookahead_s * r.rate)), len(r.mph) - 1)
            target, why = r.mph[j] * self.a.scale, ""
        target = min(max(target, 0.0), self.a.max_mph)
        self.pub_raw.publish(Float32(data=float(round(target / self.a.quantum) * self.a.quantum)))
        cap_why = self.bev_cap_reason(now)
        if cap_why and target > self.a.bev_cap_mph:
            target = self.a.bev_cap_mph
            why = (why + " " if why else "") + f"BEV CAP {self.a.bev_cap_mph:g} ({cap_why})"
        state = cap_why or ("no BEV" if (not self.a.no_bev and self.bev_seen is None) else "clear")
        if state != self.bev_state:                      # log BEV state changes once
            self.bev_state = state
            msg = {"object in path": f"BEV: object in path -> target capped at {self.a.bev_cap_mph:g} mph",
                   "BEV silent": f"BEV: {self.a.bev_topic} silent > {self.a.bev_timeout:g} s -> "
                                 f"capping at {self.a.bev_cap_mph:g} mph (fail-safe)",
                   "no BEV": f"BEV: nothing on {self.a.bev_topic} yet -- no obstacle cap (start run_bev.sh)",
                   "clear": "BEV: path clear"}[state]
            if state == "clear":                         # rclpy: one severity per call site
                self.get_logger().info(msg)
            else:
                self.get_logger().warn(msg)
        target = round(target / self.a.quantum) * self.a.quantum     # fewer, cleaner target changes
        if self.sent is None or abs(target - self.sent) > 1e-6 or now - self.t_sent > 2.0:
            if self.sent is None or abs(target - self.sent) > 1e-6:
                self.get_logger().info(f"pt {i}/{len(r.xy) - 1} ({d:.1f} m) -> target {target:.1f} mph {why}")
            if not self.a.dry_run:
                self.pub.publish(Float32(data=float(target)))
            self.sent, self.t_sent = target, now
        elif why and now - self.t_log > 2.0:
            self.t_log = now
            self.get_logger().warn(why)

    def stop(self):
        if not self.a.dry_run and rclpy.ok():
            for _ in range(3):
                self.pub.publish(Float32(data=0.0))
                self.pub_raw.publish(Float32(data=0.0))
                time.sleep(0.05)
        self.get_logger().info("route_speed stopped -- target 0 published")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("csv")
    ap.add_argument("--scale", type=float, default=1.0, help="multiply recorded speeds")
    ap.add_argument("--max-mph", type=float, default=20.0, help="hard cap on the target")
    ap.add_argument("--lookahead-s", type=float, default=4.0, help="use the speed this far ahead on the route (s)")
    ap.add_argument("--quantum", type=float, default=0.5, help="round target to this many mph")
    ap.add_argument("--hz", type=float, default=5.0, help="update rate")
    ap.add_argument("--window-s", type=float, default=30.0, help="forward search window along the route")
    ap.add_argument("--relock-m", type=float, default=8.0, help="windowed match worse than this -> full search")
    ap.add_argument("--max-off-m", type=float, default=10.0, help="further than this from the route = off route")
    ap.add_argument("--off-route-mph", type=float, default=0.0, help="target when off route")
    ap.add_argument("--gps-timeout", type=float, default=1.0)
    ap.add_argument("--dry-run", action="store_true", help="log targets, publish nothing")
    ap.add_argument("--bev-cap-mph", type=float, default=10.0,
                    help="cap the target at this while the BEV sees a person/vehicle/stop sign in the path box")
    ap.add_argument("--bev-topic", default="/bev/path_obstacle")
    ap.add_argument("--bev-hold-s", type=float, default=1.0, help="keep the cap this long after the last True")
    ap.add_argument("--bev-timeout", type=float, default=1.0, help="BEV silent this long (after being seen) -> cap")
    ap.add_argument("--no-bev", action="store_true", help="ignore the BEV (no obstacle cap)")
    a = ap.parse_args()
    if not (0.0 < a.scale <= 1.5 and 0.0 <= a.max_mph <= 40.0 and a.quantum > 0 and a.bev_cap_mph >= 0):
        raise SystemExit("check --scale (0..1.5), --max-mph (0..40), --quantum (> 0), --bev-cap-mph (>= 0)")

    rclpy.init()
    node = RouteSpeed(a)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.stop()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
