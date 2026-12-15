#!/usr/bin/env python3
"""Cross-check the unit of /filter/velocity while driving.

Prints once per second three independent speed estimates, all in m/s:
    vel   |(vx, vy)| from /filter/velocity             (what speed_pid.py uses)
    pos   distance between /filter/positionlla fixes / time
    nmea  GNSS receiver ground speed from $xxRMC (knots) on /nmea
If vel ~= pos ~= nmea, /filter/velocity is m/s. vel/pos ~ 3.6 would mean km/h,
~1000 would mean mm/s.

Run with the Xsens driver up, at a steady speed >= 3 m/s:
    python3 check_speed_units.py
"""

import math
import time

import rclpy
from geometry_msgs.msg import Vector3Stamped
from rclpy.node import Node

try:
    from nmea_msgs.msg import Sentence
except ImportError:
    Sentence = None

EARTH_R = 6371000.0


class Checker(Node):
    def __init__(self):
        super().__init__("check_speed_units")
        self.vel = []
        self.lla = []                 # (t, lat_deg, lon_deg)
        self.nmea = None
        self.create_subscription(Vector3Stamped, "/filter/velocity", self.on_vel, 50)
        self.create_subscription(Vector3Stamped, "/filter/positionlla", self.on_lla, 50)
        if Sentence:
            self.create_subscription(Sentence, "/nmea", self.on_nmea, 50)
        self.create_timer(1.0, self.report)

    def on_vel(self, m):
        self.vel.append(math.hypot(m.vector.x, m.vector.y))

    def on_lla(self, m):
        self.lla.append((time.monotonic(), m.vector.x, m.vector.y))

    def on_nmea(self, m):
        f = m.sentence.split(",")
        if f[0].endswith("RMC") and len(f) > 7 and f[7]:
            self.nmea = float(f[7]) * 0.514444      # knots -> m/s

    def report(self):
        vel = sum(self.vel) / len(self.vel) if self.vel else float("nan")
        pos = float("nan")
        if len(self.lla) >= 2:
            (t0, la0, lo0), (t1, la1, lo1) = self.lla[0], self.lla[-1]
            x = math.radians(lo1 - lo0) * math.cos(math.radians((la0 + la1) / 2))
            y = math.radians(la1 - la0)
            pos = EARTH_R * math.hypot(x, y) / (t1 - t0)
        nmea = self.nmea if self.nmea is not None else float("nan")
        ratio = vel / pos if pos > 0.5 else float("nan")
        print(f"vel {vel:7.3f}   pos {pos:7.3f}   nmea {nmea:7.3f}   vel/pos {ratio:6.2f}"
              f"   ({len(self.vel)} vel msgs/s)", flush=True)
        self.vel.clear()
        self.lla = self.lla[-1:]


def main():
    rclpy.init()
    n = Checker()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
