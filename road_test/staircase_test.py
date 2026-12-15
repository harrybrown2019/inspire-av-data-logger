#!/usr/bin/env python3
"""Open-loop throttle staircase on /dbw/accel_cmd (20 Hz, one process -> exact step timing).

Tests whether the Leaf ignores a throttle that keeps changing (like the PID ramp)
while it accepts held values.

  python3 staircase_test.py                      # 0.05 -> 0.26 in +0.03 steps, 1 s each, then hold
  python3 staircase_test.py --step-s 0.5         # faster staircase
  python3 staircase_test.py --start 0.05 --end 0.26 --inc 0.03 --step-s 1.0 --hold-s 10

After the staircase the last value is held for --hold-s, then 0 is published and the
script exits. Ctrl-C publishes 0 and exits. Disengage with d / F12 / brake as usual.
Hard cap 0.30.
"""
import argparse
import time

import rclpy
from std_msgs.msg import Float32

CAP = 0.30


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--start", type=float, default=0.05)
    ap.add_argument("--end", type=float, default=0.26)
    ap.add_argument("--inc", type=float, default=0.03)
    ap.add_argument("--step-s", type=float, default=1.0)
    ap.add_argument("--hold-s", type=float, default=10.0)
    a = ap.parse_args()

    steps, v = [], a.start
    while v <= a.end + 1e-9:
        steps.append(min(round(v, 3), CAP))
        v += a.inc
    plan = [(s, a.step_s) for s in steps[:-1]] + [(steps[-1], a.hold_s)]

    rclpy.init()
    node = rclpy.create_node("staircase_test")
    pub = node.create_publisher(Float32, "/dbw/accel_cmd", 10)
    if node.count_publishers("/dbw/accel_cmd") > 1:
        time.sleep(0.5)
    if node.count_publishers("/dbw/accel_cmd") > 1:
        print("another node publishes /dbw/accel_cmd (speed_pid? ros2 topic pub?) -- stop it first")
        return
    # Wait until car_serial (dbw_serial_bridge) has actually matched our publisher.
    # 22:47 run: the staircase printed every step but nothing ever subscribed -> car got 0.
    t_end = time.monotonic() + 10.0
    while pub.get_subscription_count() < 1 and time.monotonic() < t_end:
        time.sleep(0.1)
    if pub.get_subscription_count() < 1:
        print("NO subscriber matched /dbw/accel_cmd within 10 s (car_serial not running / ROS discovery "
              "problem, check ROS_AUTOMATIC_DISCOVERY_RANGE) -- not sending anything")
        node.destroy_node()
        rclpy.try_shutdown()
        return
    print(f"/dbw/accel_cmd matched by {pub.get_subscription_count()} subscriber(s)", flush=True)
    time.sleep(0.5)
    try:
        for val, dur in plan:
            print(f"{time.strftime('%H:%M:%S')}  accel {val:.3f} for {dur:.1f} s  "
                  f"(subs {pub.get_subscription_count()})", flush=True)
            t_end = time.monotonic() + dur
            while time.monotonic() < t_end:
                pub.publish(Float32(data=val))
                time.sleep(0.05)
    except KeyboardInterrupt:
        print("Ctrl-C")
    finally:
        for _ in range(10):
            pub.publish(Float32(data=0.0))
            time.sleep(0.05)
        print("accel 0 published, exiting")
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
