#!/usr/bin/env python3
"""Measure the brake-pedal sensor voltage at rest and at FULL press (for brake_full_v).

  CAR IN PARK, READY ON, DBW DISENGAGED (never engage for this), car_serial.py --ros running.
  python3 brake_full_cal.py            # 3 full presses, ~6 s each
  python3 brake_full_cal.py --presses 2

/dbw/ads_brake_v is only 2 Hz while disengaged, so each phase lasts several seconds.
Prints rest V, full-press V per press, and the values to use for brake_rest_v / brake_full_v.
"""
import argparse
import statistics
import time

import rclpy
from std_msgs.msg import Bool, Float32

MIN_VALID = 1.0      # ADS glitches read 0.0


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--presses", type=int, default=3)
    ap.add_argument("--hold-s", type=float, default=6.0)
    ap.add_argument("--rest-s", type=float, default=6.0)
    a = ap.parse_args()

    rclpy.init()
    node = rclpy.create_node("brake_full_cal")
    samples, engaged = [], {"v": False}
    node.create_subscription(Float32, "/dbw/ads_brake_v",
                             lambda m: samples.append(m.data) if m.data >= MIN_VALID else None, 50)
    node.create_subscription(Bool, "/dbw/engaged", lambda m: engaged.update(v=m.data), 10)

    def collect(seconds):
        samples.clear()
        t_end = time.monotonic() + seconds
        while time.monotonic() < t_end:
            rclpy.spin_once(node, timeout_sec=0.1)
        return list(samples)

    def countdown(msg, n=3):
        for i in range(n, 0, -1):
            print(f"\r{msg} in {i} ...", end="", flush=True)
            collect(1.0)
        print(f"\r{msg} NOW" + " " * 10)

    print("Waiting for /dbw/ads_brake_v (is car_serial.py --ros running, ignition ON?) ...")
    if not collect(3.0):
        print("No /dbw/ads_brake_v received -- start road_test.sh / car_serial.py --ros first.")
        return 1
    if engaged["v"]:
        print("DBW is ENGAGED -- disengage (d / F12) and run again. Not measuring.")
        return 1

    print("\nFOOT OFF the brake pedal.")
    countdown("Measuring rest")
    rest = collect(a.rest_s)
    rest_v = statistics.median(rest)
    print(f"  rest: {rest_v:.3f} V  (n {len(rest)}, range {min(rest):.3f}-{max(rest):.3f})")

    fulls = []
    for k in range(1, a.presses + 1):
        print(f"\nPress {k}/{a.presses}: push the brake pedal ALL THE WAY DOWN, firmly, and HOLD it.")
        countdown("Hold full press", 3)
        s = collect(a.hold_s)
        if engaged["v"]:
            print("DBW got ENGAGED during the test -- stopping.")
            return 1
        if not s:
            print("  no samples -- skipped")
            continue
        low = min(s)
        print(f"  full press: min {low:.3f} V, median {statistics.median(s):.3f} V (n {len(s)})")
        fulls.append(low)
        print("  RELEASE the pedal.")
        collect(3.0)

    node.destroy_node()
    rclpy.shutdown()
    if not fulls:
        print("No full-press data.")
        return 1
    full_v = statistics.median(fulls)
    print("\n================ result ================")
    print(f"rest   : {rest_v:.3f} V   (current default brake_rest_v 3.43)")
    print(f"full   : {full_v:.3f} V   (median of press minimums {', '.join(f'{f:.3f}' for f in fulls)};"
          f" current default brake_full_v 1.77)")
    print(f"span   : {rest_v - full_v:.3f} V  (default 1.66)")
    if rest_v - full_v < 0.3:
        print("!! span is tiny -- the pedal sensor did not move much. Was the pedal really pressed?"
              " Is the ignition ON?")
    print(f"\nUse: python3 car_serial.py --ros --ros-args -p brake_rest_v:={rest_v:.2f} -p brake_full_v:={full_v:.2f}")
    print(f"     python3 brake_pedal_from_bag.py --rest-v {rest_v:.2f} --full-v {full_v:.2f}")
    print("(or tell Claude the numbers to make them the defaults)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
