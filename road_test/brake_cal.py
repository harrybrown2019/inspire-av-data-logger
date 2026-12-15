#!/usr/bin/env python3
"""Measure how much OUR OWN DBW brake command moves the brake-sensor ADS pin.

Fills BRAKE_EXP_CMD / BRAKE_EXP_SHIFT in PS5_Serial.ino (brake-override mismatch check).

  CAR IN PARK, READY ON, FOOT OFF THE BRAKE PEDAL, speed_pid NOT running.
  1. start road_test.sh as usual, stop speed_pid (Ctrl-C in its pane)
  2. in the console: e   (engage)
  3. python3 brake_cal.py              # 0 -> 0.40 in steps, 3 s each
     python3 brake_cal.py --max 0.5    # go higher (hard cap 0.6)
  4. it prints a table + the two C arrays to paste into PS5_Serial.ino

The first 1 s of each step is discarded (settling); the shift is measured against the
cmd 0 step at the start. If the override trips during the run (new firmware with a
table that is too LOW), the script reports it -- that step value is too high for the
current table, which is exactly what we want to learn.
"""
import argparse
import statistics
import time

import rclpy
from std_msgs.msg import Float32, String

CAP = 0.60


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--max", type=float, default=0.40)
    ap.add_argument("--step-s", type=float, default=3.0)
    a = ap.parse_args()
    top = min(a.max, CAP)
    steps = [0.0] + [s for s in (0.05, 0.10, 0.15, 0.20, 0.30, 0.40, 0.50, 0.60) if s <= top + 1e-9] + [0.0]

    rclpy.init()
    node = rclpy.create_node("brake_cal")
    pub = node.create_publisher(Float32, "/dbw/brake_cmd", 10)
    samples, state = [], {"s": None}
    node.create_subscription(Float32, "/dbw/ads_brake_v", lambda m: samples.append((time.monotonic(), m.data)), 50)
    node.create_subscription(String, "/dbw/state", lambda m: state.__setitem__("s", m.data), 10)

    def spin_for(sec, val=None):
        t_end = time.monotonic() + sec
        while time.monotonic() < t_end:
            if val is not None:
                pub.publish(Float32(data=val))
            rclpy.spin_once(node, timeout_sec=0.05)

    spin_for(0.5)
    if node.count_publishers("/dbw/brake_cmd") > 1:
        print("another node publishes /dbw/brake_cmd (speed_pid?) -- stop it first"); return
    t_end = time.monotonic() + 10
    while pub.get_subscription_count() < 1 and time.monotonic() < t_end:
        spin_for(0.1)
    if pub.get_subscription_count() < 1:
        print("NO subscriber on /dbw/brake_cmd (car_serial not running / discovery) -- nothing sent"); return
    spin_for(1.0)
    if state["s"] != "DBW":
        print(f"state is {state['s']} -- engage first (console: e), car in PARK, foot off brake"); return
    if not samples:
        print("no /dbw/ads_brake_v received -- is car_serial publishing ADS telemetry?"); return

    rows = []
    try:
        for val in steps:
            t0 = time.monotonic()
            spin_for(a.step_s, val)
            if state["s"] != "DBW":
                print(f"  !! state {state['s']} during cmd {val:.2f} -- override tripped / disengaged, stopping")
                break
            vs = [v for t, v in samples if t0 + 1.0 <= t <= t0 + a.step_s]
            if vs:
                rows.append((val, statistics.mean(vs), min(vs), max(vs), len(vs)))
                print(f"  cmd {val:.2f}: ADS mean {rows[-1][1]:.3f}  min {rows[-1][2]:.3f}  max {rows[-1][3]:.3f}  (n {len(vs)})", flush=True)
    except KeyboardInterrupt:
        print("Ctrl-C")
    finally:
        spin_for(0.5, 0.0)

    if len(rows) < 2:
        print("not enough data"); return
    base = rows[0][1]
    print("\n  cmd   shift(mean)  shift(max)   (shift = baseline - ADS, + = toward pressed)")
    table = {}
    for val, mean, mn, mx, n in rows[:-1] if rows[-1][0] == 0.0 and len(rows) > 2 else rows:
        table[val] = max(table.get(val, 0.0), base - mn)
        print(f"  {val:.2f}  {base - mean:+.3f}       {base - mn:+.3f}")
    if rows[-1][0] == 0.0 and len(rows) > 2:
        print(f"  back to 0: ADS {rows[-1][1]:.3f} (start {base:.3f})")
    cmds = sorted(table)
    shifts, prev = [], 0.0
    for c in cmds:                                   # worst-case + 0.03 V margin, kept monotonic
        prev = max(prev, round(max(0.0, table[c]) + (0.03 if c > 0 else 0.0), 3)); shifts.append(prev)
    if cmds[-1] < 1.0:                               # extrapolate to 1.0 along the last slope, >= old 0.6 V note
        slope = (shifts[-1] - shifts[0]) / cmds[-1] if cmds[-1] > 0 else 0.6
        cmds.append(1.0); shifts.append(round(max(shifts[-1] + slope * (1.0 - cmds[-2]), 0.60), 3))
    print("\nPaste into PS5_Serial.ino (replace the two BRAKE_EXP_ lines), flash with IGNITION OFF:")
    print("static const float BRAKE_EXP_CMD[]   = {" + ", ".join(f"{c:.2f}f" for c in cmds) + "};")
    print("static const float BRAKE_EXP_SHIFT[] = {" + ", ".join(f"{s:.3f}f" for s in shifts) + "};")
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
