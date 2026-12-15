#!/usr/bin/env python3
"""Driver brake-pedal position (0..1) for recorded bags, from /dbw/ads_brake_v.

Uses the same BrakePedalEstimator as car_serial.py --ros (/dbw/brake_meas), so old
bags get the same numbers new bags record live. Engaged = /dbw/engaged (relays ON), or
/dbw/state == DBW in bags without it.

  python3 brake_pedal_from_bag.py                     # every rosbag2_* in this folder
  python3 brake_pedal_from_bag.py rosbag2_2026_11_03-23_45_50 [more bags]
  python3 brake_pedal_from_bag.py --full-v 1.77 ...   # override the full-press voltage

Writes <bag>/brake_pedal_pos.csv:
  t_s (from bag start), stamp_ns (bag receive time), ads_brake_v, engaged, rest_v, pos
pos is empty for ADS glitches (0.0 V) and while the engage baseline is being collected
(0.2-0.7 s after engage).
Run with ROS sourced:  source /opt/ros/jazzy/setup.bash
"""
import argparse
import csv
import glob
import os
import sys

import rosbag2_py
from rclpy.serialization import deserialize_message
from std_msgs.msg import Bool, Float32, String

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from car_serial import BrakePedalEstimator  # noqa: E402

TOPICS = ["/dbw/ads_brake_v", "/dbw/engaged", "/dbw/state"]


def process(bag, rest_v, full_v):
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=bag), rosbag2_py.ConverterOptions("", ""))
    names = {t.name for t in reader.get_all_topics_and_types()}
    if "/dbw/ads_brake_v" not in names:
        return None
    use_engaged = "/dbw/engaged" in names          # prefer relay state, as the live node does
    reader.set_filter(rosbag2_py.StorageFilter(topics=[t for t in TOPICS if t in names]))
    est = BrakePedalEstimator(rest_v=rest_v, full_v=full_v)
    rows, t0 = [], None
    while reader.has_next():
        topic, data, ns = reader.read_next()
        t0 = ns if t0 is None else t0
        if topic == "/dbw/engaged" and use_engaged:
            est.set_engaged(deserialize_message(data, Bool).data, ns / 1e9)
        elif topic == "/dbw/state" and not use_engaged:
            est.set_engaged(deserialize_message(data, String).data == "DBW", ns / 1e9)
        elif topic == "/dbw/ads_brake_v":
            v = deserialize_message(data, Float32).data
            pos = est.sample(v, ns / 1e9)
            rest = est.baseline if est.engaged else est.rest_v
            rows.append([f"{(ns - t0) / 1e9:.3f}", ns, f"{v:.3f}", int(est.engaged),
                         "" if rest is None else f"{rest:.3f}", "" if pos is None else f"{pos:.3f}"])
    out = os.path.join(bag, "brake_pedal_pos.csv")
    with open(out, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["t_s", "stamp_ns", "ads_brake_v", "engaged", "rest_v", "pos"])
        w.writerows(rows)
    vals = [float(r[5]) for r in rows if r[5]]
    return out, len(rows), max(vals) if vals else None


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("bags", nargs="*")
    ap.add_argument("--rest-v", type=float, default=3.43, help="disengaged foot-off voltage")
    ap.add_argument("--full-v", type=float, default=1.77, help="full-press voltage (measured 2026-12-03)")
    a = ap.parse_args()
    here = os.path.dirname(os.path.abspath(__file__))
    bags = a.bags or sorted(glob.glob(os.path.join(here, "rosbag2_*")))
    for bag in bags:
        bag = bag.rstrip("/")
        try:
            res = process(bag, a.rest_v, a.full_v)
        except Exception as e:  # unreadable / unfinished bag
            print(f"{os.path.basename(bag)}: skipped ({e})")
            continue
        if res is None:
            print(f"{os.path.basename(bag)}: no /dbw/ads_brake_v")
            continue
        out, n, peak = res
        print(f"{os.path.basename(bag)}: {n} samples, max pedal "
              f"{'-' if peak is None else f'{peak:.2f}'} -> {os.path.relpath(out, here)}")


if __name__ == "__main__":
    main()
