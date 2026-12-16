#!/usr/bin/env python3
"""Export a recorded route from a bag to CSV: t_s, lat, lon, speed_mph.

  python3 -P export_route_csv.py rosbag2_2026_11_03-13_40_36 route_2026_11_03.csv
  python3 -P export_route_csv.py <bag> <out.csv> --rate 10      # samples per second (default 10)

Position: /filter/positionlla (Xsens fused GNSS/INS, x = lat, y = lon, 100 Hz).
Speed:    /filter/velocity horizontal magnitude, nearest sample in time, in mph.
Samples with no fix (lat/lon == 0) are dropped. Only those two topics are read, so a bag with
camera images takes seconds, not minutes. The CSV is written to <out>.part first and renamed when
complete. The data logger's Road test tab runs this from "Create profile".
"""
import argparse
import bisect
import csv
import glob
import math
import os

import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

MPS_TO_MPH = 1 / 0.44704


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("bag")
    ap.add_argument("out")
    ap.add_argument("--rate", type=float, default=10.0, help="output samples per second")
    a = ap.parse_args()

    storage = "sqlite3" if glob.glob(os.path.join(a.bag, "*.db3")) else "mcap"
    r = rosbag2_py.SequentialReader()
    try:
        r.open(rosbag2_py.StorageOptions(uri=a.bag, storage_id=storage), rosbag2_py.ConverterOptions("", ""))
    except RuntimeError as e:
        raise SystemExit(f"not a readable bag: {a.bag} ({e})")
    types = {t.name: get_message(t.type) for t in r.get_all_topics_and_types()}
    for need in ("/filter/positionlla", "/filter/velocity"):
        if need not in types:
            raise SystemExit(f"{need} not in bag (no Xsens GPS recorded)")
    r.set_filter(rosbag2_py.StorageFilter(topics=["/filter/positionlla", "/filter/velocity"]))
    pos, vel = [], []
    while r.has_next():
        tp, raw, t = r.read_next()
        if tp == "/filter/positionlla":
            m = deserialize_message(raw, types[tp])
            if abs(m.vector.x) > 1e-6 and abs(m.vector.y) > 1e-6:
                pos.append((t, m.vector.x, m.vector.y))
        elif tp == "/filter/velocity":
            m = deserialize_message(raw, types[tp])
            vel.append((t, math.hypot(m.vector.x, m.vector.y) * MPS_TO_MPH))
    if not pos or not vel:
        raise SystemExit("no GPS position fix or no velocity in bag")

    vt = [v[0] for v in vel]
    t0, step_ns, next_t, n = pos[0][0], 1e9 / a.rate, pos[0][0], 0
    part = a.out + ".part"
    with open(part, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["t_s", "lat", "lon", "speed_mph"])
        for t, lat, lon in pos:
            if t < next_t:
                continue
            next_t = t + step_ns
            i = bisect.bisect_left(vt, t)
            if i > 0 and (i == len(vt) or t - vt[i - 1] < vt[i] - t):
                i -= 1
            w.writerow([f"{(t - t0) / 1e9:.2f}", f"{lat:.8f}", f"{lon:.8f}", f"{vel[i][1]:.2f}"])
            n += 1
    os.replace(part, a.out)
    dur = (pos[-1][0] - pos[0][0]) / 1e9
    print(f"wrote {n} points ({dur / 60:.1f} min) to {a.out}")


if __name__ == "__main__":
    main()
