#!/usr/bin/env python3
"""Make a GPS desires CSV (GPS navigation route) for the comma 3X from comma 20 Hz tables.

The comma runs FrogPilot with our GPS-desires change (see frogpilot_mods/README.md): the driving
model process reads a CSV with the columns latitude,longitude,signal and, within 5 m of a point,
requests that point's signal:
    0 = none, 1 = turn left, 2 = turn right, 3 = lane change left, 4 = lane change right

This script finds the turns in a recorded drive (comma_data_20hz_*.csv, made by build_20hz.py)
with the same method as extract_turns.py (~/Downloads/comma_data_acquisition, the script the
first gps_desires.csv on the comma was made with): from the fused yaw rate angvel_dev_z, a turn
is a run above --rate-thresh, moving at least --min-speed, turning at least --min-angle. Every
20 Hz GPS position within --window seconds around each turn's centre is written with signal
1 (left) or 2 (right). Drive the route once by hand, build its 20 Hz table, run this, and copy
the CSV to the comma (the GUI's "Load GPS navigation route" tab does that).

    python3 make_gps_desires.py comma_data_20hz_<dongle>_<route>--<seg>.csv [more.csv ...] \
        [--out gps_desires_<route>.csv] [--window 10] [--min-angle 40] [--rate-thresh 0.12]
    python3 make_gps_desires.py --check some_gps_desires.csv     # validate a CSV like the comma does

Several tables (segments, drives) can be given at once; their points go into one file.
Lane changes (signals 3, 4) can't be found this way, so add those rows by hand if needed.

check_csv() uses only the standard library, so the GUI can import it.
"""
import argparse
import csv
import math
import os
import re
import sys

import numpy as np

SIGNAL_NAMES = {0: "none", 1: "turn left", 2: "turn right", 3: "lane change left", 4: "lane change right"}
DEVICE_ENTER_RADIUS_M = 5.0   # GPS_DESIRE_ENTER_RADIUS in gps_desires.py on the comma


def check_csv(path):
    """Read a GPS desires CSV the way the comma's gps_desires.py does (same rules), and
    return {signal: count} of its rows with a nonzero signal. Raises ValueError on anything the
    comma would reject (it would then turn GPS desires off)."""
    counts = {}
    with open(path, newline="", encoding="utf-8-sig") as f:
        reader = csv.DictReader(f)
        if reader.fieldnames is None:
            return counts
        columns = {name.strip().lower(): name for name in reader.fieldnames if name is not None}
        missing = {"latitude", "longitude", "signal"} - columns.keys()
        if missing:
            raise ValueError(f"missing column(s): {', '.join(sorted(missing))}")
        for row in reader:
            values = [(row[columns[key]] or "").strip() for key in ("latitude", "longitude", "signal")]
            if not any(values):
                continue
            try:
                lat, lon, sig_value = (float(v) for v in values)
            except ValueError as e:
                raise ValueError(f"line {reader.line_num}: {e}") from e
            sig = int(sig_value)
            if sig != sig_value or not 0 <= sig <= 4:
                raise ValueError(f"line {reader.line_num}: signal must be 0, 1, 2, 3 or 4")
            if not (math.isfinite(lat) and math.isfinite(lon) and abs(lat) <= 90 and abs(lon) <= 180):
                raise ValueError(f"line {reader.line_num}: latitude/longitude out of range")
            if sig:
                counts[sig] = counts.get(sig, 0) + 1
    return counts


def describe(counts):
    n = sum(counts.values())
    parts = ", ".join(f"{counts[s]} {SIGNAL_NAMES[s]}" for s in sorted(counts))
    return f"{n} point(s)" + (f": {parts}" if parts else "")


def fnum(s):
    try:
        v = float(s)
    except (TypeError, ValueError):
        return None
    return v if math.isfinite(v) else None


def load_20hz(path):
    """-> list of dicts t, lat, lon, yaw (angvel_dev_z), v, steer (None where blank), sorted by time."""
    rows = []
    with open(path, newline="") as f:
        reader = csv.DictReader(f)
        cols = set(reader.fieldnames or [])
        need = {"lat", "lon", "angvel_dev_z", "v_ego_mps"}
        if not need <= cols or not ({"t_rel_s", "timestamp_unix"} & cols):
            raise ValueError(f"{path}: not a comma 20 Hz table (needs t_rel_s, lat, lon, angvel_dev_z, v_ego_mps; "
                             f"missing {', '.join(sorted(need - cols)) or 't_rel_s'})")
        tcol = "t_rel_s" if "t_rel_s" in cols else "timestamp_unix"
        for r in reader:
            t = fnum(r.get(tcol))
            if t is None:
                continue
            rows.append(dict(t=t, tu=fnum(r.get("timestamp_unix")), lat=fnum(r.get("lat")), lon=fnum(r.get("lon")),
                             yaw=fnum(r.get("angvel_dev_z")), v=fnum(r.get("v_ego_mps")),
                             steer=fnum(r.get("steer_angle_deg"))))
    rows.sort(key=lambda r: r["t"])
    return rows


FILL_SOURCES = (("Xsens", "ros/filter/positionlla/vector/x", "ros/filter/positionlla/vector/y"),
                ("LeafSpy", "leafspy/Lat", "leafspy/Long"))


def find_merged(path):
    """The run's merged_data_20hz.csv (<run>/ above the comma table), or None."""
    d = os.path.dirname(os.path.abspath(path))
    for _ in range(5):
        m = os.path.join(d, "merged_data_20hz.csv")
        if os.path.isfile(m):
            return m
        d = os.path.dirname(d)
    return None


def dist_m(la1, lo1, la2, lo2):
    k = math.pi / 180
    x = (lo2 - lo1) * k * math.cos((la1 + la2) / 2 * k)
    return 6371000 * math.hypot(x, (la2 - la1) * k)


def fill_gps(rows, merged):
    """Fill rows without a comma GPS position from the run's merged table (same unix time base): the Xsens
    (ros/filter/positionlla) first, else LeafSpy's phone GPS. The comma's GPS can take minutes to get its
    first fix after a boot, so turns early in a route would otherwise have no points.
    -> ({source: rows filled}, median distance comma GPS vs Xsens in m where both exist, or None)."""
    with open(merged, newline="") as f:
        reader = csv.DictReader(f)
        cols = set(reader.fieldnames or [])
        srcs = [s for s in FILL_SOURCES if s[1] in cols and s[2] in cols]
        if "timestamp_unix" not in cols or not srcs:
            return {}, None
        pos = {}
        for r in reader:
            tu = fnum(r.get("timestamp_unix"))
            if tu is None:
                continue
            for name, cla, clo in srcs:
                la, lo = fnum(r.get(cla)), fnum(r.get(clo))
                if la and lo:
                    pos[round(tu * 20)] = (la, lo, name)
                    break
    filled, diffs = {}, []
    for r in rows:
        if r.get("tu") is None:
            continue
        k = round(r["tu"] * 20)
        hit = pos.get(k) or pos.get(k - 1) or pos.get(k + 1)
        if not hit:
            continue
        if r["lat"] is None or r["lon"] is None:
            r["lat"], r["lon"] = hit[0], hit[1]
            filled[hit[2]] = filled.get(hit[2], 0) + 1
        elif hit[2] == "Xsens":
            diffs.append(dist_m(r["lat"], r["lon"], hit[0], hit[1]))
    diffs.sort()
    return filled, (diffs[len(diffs) // 2] if diffs else None)


def moving_average(a, n):
    if n <= 1:
        return a
    return np.convolve(a, np.ones(n) / n, mode="same")


def find_turns(rows, rate_thresh, min_angle_deg, min_speed, merge_gap_s):
    """Turn detection from extract_turns.py (~/Downloads/comma_data_acquisition), unchanged: smooth the
    fused yaw rate (angvel_dev_z) over ~0.5 s, keep runs above rate_thresh while moving at least
    min_speed, merge same-direction runs closer than merge_gap_s, and keep runs whose integrated
    heading change is at least min_angle_deg. -> [dict(t_start, t_end, t_centre, heading_change_deg,
    signal)].

    Direction: angvel_dev_z is in the device frame (x forward, y right, z DOWN), so a positive yaw
    rate is a RIGHT turn -> signal 2, negative -> signal 1 (left). extract_turns.py labels positive
    as "L", which is the wrong way round (checked against steer_angle_deg, + = left: route
    00000003--abd4d49a2a turns with the wheel at -205/-230 deg and a positive yaw rate). The
    heading_change_deg returned here is + = left, like steer_angle_deg."""
    t = np.array([r["t"] for r in rows], dtype=float)
    yr = np.nan_to_num(np.array([np.nan if r["yaw"] is None else r["yaw"] for r in rows], dtype=float))
    v = np.array([np.nan if r["v"] is None else r["v"] for r in rows], dtype=float)
    if len(t) < 2:
        return []
    dt = float(np.median(np.diff(t)))
    yr_s = moving_average(yr, max(1, int(round(0.5 / dt))))
    moving = np.nan_to_num(v, nan=min_speed + 1.0) >= min_speed
    active = (np.abs(yr_s) > rate_thresh) & moving

    runs, start = [], None
    for i, a in enumerate(active):
        if a and start is None:
            start = i
        elif not a and start is not None:
            runs.append((start, i - 1))
            start = None
    if start is not None:
        runs.append((start, len(active) - 1))

    merged = []
    for r in runs:
        if merged:
            p = merged[-1]
            same_dir = np.sign(np.mean(yr_s[p[0]:p[1] + 1])) == np.sign(np.mean(yr_s[r[0]:r[1] + 1]))
            if same_dir and (t[r[0]] - t[p[1]]) < merge_gap_s:
                merged[-1] = (p[0], r[1])
                continue
        merged.append(r)

    trapz = getattr(np, "trapezoid", None) or np.trapz
    turns = []
    for a, b in merged:
        seg_t, seg_yr = t[a:b + 1], yr_s[a:b + 1]
        if len(seg_t) < 2:
            continue
        dtheta = float(trapz(seg_yr, seg_t))
        if abs(math.degrees(dtheta)) < min_angle_deg:
            continue
        w = np.abs(seg_yr)
        centre = float(np.sum(seg_t * w) / np.sum(w)) if w.sum() > 0 else float(seg_t.mean())
        turns.append(dict(t_start=float(seg_t[0]), t_end=float(seg_t[-1]), t_centre=centre,
                          heading_change_deg=-math.degrees(dtheta), signal=2 if dtheta > 0 else 1))
    return turns


def make_points(rows, turns, window_s):
    """Every row with a GPS position within window_s/2 of a turn's centre -> ([(lat, lon, signal)],
    [(t_start, t_end, signal)] of the windows),
    like extract_turns.py's per-turn windows. Windows of neighbouring turns that would overlap are
    split halfway between the two centres."""
    half = window_s / 2
    windows = []
    for i, tn in enumerate(turns):
        a, b = tn["t_centre"] - half, tn["t_centre"] + half
        if i > 0:
            a = max(a, (turns[i - 1]["t_centre"] + tn["t_centre"]) / 2)
        if i + 1 < len(turns):
            b = min(b, (tn["t_centre"] + turns[i + 1]["t_centre"]) / 2)
        windows.append((a, b, tn["signal"]))
    points = []
    for r in rows:
        if r["lat"] is None or r["lon"] is None:
            continue
        for a, b, sig in windows:
            if a <= r["t"] <= b:
                points.append((r["lat"], r["lon"], sig))
                break
    return points, windows


def default_out(first_input):
    """<run>/gps_routes/gps_desires_<route>.csv when the table is inside a run folder, else next to it."""
    p = os.path.abspath(first_input)
    name = os.path.basename(p)
    m = re.match(r"comma_data_20hz_(?:[0-9a-fA-F]{16}_)?(.+)\.csv$", name)
    tag = m.group(1) if m else os.path.splitext(name)[0]
    data_root = os.path.abspath(os.path.expanduser(os.environ.get("DRIVE_DATA", "~/data_acquisition/data")))
    rel = os.path.relpath(p, data_root)
    if not rel.startswith(".."):
        folder = os.path.join(data_root, rel.split(os.sep)[0], "gps_routes")
    else:
        folder = os.path.dirname(p)
    return os.path.join(folder, f"gps_desires_{tag}.csv")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("inputs", nargs="*", help="comma 20 Hz table(s) (comma_data_20hz_*.csv)")
    ap.add_argument("--out", help="output CSV (default: <run>/gps_routes/gps_desires_<route>.csv)")
    ap.add_argument("--window", type=float, default=10.0,
                    help="seconds of GPS around each turn's centre to write (default 10, as extract_turns.py)")
    ap.add_argument("--min-angle", type=float, default=40.0, help="min heading change, degrees (default 40)")
    ap.add_argument("--rate-thresh", type=float, default=0.12, help="yaw-rate threshold, rad/s (default 0.12)")
    ap.add_argument("--min-speed", type=float, default=1.0, help="ignore turns below this speed, m/s (default 1)")
    ap.add_argument("--merge-gap", type=float, default=1.5,
                    help="merge same-direction runs closer than this, s (default 1.5)")
    ap.add_argument("--plot", action="store_true",
                    help="also save quality plots next to the CSV: <csv>_overview.png, <csv>_turns.png")
    ap.add_argument("--fill-gps", default="auto", metavar="MERGED|auto|none",
                    help="fill rows without comma GPS from the run's merged_data_20hz.csv (Xsens, else LeafSpy); "
                         "auto (default) = <run>/merged_data_20hz.csv if it exists")
    ap.add_argument("--check", metavar="CSV", help="only validate a GPS desires CSV and print its points")
    args = ap.parse_args()

    if args.check:
        try:
            counts = check_csv(args.check)
        except (OSError, ValueError) as e:
            print(f"INVALID: {args.check}: {e}")
            return 1
        print(f"OK: {args.check}: {describe(counts)}")
        if not counts:
            print("note: no nonzero signals, so the comma would turn GPS desires off with this file")
        return 0

    if not args.inputs:
        ap.error("give at least one comma 20 Hz table, or --check CSV")

    all_points = []
    plots = []      # (input path, rows, turns, windows) for --plot
    for path in args.inputs:
        try:
            rows = load_20hz(path)
        except (OSError, ValueError) as e:
            print(f"ERROR: {e}")
            return 1
        with_gps = sum(r["lat"] is not None for r in rows)
        dur = rows[-1]["t"] - rows[0]["t"] if rows else 0
        print(f"{os.path.basename(path)}: {len(rows)} rows, {dur:.0f} s, {with_gps} with GPS")
        merged = None if args.fill_gps == "none" else (find_merged(path) if args.fill_gps == "auto"
                                                         else args.fill_gps)
        if merged and with_gps < len(rows):
            try:
                filled, diff = fill_gps(rows, merged)
            except OSError as e:
                filled, diff = {}, None
                print(f"  could not read {merged}: {e}")
            if filled:
                print(f"  comma GPS missing in {len(rows) - with_gps} rows; filled "
                      + ", ".join(f"{n} from {src}" for src, n in filled.items())
                      + f" ({os.path.basename(merged)})")
                if diff is not None:
                    print(f"  comma GPS vs Xsens where both exist: median {diff:.1f} m apart")
                if "LeafSpy" in filled:
                    print("  note: LeafSpy positions are phone GPS at ~1 Hz, less accurate than the Xsens")
                with_gps = sum(r["lat"] is not None for r in rows)
            else:
                print(f"  comma GPS missing in {len(rows) - with_gps} rows; nothing to fill from in "
                      f"{os.path.basename(merged)}")
        elif with_gps < len(rows) and args.fill_gps != "none":
            print(f"  comma GPS missing in {len(rows) - with_gps} rows (no merged_data_20hz.csv to fill from; "
                  "run Process > Merge first)")
        if not with_gps:
            print("  WARNING: no GPS positions in this table, nothing to use")
            continue
        turns = find_turns(rows, args.rate_thresh, args.min_angle, args.min_speed, args.merge_gap)
        t0 = rows[0]["t"]
        for tn in turns:
            print(f"  turn: {SIGNAL_NAMES[tn['signal']]:<10}  centre t = {tn['t_centre'] - t0:6.1f} s  "
                  f"heading {tn['heading_change_deg']:+5.0f} deg (+ = left)  ({tn['t_end'] - tn['t_start']:.1f} s)")
        if not turns:
            print("  no turns found - try a lower --min-angle or --rate-thresh")
        points, windows = make_points(rows, turns, args.window)
        t0 = rows[0]["t"]
        for a, b_, sig in windows:
            if not any(r["lat"] is not None and a <= r["t"] <= b_ for r in rows):
                print(f"  WARNING: no GPS position around the turn at t = {(a + b_) / 2 - t0:.1f} s, "
                      "so it gets no points")
        all_points += points
        plots.append((path, rows, turns, windows))

    if not all_points:
        print("ERROR: no turn points found, no file written"
              + (" (turns were found, but there is no GPS position around them)" if any(p[2] for p in plots) else ""))
        return 1

    out = args.out or default_out(args.inputs[0])
    os.makedirs(os.path.dirname(os.path.abspath(out)), exist_ok=True)
    tmp = out + ".tmp"
    with open(tmp, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["latitude", "longitude", "signal"])
        for lat, lon, sig in all_points:
            w.writerow([f"{lat:.9f}", f"{lon:.9f}", sig])
    counts = check_csv(tmp)        # same rules as the comma, so a bad file is never left behind
    os.replace(tmp, out)
    print(f"wrote {out}: {describe(counts)}")
    if args.plot:
        from plot_gps_desires import plot
        for path, rows, turns, windows in plots:
            m = re.match(r"comma_data_20hz_(?:[0-9a-fA-F]{16}_)?(.+)\.csv$", os.path.basename(path))
            tag = m.group(1) if m else os.path.splitext(os.path.basename(path))[0]
            target = out if len(plots) == 1 else f"{os.path.splitext(out)[0]}_{tag}.csv"
            for png in plot(rows, turns, windows, target, args.rate_thresh, title=tag):
                print(f"plot: {png}")
    print(f"(the comma triggers a point within {DEVICE_ENTER_RADIUS_M:g} m; copy the file with the GUI's "
          "'Load GPS navigation route' tab)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
