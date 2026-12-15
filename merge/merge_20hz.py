#!/usr/bin/env python3
"""Time-sync and merge the three 20 Hz tables into one CSV.

    ros      <run>/ros/ros_data_20hz.csv                         (ros/run_ros.sh)
    comma    <run>/comma/<route>_export/comma_data_20hz_*.csv    (comma/run_comma.sh)
    leafspy  <run>/leafspy/<LeafSpy log>_20hz.csv                (leafspy/leafspy_extract.py)

Default: files recorded on the same drive (real time, no shift)
- Each file's time (ros: Timestamp, comma/leafspy: timestamp_unix) is snapped
  to the nearest 0.05 s (the sources sit a few ms apart, e.g. comma rows at
  x.x45 / x.x95 s, so a row moves by at most 25 ms).
- Start = the latest start of the three files; end = the earliest end.
  The output has one row per 0.05 s from start to end, and each source's row
  for that time. If a source has a gap inside the window (logger dropped out),
  its cells are left empty for those rows and the script reports how many.
- Values are not changed or interpolated.
- If the files do not overlap in time, the script stops (use --shift-to-ros
  for test files recorded at different times).

--shift-to-ros: test files recorded at different times
- The ROS file sets the number of rows (N) and the time base. N rows of the
  comma and LeafSpy files (from --comma-start / --leafspy-start, default row 0)
  are put on the ROS Timestamp of the same row, i.e. each file is shifted so
  its first row starts at the ROS start time. Gaps in a selected block are
  closed by this and printed as warnings.

Usage:
    python3 merge_20hz.py --run <run>                  # same-drive files, real time
    python3 merge_20hz.py --run <run> --shift-to-ros   # test files from different times
    python3 merge_20hz.py --run <run> --shift-to-ros --leafspy-start 549
    python3 merge_20hz.py --ros R.csv --comma C.csv --leafspy L.csv -o merged.csv

--run takes a run name (a folder under $DRIVE_DATA, default ~/data_acquisition/data) or a
path to a run folder, and finds the three files inside it:
    <run>/ros/ros_data_20hz.csv
    <run>/comma/*/comma_data_20hz_*.csv
    <run>/leafspy/*_20hz.csv
and writes <run>/merged_data_20hz.csv. --ros/--comma/--leafspy/-o override.

Output (merged_data_20hz.csv): one time column, timestamp_unix (Unix s), then
all other columns of the three files side by side, ROS first, then comma, then
LeafSpy, each prefixed with its source: ros/bev/camera/left/compressed, ...,
comma/t_rel_s, comma/v_ego_mps, ..., leafspy/Lat, leafspy/SOC, ... The sources'
own time columns are dropped. Camera-frame columns are made absolute paths.
"""
import argparse
import glob
import os
import sys

import numpy as np
import pandas as pd

DATA_ROOT = os.path.expanduser(os.environ.get("DRIVE_DATA", "~/data_acquisition/data"))
DT = 0.05  # 20 Hz

DEFAULTS = {  # inside the run folder
    "ros": os.path.join("ros", "ros_data_20hz.csv"),
    "comma": os.path.join("comma", "*", "comma_data_20hz_*.csv"),
    "leafspy": os.path.join("leafspy", "*_20hz.csv"),
}
TIME_COL = {"ros": "Timestamp", "comma": "timestamp_unix", "leafspy": "timestamp_unix"}
FRAME_COLS = {
    "ros": ["/bev/camera/left/compressed", "/bev/camera/middle/compressed",
            "/bev/camera/right/compressed"],
    "comma": ["narrow_frame", "wide_frame", "driver_monitor_frame"],
    "leafspy": [],
}


def run_dir(run):
    """Run name (folder under DATA_ROOT) or path to a run folder."""
    path = os.path.expanduser(run)
    if os.sep not in run and not os.path.isdir(path):
        path = os.path.join(DATA_ROOT, run)
    if not os.path.isdir(path):
        sys.exit(f"run folder not found: {path}")
    return path


def resolve(name, value, run):
    if value:
        path = value
    elif run:
        path = os.path.join(run, DEFAULTS[name])
    else:
        sys.exit(f"{name}: give --run or --{name}")
    hits = sorted(glob.glob(os.path.expanduser(path)))
    if not hits:
        sys.exit(f"{name}: no file matches {path}")
    if len(hits) > 1:
        sys.exit(f"{name}: {len(hits)} files match {path}; pick one with --{name}:\n  "
                 + "\n  ".join(hits))
    return hits[0]


def load(name, path):
    df = pd.read_csv(path, low_memory=False)
    tcol = TIME_COL[name]
    if tcol not in df.columns:
        sys.exit(f"{name}: no {tcol} column in {path}")
    base = os.path.dirname(os.path.abspath(path))
    for col in FRAME_COLS[name]:
        if col in df.columns:
            df[col] = df[col].map(
                lambda p: p if pd.isna(p) or os.path.isabs(str(p)) else os.path.join(base, str(p)))
    return df


def fmt(t):
    return f"{pd.to_datetime(t, unit='s'):%Y-%m-%d %H:%M:%S.%f}"[:-4]


def write(parts, t, out):
    """parts: name -> DataFrame (same row order as t). One shared time column."""
    cols = {}
    for name, df in parts.items():
        df = df.drop(columns=TIME_COL[name]).reset_index(drop=True)
        df.columns = [f"{name}/{c.lstrip('/')}" for c in df.columns]
        cols[name] = df
    merged = pd.concat(cols.values(), axis=1)
    merged.insert(0, "timestamp_unix", t)
    merged.to_csv(out, index=False)
    shape = "1 + " + " + ".join(str(p.shape[1]) for p in cols.values())
    print(f"\nwrote {out}\n  {len(merged)} rows x {merged.shape[1]} cols ({shape})")


def merge_real_time(dfs, paths, out):
    slots = {}
    for name, df in dfs.items():
        t = df[TIME_COL[name]].astype(float).to_numpy()
        slot = np.rint(t / DT).astype(np.int64)
        err = np.abs(t - slot * DT)
        df = df.assign(_slot=slot, _err=err).sort_values(["_slot", "_err"])
        n_dup = int(df["_slot"].duplicated().sum())
        df = df.drop_duplicates("_slot").drop(columns="_err").set_index("_slot")
        slots[name] = df
        print(f"{name:8s} {len(df):6d} rows  {fmt(df.index[0] * DT)} -> {fmt(df.index[-1] * DT)} UTC   "
              f"{paths[name]}" + (f"  ({n_dup} duplicate-slot rows dropped)" if n_dup else ""))

    start_name = max(slots, key=lambda k: slots[k].index[0])
    end_name = min(slots, key=lambda k: slots[k].index[-1])
    start, end = slots[start_name].index[0], slots[end_name].index[-1]
    if start > end:
        sys.exit(f"\nthe files do not overlap in time ({start_name} starts after {end_name} ends); "
                 "were they recorded on the same drive? For test files use --shift-to-ros")
    print(f"\nwindow   {fmt(start * DT)} (start of {start_name}) -> "
          f"{fmt(end * DT)} (end of {end_name}) UTC, {(end - start) * DT:.2f} s")

    grid = np.arange(start, end + 1)
    parts = {}
    for name, df in slots.items():
        df = df.reindex(grid)
        missing = int(df[TIME_COL[name]].isna().sum())
        if missing:
            print(f"  WARNING: {name} has no row for {missing} of {len(grid)} times in the window "
                  "(gap in its log); its cells are empty there")
        parts[name] = df
    write(parts, np.round(grid * DT, 2), out)


def merge_shift_to_ros(dfs, paths, starts, out):
    ros = dfs["ros"]
    n = len(ros)
    t_ros = ros[TIME_COL["ros"]].astype(float).to_numpy()
    print(f"ros      rows 0-{n - 1} ({n} rows, {ros.shape[1]} cols)  "
          f"{fmt(t_ros[0])} UTC  <- time base   {paths['ros']}")
    parts = {"ros": ros}
    for name in ("comma", "leafspy"):
        df, start = dfs[name], starts[name]
        if start < 0 or start + n > len(df):
            sys.exit(f"{name}: needs rows {start}-{start + n - 1}, file has {len(df)} rows")
        block = df.iloc[start:start + n].reset_index(drop=True)
        t = block[TIME_COL[name]].astype(float).to_numpy()
        print(f"{name:8s} rows {start}-{start + n - 1} ({n} rows, {block.shape[1]} cols)  "
              f"{fmt(t[0])} UTC  shifted by {t_ros[0] - t[0]:+.3f} s   {paths[name]}")
        for g in np.where(np.diff(t) > DT * 1.5)[0]:
            print(f"  WARNING: {name} gap of {t[g + 1] - t[g]:.2f} s between rows "
                  f"{start + g} and {start + g + 1}; the row-by-row sync closes it")
        parts[name] = block
    write(parts, t_ros, out)


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    for name in DEFAULTS:
        ap.add_argument(f"--{name}", help=f"{name} 20 Hz CSV (default: <run>/{DEFAULTS[name]})")
    ap.add_argument("--shift-to-ros", action="store_true",
                    help="test mode: shift comma/LeafSpy to the ROS start and merge row by row")
    ap.add_argument("--comma-start", type=int, default=0, help="--shift-to-ros: first comma row (default 0)")
    ap.add_argument("--leafspy-start", type=int, default=0, help="--shift-to-ros: first LeafSpy row (default 0)")
    ap.add_argument("--run", help="run name under $DRIVE_DATA (~/data_acquisition/data) or run folder path")
    ap.add_argument("-o", "--output", help="output CSV (default: <run>/merged_data_20hz.csv)")
    args = ap.parse_args()

    run = run_dir(args.run) if args.run else None
    if not args.output:
        if not run:
            ap.error("give --run or -o")
        args.output = os.path.join(run, "merged_data_20hz.csv")
    paths = {name: resolve(name, getattr(args, name), run) for name in DEFAULTS}
    dfs = {name: load(name, p) for name, p in paths.items()}
    if args.shift_to_ros:
        merge_shift_to_ros(dfs, paths, {"comma": args.comma_start, "leafspy": args.leafspy_start},
                           args.output)
    else:
        merge_real_time(dfs, paths, args.output)


if __name__ == "__main__":
    main()
