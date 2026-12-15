#!/usr/bin/env python3
"""Extract selected battery/drive parameters from a LeafSpy CSV log and
resample them onto a uniform 20 Hz grid keyed by Unix time.

Usage:
    python3 leafspy_extract.py --run <run>          # ~/data_acquisition/data/<run>/leafspy/<log>.csv
    python3 leafspy_extract.py INPUT_CSV [-o OUTPUT_CSV] [--hz 20] [--max-gap 2.0]

    --run takes a run name (a folder under $DRIVE_DATA, default ~/data_acquisition/data) or a
    path to a run folder, and reads the one raw LeafSpy log in <run>/leafspy/.
    Output default: <input>_20hz.csv next to the input.

Notes
- Timestamps come from LeafSpy's "epoch time" column (Unix seconds with ms),
  which is more precise than the 1-second "Date/Time" text column. The output
  column is named "timestamp_unix".
- Lat/Long are stored by LeafSpy as "DD MM.mmmmm" (degrees + decimal minutes);
  they are converted to signed decimal degrees so they can be interpolated.
- CP1..CP96 cell voltages: LeafSpy prints a cell as negative (e.g. -3815) when
  its balancing shunt is active. The magnitude is the cell voltage in mV, so the
  absolute value is written out.
- LeafSpy logs at an irregular ~1.3-2 Hz. Continuous signals are linearly
  interpolated to the target rate; counter/state columns (QC, L1/L2) are held
  at the last logged value. Gaps longer than --max-gap seconds (logging
  paused) are NOT filled: no rows are produced inside them.
- Zero placeholders LeafSpy writes before the BMS answers (Pack Volts/Amps,
  SOH) are treated as missing and filled from neighbouring samples.
"""
import argparse
import glob
import os
import sys

import numpy as np
import pandas as pd

DATA_ROOT = os.path.expanduser(os.environ.get("DRIVE_DATA", "~/data_acquisition/data"))


def run_dir(run):
    """Run name (folder under DATA_ROOT) or path to a run folder."""
    path = os.path.expanduser(run)
    if os.sep not in run and not os.path.isdir(path):
        path = os.path.join(DATA_ROOT, run)
    if not os.path.isdir(path):
        sys.exit(f"run folder not found: {path}")
    return path


def find_log(run):
    folder = os.path.join(run_dir(run), "leafspy")
    hits = [p for p in sorted(glob.glob(os.path.join(folder, "*.csv")))
            if not os.path.splitext(p)[0].endswith("hz")]
    if len(hits) != 1:
        sys.exit(f"expected one raw LeafSpy CSV in {folder}, found {len(hits)}"
                 + ("".join(f"\n  {h}" for h in hits)) + "\npass the file as INPUT_CSV instead")
    return hits[0]

CONTINUOUS = (
    ["Lat", "Long", "SOC", "SOH", "AHr", "Pack Volts", "Pack Amps", "RegenWh",
     "HVolt1", "HVolt2", "Motor Temp", "Torque Nm", "12v Bat Volts", "Ambient",
     "Max CP mV", "Min CP mV", "Avg CP mV", "CP mV Diff"]
    + [f"Pack T{i} C" for i in range(1, 5)]
    + [f"CP{i}" for i in range(1, 97)]
)
HOLD = ["QC", "L1/L2"]  # counters: step, don't interpolate
OUTPUT_ORDER = (
    ["timestamp_unix", "Lat", "Long", "SOC", "SOH", "AHr", "Pack Volts",
     "Pack Amps", "RegenWh", "HVolt1", "HVolt2", "Motor Temp", "Torque Nm",
     "12v Bat Volts", "QC", "L1/L2", "Ambient", "Max CP mV", "Min CP mV",
     "Avg CP mV", "CP mV Diff"]
    + [f"Pack T{i} C" for i in range(1, 5)]
    + [f"CP{i}" for i in range(1, 97)]
)


def dm_to_decimal(value):
    """'35 15.34241' -> 35.255707; '-97 29.93866' -> -97.498978."""
    if pd.isna(value):
        return np.nan
    parts = str(value).split()
    if len(parts) == 1:
        return float(parts[0])
    deg, minutes = float(parts[0]), float(parts[1])
    sign = -1.0 if parts[0].startswith("-") else 1.0
    return sign * (abs(deg) + minutes / 60.0)


def load(path):
    df = pd.read_csv(path, skipinitialspace=True)
    df.columns = df.columns.str.strip()
    cols = {"timestamp_unix": pd.to_numeric(df["epoch time"], errors="coerce"),
            "Lat": df["Lat"].map(dm_to_decimal),
            "Long": df["Long"].map(dm_to_decimal)}
    for col in CONTINUOUS[2:] + HOLD:
        cols[col] = pd.to_numeric(df[col], errors="coerce")
    out = pd.DataFrame(cols)
    # LeafSpy writes 0 placeholders for BMS values until the first BMS reply
    # after (re)connecting; treat them as missing instead of real zeros.
    no_bms = out["Pack Volts"] == 0
    out.loc[no_bms, ["Pack Volts", "Pack Amps"]] = np.nan
    out.loc[out["SOH"] == 0, "SOH"] = np.nan
    cp_cols = [f"CP{i}" for i in range(1, 97)]
    out[cp_cols] = out[cp_cols].abs()
    out = out.dropna(subset=["timestamp_unix"])
    out = out.sort_values("timestamp_unix").drop_duplicates("timestamp_unix")
    return out.reset_index(drop=True)


def resample(df, hz, max_gap):
    step = 1.0 / hz
    t = df["timestamp_unix"].to_numpy()
    # split into continuous segments wherever logging paused
    breaks = np.where(np.diff(t) > max_gap)[0] + 1
    segments = np.split(np.arange(len(t)), breaks)

    pieces = []
    for idx in segments:
        seg = df.iloc[idx]
        ts = seg["timestamp_unix"].to_numpy()
        # grid aligned to multiples of the step so segments share a common phase
        start = np.ceil(ts[0] / step) * step
        grid = np.arange(start, ts[-1] + 1e-9, step)
        if grid.size == 0:
            continue
        cols = {"timestamp_unix": np.round(grid, 3)}
        for col in CONTINUOUS:
            y = seg[col].to_numpy(dtype=float)
            ok = ~np.isnan(y)
            cols[col] = np.interp(grid, ts[ok], y[ok]) if ok.sum() >= 2 else np.full(grid.size, np.nan)
        pos = np.searchsorted(ts, grid, side="right") - 1
        for col in HOLD:
            cols[col] = seg[col].to_numpy()[pos]
        pieces.append(pd.DataFrame(cols))
    return pd.concat(pieces, ignore_index=True), len(segments)


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("input", nargs="?", help="raw LeafSpy CSV (or use --run)")
    ap.add_argument("--run", help="run name under $DRIVE_DATA (~/data_acquisition/data) or run folder path")
    ap.add_argument("-o", "--output", help="default: <input>_20hz.csv next to the input")
    ap.add_argument("--hz", type=float, default=20.0)
    ap.add_argument("--max-gap", type=float, default=2.0,
                    help="seconds; longer logging gaps are left empty (default 2.0)")
    args = ap.parse_args()
    if not args.input:
        if not args.run:
            ap.error("give INPUT_CSV or --run")
        args.input = find_log(args.run)

    out_path = args.output or os.path.join(
        os.path.dirname(os.path.abspath(args.input)),
        os.path.splitext(os.path.basename(args.input))[0] + f"_{int(args.hz)}hz.csv")

    raw = load(args.input)
    res, nseg = resample(raw, args.hz, args.max_gap)
    res = res[OUTPUT_ORDER]

    # sensible precision
    res["Lat"] = res["Lat"].round(7)
    res["Long"] = res["Long"].round(7)
    other = [c for c in res.columns if c not in ("timestamp_unix", "Lat", "Long", *HOLD)]
    res[other] = res[other].round(3)
    res.to_csv(out_path, index=False)

    span = raw["timestamp_unix"].iloc[-1] - raw["timestamp_unix"].iloc[0]
    print(f"input : {args.input}")
    print(f"        {len(raw)} rows over {span:.1f} s "
          f"(median {1 / raw['timestamp_unix'].diff().median():.2f} Hz), {nseg} segment(s) after splitting gaps > {args.max_gap}s")
    print(f"output: {out_path}")
    print(f"        {len(res)} rows at {args.hz:g} Hz, {len(res.columns)} columns")


if __name__ == "__main__":
    main()
