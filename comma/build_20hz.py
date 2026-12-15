#!/usr/bin/env python3
"""
Merge a comma_export.py run into ONE uniform 20 Hz table.

comma_export.py writes one CSV per stream, each at its own native rate
(carstate ~100 Hz, pose ~17 Hz, model ~20 Hz, gps ~1-10 Hz, frames at --fps).
This script resamples all of them onto a single uniform grid and emits one row
per tick, with the camera frames referenced by filename.

    timestamp_unix,t_rel_s,log_mono_ns,
    narrow_frame,wide_frame,driver_monitor_frame,
    v_ego_mps,a_ego_mps2,steer_angle_deg,steer_torque_driver,steer_pressed,
    standstill,gear,
    lat,lon,alt_m,
    accel_x,accel_y,accel_z,gyro_x,gyro_y,gyro_z,
    cmd_steer_angle_deg,out_steer_angle_deg,cmd_curv,out_curv,
    path_y_0m..path_y_30m,path_heading_0m..path_heading_30m,
    left_lane_y,right_lane_y,
    vel_x,vel_y,vel_z,roll_rate,pitch_rate,yaw_rate,
    vel_dev_*,accel_dev_*,angvel_dev_*,
    orient_ned_roll,orient_ned_pitch,orient_ned_yaw

How each column is resampled
----------------------------
  linear   continuous signals -- linear interpolation between the two
           neighbouring samples
  hold     discrete/categorical (gear, steer_pressed, standstill) -- zero-order
           hold, i.e. the last value at or before the tick. Interpolating these
           would invent states the car was never in.
  angle    orient_ned_* -- unwrapped before interpolating and re-wrapped after,
           because yaw jumps +pi -> -pi. Linear interpolation across that seam
           would produce a ~360 deg/tick spike.
  nearest  frame filenames -- nearest frame within --frame-tol seconds, else
           blank. Never interpolated.

A column is left BLANK rather than guessed when the gap between the two
neighbouring samples exceeds --max-gap (default 0.5 s). That keeps a dropout
visible instead of papering over it with a straight line.

Position comes from gps_20hz.csv (densify_gps.py) when that file is present,
since raw gps.csv is ~1 Hz and linear interpolation over a 1 s gap cuts corners
badly. Otherwise raw gps.csv is used and a warning is printed.

Usage
-----
    python build_20hz.py <export_dir | export.zip> [--out FILE]

    Default output: comma_data_20hz_<dongle>_<route>--<seg>.csv in the export dir
    (e.g. comma_data_20hz_2d316dc7e5754b05_00000003--abd4d49a2a--1.csv; a segment
    range is written --<first>-<last>). Route, segments and dongle come from
    meta.json; parts that are missing are left out of the name.

    --rate 20           output rate in Hz
    --max-gap 0.5       blank a continuous column across gaps longer than this
    --hold-max-gap 2.0  same, for zero-order-hold columns
    --frame-tol 0.05    max |dt| to match a camera frame to a tick
    --copy-images DIR   gather every referenced frame into DIR
    --segments 2:5      inclusive segment range
"""
import argparse
import bisect
import csv
import json
import math
import os
import shutil
import sys
import tempfile
import zipfile

PATH_X = (0, 5, 10, 15, 20, 30)

# out_name, source, source_column, method
SPEC = [
    ("v_ego_mps",            "cs",   "v_ego_mps",            "linear"),
    ("a_ego_mps2",           "cs",   "a_ego_mps2",           "linear"),
    ("steer_angle_deg",      "cs",   "steer_angle_deg",      "linear"),
    ("steer_torque_driver",  "cs",   "steer_torque_driver",  "linear"),
    ("steer_pressed",        "cs",   "steer_pressed",        "hold"),
    ("standstill",           "cs",   "standstill",           "hold"),
    ("gear",                 "cs",   "gear",                 "hold"),

    ("lat",                  "gps",  "lat",                  "linear"),
    ("lon",                  "gps",  "lon",                  "linear"),
    ("alt_m",                "gps",  "alt_m",                "linear"),

    ("accel_x",              "imu",  "accel_x",              "linear"),
    ("accel_y",              "imu",  "accel_y",              "linear"),
    ("accel_z",              "imu",  "accel_z",              "linear"),
    ("gyro_x",               "imu",  "gyro_x",               "linear"),
    ("gyro_y",               "imu",  "gyro_y",               "linear"),
    ("gyro_z",               "imu",  "gyro_z",               "linear"),

    ("cmd_steer_angle_deg",  "lat",  "cmd_steer_angle_deg",  "linear"),
    ("out_steer_angle_deg",  "lat",  "out_steer_angle_deg",  "linear"),
    ("cmd_curv",             "lat",  "cmd_curv",             "linear"),
    ("out_curv",             "lat",  "out_curv",             "linear"),
]
SPEC += [(f"path_y_{x}m",       "model", f"path_y_{x}m",       "linear") for x in PATH_X]
SPEC += [(f"path_heading_{x}m", "model", f"path_heading_{x}m", "linear") for x in PATH_X]
SPEC += [
    ("left_lane_y",          "model", "left_lane_y",          "linear"),
    ("right_lane_y",         "model", "right_lane_y",         "linear"),

    ("vel_x",                "odo",  "vel_x",                 "linear"),
    ("vel_y",                "odo",  "vel_y",                 "linear"),
    ("vel_z",                "odo",  "vel_z",                 "linear"),
    ("roll_rate",            "odo",  "roll_rate",             "linear"),
    ("pitch_rate",           "odo",  "pitch_rate",            "linear"),
    ("yaw_rate",             "odo",  "yaw_rate",              "linear"),

    ("vel_dev_x",            "pose", "vel_dev_x",             "linear"),
    ("vel_dev_y",            "pose", "vel_dev_y",             "linear"),
    ("vel_dev_z",            "pose", "vel_dev_z",             "linear"),
    ("accel_dev_x",          "pose", "accel_dev_x",           "linear"),
    ("accel_dev_y",          "pose", "accel_dev_y",           "linear"),
    ("accel_dev_z",          "pose", "accel_dev_z",           "linear"),
    ("angvel_dev_x",         "pose", "angvel_dev_x",          "linear"),
    ("angvel_dev_y",         "pose", "angvel_dev_y",          "linear"),
    ("angvel_dev_z",         "pose", "angvel_dev_z",          "linear"),
    ("orient_ned_roll",      "pose", "orient_ned_roll",       "angle"),
    ("orient_ned_pitch",     "pose", "orient_ned_pitch",      "angle"),
    ("orient_ned_yaw",       "pose", "orient_ned_yaw",        "angle"),
]

# camera streams: out_name -> source
FRAMES = [("narrow_frame", "nf"), ("wide_frame", "wf"), ("driver_monitor_frame", "df")]

# output precision per column name suffix; default 4
PRECISION = {"lat": 7, "lon": 7, "alt_m": 2, "cmd_curv": 6, "out_curv": 6}
for _x in PATH_X:
    PRECISION[f"path_heading_{_x}m"] = 5
for _c in ("roll_rate", "pitch_rate", "yaw_rate"):
    PRECISION[_c] = 5
for _c in ("orient_ned_roll", "orient_ned_pitch", "orient_ned_yaw"):
    PRECISION[_c] = 5

# file basename for each source key
FILES = {"cs": "carstate.csv", "lat": "lateral.csv", "imu": "imu.csv",
         "pose": "pose.csv", "model": "model_path.csv", "odo": "odometry.csv",
         "wf": "wide_frames.csv", "nf": "narrow_frames.csv", "df": "driver_frames.csv"}


def warn(msg):
    print(f"  ! {msg}", file=sys.stderr)


class Stream:
    """One source CSV: a time axis plus per-column (t, value) series.

    Each column keeps its own time array, filtered to rows where that column is
    non-empty -- the streams are sparse in different places (early rows before a
    sensor warms up, fields a fork never populates), and a column must not
    inherit another column's timestamps.
    """

    def __init__(self, name, rows, tkey):
        self.name = name
        self.rows = rows
        self.num = {}    # col -> (times[], values[])
        self.raw = {}    # col -> (times[], str values[])  for hold/nearest
        self.t = []
        for r in rows:
            t = tkey(r)
            if t is not None:
                self.t.append(t)
        self.t.sort()

    def series(self, col, numeric=True, tkey=None):
        cache = self.num if numeric else self.raw
        if col in cache:
            return cache[col]
        ts, vs = [], []
        for r in self.rows:
            v = r.get(col, "")
            if v == "" or v is None:
                continue
            t = tkey(r)
            if t is None:
                continue
            if numeric:
                try:
                    v = float(v)
                except ValueError:
                    continue
            ts.append(t)
            vs.append(v)
        order = sorted(range(len(ts)), key=ts.__getitem__)
        ts = [ts[i] for i in order]
        vs = [vs[i] for i in order]
        cache[col] = (ts, vs)
        return cache[col]


def interp_linear(ts, vs, x, max_gap):
    """Linear interpolation, blank across gaps > max_gap and outside the span."""
    if not ts:
        return None
    i = bisect.bisect_left(ts, x)
    if i == 0:
        return vs[0] if abs(ts[0] - x) <= max_gap else None
    if i >= len(ts):
        return vs[-1] if abs(x - ts[-1]) <= max_gap else None
    t0, t1 = ts[i - 1], ts[i]
    if t1 - t0 > max_gap:
        return None
    if t1 == t0:
        return vs[i]
    f = (x - t0) / (t1 - t0)
    return vs[i - 1] + f * (vs[i] - vs[i - 1])


def interp_angle(ts, vs, x, max_gap):
    """Interpolate a wrapping angle by taking the shortest way round.

    yaw lives in [-pi, pi]; between two samples straddling the seam the linear
    path runs the long way (e.g. 3.14 -> -3.14 reads as -6.28 rad instead of
    +0.003). Interpolating the wrapped *delta* avoids that.
    """
    if not ts:
        return None
    i = bisect.bisect_left(ts, x)
    if i == 0:
        return vs[0] if abs(ts[0] - x) <= max_gap else None
    if i >= len(ts):
        return vs[-1] if abs(x - ts[-1]) <= max_gap else None
    t0, t1 = ts[i - 1], ts[i]
    if t1 - t0 > max_gap:
        return None
    if t1 == t0:
        return vs[i]
    a0, a1 = vs[i - 1], vs[i]
    d = (a1 - a0 + math.pi) % (2 * math.pi) - math.pi
    f = (x - t0) / (t1 - t0)
    a = a0 + f * d
    return (a + math.pi) % (2 * math.pi) - math.pi


def interp_hold(ts, vs, x, max_gap):
    """Zero-order hold: the last sample at or before x."""
    if not ts:
        return None
    i = bisect.bisect_right(ts, x) - 1
    if i < 0:
        return vs[0] if abs(ts[0] - x) <= max_gap else None
    return vs[i] if (x - ts[i]) <= max_gap else None


def nearest_idx(ts, x):
    if not ts:
        return None
    i = bisect.bisect_left(ts, x)
    if i == 0:
        return 0
    if i >= len(ts):
        return len(ts) - 1
    return i if (ts[i] - x) < (x - ts[i - 1]) else i - 1


def default_out_name(src, seg_lo=None, seg_hi=None):
    """comma_data_20hz_<dongle>_<route>--<seg>.csv from the export's meta.json."""
    try:
        with open(os.path.join(src, "meta.json"), encoding="utf-8") as fh:
            meta = json.load(fh)
    except (OSError, ValueError):
        meta = {}
    route = str(meta.get("route") or "")
    dongle = str(meta.get("dongle_id") or "")
    segs = sorted(int(s) for s in meta.get("segments") or [])
    if seg_lo is not None:
        segs = [s for s in segs if seg_lo <= s <= seg_hi] or list(range(seg_lo, seg_hi + 1))
    name = "comma_data_20hz"
    if dongle:
        name += f"_{dongle}"
    if route:
        name += f"_{route}"
        if segs:
            name += f"--{segs[0]}" if segs[0] == segs[-1] else f"--{segs[0]}-{segs[-1]}"
    return name + ".csv"


def load_csv(path):
    with open(path, newline="", encoding="utf-8") as fh:
        return list(csv.DictReader(fh))


def median_dt(ts):
    if len(ts) < 3:
        return None
    d = sorted(ts[i + 1] - ts[i] for i in range(len(ts) - 1))
    return d[len(d) // 2]


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("export", help="export dir or .zip from comma_export.py")
    ap.add_argument("--out", default=None)
    ap.add_argument("--rate", type=float, default=20.0)
    ap.add_argument("--max-gap", type=float, default=0.5)
    ap.add_argument("--hold-max-gap", type=float, default=2.0)
    ap.add_argument("--frame-tol", type=float, default=0.05)
    ap.add_argument("--gps-max-gap", type=float, default=2.0,
                    help="max gap to interpolate position across; raw GPS is ~1 Hz")
    ap.add_argument("--copy-images", default=None)
    ap.add_argument("--segments", default=None)
    ap.add_argument("--start", type=float, default=None,
                    help="window start: seconds from route start, or an absolute "
                         "unix timestamp if > 1e6")
    ap.add_argument("--duration", type=float, default=None,
                    help="window length in seconds (e.g. 10)")
    a = ap.parse_args()

    src = a.export
    tmp = None
    if src.endswith(".zip"):
        tmp = tempfile.mkdtemp(prefix="b20_")
        with zipfile.ZipFile(src) as z:
            z.extractall(tmp)
        src = tmp
    if not os.path.isdir(src):
        sys.exit(f"not a directory: {src}")

    seg_lo = seg_hi = None
    if a.segments:
        try:
            lo, hi = a.segments.split(":")
            seg_lo, seg_hi = int(lo), int(hi)
        except ValueError:
            ap.error("--segments must look like 2:5")

    # ---- load every stream that exists ---------------------------------- #
    print(f"reading {src}")
    raw = {}
    for key, fname in FILES.items():
        p = os.path.join(src, fname)
        if os.path.exists(p):
            raw[key] = load_csv(p)
        else:
            raw[key] = None

    # position: prefer the 20 Hz reconstruction from densify_gps.py
    g20 = os.path.join(src, "gps_20hz.csv")
    graw = os.path.join(src, "gps.csv")
    raw["gps_fb"] = load_csv(graw) if os.path.exists(graw) else None
    if os.path.exists(g20):
        raw["gps"] = load_csv(g20)
        gps_src = "gps_20hz.csv"
    elif raw["gps_fb"]:
        raw["gps"], raw["gps_fb"] = raw["gps_fb"], None
        gps_src = "gps.csv"
        warn("gps_20hz.csv not found -- using raw gps.csv (~1 Hz). "
             "Run densify_gps.py first for real 20 Hz position.")
    else:
        raw["gps"] = None
        gps_src = "none"

    if not raw.get("cs"):
        sys.exit("carstate.csv missing or empty -- nothing to build a timebase on")

    if seg_lo is not None:
        for k, rows in raw.items():
            if rows:
                raw[k] = [r for r in rows if seg_lo <= int(r.get("seg", 0) or 0) <= seg_hi]

    # ---- pick a time key ------------------------------------------------ #
    # every CSV carries t_wall_unix (unix seconds, from the GPS-derived offset).
    # If the route had no GPS fix the exporter leaves it blank, and we fall back
    # to the boot-monotonic clock -- consistent for everything but imu.csv,
    # whose sensor_ts_ns is a different clock.
    cs_wall = sum(1 for r in raw["cs"] if r.get("t_wall_unix"))
    use_wall = cs_wall > len(raw["cs"]) / 2

    def tkey(r):
        if use_wall:
            v = r.get("t_wall_unix", "")
            if v:
                try:
                    return float(v)
                except ValueError:
                    return None
            return None
        v = r.get("log_mono_ns") or r.get("sensor_ts_ns") or r.get("timestamp_sof_ns")
        try:
            return float(v) / 1e9
        except (TypeError, ValueError):
            return None

    if not use_wall:
        warn("t_wall_unix is mostly blank (no GPS fix?) -- using the boot clock. "
             "imu.csv rides a different clock, so IMU may be offset by ~ms.")

    streams = {}
    for k, rows in raw.items():
        if rows:
            streams[k] = Stream(k, rows, tkey)

    for key, _, _, _ in SPEC:
        pass
    missing = [FILES[k] for k in ("lat", "imu", "pose", "model", "odo")
               if k in FILES and not raw.get(k)]
    if missing:
        warn(f"absent, their columns stay blank: {', '.join(missing)}")
    for k, label in (("nf", "narrow_frame"), ("wf", "wide_frame"),
                     ("df", "driver_monitor_frame")):
        if not raw.get(k):
            warn(f"{FILES[k]} absent -- {label} stays blank"
                 + (" (re-export with --driver)" if k == "df" else ""))

    # ---- build the grid ------------------------------------------------- #
    cs_t = streams["cs"].t
    route_t0, t0, t1 = cs_t[0], cs_t[0], cs_t[-1]
    dt = 1.0 / a.rate

    # --start/--duration cut a window out of a long route. Everything else is
    # unchanged: the source series still hold the whole route, so interpolation
    # at the window edges still sees the neighbouring samples outside it.
    if a.start is not None:
        t0 = a.start if a.start > 1e6 else route_t0 + a.start
        if t0 < cs_t[0] or t0 > cs_t[-1]:
            warn(f"--start is outside the data ({cs_t[0]:.3f}..{cs_t[-1]:.3f}); "
                 "the window will be empty or clipped")
    if a.duration is not None:
        t1 = min(t1, t0 + a.duration)
    if t1 < t0:
        sys.exit("empty window: --start is past the end of the data")

    n = int(math.floor((t1 - t0) / dt)) + 1
    win = "" if a.start is None and a.duration is None else \
        f"  [window {t0 - route_t0:+.2f}s .. {t1 - route_t0:+.2f}s of route]"
    print(f"  span {t1 - t0:.1f}s  ->  {n} rows at {a.rate:g} Hz   (gps: {gps_src}){win}")

    # warn when the exported frame rate is too coarse to populate every tick
    for key, label in (("wf", "wide"), ("nf", "narrow"), ("df", "driver")):
        if raw.get(key):
            ts, _ = streams[key].series("timestamp_sof_ns", numeric=True, tkey=tkey)
            md = median_dt(streams[key].t)
            if md and md > dt * 1.5:
                warn(f"{label} frames are ~{1 / md:.1f} Hz, below the {a.rate:g} Hz grid -- "
                     f"most rows will have no {label} image. Re-export with --fps 0.")

    # resolve each column's series once, up front
    resolved = []
    for out, skey, col, method in SPEC:
        st = streams.get(skey)
        if st is None or col not in (st.rows[0] if st.rows else {}):
            resolved.append((out, None, None, method))
            continue
        numeric = method != "hold"
        ts, vs = st.series(col, numeric=numeric, tkey=tkey)
        resolved.append((out, ts, vs, method))

    # densify_gps.py is typically run over just the window of interest, so
    # gps_20hz.csv can be shorter than the route. Outside its span fall back to
    # raw gps.csv, so position stays populated (at raw ~1 Hz fidelity).
    GPS_COLS = ("lat", "lon", "alt_m")
    gps_fb = {}
    if streams.get("gps_fb"):
        for c in GPS_COLS:
            if c in raw["gps_fb"][0]:
                gps_fb[c] = streams["gps_fb"].series(c, True, tkey)
    gps_from = {"primary": 0, "fallback": 0, "none": 0}

    frame_series = {}
    for out, skey in FRAMES:
        st = streams.get(skey)
        if st is None:
            frame_series[out] = None
            continue
        ts, vs = st.series("image", numeric=False, tkey=tkey)
        frame_series[out] = (ts, vs)

    mono_ts, mono_vs = streams["cs"].series("log_mono_ns", numeric=True, tkey=tkey)

    # No "seg" column: the segment is in the file name (default_out_name).
    header = (["timestamp_unix", "t_rel_s", "log_mono_ns"]
              + [o for o, _ in FRAMES] + [o for o, _, _, _ in SPEC])

    out_path = a.out or os.path.join(src, default_out_name(src, seg_lo, seg_hi))
    used_images = set()
    filled = {h: 0 for h in header}

    with open(out_path, "w", newline="", encoding="utf-8") as fh:
        wr = csv.writer(fh)
        wr.writerow(header)
        for i in range(n):
            x = t0 + i * dt
            row = []

            row.append(f"{x:.3f}")
            row.append(f"{x - route_t0:.2f}")
            mv = interp_hold(mono_ts, mono_vs, x, a.hold_max_gap)
            row.append(f"{int(mv)}" if mv is not None else "")

            for out, _ in FRAMES:
                s = frame_series.get(out)
                v = ""
                if s and s[0]:
                    j = nearest_idx(s[0], x)
                    if j is not None and abs(s[0][j] - x) <= a.frame_tol:
                        v = s[1][j]
                        used_images.add(v)
                row.append(v)
                if v != "":
                    filled[out] += 1

            for out, ts, vs, method in resolved:
                if ts is None:
                    row.append("")
                    continue
                if out in GPS_COLS:
                    v = interp_linear(ts, vs, x, a.gps_max_gap)
                    tag = "primary"
                    if v is None and out in gps_fb:
                        v = interp_linear(gps_fb[out][0], gps_fb[out][1], x,
                                          a.gps_max_gap)
                        tag = "fallback"
                    if v is None:
                        row.append("")
                        if out == "lat":
                            gps_from["none"] += 1
                        continue
                    if out == "lat":
                        gps_from[tag] += 1
                    row.append(f"{v:.{PRECISION.get(out, 4)}f}")
                    filled[out] += 1
                    continue
                if method == "linear":
                    v = interp_linear(ts, vs, x, a.max_gap)
                elif method == "angle":
                    v = interp_angle(ts, vs, x, a.max_gap)
                else:
                    v = interp_hold(ts, vs, x, a.hold_max_gap)
                if v is None:
                    row.append("")
                else:
                    if method == "hold":
                        row.append(v)
                    else:
                        row.append(f"{v:.{PRECISION.get(out, 4)}f}")
                    filled[out] += 1
            wr.writerow(row)

    print(f"\nwrote {out_path}  ({n} rows x {len(header)} cols)")

    empty = [h for h, c in filled.items() if c == 0 and h in
             set([o for o, _ in FRAMES]) | set(o for o, _, _, _ in SPEC)]
    thin = [(h, c) for h, c in filled.items()
            if 0 < c < n * 0.5]
    print("\ncolumn fill:")
    for h, _, _, _ in resolved:
        pass
    for h in [o for o, _ in FRAMES] + [o for o, _, _, _ in SPEC]:
        pct = 100.0 * filled[h] / n if n else 0
        flag = "" if pct > 99 else ("  <-- EMPTY" if pct == 0 else "  <-- partial")
        if pct < 100:
            print(f"  {h:24s} {pct:5.1f}%{flag}")
    if all(filled[h] == n for h in
           [o for o, _ in FRAMES] + [o for o, _, _, _ in SPEC]):
        print("  all columns 100% filled")

    if gps_src != "none":
        tot = sum(gps_from.values()) or 1
        print(f"\nposition source: {100.0 * gps_from['primary'] / tot:.1f}% {gps_src}"
              f", {100.0 * gps_from['fallback'] / tot:.1f}% raw gps.csv"
              f", {100.0 * gps_from['none'] / tot:.1f}% unavailable")

    if a.copy_images and used_images:
        os.makedirs(a.copy_images, exist_ok=True)
        n_cp = 0
        for rel in sorted(used_images):
            s_ = os.path.join(src, rel)
            if os.path.exists(s_):
                d_ = os.path.join(a.copy_images, rel.replace("/", "__"))
                shutil.copy2(s_, d_)
                n_cp += 1
        print(f"\ncopied {n_cp} images -> {a.copy_images}")

    if tmp:
        print(f"\n(zip was extracted to {tmp}; images referenced in the CSV live there)")


if __name__ == "__main__":
    main()
